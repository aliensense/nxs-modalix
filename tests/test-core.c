// SPDX-License-Identifier: GPL-2.0-only
/*
 * test-core.c - nxs-csi2-core against a camera door of the NXS Device Interface
 *
 * Copyright (C) 2026 Aliensense
 *
 * Each test builds a description, serves it from a fake door and drives
 * the core as an adapter does: the probe through the header, the region
 * table and the paged window, the maskless commit and its windows, the
 * epoch the commit runs under, and the controls by row id and shape. The
 * last tests probe nxs-csi2.c, the sub-device, on the same door.
 */

#include "adapter.h"
#include "fake-door.h"
#include "nxs-csi2-core.h"

extern bool kstub_verbose;

static int failures;
static const char *current;

#define CHECK(cond) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL %s: %s:%d: %s\n", current, __FILE__, __LINE__, #cond); \
		failures++; \
	} \
} while (0)

/* ---- descriptions ------------------------------------------------------ */

struct desc {
	u8 buf[3 * NXS_DESC_PAGE_SIZE];
	u32 len;
	/* Where the open trailer's count byte sits. */
	u32 trailer;
};

static void desc_trailer(struct desc *d)
{
	d->trailer = d->len;
	d->buf[d->len++] = 0;
}

static u8 *desc_record(struct desc *d, u8 type, u32 len)
{
	u8 *rec = d->buf + d->len + 3;

	d->buf[d->len] = type;
	d->buf[d->len + 1] = len & 0xff;
	d->buf[d->len + 2] = len >> 8;
	memset(rec, 0, len);
	d->len += 3 + len;
	d->buf[d->trailer]++;

	return rec;
}

static void put16(u8 *p, u16 v)
{
	p[0] = v & 0xff;
	p[1] = v >> 8;
}

static void put32(u8 *p, u32 v)
{
	put16(p, v & 0xffff);
	put16(p + 2, v >> 16);
}

/* One PARAMS row: a range of min, max and step, or an enum of @n u16 values. */
static void row_range(u8 *row, const char *name, const char *unit, u16 id, u8 kind, u8 flags,
		      u32 min, u32 max, u32 step, u32 def)
{
	strncpy((char *)row + NXS_ROW_FIELD_NAME, name, NXS_ROW_NAME_LEN - 1);
	strncpy((char *)row + NXS_ROW_FIELD_UNIT, unit, NXS_ROW_UNIT_LEN);
	put16(row + NXS_ROW_FIELD_ID, id);
	row[NXS_ROW_FIELD_TYPE] = NXS_ROW_TYPE_RANGE;
	row[NXS_ROW_FIELD_KIND] = kind;
	row[NXS_ROW_FIELD_FLAGS] = flags;
	row[NXS_ROW_FIELD_COUNT] = 3;
	put32(row + NXS_ROW_FIELD_DEFAULT, def);
	put32(row + NXS_ROW_FIELD_VALUES, min);
	put32(row + NXS_ROW_FIELD_VALUES + 4, max);
	put32(row + NXS_ROW_FIELD_VALUES + 8, step);
}

static void row_enum(u8 *row, const char *name, u16 id, u8 kind, u8 n, u32 def)
{
	unsigned int i;

	strncpy((char *)row + NXS_ROW_FIELD_NAME, name, NXS_ROW_NAME_LEN - 1);
	put16(row + NXS_ROW_FIELD_ID, id);
	row[NXS_ROW_FIELD_KIND] = kind;
	row[NXS_ROW_FIELD_COUNT] = n;
	put32(row + NXS_ROW_FIELD_DEFAULT, def);
	for (i = 0; i < n; i++)
		put16(row + NXS_ROW_FIELD_VALUES + 2 * i, i);
}

/* The rows of the manual's IMX900 head, §14.1: seven rows, the camera's. */
#define IMX900_ROWS	7
/* Where a camera trailer's PARAMS rows start: its count, the identity record and the PARAMS head. */
#define ROWS_AT		(1 + 3 + 64 + 3)

static void imx900_rows(u8 *rows)
{
	row_range(rows + 0 * NXS_ROW_SIZE, "exposure", "us", NXS_PARAM_ID_EXPOSURE_US,
		  NXS_PARAM_KIND_APPLY, 0, 4, 82241492, 1, 4216);
	row_range(rows + 1 * NXS_ROW_SIZE, "fps", "mfps", NXS_PARAM_ID_FRAME_RATE_MFPS,
		  NXS_PARAM_KIND_APPLY, 0, 12, 215843, 1, 215843);
	row_range(rows + 2 * NXS_ROW_SIZE, "gain", "mdB", NXS_PARAM_ID_GAIN_MDB,
		  NXS_PARAM_KIND_APPLY, 0, 0, 48000, 100, 0);
	row_enum(rows + 3 * NXS_ROW_SIZE, "trigger", NXS_PARAM_ID_TRIGGER, NXS_PARAM_KIND_RUN, 2, 0);
	row_enum(rows + 4 * NXS_ROW_SIZE, "stream", NXS_PARAM_ID_STREAM, NXS_PARAM_KIND_GATE, 2, 0);
	row_enum(rows + 5 * NXS_ROW_SIZE, "mode", NXS_PARAM_ID_MODE, NXS_PARAM_KIND_RUN, 4, 0);
	row_range(rows + 6 * NXS_ROW_SIZE, "line_time", "ns", NXS_PARAM_ID_LINE_TIME_NS,
		  NXS_PARAM_KIND_RUN, NXS_ROW_FLAG_GRAPH, 4902, 8215, 1, 4902);
}

/* The modes the door serves: the manual's four, or the first of them alone. */
static unsigned int mode_total = 4;

/* The CSI-2 data type each mode row names: the manual's RAW10 and RAW12 unless a test sets another. */
static u8 mode_type[4] = {
	NXS_CSI2_DATA_TYPE_RAW10, NXS_CSI2_DATA_TYPE_RAW10,
	NXS_CSI2_DATA_TYPE_RAW12, NXS_CSI2_DATA_TYPE_RAW10,
};

/*
 * The first mode_total of the manual's four modes, in a CAMERA_MAP record
 * after its head and law rows. Byte 4 of a row is reserved and reads 0.
 */
static void camera_map(struct desc *d)
{
	static const struct { u16 w, h; u32 fps; u8 phase; } modes[4] = {
		{ 1032, 776, 215843, 2 }, { 1920, 1080, 160488, 0 },
		{ 2064, 1552, 72067, 0 }, { 2064, 1552, 117028, 0 },
	};
	const unsigned int head = NXS_CAMERA_MAP_HEAD_SIZE;
	const unsigned int law = NXS_CAMERA_LAW_ROW_SIZE;
	u8 *rec = desc_record(d, NXS_TRAILER_RECORD_CAMERA_MAP,
			      head + mode_total * (law + NXS_MODE_ENTRY_SIZE) + NXS_CAMERA_MAP_TAIL_SIZE);
	unsigned int i;

	rec[NXS_CAMERA_MAP_FIELD_MODE_COUNT] = mode_total;
	put16(rec + NXS_CAMERA_MAP_FIELD_GAIN_FACTOR, 1);
	for (i = 0; i < mode_total; i++) {
		u8 *m = rec + head + mode_total * law + i * NXS_MODE_ENTRY_SIZE;

		put32(rec + head + i * law + NXS_CAMERA_LAW_FIELD_LINE_TIME_NS, 4902);
		put16(m + NXS_MODE_ENTRY_WIDTH, modes[i].w);
		put16(m + NXS_MODE_ENTRY_HEIGHT, modes[i].h);
		m[NXS_MODE_ENTRY_LANES] = 4;
		put16(m + NXS_MODE_ENTRY_RATE_MBPS, 2376);
		m[NXS_MODE_ENTRY_DATA_TYPE] = mode_type[i];
		m[NXS_MODE_ENTRY_FLAGS] = (i ? 0 : NXS_MODE_FLAG_DEFAULT) | NXS_MODE_FLAG_TRIGGERABLE;
		put32(m + NXS_MODE_ENTRY_FPS_MAX_MILLI, modes[i].fps);
		m[NXS_MODE_ENTRY_MODE_VALUE] = i;
		m[NXS_MODE_ENTRY_PIXEL_PHASE] = modes[i].phase;
	}
}

/* A LIST row after the rows: its id, its value count, and its ROW_VALUES record ahead of the PARAMS. */
struct list_shape {
	u16 id;
	unsigned int n;
	bool first;
};

static const struct list_shape filter_list = { NXS_PARAM_ID_CUSTOM, 20, false };

/* The ROW_VALUES record of row @index: 1000, 1007 and on. */
static void list_record(struct desc *d, unsigned int index, const struct list_shape *list)
{
	u8 *rec = desc_record(d, NXS_TRAILER_RECORD_ROW_VALUES, 4 + 4 * list->n);
	unsigned int i;

	put16(rec, index);
	put16(rec + 2, list->n);
	for (i = 0; i < list->n; i++)
		put32(rec + 4 + 4 * i, 1000 + 7 * i);
}

/* A record of a type the map header does not name, between the rows and the camera map. */
#define STRAY_TYPE	(NXS_TRAILER_RECORD_VENDOR_BASE - 1)
static u8 stray_type = STRAY_TYPE;
/* Its length, -1 for no such record, and where its type byte sits in the description. */
static int stray_len = -1;
static u32 stray_at;
/* It comes after the camera map instead, the trailer's last record. */
static bool stray_last;

/* Its bytes read as the head of a PARAMS record longer than any description. */
static void stray_record(struct desc *d)
{
	u8 *rec;
	int i;

	stray_at = d->len;
	rec = desc_record(d, stray_type, stray_len);
	for (i = 0; i < stray_len; i++)
		rec[i] = i % 3 ? 0xff : NXS_TRAILER_RECORD_PARAMS;
}

/*
 * The camera trailer: an identity, @pad bytes of a record no host reads,
 * the seven rows and @extra custom range rows after them, a LIST row of
 * @list's shape when @list is not NULL, the stray record when stray_len
 * says so, then the camera map, and the stray record last with stray_last.
 */
static void camera_trailer(struct desc *d, u32 pad, unsigned int extra,
			   const struct list_shape *list)
{
	unsigned int n = IMX900_ROWS + extra + !!list;
	unsigned int i;
	u8 *rows;

	desc_trailer(d);
	desc_record(d, NXS_TRAILER_RECORD_IDENTITY, 64);
	if (pad)
		desc_record(d, NXS_TRAILER_RECORD_VENDOR_BASE, pad);
	if (list && list->first)
		list_record(d, IMX900_ROWS + extra, list);
	rows = desc_record(d, NXS_TRAILER_RECORD_PARAMS, n * NXS_ROW_SIZE);
	imx900_rows(rows);
	for (i = 0; i < extra; i++) {
		char name[16];

		snprintf(name, sizeof(name), "custom_%u", i);
		row_range(rows + (IMX900_ROWS + i) * NXS_ROW_SIZE, name, "", NXS_PARAM_ID_CUSTOM,
			  NXS_PARAM_KIND_APPLY, 0, 0, 1000, 1, 0);
	}
	if (list) {
		u8 *row = rows + (IMX900_ROWS + extra) * NXS_ROW_SIZE;

		row_enum(row, "filter", list->id, NXS_PARAM_KIND_APPLY, 0, 1000);
		row[NXS_ROW_FIELD_TYPE] = NXS_ROW_TYPE_LIST;
		if (!list->first)
			list_record(d, IMX900_ROWS + extra, list);
	}
	if (stray_len >= 0 && !stray_last)
		stray_record(d);
	camera_map(d);
	if (stray_len >= 0 && stray_last)
		stray_record(d);
}

static struct desc d1, d2;
static struct fake_door door;
static struct nxs_csi2_core core;

/* The door with the manual's head, its CELLS region at @cells for @capacity rows. */
static void serve_list(u16 cells, u16 capacity, u32 pad, unsigned int extra,
		       const struct list_shape *list)
{
	unsigned int n = IMX900_ROWS + extra + !!list;
	unsigned int i;

	memset(&d1, 0, sizeof(d1));
	camera_trailer(&d1, pad, extra, list);
	fake_door_init(&door, cells, capacity, d1.buf, d1.len);
	fake_door_counts(&door, n, 1);
	door.trigger_row = 3;
	door.stream_row = 4;
	fake_door_row(&door, 0, NXS_PARAM_KIND_APPLY, 4216, 4, 19000, 1);
	fake_door_row(&door, 1, NXS_PARAM_KIND_APPLY, 215843, 12, 215843, 1);
	fake_door_row(&door, 2, NXS_PARAM_KIND_APPLY, 0, 0, 48000, 100);
	fake_door_row(&door, 3, NXS_PARAM_KIND_RUN, 0, 0, 1, 1);
	fake_door_row(&door, 4, NXS_PARAM_KIND_GATE, 0, 0, 1, 1);
	fake_door_row(&door, 5, NXS_PARAM_KIND_RUN, 0, 0, 3, 1);
	fake_door_row(&door, 6, NXS_PARAM_KIND_RUN, 4902, 4902, 8215, 1);
	for (i = IMX900_ROWS; i < n; i++)
		fake_door_row(&door, i, NXS_PARAM_KIND_APPLY, 0, 0,
			      i < IMX900_ROWS + extra ? 1000 : list->n - 1, 1);
	fake_door_use(&door);
	kstub_devm_release(&door.client.dev);
	memset(&core, 0, sizeof(core));
}

static void serve(u16 cells, u16 capacity, u32 pad, unsigned int extra, bool list)
{
	serve_list(cells, capacity, pad, extra, list ? &filter_list : NULL);
}

static void begin(const char *name)
{
	current = name;
}

/* The bus lock was taken and released in pairs, and no transfer broke its rule. */
static void check_lock(void)
{
	CHECK(door.adapter.locked == 0);
	CHECK(door.adapter.lock_errors == 0);
	CHECK(door.adapter.quirk_errors == 0);
}

/* ---- the probe --------------------------------------------------------- */

static void test_probe_reads_the_header_and_the_description(void)
{
	const struct nxs_csi2_mode *mode;

	begin("probe reads the header and the description");
	serve(0x1000, 256, 0, 0, false);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.read);
	CHECK(core.param_count == IMX900_ROWS && core.door_rows == IMX900_ROWS);
	CHECK(core.mode_count == 4 && core.capacity == 256 && core.cells == 0x1000);
	CHECK(core.release[0] == 1 && core.release[1] == 4 && core.release[2] == 0);
	CHECK(!strcmp(core.rows[0].name, "exposure") && core.rows[0].id == NXS_PARAM_ID_EXPOSURE_US);
	CHECK(core.rows[0].live == 4216 && core.rows[0].range[NXS_CSI2_MAX] == 19000);
	CHECK(core.rows[2].range[NXS_CSI2_STEP] == 100);
	CHECK(core.rows[6].live == 4902 && core.rows[6].range[NXS_CSI2_MIN] == 4902);
	CHECK(nxs_csi2_core_row(&core, NXS_PARAM_ID_MODE) == 5);
	CHECK(nxs_csi2_core_row(&core, NXS_PARAM_ID_STREAM) == 4);
	mode = nxs_csi2_core_find_mode(&core, 2);
	CHECK(mode && mode->width == 2064 && mode->height == 1552 && mode->bit_depth == 12);
	CHECK(mode && mode->lanes == 4 && mode->rate_mbps == 2376 && mode->phase == 0);
	CHECK(core.modes[0].flags & NXS_MODE_FLAG_DEFAULT);
	CHECK(nxs_csi2_core_mbus_code(&core.modes[0], 0) == MEDIA_BUS_FMT_SGBRG10_1X10);
	check_lock();
}

static void test_probe_writes_nothing_for_one_page(void)
{
	unsigned int i;
	bool wrote = false;

	begin("a description of one page reads with no write");
	serve(0x1000, 256, 0, 0, false);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	for (i = 0; i < door.log_count; i++)
		wrote |= !door.log[i].read;
	CHECK(!wrote);
	CHECK(door.log[0].read && door.log[0].reg == 0 && door.log[0].len == NXS_MAP_LATCH_SIZE);
}

static void test_probe_gates_the_door(void)
{
	begin("probe takes MAP_ID 0xC4, DOOR 2 and a release of its MAJOR");
	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_RELEASE + 1] = 2;
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.release[1] == 2);

	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_RELEASE + 1] = 4;
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);

	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_RELEASE] = 2;
	CHECK(nxs_csi2_core_init(&core, &door.client) == -ENODEV);

	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_DOOR] = NXS_DOOR_MAIN;
	CHECK(nxs_csi2_core_init(&core, &door.client) == -ENODEV);

	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_MAP_ID] = 0xAB;
	CHECK(nxs_csi2_core_init(&core, &door.client) == -ENODEV);

	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_PERSONALITY_COUNT] = 0;
	CHECK(nxs_csi2_core_init(&core, &door.client) == -ENOENT);

	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_PARAM_COUNT] = IMX900_ROWS + 1;
	CHECK(nxs_csi2_core_init(&core, &door.client) == -EBADMSG);
}

/* The release the map header names: MAJOR and MINOR, from the low byte. */
#define OWN_MAJOR	(NXS_RELEASE_VALUE & 0xff)
#define OWN_MINOR	((NXS_RELEASE_VALUE >> 8) & 0xff)

static void test_probe_takes_a_later_minor(void)
{
	static const u8 later[][2] = { { OWN_MINOR + 1, 0 }, { OWN_MINOR + 1, 7 }, { 0xff, 0xff } };
	char line[64];
	unsigned int i;

	begin("probe takes a door of its MAJOR at a later MINOR and any PATCH, its description as it knows it");
	for (i = 0; i < ARRAY_SIZE(later); i++) {
		serve(0x1000, 256, 0, 0, false);
		door.map[NXS_MAP_REG_RELEASE + 1] = later[i][0];
		door.map[NXS_MAP_REG_RELEASE + 2] = later[i][1];
		kstub_log_clear();
		CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
		CHECK(core.read);
		CHECK(core.release[0] == OWN_MAJOR && core.release[1] == later[i][0] &&
		      core.release[2] == later[i][1]);
		CHECK(core.param_count == IMX900_ROWS && core.mode_count == 4);
		CHECK(core.param_count && !strcmp(core.rows[6].name, "line_time"));
		snprintf(line, sizeof(line), "camera door of release %u.%u.%u at 0x31: ", OWN_MAJOR,
			 later[i][0], later[i][1]);
		CHECK(kstub_log_holds(line));
		check_lock();
	}
}

static void test_probe_refuses_a_later_major(void)
{
	static const u8 other[][2] = { { OWN_MAJOR + 1, OWN_MINOR }, { OWN_MAJOR + 1, OWN_MINOR + 1 },
				       { 0xff, 0 } };
	char line[96];
	unsigned int i;

	begin("probe refuses a door of a later MAJOR with ENODEV and names both releases");
	for (i = 0; i < ARRAY_SIZE(other); i++) {
		serve(0x1000, 256, 0, 0, false);
		door.map[NXS_MAP_REG_RELEASE] = other[i][0];
		door.map[NXS_MAP_REG_RELEASE + 1] = other[i][1];
		kstub_log_clear();
		CHECK(nxs_csi2_core_init(&core, &door.client) == -ENODEV);
		CHECK(!core.read && !core.param_count);
		snprintf(line, sizeof(line),
			 "camera door at 0x31: release %u.%u.0 of another MAJOR, this driver of release %s reads MAJOR %u",
			 other[i][0], other[i][1], NXS_VERSION, OWN_MAJOR);
		CHECK(kstub_log_holds(line));
		check_lock();
	}
}

/* An NXS Pod of release 1.2 at the door: it serves no RELEASE, and the cell reads 0. False: updated to the header's release. */
static void serve_an_earlier_major(bool earlier)
{
	put32(door.map + NXS_MAP_REG_RELEASE, earlier ? 0 : NXS_RELEASE_VALUE);
}

static void test_a_door_of_an_earlier_major_is_read_again_once_it_was_updated(void)
{
	static const u8 earlier[][3] = { { 0, 0, 0 }, { OWN_MAJOR - 1, OWN_MINOR, 0 }, { OWN_MAJOR - 1, 0xff, 0xff } };
	char line[128];
	unsigned int i;

	begin("a door of an earlier MAJOR answers EPROTONOSUPPORT, named once, and reads once it was updated");
	for (i = 0; i < ARRAY_SIZE(earlier); i++) {
		serve(0x1000, 256, 0, 0, false);
		memcpy(door.map + NXS_MAP_REG_RELEASE, earlier[i], sizeof(earlier[i]));
		kstub_log_clear();
		CHECK(nxs_csi2_core_init(&core, &door.client) == -EPROTONOSUPPORT);
		CHECK(!core.read && !core.param_count && !core.door.layout.header);
		snprintf(line, sizeof(line),
			 "camera door at 0x31: release %u.%u.%u, and this driver of release %s reads MAJOR %u: update the device with nxs compose",
			 earlier[i][0], earlier[i][1], earlier[i][2], NXS_VERSION, OWN_MAJOR);
		CHECK(kstub_log_holds(line));
		/* A door still of the earlier MAJOR says nothing again. */
		kstub_log_clear();
		CHECK(nxs_csi2_core_init(&core, &door.client) == -EPROTONOSUPPORT);
		CHECK(!kstub_log_holds("camera door at 0x31: release"));
		serve_an_earlier_major(false);
		CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
		CHECK(core.read && core.param_count > 0);
		/* One that went back to it does. */
		memcpy(door.map + NXS_MAP_REG_RELEASE, earlier[i], sizeof(earlier[i]));
		CHECK(nxs_csi2_core_init(&core, &door.client) == -EPROTONOSUPPORT);
		CHECK(kstub_log_holds(line));
		check_lock();
	}
}

/* The rows and the modes the core read, field by field. */
static struct nxs_csi2_row want_rows[IMX900_ROWS];
static struct nxs_csi2_mode want_modes[NXS_MODE_TABLE_MAX];
static unsigned int want_mode_count;

static void keep_reading(void)
{
	memcpy(want_rows, core.rows, sizeof(want_rows));
	memcpy(want_modes, core.modes, sizeof(want_modes));
	want_mode_count = core.mode_count;
}

static void check_same_reading(void)
{
	unsigned int i;

	CHECK(core.param_count == IMX900_ROWS && core.mode_count == want_mode_count);
	if (core.param_count != IMX900_ROWS)
		return;
	for (i = 0; i < IMX900_ROWS; i++) {
		const struct nxs_csi2_row *a = &core.rows[i];
		const struct nxs_csi2_row *b = &want_rows[i];

		CHECK(!strcmp(a->name, b->name) && a->id == b->id && a->index == b->index);
		CHECK(a->type == b->type && a->kind == b->kind && a->flags == b->flags);
		CHECK(a->count == b->count && a->def == b->def && a->live == b->live && a->std == b->std);
		CHECK(!memcmp(a->values, b->values, sizeof(a->values)));
		CHECK(!memcmp(a->range, b->range, sizeof(a->range)));
		CHECK(!a->list && !b->list);
	}
	CHECK(!memcmp(core.modes, want_modes, sizeof(want_modes)));
}

static void test_probe_skips_a_record_of_a_type_it_does_not_know(void)
{
	u32 plain;

	begin("a record of a type the core does not know, between known ones, is skipped by its own length");
	serve(0x1000, 256, 0, 0, false);
	plain = d1.len;
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	keep_reading();

	stray_len = 37;
	serve(0x1000, 256, 0, 0, false);
	stray_len = -1;
	CHECK(d1.len == plain + 3 + 37);
	CHECK(d1.buf[stray_at] == STRAY_TYPE && d1.buf[stray_at + 3] == NXS_TRAILER_RECORD_PARAMS);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.read);
	check_same_reading();
	check_lock();
}

static void test_probe_refuses_a_stray_record_past_the_description(void)
{
	static const u32 past[] = { 1, 2, 0xffff };
	unsigned int i;

	begin("a record of a type the core does not know whose length runs past the description is a bad message");
	for (i = 0; i < 2 * ARRAY_SIZE(past); i++) {
		/* Last in its trailer, no record head after it stops the walk. */
		stray_last = i >= ARRAY_SIZE(past);
		stray_len = 37;
		serve(0x1000, 256, 0, 0, false);
		stray_len = -1;
		stray_last = false;
		CHECK(d1.buf[stray_at] == STRAY_TYPE);
		CHECK((stray_at + 3 + 37 == d1.len) == (i >= ARRAY_SIZE(past)));
		put16(d1.buf + stray_at + 1,
		      min_t(u32, d1.len - (stray_at + 3) + past[i % ARRAY_SIZE(past)], 0xffff));
		CHECK(nxs_csi2_core_init(&core, &door.client) == -EBADMSG);
		CHECK(!core.read && !core.param_count);
		check_lock();
	}
}

static void test_probe_skips_a_stray_record_of_length_0_by_its_head(void)
{
	begin("a record of a type the core does not know and length 0 is skipped by its head, as libnxs skips it");
	serve(0x1000, 256, 0, 0, false);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	keep_reading();

	stray_len = 0;
	serve(0x1000, 256, 0, 0, false);
	stray_len = -1;
	CHECK(d1.buf[stray_at] == STRAY_TYPE && !d1.buf[stray_at + 1] && !d1.buf[stray_at + 2]);
	CHECK(d1.buf[stray_at + 3] == NXS_TRAILER_RECORD_CAMERA_MAP);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	check_same_reading();
	check_lock();
}

static void test_probe_line_counts_the_modes(void)
{
	begin("the probe line names 1 mode and 4 modes");
	mode_total = 1;
	serve(0x1000, 256, 0, 0, false);
	kstub_log_clear();
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.mode_count == 1);
	CHECK(kstub_log_holds(", 7 rows, 1 mode, "));
	mode_total = 4;
	serve(0x1000, 256, 0, 0, false);
	kstub_log_clear();
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(kstub_log_holds(", 7 rows, 4 modes, "));
}

/* The manual's mode rows: a RAW10 row gives depth 10 and a RAW12 row depth 12, byte 4 at 0. */
static void test_modes_take_their_depth_from_the_data_type(void)
{
	const u8 *row;

	begin("a RAW10 and a RAW12 mode row give depths 10 and 12 and their bus codes, byte 4 at 0");
	serve(0x1000, 256, 0, 0, false);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.mode_count == 4);
	row = core.desc + ROWS_AT + IMX900_ROWS * NXS_ROW_SIZE + 3 + NXS_CAMERA_MAP_HEAD_SIZE +
	      4 * NXS_CAMERA_LAW_ROW_SIZE;
	CHECK(row[4] == 0 && row[NXS_MODE_ENTRY_DATA_TYPE] == NXS_CSI2_DATA_TYPE_RAW10);
	CHECK(row[2 * NXS_MODE_ENTRY_SIZE + 4] == 0);
	CHECK(row[2 * NXS_MODE_ENTRY_SIZE + NXS_MODE_ENTRY_DATA_TYPE] == NXS_CSI2_DATA_TYPE_RAW12);
	CHECK(core.modes[0].bit_depth == 10 && core.modes[2].bit_depth == 12);
	CHECK(nxs_csi2_core_mbus_code(&core.modes[0], 0) == MEDIA_BUS_FMT_SGBRG10_1X10);
	CHECK(nxs_csi2_core_mbus_code(&core.modes[1], 0) == MEDIA_BUS_FMT_SRGGB10_1X10);
	CHECK(nxs_csi2_core_mbus_code(&core.modes[2], 0) == MEDIA_BUS_FMT_SRGGB12_1X12);
	CHECK(nxs_csi2_core_mbus_code(&core.modes[2], NXS_FLIP_X | NXS_FLIP_Y) ==
	      MEDIA_BUS_FMT_SBGGR12_1X12);
	CHECK(nxs_csi2_core_find_geometry(&core, 2064, 1552, 12) == &core.modes[2]);
	CHECK(nxs_csi2_core_find_geometry(&core, 2064, 1552, 10) == &core.modes[3]);
	check_lock();
}

/* Mode 1 of the manual's four rows names @code: the core leaves it out and logs it, the code in hex. */
static void check_mode_left_out(u8 code, const char *line)
{
	mode_type[1] = code;
	serve(0x1000, 256, 0, 0, false);
	mode_type[1] = NXS_CSI2_DATA_TYPE_RAW10;
	kstub_log_clear();
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.mode_count == 3);
	CHECK(!nxs_csi2_core_find_mode(&core, 1));
	CHECK(nxs_csi2_core_find_mode(&core, 2) == &core.modes[1]);
	CHECK(!nxs_csi2_core_find_geometry(&core, 1920, 1080, 0));
	CHECK(kstub_log_holds(line));
	CHECK(kstub_log_holds(", 7 rows, 3 modes, "));
	check_lock();
}

static void test_a_yuv_mode_is_left_out(void)
{
	begin("a mode row of data type 0x1E, YUV 4:2:2 8-bit, is left out and logged");
	check_mode_left_out(NXS_CSI2_DATA_TYPE_YUV422_8,
			    "[warn] mode 1: CSI-2 data type 0x1e, no media bus code for it, not offered");
}

static void test_a_mode_of_an_unnamed_data_type_is_left_out(void)
{
	begin("a mode row of a data type the map header does not name is left out and logged");
	CHECK(!nxs_csi2_data_type_sample_bits(0x29) && !nxs_csi2_data_type_pixel_bits(0x29));
	check_mode_left_out(0x29, "[warn] mode 1: CSI-2 data type 0x29, no media bus code for it, not offered");
}

static void test_probe_is_ready_on_a_description_and_a_personality(void)
{
	begin("probe is ready on DESC_SIZE and PERSONALITY_COUNT, the modes from the CAMERA_MAP record");
	serve(0x1000, 256, 0, 0, false);
	/* The header names no payload: 0x0007 to 0x0009 are reserved and read 0. */
	CHECK(!door.map[0x0007] && !door.map[0x0008] && !door.map[0x0009]);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.mode_count == 4);

	serve(0x1000, 256, 0, 0, false);
	door.desc_size = 0;
	CHECK(nxs_csi2_core_init(&core, &door.client) == -ENOENT);
	CHECK(!core.read);

	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_PERSONALITY_COUNT] = 0;
	CHECK(nxs_csi2_core_init(&core, &door.client) == -ENOENT);
	check_lock();
}

static void test_rows_by_family(void)
{
	const u32 at = 1 + 3 + 64 + 3 + NXS_ROW_FIELD_ID;
	struct v4l2_ctrl_handler hdl = { };

	begin("a row's id is a family byte above an id: the camera family's are standard, others custom");
	serve(0x1000, 256, 0, 3, false);
	put16(d1.buf + at + (IMX900_ROWS + 0) * NXS_ROW_SIZE, NXS_PARAM_ID_POSITION);
	put16(d1.buf + at + (IMX900_ROWS + 1) * NXS_ROW_SIZE, NXS_PARAM_ID_ENABLE);
	put16(d1.buf + at + (IMX900_ROWS + 2) * NXS_ROW_SIZE, NXS_PARAM_ID_PART);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(nxs_csi2_core_row(&core, NXS_PARAM_ID_EXPOSURE_US) == 0);
	CHECK(nxs_csi2_core_row(&core, NXS_PARAM_ID_TRIGGER) == 3);
	CHECK(nxs_csi2_core_row(&core, NXS_PARAM_ID_STREAM) == 4);
	CHECK(nxs_csi2_core_row(&core, NXS_PARAM_ID_LINE_TIME_NS) == 6);
	CHECK(nxs_csi2_core_row(&core, NXS_PARAM_ID_POSITION) == -1);
	CHECK(nxs_csi2_core_row(&core, NXS_PARAM_ID_ENABLE) == -1);
	CHECK(nxs_csi2_core_row(&core, NXS_PARAM_ID_PART) == -1);
	CHECK(!core.rows[IMX900_ROWS].std && !core.rows[IMX900_ROWS + 1].std &&
	      !core.rows[IMX900_ROWS + 2].std);
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	CHECK(kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, IMX900_ROWS)));
	CHECK(kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, IMX900_ROWS + 1)));
	CHECK(kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, IMX900_ROWS + 2)));
	kstub_ctrl_handler_free(&hdl);
	check_lock();
}

static void test_probe_finds_the_cells_by_the_region_table(void)
{
	begin("the cells sit where the region table says, at the declared capacity");
	serve(0x2400, 300, 0, 0, false);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.cells == 0x2400 && core.capacity == 300);
	CHECK(core.rows[0].live == 4216 && core.rows[0].range[NXS_CSI2_MAX] == 19000);
	CHECK(core.rows[2].range[NXS_CSI2_STEP] == 100);

	serve(0x2400, 300, 0, 0, false);
	door.map[NXS_MAP_REG_REGION_TABLE] = NXS_REGION_TYPE_SAMPLES;
	CHECK(nxs_csi2_core_init(&core, &door.client) == -ENODEV);
}

static void test_probe_reads_a_description_of_two_pages(void)
{
	begin("a description past 32 KB reads page by page through DESC_PAGE");
	serve(0x1000, 256, 40000, 0, false);
	CHECK(door.desc_size > NXS_DESC_PAGE_SIZE);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.param_count == IMX900_ROWS && !strcmp(core.rows[6].name, "line_time"));
	CHECK(nxs_csi2_core_find_mode(&core, 3) != NULL);
	/* The door serves page 0 already: the core writes page 1, then 0 back. */
	CHECK(door.page_writes == 2);
	CHECK(door.pages[0] == 1 && door.pages[1] == 0);
	CHECK(door.desc_page == 0);
	check_lock();
}

static void test_probe_resets_a_page_left_set(void)
{
	begin("a DESC_PAGE another host left set reads page 0 first, and ends at 0 after an error");
	serve(0x1000, 256, 0, 0, false);
	door.desc_page = 1;
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.param_count == IMX900_ROWS);
	CHECK(door.page_writes == 1 && door.pages[0] == 0 && door.desc_page == 0);
	check_lock();

	serve(0x1000, 256, 40000, 0, false);
	door.cut_window_read = 2;
	CHECK(nxs_csi2_core_init(&core, &door.client) == -EIO);
	CHECK(door.desc_page == 0);
	check_lock();
}

static void test_probe_takes_a_list_before_its_rows(void)
{
	static const struct list_shape ahead = { NXS_PARAM_ID_CUSTOM, 20, true };

	begin("a ROW_VALUES record ahead of the PARAMS record binds to its row");
	serve_list(0x1000, 256, 0, 0, &ahead);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.param_count == IMX900_ROWS + 1);
	if (core.param_count <= IMX900_ROWS)
		return;
	CHECK(core.rows[IMX900_ROWS].count == 20);
	CHECK(nxs_csi2_row_value(&core.rows[IMX900_ROWS], 19) == 1000 + 7 * 19);
}

static void test_probe_reads_again_when_the_epoch_moved(void)
{
	begin("a description that moved under its read is read again");
	serve(0x1000, 256, 0, 0, false);
	memset(&d2, 0, sizeof(d2));
	camera_trailer(&d2, 0, 0, NULL);
	strcpy((char *)d2.buf + 1 + 3 + 64 + 3 + 6 * NXS_ROW_SIZE, "line_ns");
	door.next_desc = d2.buf;
	door.next_desc_size = d2.len;
	door.move_after_reads = 1;
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(!strcmp(core.rows[6].name, "line_ns"));
	CHECK(core.epoch == 1);
}

static void test_probe_reads_in_the_adapters_pieces(void)
{
	static const struct i2c_adapter_quirks quirks = { .max_read_len = NXS_MAP_LATCH_SIZE };
	unsigned int window = 0;
	unsigned int i;

	begin("the description reads in the pieces the adapter takes");
	serve(0x1000, 256, 0, 0, false);
	door.adapter.quirks = &quirks;
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(door.log[0].reg == 0 && door.log[0].len == NXS_MAP_LATCH_SIZE);
	for (i = 1; i < door.log_count; i++)
		window += door.log[i].reg >= 0x8000;
	CHECK(window == DIV_ROUND_UP(door.desc_size, NXS_MAP_LATCH_SIZE));
	CHECK(core.param_count == IMX900_ROWS);
	check_lock();
}

static void test_probe_refuses_an_adapter_short_of_the_header(void)
{
	static const struct i2c_adapter_quirks quirks = { .max_read_len = NXS_MAP_LATCH_SIZE - 1 };

	begin("an adapter that cannot read the header at once is refused before any transfer");
	serve(0x1000, 256, 0, 0, false);
	door.adapter.quirks = &quirks;
	CHECK(nxs_csi2_core_init(&core, &door.client) == -EOPNOTSUPP);
	CHECK(door.log_count == 0);
	check_lock();
}

static void test_rows_past_255_and_a_list(void)
{
	struct v4l2_ctrl_handler hdl = { };
	struct nxs_csi2_rows rows = { };
	const unsigned int last = IMX900_ROWS + 293 - 1;
	struct v4l2_ctrl *ctrl;

	begin("u16 row indices, and an enum of 20 values from its ROW_VALUES record");
	serve(0x1000, 512, 0, 293, true);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.param_count == 301);
	CHECK(!strcmp(core.rows[last].name, "custom_292") && core.rows[last].index == last);
	CHECK(core.rows[300].count == 20 && nxs_csi2_row_value(&core.rows[300], 19) == 1000 + 7 * 19);
	CHECK(core.rows[300].range[NXS_CSI2_MAX] == 19);

	nxs_csi2_core_session(&core, true);
	nxs_csi2_core_stage(&core, last, 777);
	nxs_csi2_rows_add(&rows, last);
	CHECK(nxs_csi2_core_commit(&core, &rows, "row 299") == 0);
	CHECK(fake_door_cell(&door, 0, last) == 777);
	CHECK(fake_door_cell(&door, 4, last) == 777);

	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, 300));
	CHECK(ctrl && ctrl->type == V4L2_CTRL_TYPE_INTEGER_MENU && ctrl->maximum == 19);
	CHECK(ctrl && ctrl->qmenu_int[19] == 1000 + 7 * 19);
	CHECK(ctrl && ctrl->default_value == 0);
	if (ctrl) {
		ctrl->val = 19;
		CHECK(ctrl->ops->s_ctrl(ctrl) == 0);
		CHECK(fake_door_cell(&door, 0, 300) == 1000 + 7 * 19);
	}
	CHECK(kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, last)) != NULL);
	kstub_ctrl_handler_free(&hdl);
	check_lock();
}

/* ---- the commit -------------------------------------------------------- */

static void commit_rows(const unsigned int *idx, unsigned int n, const u32 *values, int expect)
{
	struct nxs_csi2_rows rows = { };
	unsigned int i;

	for (i = 0; i < n; i++) {
		nxs_csi2_core_stage(&core, idx[i], values[i]);
		nxs_csi2_rows_add(&rows, idx[i]);
	}
	CHECK(nxs_csi2_core_commit(&core, &rows, "test") == expect);
}

static void ready(void)
{
	serve(0x1000, 256, 0, 0, false);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	nxs_csi2_core_session(&core, true);
	fake_door_clear_log(&door);
}

static void test_commit_is_maskless(void)
{
	static const unsigned int idx[] = { 0, 2 };
	static const u32 values[] = { 20000, 1200 };
	u16 step = 0x1000 + 12 * 256;
	u16 staged = 0x1000 + 16 * 256;
	const struct fake_xfer *x = door.log;

	begin("a commit reads STEP, writes the staged cells, reads RUN_MS, writes COMMIT 1 and reads STATE once");
	ready();
	commit_rows(idx, 2, values, 0);
	CHECK(door.log_count == 8);
	CHECK(x[0].read && x[0].reg == NXS_MAP_REG_STATE &&
	      x[0].len == NXS_MAP_REG_DESCRIPTOR_EPOCH + 1 - NXS_MAP_REG_STATE);
	CHECK(x[1].read && x[1].reg == step && x[1].len == 4);
	CHECK(x[2].read && x[2].reg == step + 8 && x[2].len == 4);
	CHECK(!x[3].read && x[3].reg == staged && x[3].len == 4);
	CHECK(!x[4].read && x[4].reg == staged + 8 && x[4].len == 4);
	CHECK(x[5].read && x[5].reg == NXS_MAP_REG_RUN_MS && x[5].len == 2);
	CHECK(!x[6].read && x[6].reg == NXS_MAP_REG_COMMIT && x[6].len == 1 &&
	      x[6].first == NXS_COMMIT_APPLY);
	CHECK(x[7].read && x[7].reg == NXS_MAP_REG_STATE);
	/* The host waits the painted RUN_MS, the APPLY bound 3 ms plus 5. */
	CHECK(x[7].at_us - x[6].at_us >= 8000);
	CHECK(x[0].locked && x[1].locked && x[7].locked);
	CHECK(fake_door_cell(&door, 0, 0) == 20000 && fake_door_cell(&door, 0, 2) == 1200);
	CHECK(door.apply_count == 1 && door.commit_count == 1);
	check_lock();
}

static void test_commit_writes_adjacent_rows_at_once(void)
{
	static const unsigned int idx[] = { 0, 1, 2 };
	static const u32 values[] = { 5000, 100000, 600 };

	begin("adjacent rows read their STEP in one read and stage in one write");
	ready();
	commit_rows(idx, 3, values, 0);
	CHECK(door.log_count == 6);
	CHECK(door.log[1].read && door.log[1].reg == 0x1000 + 12 * 256 && door.log[1].len == 12);
	CHECK(!door.log[2].read && door.log[2].reg == 0x1000 + 16 * 256 && door.log[2].len == 12);
	CHECK(fake_door_cell(&door, 0, 1) == 100000);
}

static void test_commit_leaves_out_a_row_that_takes_no_value(void)
{
	static const unsigned int idx[] = { 0, 1 };
	static const u32 values[] = { 5000, 100000 };
	static const unsigned int rate[] = { 1 };

	begin("a row whose STEP reads 0 is never staged");
	ready();
	/* The rate takes no value now: a trigger the host tool set, say. */
	fake_door_row(&door, 1, NXS_PARAM_KIND_APPLY, 215843, 12, 215843, 0);
	commit_rows(idx, 2, values, 0);
	CHECK(door.fault_count == 0 && door.apply_count == 1);
	CHECK(fake_door_cell(&door, 0, 0) == 5000);
	CHECK(fake_door_cell(&door, 4, 1) == 0 && fake_door_cell(&door, 0, 1) == 215843);
	CHECK(!door.log[2].read && door.log[2].len == 4);
	CHECK(!nxs_csi2_row_takes_value(&core.rows[1]));

	fake_door_clear_log(&door);
	commit_rows(rate, 1, values + 1, 0);
	CHECK(door.commit_count == 0 && door.fault_count == 0);
	check_lock();
}

static void test_commit_refuses_a_run_ms_of_0(void)
{
	static const unsigned int idx[] = { 2 };
	static const u32 values[] = { 1200 };

	begin("a RUN_MS of 0 for a staged set discards it with no COMMIT 1");
	ready();
	door.no_run_ms = true;
	commit_rows(idx, 1, values, -EPROTO);
	CHECK(door.commit_count == 1 && door.commits[0] == NXS_COMMIT_DISCARD);
	CHECK(door.apply_count == 0 && fake_door_cell(&door, 0, 2) == 0);
	check_lock();
}

static void test_commit_splits_the_kinds(void)
{
	static const unsigned int idx[] = { 2, 3 };
	static const u32 values[] = { 600, 1 };

	begin("rows of two kinds commit as two sets");
	ready();
	commit_rows(idx, 2, values, 0);
	CHECK(door.commit_count == 2 && door.apply_count == 2);
	CHECK(fake_door_cell(&door, 0, 3) == 1);
}

static void test_a_row_of_the_retired_kind_3(void)
{
	static const unsigned int idx[] = { IMX900_ROWS };
	static const u32 values[] = { 600 };
	struct v4l2_ctrl_handler hdl = { };

	begin("a row whose KIND reads the retired 3 takes no control, and the door refuses its commit");
	serve(0x1000, 256, 0, 1, false);
	d1.buf[1 + 3 + 64 + 3 + IMX900_ROWS * NXS_ROW_SIZE + NXS_ROW_FIELD_KIND] = 3;
	door.kind[IMX900_ROWS] = 3;
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.rows[IMX900_ROWS].kind == 3);
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	CHECK(!kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, IMX900_ROWS)));
	kstub_ctrl_handler_free(&hdl);
	nxs_csi2_core_session(&core, true);
	fake_door_clear_log(&door);
	commit_rows(idx, 1, values, -EINVAL);
	CHECK(door.fault_count == 1 && fake_door_cell(&door, 0, IMX900_ROWS) == 0);
	check_lock();
}

static void test_commit_reports_the_fault(void)
{
	static const unsigned int idx[] = { 2 };
	static const u32 values[] = { 600 };

	begin("a set the door refuses ends FAULT with its errno");
	ready();
	door.read_only[2] = true;
	commit_rows(idx, 1, values, -EINVAL);
	CHECK(door.fault_count == 1 && fake_door_cell(&door, 0, 2) == 0);
	check_lock();
}

static void test_commit_runs_under_the_epoch(void)
{
	static const unsigned int idx[] = { 2 };
	static const u32 values[] = { 600 };
	struct nxs_csi2_status status;
	bool changed = false;

	begin("a commit under an epoch that moved ends stale and writes nothing");
	ready();
	door.epoch++;
	commit_rows(idx, 1, values, -ESTALE);
	CHECK(door.log_count == 1 && door.log[0].read);
	CHECK(nxs_csi2_core_read_status(&core, &status) == 0);
	CHECK(status.epoch == 1);
	CHECK(nxs_csi2_core_changed(&core, &status, &changed) == 0 && changed);
	check_lock();
}

static void test_commit_discards_a_cut_staging_write(void)
{
	static const unsigned int idx[] = { 0, 2 };
	static const u32 values[] = { 20000, 1200 };

	begin("a staging write the bus cut ends with COMMIT 2");
	ready();
	door.cut_reg = 0x1000 + 16 * 256 + 8;
	commit_rows(idx, 2, values, -EIO);
	CHECK(door.commit_count == 1 && door.commits[0] == NXS_COMMIT_DISCARD);
	CHECK(!door.marked[0] && door.apply_count == 0);
	CHECK(fake_door_cell(&door, 0, 0) == 4216);
	check_lock();
}

static void test_commit_tells_a_cut_commit_by_the_counts(void)
{
	static const unsigned int idx[] = { 2 };
	static const u32 values[] = { 1200 };
	unsigned int n;

	begin("a COMMIT write the bus cut is told by the counts after RUN_MS");
	ready();
	door.cut_reg = NXS_MAP_REG_COMMIT;
	door.cut_taken = true;
	commit_rows(idx, 1, values, 0);
	n = door.log_count;
	CHECK(n == 6 && door.log[n - 1].read && door.log[n - 1].at_us - door.log[n - 2].at_us >= 8000);
	CHECK(fake_door_cell(&door, 0, 2) == 1200);

	ready();
	door.cut_reg = NXS_MAP_REG_COMMIT;
	door.cut_taken = false;
	commit_rows(idx, 1, values, -EIO);
	CHECK(door.commit_count == 1 && door.commits[0] == NXS_COMMIT_DISCARD);
	CHECK(fake_door_cell(&door, 0, 2) == 0 && door.apply_count == 0);
	check_lock();
}

static void test_commit_waits_for_a_session(void)
{
	static const unsigned int idx[] = { 2 };
	static const u32 values[] = { 600 };

	begin("a set with no session open waits in the held rows");
	ready();
	nxs_csi2_core_session(&core, false);
	commit_rows(idx, 1, values, 0);
	CHECK(door.log_count == 0 && nxs_csi2_core_holds(&core));
	nxs_csi2_core_session(&core, true);
	CHECK(nxs_csi2_core_commit_held(&core) == 0);
	CHECK(!nxs_csi2_core_holds(&core) && fake_door_cell(&door, 0, 2) == 600);
}

static void test_commit_ends_busy_at_step_1(void)
{
	static const unsigned int idx[] = { 2 };
	static const u32 values[] = { 600 };

	begin("a door BUSY at step 1 ends the attempt with EBUSY, the bus released and nothing written");
	ready();
	door.busy_until_us = door.now_us + 100000;
	commit_rows(idx, 1, values, -EBUSY);
	CHECK(door.log_count == 1 && door.log[0].read && door.log[0].reg == NXS_MAP_REG_STATE);
	CHECK(!nxs_csi2_core_holds(&core) && fake_door_cell(&door, 4, 2) == 0);
	check_lock();
}

static void test_commit_holds_at_an_inert_door(void)
{
	static const unsigned int idx[] = { 2 };
	static const u32 values[] = { 600 };

	begin("a door INERT at step 1 takes nothing, and the rows wait in the held rows");
	ready();
	door.state = NXS_MAP_STATE_INERT;
	commit_rows(idx, 1, values, NXS_CSI2_INERT);
	CHECK(door.log_count == 1 && door.log[0].read);
	CHECK(nxs_csi2_core_holds(&core) && fake_door_cell(&door, 4, 2) == 0);
	check_lock();
	door.state = NXS_MAP_STATE_READY;
	CHECK(nxs_csi2_core_commit_held(&core) == 0);
	CHECK(!nxs_csi2_core_holds(&core) && fake_door_cell(&door, 0, 2) == 600);
	check_lock();
}

static void test_commit_ends_busy_past_run_ms(void)
{
	static const unsigned int idx[] = { 2 };
	static const u32 values[] = { 600 };
	unsigned int n;

	begin("BUSY at the one STATE read after RUN_MS is the device's failure: EBUSY");
	ready();
	door.run_ms = 50;
	commit_rows(idx, 1, values, -EBUSY);
	n = door.log_count;
	CHECK(door.commit_count == 1 && door.commits[0] == NXS_COMMIT_APPLY);
	CHECK(door.log[n - 1].read && door.log[n - 1].reg == NXS_MAP_REG_STATE);
	CHECK(door.log[n - 1].at_us - door.log[n - 2].at_us < 50000);
	check_lock();
}

static void test_commit_discards_a_cut_run_ms_read(void)
{
	static const unsigned int idx[] = { 2 };
	static const u32 values[] = { 600 };

	begin("a RUN_MS read the bus cut ends with COMMIT 2 and no COMMIT 1");
	ready();
	door.cut_read = NXS_MAP_REG_RUN_MS;
	commit_rows(idx, 1, values, -EIO);
	CHECK(door.commit_count == 1 && door.commits[0] == NXS_COMMIT_DISCARD);
	CHECK(!door.marked[2] && door.apply_count == 0 && fake_door_cell(&door, 0, 2) == 0);
	check_lock();
}

static void test_commit_held_commits_the_trigger_first(void)
{
	static const unsigned int idx[] = { 2, 3 };
	static const u32 values[] = { 600, 1 };
	const u16 staged = 0x1000 + 16 * 256;
	unsigned int writes = 0;
	u16 first = 0;
	u16 second = 0;
	unsigned int i;

	begin("the held rows commit the trigger row alone first, then the rest");
	ready();
	nxs_csi2_core_session(&core, false);
	commit_rows(idx, 2, values, 0);
	CHECK(door.log_count == 0 && nxs_csi2_core_holds(&core));
	nxs_csi2_core_session(&core, true);
	CHECK(nxs_csi2_core_commit_held(&core) == 0);
	for (i = 0; i < door.log_count; i++) {
		const struct fake_xfer *x = &door.log[i];

		if (x->read || x->reg < staged || x->reg >= staged + 4 * 256)
			continue;
		if (!writes++)
			first = x->reg;
		else
			second = x->reg;
	}
	CHECK(writes == 2 && first == staged + 4 * 3 && second == staged + 4 * 2);
	CHECK(door.commit_count == 2 && door.apply_count == 2);
	CHECK(!nxs_csi2_core_holds(&core));
	check_lock();
}

static void test_commit_translates_the_devices_errnos(void)
{
	static const struct { u8 dev; int linux_errno; } table[] = {
		{ NXS_DEV_ETIMEDOUT, ETIMEDOUT }, { NXS_DEV_ESTALE, ESTALE },
		{ NXS_DEV_ENOTSUP, EOPNOTSUPP }, { NXS_DEV_EILSEQ, EILSEQ },
		{ NXS_DEV_ECANCELED, ECANCELED }, { NXS_DEV_EBADMSG, EBADMSG },
		{ NXS_DEV_ENODATA, ENODATA }, { NXS_DEV_EBUSY, EBUSY },
	};
	static const unsigned int idx[] = { 2 };
	static const u32 values[] = { 600 };
	unsigned int i;

	begin("a FAULT's ERROR reads in the kernel's numbering, the six that differ among them");
	for (i = 0; i < ARRAY_SIZE(table); i++) {
		ready();
		door.read_only[2] = true;
		door.refuse_error = table[i].dev;
		commit_rows(idx, 1, values, -table[i].linux_errno);
	}
	check_lock();
}

/* ---- a commit another committer asks for ------------------------------ */

/* The STAGED cell of row 0 of a door of 256 rows whose CELLS region is at 0x1000. */
#define ASKED_STAGED	(0x1000 + 16 * 256)
#define ASKED_BUS	7

/* The door read and in the core's list, its device of @kind. */
static void asked_ready(u8 kind)
{
	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_MODULE_KIND] = kind;
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	nxs_csi2_core_join(&core);
	fake_door_clear_log(&door);
}

static struct nxs_door_commit asked_request(u16 addr, u8 count)
{
	struct nxs_door_commit request = {
		.bus = ASKED_BUS,
		.addr = addr,
		.staged = ASKED_STAGED,
		.count = count,
	};

	return request;
}

/* The exposure and the gain, rows 0 and 2: two staging writes. */
static const struct nxs_door_row asked_rows[] = {
	{ .index = 0, .value = 20000 },
	{ .index = 2, .value = 1200 },
};

static void test_an_asked_window_holds_the_bus_from_its_first_read_to_its_verdict(void)
{
	struct nxs_door_commit request = asked_request(0x31, 2);
	struct nxs_door_commit answer;
	const struct fake_xfer *x = door.log;
	unsigned int i;

	begin("an asked window holds the bus from its first read to its verdict, in the manual's order");
	asked_ready(NXS_MODULE_KIND_FIXED);
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows, &answer) == 0);
	CHECK(door.log_count == 6);
	for (i = 0; i < door.log_count; i++)
		CHECK(x[i].locked && x[i].addr == 0x31);
	CHECK(x[0].read && x[0].reg == NXS_MAP_REG_STATE &&
	      x[0].len == NXS_MAP_REG_DESCRIPTOR_EPOCH + 1 - NXS_MAP_REG_STATE);
	CHECK(!x[1].read && x[1].reg == ASKED_STAGED && x[1].len == 4);
	CHECK(!x[2].read && x[2].reg == ASKED_STAGED + 8 && x[2].len == 4);
	CHECK(x[3].read && x[3].reg == NXS_MAP_REG_RUN_MS && x[3].len == 2);
	CHECK(!x[4].read && x[4].reg == NXS_MAP_REG_COMMIT && x[4].len == 1 &&
	      x[4].first == NXS_COMMIT_APPLY);
	CHECK(x[5].read && x[5].reg == NXS_MAP_REG_STATE);
	/* The painted RUN_MS on the door's clock: the APPLY bound 3 ms plus 5. */
	CHECK(answer.run_ms == 8 && x[5].at_us - x[4].at_us >= 8000 && answer.held_ms >= 8);
	CHECK(answer.state == NXS_MAP_STATE_READY && answer.error == 0);
	CHECK(fake_door_cell(&door, 0, 0) == 20000 && fake_door_cell(&door, 0, 2) == 1200);
	CHECK(door.apply_count == 1 && door.commit_count == 1);
	nxs_csi2_core_leave(&core);
	check_lock();
}

/* Another client's read of the status, as a volatile control's or an I2C_RDWR of user space. */
static u8 other_pointer[2] = { NXS_MAP_REG_STATE >> 8, NXS_MAP_REG_STATE & 0xff };
static u8 other_status[NXS_MAP_REG_DESCRIPTOR_EPOCH + 1 - NXS_MAP_REG_STATE];
static struct i2c_msg other_read[2] = {
	{ .addr = 0x31, .len = sizeof(other_pointer), .buf = other_pointer },
	{ .addr = 0x31, .flags = I2C_M_RD, .len = sizeof(other_status), .buf = other_status },
};
static unsigned int other_reads;

static void other_client_reads(struct fake_door *d)
{
	other_reads++;
	i2c_transfer(&d->adapter, other_read, 2);
}

static void test_a_transfer_of_another_client_never_lands_in_an_asked_window(void)
{
	struct nxs_door_commit request = asked_request(0x31, 2);
	struct nxs_door_commit answer;
	unsigned int i;

	begin("another client's transfer at any gap of an asked window waits for its verdict");
	asked_ready(NXS_MODULE_KIND_FIXED);
	door.between = other_client_reads;
	other_reads = 0;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows, &answer) == 0);
	door.between = NULL;
	/*
	 * One read at each of the window's six transfers: after the first
	 * read, after each staging write, after the RUN_MS read, in the
	 * silence after COMMIT and after the verdict.
	 */
	CHECK(other_reads == 6 && door.log_count == 12);
	for (i = 0; i < 6; i++)
		CHECK(door.log[i].locked);
	for (i = 6; i < door.log_count; i++)
		CHECK(!door.log[i].locked && door.log[i].read && door.log[i].reg == NXS_MAP_REG_STATE);
	CHECK(door.apply_count == 1 && door.fault_count == 0);
	nxs_csi2_core_leave(&core);
	check_lock();
}

static void test_an_asked_window_runs_at_the_pods_main_door(void)
{
	struct nxs_door_commit request = asked_request(0x30, 1);
	struct nxs_door_commit answer;
	unsigned int i;

	begin("an asked window at an NXS Pod's main door names the address below the client's");
	asked_ready(NXS_MODULE_KIND_POD);
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows + 1, &answer) == 0);
	CHECK(door.log_count == 5 && answer.state == NXS_MAP_STATE_READY);
	for (i = 0; i < door.log_count; i++)
		CHECK(door.log[i].locked && door.log[i].addr == 0x30);
	CHECK(fake_door_cell(&door, 0, 2) == 1200);
	nxs_csi2_core_leave(&core);
	check_lock();

	begin("an NXS Camera's door serves its own address alone, on its own bus");
	asked_ready(NXS_MODULE_KIND_FIXED);
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows + 1, &answer) == -ENODEV);
	request.addr = 0x32;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows + 1, &answer) == -ENODEV);
	request.addr = 0x10;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows + 1, &answer) == -ENODEV);
	request.addr = 0x31;
	request.bus = ASKED_BUS + 1;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows + 1, &answer) == -ENODEV);
	CHECK(door.log_count == 0 && answer.state == 0);
	nxs_csi2_core_leave(&core);
	request.bus = ASKED_BUS;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows + 1, &answer) == -ENODEV);
	CHECK(door.log_count == 0);
	check_lock();
}

static void test_an_asked_window_stages_nothing_at_a_busy_an_inert_or_a_moved_door(void)
{
	struct nxs_door_commit request = asked_request(0x31, 2);
	struct nxs_door_commit answer;

	begin("an asked window at a door BUSY, INERT or of another epoch reads once and writes nothing");
	asked_ready(NXS_MODULE_KIND_FIXED);
	door.busy_until_us = door.now_us + 100000;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows, &answer) == -EBUSY);
	CHECK(door.log_count == 1 && door.log[0].read && answer.state == 0);
	door.busy_until_us = 0;
	fake_door_clear_log(&door);
	door.state = NXS_MAP_STATE_INERT;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows, &answer) == -ENODATA);
	CHECK(door.log_count == 1 && door.log[0].read && answer.state == 0);
	door.state = NXS_MAP_STATE_READY;
	fake_door_clear_log(&door);
	request.epoch = 1;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows, &answer) == -ESTALE);
	CHECK(door.log_count == 1 && door.log[0].read && answer.state == 0);
	CHECK(fake_door_cell(&door, 4, 0) == 0 && fake_door_cell(&door, 4, 2) == 0);
	nxs_csi2_core_leave(&core);
	check_lock();
}

static void test_an_asked_window_tells_a_commit_the_door_never_took(void)
{
	struct nxs_door_commit request = asked_request(0x31, 2);
	struct nxs_door_commit answer;

	begin("an asked window whose counts stood still ends EPROTO after COMMIT 2");
	asked_ready(NXS_MODULE_KIND_FIXED);
	door.drop_commit = true;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows, &answer) == -EPROTO);
	CHECK(door.commit_count == 2 && door.commits[0] == NXS_COMMIT_APPLY &&
	      door.commits[1] == NXS_COMMIT_DISCARD);
	CHECK(!door.marked[0] && !door.marked[2] && door.apply_count == 0);
	CHECK(fake_door_cell(&door, 0, 0) == 4216 && answer.state == NXS_MAP_STATE_READY);
	nxs_csi2_core_leave(&core);
	check_lock();
}

static void test_an_asked_window_refuses_rows_out_of_order_and_a_staged_address_not_the_doors(void)
{
	static const struct nxs_door_row backwards[] = { { .index = 2 }, { .index = 0 } };
	static const struct nxs_door_row twice[] = { { .index = 2 }, { .index = 2 } };
	static const struct nxs_door_row reserved[] = { { .index = 2, .reserved = 1 } };
	static const struct nxs_door_row past[] = { { .index = 256 } };
	struct nxs_door_commit request = asked_request(0x31, 2);
	struct nxs_door_commit answer;

	begin("an asked window refuses a malformed request with EINVAL before any transfer");
	asked_ready(NXS_MODULE_KIND_FIXED);
	CHECK(nxs_csi2_core_door_commit(&request, backwards, &answer) == -EINVAL);
	CHECK(nxs_csi2_core_door_commit(&request, twice, &answer) == -EINVAL);
	request.count = 1;
	CHECK(nxs_csi2_core_door_commit(&request, reserved, &answer) == -EINVAL);
	CHECK(nxs_csi2_core_door_commit(&request, past, &answer) == -EINVAL);
	request.staged = ASKED_STAGED + 4;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows, &answer) == -EINVAL);
	request.staged = ASKED_STAGED;
	request.reserved[5] = 1;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows, &answer) == -EINVAL);
	request.reserved[5] = 0;
	/* Byte 17, the one after the floor, is reserved too, and refused before the lookup. */
	((u8 *)&request)[17] = 1;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows, &answer) == -EINVAL);
	request.bus = ASKED_BUS + 1;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows, &answer) == -EINVAL);
	((u8 *)&request)[17] = 0;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows, &answer) == -ENODEV);
	request.bus = ASKED_BUS;
	/* The count is read before a row: 65 rows of a two-row array are never read. */
	request.count = NXS_DOOR_ROWS_MAX + 1;
	CHECK(nxs_csi2_core_door_commit(&request, asked_rows, &answer) == -EINVAL);
	CHECK(door.log_count == 0 && answer.state == 0);
	nxs_csi2_core_leave(&core);
	check_lock();
}

static void test_the_empty_set_waits_its_floor(void)
{
	struct nxs_door_commit request = asked_request(0x31, 0);
	struct nxs_door_commit answer;
	const struct fake_xfer *x = door.log;

	begin("the empty set writes COMMIT 1 and waits the floor whatever RUN_MS reads");
	asked_ready(NXS_MODULE_KIND_FIXED);
	request.floor_ms = 9;
	CHECK(nxs_csi2_core_door_commit(&request, NULL, &answer) == 0);
	CHECK(door.log_count == 4 && x[0].read && x[1].read && x[1].reg == NXS_MAP_REG_RUN_MS);
	CHECK(!x[2].read && x[2].reg == NXS_MAP_REG_COMMIT && x[2].first == NXS_COMMIT_APPLY);
	CHECK(x[3].read && x[3].reg == NXS_MAP_REG_STATE && x[3].at_us - x[2].at_us >= 9000);
	CHECK(answer.run_ms == 0 && answer.state == NXS_MAP_STATE_READY && door.commit_count == 1);
	nxs_csi2_core_leave(&core);
	check_lock();
}

static void test_the_request_is_32_bytes_and_a_row_8(void)
{
	begin("the request is 32 bytes and a row 8, each field at its offset");
	CHECK(sizeof(struct nxs_door_commit) == 32 && sizeof(struct nxs_door_row) == 8);
	CHECK(offsetof(struct nxs_door_commit, rows) == 0);
	CHECK(offsetof(struct nxs_door_commit, bus) == 8);
	CHECK(offsetof(struct nxs_door_commit, addr) == 10);
	CHECK(offsetof(struct nxs_door_commit, staged) == 12);
	CHECK(offsetof(struct nxs_door_commit, count) == 14);
	CHECK(offsetof(struct nxs_door_commit, epoch) == 15);
	/* The floor is one byte, the byte after it reserved: the type is the floor's bound. */
	CHECK(offsetof(struct nxs_door_commit, floor_ms) == 16 &&
	      sizeof(((struct nxs_door_commit *)0)->floor_ms) == 1);
	CHECK(offsetof(struct nxs_door_commit, run_ms) == 18);
	CHECK(offsetof(struct nxs_door_commit, held_ms) == 20);
	CHECK(offsetof(struct nxs_door_commit, state) == 24);
	CHECK(offsetof(struct nxs_door_commit, error) == 25);
	CHECK(offsetof(struct nxs_door_commit, reserved) == 26);
	CHECK(offsetof(struct nxs_door_row, index) == 0);
	CHECK(offsetof(struct nxs_door_row, reserved) == 2);
	CHECK(offsetof(struct nxs_door_row, value) == 4);
}

/* NXS_DOOR_COMMIT on the node, as a program's ioctl() reaches it, native or 32-bit. */
static long door_ioctl(bool compat, unsigned int cmd, struct nxs_door_commit *request)
{
	struct file file = { .f_op = kstub_misc->fops };
	const struct file_operations *fops = kstub_misc->fops;

	return compat ? fops->compat_ioctl(&file, cmd, (unsigned long)request) :
			fops->unlocked_ioctl(&file, cmd, (unsigned long)request);
}

static void test_the_device_copies_a_request_in_and_its_answer_out(void)
{
	struct nxs_door_row rows[2] = { asked_rows[0], asked_rows[1] };
	struct nxs_door_commit request = asked_request(0x31, 2);

	begin("/dev/nxs-door copies a request in, runs its window and copies the answer out");
	CHECK(kstub_module_init() == 0);
	CHECK(kstub_misc && !strcmp(kstub_misc->name, "nxs-door") &&
	      kstub_misc->minor == MISC_DYNAMIC_MINOR);
	asked_ready(NXS_MODULE_KIND_FIXED);
	request.rows = (uintptr_t)rows;
	CHECK(door_ioctl(false, NXS_DOOR_COMMIT, &request) == 0);
	CHECK(request.state == NXS_MAP_STATE_READY && request.run_ms == 8 && request.held_ms >= 8);
	CHECK(request.rows == (uintptr_t)rows && request.count == 2 && request.addr == 0x31);
	CHECK(fake_door_cell(&door, 0, 0) == 20000 && fake_door_cell(&door, 0, 2) == 1200);

	begin("a 32-bit program's request takes the same path");
	request = asked_request(0x31, 2);
	request.rows = (uintptr_t)rows;
	rows[1].value = 2400;
	CHECK(door_ioctl(true, NXS_DOOR_COMMIT, &request) == 0);
	CHECK(request.state == NXS_MAP_STATE_READY && fake_door_cell(&door, 0, 2) == 2400);

	begin("a pointer the copy faults ends EFAULT with no transfer, and the count bounds the rows first");
	fake_door_clear_log(&door);
	request = asked_request(0x31, 2);
	request.rows = (uintptr_t)rows;
	kstub_user_fault = &rows[1];
	CHECK(door_ioctl(false, NXS_DOOR_COMMIT, &request) == -EFAULT);
	request.count = NXS_DOOR_ROWS_MAX + 1;
	CHECK(door_ioctl(false, NXS_DOOR_COMMIT, &request) == -EINVAL);
	kstub_user_fault = &request;
	CHECK(door_ioctl(false, NXS_DOOR_COMMIT, &request) == -EFAULT);
	kstub_user_fault = NULL;
	CHECK(door_ioctl(false, NXS_DOOR_COMMIT, NULL) == -EFAULT);
	CHECK(door_ioctl(false, NXS_DOOR_COMMIT + 1, &request) == -ENOTTY);
	CHECK(door.log_count == 0);

	begin("a request that does not copy in ends EFAULT before any lookup, with the copy out working");
	request = asked_request(0x31, 2);
	request.rows = (uintptr_t)rows;
	/* The bytes from the floor on fault: the kernel's copy zeroes them, and the door's fields stand. */
	kstub_user_fault_in = &request.floor_ms;
	CHECK(door_ioctl(false, NXS_DOOR_COMMIT, &request) == -EFAULT);
	kstub_user_fault_in = NULL;
	CHECK(door.log_count == 0 && request.state == 0 && request.run_ms == 0);
	nxs_csi2_core_leave(&core);
	kstub_module_exit();
	CHECK(!kstub_misc);
	check_lock();
}

static void test_mode_run(void)
{
	begin("a mode run stages the MODE row and commits it alone");
	ready();
	CHECK(nxs_csi2_core_run_mode(&core, nxs_csi2_core_find_mode(&core, 2)) == 0);
	CHECK(fake_door_cell(&door, 4, 5) == 2 && fake_door_cell(&door, 0, 5) == 2);
	CHECK(door.commit_count == 1);
	/* The RUN bound 400 ms plus 5. */
	CHECK(door.log[door.log_count - 1].at_us - door.log[door.log_count - 2].at_us >= 405000);
	check_lock();
}

static void test_mode_run_while_streaming(void)
{
	static const unsigned int mode_row[] = { 5 };
	static const unsigned int trigger_row[] = { 3 };
	static const u32 two[] = { 2 };
	static const u32 one[] = { 1 };

	begin("a RUN while streaming is refused, the trigger alone runs, and a mode run parks first and leaves the gate");
	ready();
	fake_door_row(&door, 4, NXS_PARAM_KIND_GATE, 1, 0, 1, 1);
	commit_rows(mode_row, 1, two, -EINVAL);
	CHECK(door.fault_count == 1 && fake_door_cell(&door, 0, 5) == 0);
	commit_rows(trigger_row, 1, one, 0);
	CHECK(fake_door_cell(&door, 0, 3) == 1 && fake_door_cell(&door, 0, 4) == 1);
	fake_door_clear_log(&door);
	CHECK(nxs_csi2_core_run_mode(&core, nxs_csi2_core_find_mode(&core, 2)) == 0);
	CHECK(door.commit_count == 2 && door.fault_count == 1);
	CHECK(fake_door_cell(&door, 0, 4) == 0 && fake_door_cell(&door, 0, 5) == 2);
	check_lock();
}

static void test_status_reads_the_stream_and_the_mode_in_the_rows(void)
{
	struct nxs_csi2_status status;

	begin("a session reads the stream and the mode in the LIVE cells of the STREAM and MODE rows");
	ready();
	door.map[0x0007] = 0xaa;
	door.map[0x0008] = 0xaa;
	door.map[0x0009] = 0xaa;
	fake_door_row(&door, 4, NXS_PARAM_KIND_GATE, 1, 0, 1, 1);
	fake_door_row(&door, 5, NXS_PARAM_KIND_RUN, 2, 0, 3, 1);
	CHECK(nxs_csi2_core_read_status(&core, &status) == 0);
	CHECK(status.stream == 1 && status.current_mode == 2);
	/* The two rows are adjacent: one read of both LIVE cells after the header's. */
	CHECK(door.log_count == 2 && door.log[1].read && door.log[1].reg == 0x1000 + 4 * 4 &&
	      door.log[1].len == 8);
	door.state = NXS_MAP_STATE_INERT;
	CHECK(nxs_csi2_core_read_status(&core, &status) == 0);
	CHECK(status.current_mode == NXS_CSI2_NO_MODE);
	door.state = NXS_MAP_STATE_READY;
	fake_door_clear_log(&door);
	CHECK(nxs_csi2_core_park(&core) == 0);
	CHECK(door.commit_count == 1 && fake_door_cell(&door, 0, 4) == 0);
	check_lock();
}

static void test_tree_modes_against_the_map(void)
{
	begin("a tree mode of another camera and a rate within 0.1 fps log a note, a rate past it warns, every map mode reached logs nothing");
	ready();
	kstub_log_clear();
	CHECK(nxs_csi2_core_check_tree_mode(&core, 2, 2064, 1552, 10, 117028) == &core.modes[3]);
	CHECK(!kstub_log_holds("mode2"));
	CHECK(nxs_csi2_core_check_tree_mode(&core, 1, 1920, 1080, 10, 160491) == &core.modes[1]);
	CHECK(kstub_log_holds("[info] mode1: 160.491 fps in the device tree, the camera map tops at 160.488"));
	CHECK(nxs_csi2_core_check_tree_mode(&core, 1, 1920, 1080, 10, 160588) == &core.modes[1]);
	CHECK(!nxs_csi2_core_check_tree_mode(&core, 3, 4096, 2160, 10, 30000));
	CHECK(kstub_log_holds("[info] mode3: 4096x2160 at 10 bits is in the device tree and not in the camera map"));
	nxs_csi2_core_check_tree_reach(&core, BIT(0) | BIT(1) | BIT(2) | BIT(3));
	CHECK(!kstub_log_holds("reaches"));
	CHECK(!kstub_log_holds("[warn]"));
	CHECK(nxs_csi2_core_check_tree_mode(&core, 1, 1920, 1080, 10, 160589) == &core.modes[1]);
	CHECK(kstub_log_holds("[warn] mode1: 160.589 fps in the device tree, the camera map tops at 160.488"));
}

/*
 * The tree of a port that may boot two cameras: the IMX335's 1080p row, then
 * the IMX900's 1080p and full RAW10 rows. The adapter collects the map modes
 * the tree's modes land on, as nxs-csi2-tegra.c does.
 */
static void test_unreached_map_modes_are_named(void)
{
	static const struct {
		u32 width, height;
		u8 bit_depth;
		u64 fps_milli;
	} tree[] = {
		{1920, 1080, 10, 59840},
		{1920, 1080, 10, 141793},
		{2064, 1552, 10, 100233},
	};
	const struct nxs_csi2_mode *mode;
	u32 reached = 0;
	unsigned int i;

	begin("a tree that reaches map modes 1 and 3 names modes 0 and 2 by value, size and depth in one line");
	ready();
	kstub_log_clear();
	for (i = 0; i < ARRAY_SIZE(tree); i++) {
		mode = nxs_csi2_core_check_tree_mode(&core, i, tree[i].width, tree[i].height,
						     tree[i].bit_depth, tree[i].fps_milli);
		CHECK(mode);
		if (mode)
			reached |= BIT(mode - core.modes);
	}
	CHECK(reached == (BIT(1) | BIT(3)));
	nxs_csi2_core_check_tree_reach(&core, reached);
	CHECK(kstub_log_holds("[info] no device-tree mode reaches camera map modes 0 (1032x776 at 10 bits), 2 (2064x1552 at 12 bits)\n"));
	CHECK(!kstub_log_holds("[warn]"));
	kstub_log_clear();
	nxs_csi2_core_check_tree_reach(&core, reached | BIT(2));
	CHECK(kstub_log_holds("[info] no device-tree mode reaches camera map mode 0 (1032x776 at 10 bits)\n"));
}

/* The door of ready() with its camera's name in the IDENTITY record, none for @name NULL. */
static void ready_camera(const char *name)
{
	serve(0x1000, 256, 0, 0, false);
	if (name)
		strncpy((char *)d1.buf + 4 + NXS_IDENTITY_FIELD_COMPATIBLE, name,
			NXS_IDENTITY_FIELD_COMPATIBLE_LEN);
	CHECK(d1.buf[1] == NXS_TRAILER_RECORD_IDENTITY);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	kstub_log_clear();
}

/*
 * Rig 01's tree: the IMX335's 1080p row stands before the IMX900's, and both
 * have the size and the depth of the IMX900's own mode.
 */
static void test_a_tree_mode_belongs_to_the_camera_it_names(void)
{
	begin("a tree mode that names another camera is that camera's, whatever its size");
	ready_camera("framos,imx900");
	CHECK(!strcmp(core.camera, "framos,imx900"));
	CHECK(!nxs_csi2_core_owns_tree_mode(&core, "framos,imx335;"));
	CHECK(nxs_csi2_core_owns_tree_mode(&core, "framos,imx900;"));
	CHECK(nxs_csi2_core_owns_tree_mode(&core, "framos,imx335;framos,imx900;"));
	CHECK(nxs_csi2_core_owns_tree_mode(&core, "framos,imx335;framos,imx900"));
	begin("a name that only begins or ends as the camera's is another camera's");
	CHECK(!nxs_csi2_core_owns_tree_mode(&core, "framos,imx900c;"));
	CHECK(!nxs_csi2_core_owns_tree_mode(&core, "aframos,imx900;"));
	begin("a tree mode that names no camera is every camera's, and a door that names none takes every mode");
	CHECK(nxs_csi2_core_owns_tree_mode(&core, NULL));
	CHECK(nxs_csi2_core_owns_tree_mode(&core, ""));
	ready_camera(NULL);
	CHECK(!core.camera[0]);
	CHECK(nxs_csi2_core_owns_tree_mode(&core, "framos,imx335;"));
	begin("a name that fills its field ends within it");
	ready_camera("acme,a-camera-with-32-characters");
	CHECK(strlen(core.camera) == NXS_IDENTITY_FIELD_COMPATIBLE_LEN);
	CHECK(nxs_csi2_core_owns_tree_mode(&core, "acme,a-camera-with-32-characters;"));
	begin("an identity shorter than its record, the description's last bytes, is read by no name");
	stray_type = NXS_TRAILER_RECORD_IDENTITY;
	stray_len = NXS_IDENTITY_FIELD_COMPATIBLE + 13;
	stray_last = true;
	ready_camera("framos,imx900");
	stray_type = STRAY_TYPE;
	stray_len = -1;
	stray_last = false;
	CHECK(!strcmp(core.camera, "framos,imx900"));
}

static void test_a_session_on_another_cameras_mode_is_warned_of(void)
{
	begin("a session on another camera's mode is warned of by both names and by the mode to ask for");
	ready_camera("framos,imx900");
	nxs_csi2_core_warn_foreign_mode(&core, 0, "framos,imx335;", 1);
	CHECK(kstub_log_holds("[warn] mode0 is framos,imx335's, and this door serves framos,imx900: its rates and its line length are not this camera's, ask for mode1\n"));
	kstub_log_clear();
	nxs_csi2_core_warn_foreign_mode(&core, 0, "framos,imx335;", -1);
	CHECK(kstub_log_holds("[warn] mode0 is framos,imx335's, and this door serves framos,imx900: its rates and its line length are not this camera's, and the device tree has no mode of this size for it\n"));
}

/* ---- the controls ------------------------------------------------------ */

/* The bytes of the first record of @type in @d's first trailer, NULL for none. */
static u8 *desc_find(struct desc *d, u8 type)
{
	u8 *p = d->buf + 1;
	unsigned int r;

	for (r = 0; r < d->buf[0]; r++) {
		if (p[0] == type)
			return p + 3;
		p += 3 + (p[1] | p[2] << 8);
	}

	return NULL;
}

/* The door serves @d next, under a moved epoch, with @rows rows. */
static void serve_next(const struct desc *d, unsigned int rows)
{
	door.desc = d->buf;
	door.desc_size = d->len;
	door.epoch++;
	fake_door_counts(&door, rows, 1);
}

static void test_controls_follow_their_rows_by_name(void)
{
	struct v4l2_ctrl_handler hdl = { };
	struct nxs_csi2_status status;
	struct v4l2_ctrl *ctrl;
	bool changed = false;

	begin("a re-read description keeps a custom row's control on the row of its name and shape");
	serve(0x1000, 256, 0, 2, false);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, 8));
	CHECK(ctrl && ctrl->priv == &core.rows[8]);

	/* The next description drops custom_0: custom_1 moves to row 7. */
	memset(&d2, 0, sizeof(d2));
	camera_trailer(&d2, 0, 1, NULL);
	strcpy((char *)d2.buf + 1 + 3 + 64 + 3 + 7 * NXS_ROW_SIZE, "custom_1");
	door.desc = d2.buf;
	door.desc_size = d2.len;
	door.epoch++;
	fake_door_counts(&door, IMX900_ROWS + 1, 1);
	CHECK(nxs_csi2_core_read_status(&core, &status) == 0);
	CHECK(nxs_csi2_core_changed(&core, &status, &changed) == 0 && changed);
	CHECK(nxs_csi2_core_reread(&core) == 0);
	CHECK(ctrl && ctrl->priv == &core.rows[7] && !(ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, 7));
	CHECK(ctrl && ctrl->priv == &core.orphan && (ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));
	kstub_ctrl_handler_free(&hdl);
}

static void test_controls_follow_a_standard_row_by_its_id(void)
{
	struct v4l2_ctrl_handler hdl = { };
	struct v4l2_ctrl *ctrl;

	begin("a standard row's control follows its id whatever the device names the row");
	serve(0x1000, 256, 0, 0, false);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, 6));
	CHECK(ctrl && ctrl->priv == &core.rows[6]);
	memset(&d2, 0, sizeof(d2));
	camera_trailer(&d2, 0, 0, NULL);
	strcpy((char *)d2.buf + ROWS_AT + 6 * NXS_ROW_SIZE, "tline");
	serve_next(&d2, IMX900_ROWS);
	CHECK(nxs_csi2_core_reread(&core) == 0);
	CHECK(!strcmp(core.rows[6].name, "tline"));
	CHECK(ctrl && ctrl->priv == &core.rows[6] && !(ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));
	CHECK(core.detached_count == 0);
	kstub_ctrl_handler_free(&hdl);
}

static void test_controls_refuse_a_row_of_another_shape(void)
{
	struct v4l2_ctrl_handler hdl = { };
	struct v4l2_ctrl *ctrl;

	begin("a row of the same name and another shape takes no detached control");
	serve(0x1000, 256, 0, 0, true);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, IMX900_ROWS));
	CHECK(ctrl && ctrl->type == V4L2_CTRL_TYPE_INTEGER_MENU && ctrl->maximum == 19);

	/* The enum row filter becomes a range row of the same name. */
	memset(&d2, 0, sizeof(d2));
	camera_trailer(&d2, 0, 1, NULL);
	strcpy((char *)d2.buf + ROWS_AT + IMX900_ROWS * NXS_ROW_SIZE, "filter");
	serve_next(&d2, IMX900_ROWS + 1);
	fake_door_row(&door, IMX900_ROWS, NXS_PARAM_KIND_APPLY, 0, 0, 1000, 1);
	CHECK(nxs_csi2_core_reread(&core) == 0);
	CHECK(core.rows[IMX900_ROWS].type & NXS_ROW_TYPE_RANGE);
	CHECK(ctrl && ctrl->priv == &core.orphan && (ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));
	CHECK(core.rows[IMX900_ROWS].ctrl == NULL && core.detached_count == 1);
	CHECK(nxs_csi2_core_refresh(&core) == 0);
	CHECK(ctrl && ctrl->maximum == 19);

	kstub_ctrl_handler_free(&hdl);

	/* An enum of the same name and count with other values is another shape too. */
	serve(0x1000, 256, 0, 0, true);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, IMX900_ROWS));
	memcpy(&d2, &d1, sizeof(d2));
	put32(desc_find(&d2, NXS_TRAILER_RECORD_ROW_VALUES) + 4, 999);
	serve_next(&d2, IMX900_ROWS + 1);
	CHECK(nxs_csi2_core_reread(&core) == 0);
	CHECK(nxs_csi2_row_value(&core.rows[IMX900_ROWS], 0) == 999);
	CHECK(ctrl && ctrl->priv == &core.orphan && (ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));

	/* The same values again: the control comes back. */
	put32(desc_find(&d2, NXS_TRAILER_RECORD_ROW_VALUES) + 4, 1000);
	serve_next(&d2, IMX900_ROWS + 1);
	CHECK(nxs_csi2_core_reread(&core) == 0);
	CHECK(ctrl && ctrl->priv == &core.rows[IMX900_ROWS] && !(ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));
	kstub_ctrl_handler_free(&hdl);

	/* An unsigned range whose MAX passes S32_MAX takes a 64-bit control, never the 32-bit one. */
	serve(0x1000, 256, 0, 1, false);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, IMX900_ROWS));
	CHECK(ctrl && ctrl->type == V4L2_CTRL_TYPE_INTEGER && ctrl->maximum == 1000);
	memset(&d2, 0, sizeof(d2));
	camera_trailer(&d2, 0, 1, NULL);
	put32(d2.buf + ROWS_AT + IMX900_ROWS * NXS_ROW_SIZE + NXS_ROW_FIELD_VALUES + 4, 0xFFFFFFF0);
	serve_next(&d2, IMX900_ROWS + 1);
	fake_door_row(&door, IMX900_ROWS, NXS_PARAM_KIND_APPLY, 0, 0, 0xFFFFFFF0, 1);
	CHECK(nxs_csi2_core_reread(&core) == 0);
	CHECK(ctrl && ctrl->priv == &core.orphan && (ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));
	CHECK(core.rows[IMX900_ROWS].ctrl == NULL && core.detached_count == 1);
	CHECK(nxs_csi2_core_refresh(&core) == 0);
	CHECK(ctrl && ctrl->maximum == 1000);

	/* Back under S32_MAX, the row takes its control again. */
	put32(d2.buf + ROWS_AT + IMX900_ROWS * NXS_ROW_SIZE + NXS_ROW_FIELD_VALUES + 4, 1000);
	serve_next(&d2, IMX900_ROWS + 1);
	fake_door_row(&door, IMX900_ROWS, NXS_PARAM_KIND_APPLY, 0, 0, 1000, 1);
	CHECK(nxs_csi2_core_reread(&core) == 0);
	CHECK(ctrl && ctrl->priv == &core.rows[IMX900_ROWS] && !(ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));
	kstub_ctrl_handler_free(&hdl);
}

static void test_controls_follow_rows_that_moved_to_a_larger_array(void)
{
	struct v4l2_ctrl_handler hdl = { };
	struct v4l2_ctrl *ctrl;

	begin("a re-read of more rows than the core holds puts every control on the new rows");
	serve(0x1000, 256, 0, 0, false);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.rows_cap == IMX900_ROWS);
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	memset(&d2, 0, sizeof(d2));
	camera_trailer(&d2, 0, 3, NULL);
	serve_next(&d2, IMX900_ROWS + 3);
	CHECK(nxs_csi2_core_reread(&core) == 0);
	CHECK(core.rows_cap == IMX900_ROWS + 3);
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_TRIGGER_MODE(NXS_CSI2_CID_BASE));
	CHECK(ctrl && ctrl->priv == &core.rows[3] && core.rows[3].ctrl == ctrl);
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, 6));
	CHECK(ctrl && ctrl->priv == &core.rows[6] && core.rows[6].ctrl == ctrl);
	CHECK(core.detached_count == 0);
	kstub_ctrl_handler_free(&hdl);
}

static void test_inline_enum_values_are_unsigned(void)
{
	struct v4l2_ctrl_handler hdl = { };
	u8 *row = d1.buf + ROWS_AT + IMX900_ROWS * NXS_ROW_SIZE;
	struct v4l2_ctrl *ctrl;

	begin("a signed enum row's inline u16 values read unsigned: 40000 stays 40000");
	serve(0x1000, 256, 0, 1, false);
	memset(row, 0, NXS_ROW_SIZE);
	row_enum(row, "levels", NXS_PARAM_ID_CUSTOM, NXS_PARAM_KIND_APPLY, 2, 40000);
	row[NXS_ROW_FIELD_TYPE] = NXS_ROW_TYPE_SIGNED;
	put16(row + NXS_ROW_FIELD_VALUES + 2, 40000);
	fake_door_row(&door, IMX900_ROWS, NXS_PARAM_KIND_APPLY, 0, 0, 1, 1);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(nxs_csi2_row_value(&core.rows[IMX900_ROWS], 1) == 40000);
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, IMX900_ROWS));
	CHECK(ctrl && ctrl->qmenu_int[1] == 40000 && ctrl->default_value == 1);
	nxs_csi2_core_session(&core, true);
	if (ctrl) {
		ctrl->val = 1;
		CHECK(ctrl->ops->s_ctrl(ctrl) == 0);
	}
	CHECK(fake_door_cell(&door, 4, IMX900_ROWS) == 40000);
	kstub_ctrl_handler_free(&hdl);
	check_lock();
}

static void test_a_row_with_no_reading_yet(void)
{
	struct v4l2_ctrl_handler hdl = { };
	u8 *row = d1.buf + ROWS_AT + IMX900_ROWS * NXS_ROW_SIZE;
	struct v4l2_ctrl *ctrl;

	begin("a read-only row that serves ROW_UNREAD reads no value, its control inactive until a reading");
	serve(0x1000, 256, 0, 1, false);
	memset(row, 0, NXS_ROW_SIZE);
	row_range(row, "temperature", "dC", NXS_PARAM_ID_TEMPERATURE_DC, NXS_PARAM_KIND_APPLY,
		  NXS_ROW_FLAG_READ_ONLY, (u32)-400, 1250, 1, 0);
	row[NXS_ROW_FIELD_TYPE] |= NXS_ROW_TYPE_SIGNED;
	fake_door_row(&door, IMX900_ROWS, NXS_PARAM_KIND_APPLY, NXS_ROW_UNREAD, (u32)-400, 1250, 1);
	door.read_only[IMX900_ROWS] = true;
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(nxs_csi2_row_unread(&core.rows[IMX900_ROWS]));
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_TEMPERATURE(NXS_CSI2_CID_BASE));
	CHECK(ctrl && (ctrl->flags & V4L2_CTRL_FLAG_INACTIVE) && ctrl->val == 0);
	if (!ctrl)
		return;
	CHECK(ctrl->ops->g_volatile_ctrl(ctrl) == 0);
	CHECK((ctrl->flags & V4L2_CTRL_FLAG_INACTIVE) && ctrl->val == 0);
	CHECK(nxs_csi2_core_refresh(&core) == 0);
	CHECK(ctrl->flags & V4L2_CTRL_FLAG_INACTIVE);

	/* The first reading. */
	fake_door_row(&door, IMX900_ROWS, NXS_PARAM_KIND_APPLY, (u32)-35, (u32)-400, 1250, 1);
	CHECK(ctrl->ops->g_volatile_ctrl(ctrl) == 0);
	CHECK(!(ctrl->flags & V4L2_CTRL_FLAG_INACTIVE) && ctrl->val == -35);
	kstub_ctrl_handler_free(&hdl);
	check_lock();
}

static void test_controls_of_a_row_that_takes_no_value(void)
{
	struct v4l2_ctrl_handler hdl = { };
	struct v4l2_ctrl *ctrl;

	begin("a row whose STEP reads 0 keeps it, and its control reads inactive");
	serve(0x1000, 256, 0, 1, false);
	fake_door_row(&door, IMX900_ROWS, NXS_PARAM_KIND_APPLY, 0, 0, 0, 0);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.rows[IMX900_ROWS].range[NXS_CSI2_STEP] == 0);
	CHECK(core.rows[IMX900_ROWS].range[NXS_CSI2_MAX] == 0);
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, IMX900_ROWS));
	CHECK(ctrl && (ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_TRIGGER_MODE(NXS_CSI2_CID_BASE));
	CHECK(ctrl && !(ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));

	/* The device paints the row's range again: the control follows at the refresh. */
	fake_door_row(&door, IMX900_ROWS, NXS_PARAM_KIND_APPLY, 0, 0, 1000, 1);
	CHECK(nxs_csi2_core_refresh(&core) == 0);
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, IMX900_ROWS));
	CHECK(ctrl && !(ctrl->flags & V4L2_CTRL_FLAG_INACTIVE) && ctrl->maximum == 1000);
	kstub_ctrl_handler_free(&hdl);
}

static void test_controls_leave_their_rows_without_memory(void)
{
	struct v4l2_ctrl_handler hdl = { };
	struct v4l2_ctrl *ctrl;

	begin("a re-read with no memory for the names still takes every control off its row");
	serve(0x1000, 256, 0, 0, false);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_TRIGGER_MODE(NXS_CSI2_CID_BASE));
	CHECK(ctrl && ctrl->priv == &core.rows[3]);

	/* Two more rows: the re-read allocates the rows again and frees the old. */
	memset(&d2, 0, sizeof(d2));
	camera_trailer(&d2, 0, 2, NULL);
	door.desc = d2.buf;
	door.desc_size = d2.len;
	door.epoch++;
	fake_door_counts(&door, IMX900_ROWS + 2, 1);
	kstub_kvcalloc_failures = 1;
	CHECK(nxs_csi2_core_reread(&core) == 0);
	CHECK(kstub_kvcalloc_failures == 0);
	CHECK(ctrl && ctrl->priv == &core.orphan && (ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));
	CHECK(ctrl && ctrl->ops->g_volatile_ctrl(ctrl) == 0);
	CHECK(core.detached_count == 0);
	kstub_ctrl_handler_free(&hdl);
}

static void test_reread_takes_the_handlers_lock_itself(void)
{
	struct v4l2_ctrl_handler hdl = { };
	struct v4l2_ctrl *ctrl;
	unsigned int controls = 0;
	unsigned int takes;

	begin("the re-read of a caller that holds no lock takes the handler's lock and releases it");
	serve(0x1000, 256, 0, 1, false);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	for (ctrl = hdl.ctrls; ctrl; ctrl = ctrl->next)
		controls++;
	CHECK(controls > 0 && hdl.lock == &hdl._lock);
	takes = hdl._lock.takes;
	memset(&d2, 0, sizeof(d2));
	camera_trailer(&d2, 0, 1, NULL);
	serve_next(&d2, IMX900_ROWS + 1);
	CHECK(nxs_csi2_core_reread(&core) == 0);
	/* Each control leaves its row and comes back to it: one take for each. */
	CHECK(hdl._lock.takes - takes == 2 * controls);
	CHECK(hdl._lock.holder == NULL);
	kstub_ctrl_handler_free(&hdl);
}

static void test_test_pattern_menu_past_256(void)
{
	static const struct list_shape patterns = { NXS_PARAM_ID_TEST_PATTERN, 300, false };
	struct v4l2_ctrl_handler hdl = { };
	struct v4l2_ctrl *ctrl;

	begin("a test pattern list past 256 codes offers the first 256");
	serve_list(0x1000, 512, 0, 0, &patterns);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(core.param_count == IMX900_ROWS + 1);
	if (core.param_count <= IMX900_ROWS)
		return;
	CHECK(core.rows[IMX900_ROWS].count == 300);
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	ctrl = kstub_ctrl_find(&hdl, V4L2_CID_TEST_PATTERN);
	CHECK(ctrl && ctrl->maximum == 255);
	CHECK(ctrl && !strcmp(ctrl->qmenu[255], "Pattern 2785"));
	kstub_ctrl_handler_free(&hdl);
}

static void test_controls_made_under_no_lock_activate_under_the_handlers(void)
{
	struct v4l2_ctrl_handler hdl = { };
	struct v4l2_ctrl *ctrl;
	unsigned int takes;

	begin("the core makes its controls under no lock and activates them under the handler's");
	serve(0x1000, 256, 0, 0, false);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	kstub_ctrl_handler_init(&hdl);
	takes = hdl._lock.takes;
	kstub_unlocked_activations = 0;
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	CHECK(kstub_unlocked_activations == 0);
	/* The trigger and the line row join the handler, and the activation takes the lock once. */
	CHECK(hdl._lock.takes - takes == 3 && !hdl._lock.holder);
	ctrl = kstub_ctrl_find(&hdl, NXS_CSI2_CID_TRIGGER_MODE(NXS_CSI2_CID_BASE));
	CHECK(ctrl && !(ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));
	kstub_ctrl_handler_free(&hdl);
}

static void test_a_core_control_on_no_row_yet_sets_and_reads_nothing(void)
{
	static const struct list_shape patterns = { NXS_PARAM_ID_TEST_PATTERN, 4, false };
	struct v4l2_ctrl_handler hdl = { };
	struct v4l2_ctrl *pattern;
	struct v4l2_ctrl *trigger;
	struct v4l2_ctrl *custom;
	s32 val;

	begin("a core control met before it stands on its row sets and reads nothing");
	serve_list(0x1000, 256, 0, 1, &patterns);
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	CHECK(nxs_csi2_core_init_controls(&core, &hdl, NXS_CSI2_CID_BASE) == 0);
	nxs_csi2_core_session(&core, true);
	pattern = kstub_ctrl_find(&hdl, V4L2_CID_TEST_PATTERN);
	trigger = kstub_ctrl_find(&hdl, NXS_CSI2_CID_TRIGGER_MODE(NXS_CSI2_CID_BASE));
	custom = kstub_ctrl_find(&hdl, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, IMX900_ROWS));
	CHECK(pattern && trigger && custom);
	if (!pattern || !trigger || !custom)
		return;
	/*
	 * As between v4l2_ctrl_new_std_menu_items() and the line that puts the
	 * menu on its row, and between v4l2_ctrl_new_custom() and the line
	 * where the row takes the control.
	 */
	pattern->priv = NULL;
	core.rows[3].ctrl = NULL;
	core.rows[IMX900_ROWS].ctrl = NULL;
	fake_door_clear_log(&door);
	CHECK(kstub_ctrl_set(pattern, 1) == 0);
	CHECK(kstub_ctrl_set(custom, 5) == 0);
	CHECK(kstub_ctrl_get(trigger, &val) == 0);
	CHECK(door.log_count == 0 && !nxs_csi2_core_holds(&core));
	trigger->priv = NULL;
	CHECK(kstub_ctrl_get(trigger, &val) == 0);
	CHECK(door.log_count == 0);
	kstub_ctrl_handler_free(&hdl);
}

/* ---- the sub-device ----------------------------------------------------- */

static void test_adapter_finds_the_line_by_its_id(void)
{
	begin("the sub-device times the line from the row of id LINE_TIME_NS, whatever its name");
	serve(0x1000, 256, 0, 0, false);
	strcpy((char *)d1.buf + ROWS_AT + 6 * NXS_ROW_SIZE, "tline");
	fake_door_row(&door, 6, NXS_PARAM_KIND_RUN, 8000, 4902, 8215, 1);
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(adapter_line_row(&door.client) == 6);
	CHECK(adapter_line_ns(&door.client) == 8000);
	adapter_remove(&door.client);

	/* A line row with no reading yet times the line at its declared default. */
	serve(0x1000, 256, 0, 0, false);
	fake_door_row(&door, 6, NXS_PARAM_KIND_RUN, NXS_ROW_UNREAD, 4902, 8215, 1);
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(adapter_line_row(&door.client) == 6);
	CHECK(adapter_line_ns(&door.client) == 4902);
	adapter_remove(&door.client);
	check_lock();
}

/* Row @i of @d becomes a FLIPS enum row of @n values from 0. */
static void flips_row(struct desc *d, unsigned int i, unsigned int n)
{
	u8 *row = d->buf + ROWS_AT + i * NXS_ROW_SIZE;

	memset(row, 0, NXS_ROW_SIZE);
	row_enum(row, "flips", NXS_PARAM_ID_FLIPS, NXS_PARAM_KIND_APPLY, n, 0);
}

static void test_adapter_flips_follow_a_reread(void)
{
	const unsigned int moved = IMX900_ROWS + 2;
	struct nxs_csi2_core *c;
	struct v4l2_ctrl *vflip;

	begin("both flips leave the FLIPS row at a re-read and come back to it, however the rows moved");
	serve(0x1000, 256, 0, 1, false);
	flips_row(&d1, IMX900_ROWS, 4);
	fake_door_row(&door, IMX900_ROWS, NXS_PARAM_KIND_APPLY, 0, 0, 3, 1);
	CHECK(adapter_probe(&door.client) == 0);
	vflip = adapter_flip(&door.client, true);
	CHECK(adapter_flip(&door.client, false) && vflip);
	if (!vflip)
		return;

	/* Three more rows than the core holds, the FLIPS row two further on. */
	memset(&d2, 0, sizeof(d2));
	camera_trailer(&d2, 0, 3, NULL);
	flips_row(&d2, moved, 4);
	serve_next(&d2, IMX900_ROWS + 3);
	fake_door_row(&door, IMX900_ROWS, NXS_PARAM_KIND_APPLY, 0, 0, 1000, 1);
	fake_door_row(&door, IMX900_ROWS + 1, NXS_PARAM_KIND_APPLY, 0, 0, 1000, 1);
	fake_door_row(&door, moved, NXS_PARAM_KIND_APPLY, 0, 0, 3, 1);
	CHECK(adapter_get_fmt(&door.client, NULL) == 0);
	c = adapter_core(&door.client);
	CHECK(c->param_count == IMX900_ROWS + 3 && c->rows_cap == IMX900_ROWS + 3);
	CHECK(vflip->priv == &c->rows[moved]);
	CHECK(!(vflip->flags & V4L2_CTRL_FLAG_INACTIVE));
	CHECK(adapter_set_flips(&door.client, false, true) == 0);
	CHECK(fake_door_cell(&door, 0, moved) == NXS_FLIP_Y);
	CHECK(fake_door_cell(&door, 0, IMX900_ROWS) == 0 && fake_door_cell(&door, 0, IMX900_ROWS + 1) == 0);

	/* A FLIPS row of another shape, X alone: both flips stay off it, and a set stages nothing. */
	memset(&d2, 0, sizeof(d2));
	camera_trailer(&d2, 0, 3, NULL);
	flips_row(&d2, moved, 2);
	serve_next(&d2, IMX900_ROWS + 3);
	fake_door_clear_log(&door);
	CHECK(adapter_get_fmt(&door.client, NULL) == 0);
	CHECK(vflip->priv == NULL && (vflip->flags & V4L2_CTRL_FLAG_INACTIVE));
	CHECK(adapter_flip(&door.client, false)->priv == NULL);
	fake_door_clear_log(&door);
	CHECK(adapter_set_flips(&door.client, true, false) == 0);
	CHECK(door.commit_count == 0);
	adapter_remove(&door.client);
	check_lock();
}

/*
 * A sub-device probed on a door of one custom row, then the door serves a
 * description of two behind it: custom_0 moves to row 8, and mode 0 runs
 * 1280x720. Returns custom_0's control, on row 7.
 */
static struct v4l2_ctrl *adapter_serve_moved(void)
{
	const unsigned int law = NXS_CAMERA_LAW_ROW_SIZE;
	struct v4l2_ctrl *custom;
	u8 *mode;

	serve(0x1000, 256, 0, 1, false);
	CHECK(adapter_probe(&door.client) == 0);
	custom = adapter_ctrl(&door.client, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, IMX900_ROWS));
	CHECK(custom && custom->priv == &adapter_core(&door.client)->rows[IMX900_ROWS]);
	memset(&d2, 0, sizeof(d2));
	camera_trailer(&d2, 0, 2, NULL);
	strcpy((char *)d2.buf + ROWS_AT + IMX900_ROWS * NXS_ROW_SIZE, "custom_9");
	strcpy((char *)d2.buf + ROWS_AT + (IMX900_ROWS + 1) * NXS_ROW_SIZE, "custom_0");
	mode = desc_find(&d2, NXS_TRAILER_RECORD_CAMERA_MAP) + NXS_CAMERA_MAP_HEAD_SIZE +
	       mode_total * law;
	put16(mode + NXS_MODE_ENTRY_WIDTH, 1280);
	put16(mode + NXS_MODE_ENTRY_HEIGHT, 720);
	serve_next(&d2, IMX900_ROWS + 2);
	fake_door_row(&door, IMX900_ROWS + 1, NXS_PARAM_KIND_APPLY, 0, 0, 1000, 1);

	return custom;
}

/*
 * The re-read returned with the lock released: the new mode's format,
 * custom_0's control on row 8 and the trigger's on row 3.
 */
static void adapter_check_moved(const struct v4l2_mbus_framefmt *fmt, struct v4l2_ctrl *custom)
{
	struct nxs_csi2_core *c = adapter_core(&door.client);
	struct v4l2_ctrl *trigger;

	CHECK(adapter_lock(&door.client)->holder == NULL);
	CHECK(c->read && c->param_count == IMX900_ROWS + 2 && c->detached_count == 0);
	CHECK(fmt->width == 1280 && fmt->height == 720);
	CHECK(fmt->code == MEDIA_BUS_FMT_SGBRG10_1X10);
	CHECK(custom && custom->priv == &c->rows[IMX900_ROWS + 1]);
	CHECK(c->rows[IMX900_ROWS + 1].ctrl == custom);
	CHECK(custom && !(custom->flags & V4L2_CTRL_FLAG_INACTIVE));
	CHECK(c->rows[IMX900_ROWS].ctrl == NULL);
	trigger = adapter_ctrl(&door.client, NXS_CSI2_CID_TRIGGER_MODE(NXS_CSI2_CID_BASE));
	CHECK(trigger && trigger->priv == &c->rows[3]);
	CHECK(trigger && !(trigger->flags & V4L2_CTRL_FLAG_INACTIVE));
}

static void test_adapter_get_fmt_rereads_under_the_held_lock(void)
{
	struct v4l2_mbus_framefmt fmt = { };
	struct v4l2_ctrl *custom;

	begin("a format read on a changed door re-reads it under the state lock the pad op holds");
	custom = adapter_serve_moved();
	CHECK(adapter_get_fmt(&door.client, &fmt) == 0);
	adapter_check_moved(&fmt, custom);
	adapter_remove(&door.client);
	check_lock();
}

static void test_adapter_set_fmt_rereads_under_the_held_lock(void)
{
	struct v4l2_mbus_framefmt fmt = { .width = 1032, .height = 776 };
	struct v4l2_ctrl *custom;

	begin("a format set on a changed door re-reads it under the state lock the pad op holds");
	custom = adapter_serve_moved();
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	adapter_check_moved(&fmt, custom);
	adapter_remove(&door.client);
	check_lock();
}

static void test_adapter_stream_on_rereads_under_its_lock(void)
{
	struct v4l2_mbus_framefmt fmt = { };
	struct v4l2_ctrl *custom;

	begin("a stream start on a changed door re-reads it under the lock the stream op takes");
	custom = adapter_serve_moved();
	CHECK(adapter_s_stream(&door.client, true) == 0);
	CHECK(adapter_streaming(&door.client));
	CHECK(fake_door_cell(&door, 0, 4) == 1);
	CHECK(adapter_get_fmt(&door.client, &fmt) == 0);
	adapter_check_moved(&fmt, custom);
	CHECK(adapter_s_stream(&door.client, false) == 0);
	CHECK(!adapter_streaming(&door.client) && fake_door_cell(&door, 0, 4) == 0);
	adapter_remove(&door.client);
	check_lock();
}

static void test_adapter_reads_a_door_emptied_mid_upload_under_the_held_lock(void)
{
	struct v4l2_mbus_framefmt fmt = { };
	struct v4l2_ctrl *custom;
	u32 size;

	begin("a door read again mid-upload, then served its description, is read under the state lock");
	custom = adapter_serve_moved();
	size = door.desc_size;
	door.desc_size = 0;
	CHECK(adapter_get_fmt(&door.client, &fmt) == 0);
	CHECK(!adapter_core(&door.client)->read && adapter_core(&door.client)->detached_count > 0);
	CHECK(custom && (custom->flags & V4L2_CTRL_FLAG_INACTIVE));
	door.desc_size = size;
	door.epoch++;
	CHECK(adapter_get_fmt(&door.client, &fmt) == 0);
	adapter_check_moved(&fmt, custom);
	adapter_remove(&door.client);
	check_lock();
}

/* ---- a door joined unread, at a request -------------------------------- */

/* The mode a door declares while no NXS Pod answers at its probe: 1032x776 RAW10. */
static const u32 declared_mode[] = { 1032, 776, 10, 2, 2376, 4 };

/* An NXS Pod's camera door probed while its device does not answer: it joins unread, on its declared mode. */
static void probe_unread(void)
{
	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_MODULE_KIND] = NXS_MODULE_KIND_POD;
	kstub_properties_clear();
	kstub_property_set("aliensense,modes", declared_mode, ARRAY_SIZE(declared_mode));
	door.silent = true;
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(!adapter_core(&door.client)->read && !adapter_core(&door.client)->door.layout.read);
	fake_door_clear_log(&door);
}

/* The transfers of the door's log under the held bus. */
static unsigned int locked_transfers(unsigned int from)
{
	unsigned int n = 0;
	unsigned int i;

	for (i = from; i < door.log_count; i++)
		n += door.log[i].locked;

	return n;
}

static const struct nxs_door_row unread_gain[] = { { .index = 2, .value = 1200 } };

static void test_a_door_joined_unread_is_read_at_the_request_that_names_it(void)
{
	struct nxs_door_commit request = asked_request(0x31, 1);
	struct nxs_door_commit answer;

	begin("a door joined unread whose device answers at the request is read, then its window runs");
	probe_unread();
	door.silent = false;
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == 0);
	CHECK(adapter_core(&door.client)->read && adapter_core(&door.client)->door.layout.read);
	CHECK(answer.state == NXS_MAP_STATE_READY && fake_door_cell(&door, 0, 2) == 1200);
	/* The door's read first, each transfer locking the bus, then the window's five under the held bus. */
	CHECK(door.log_count > 5 && !door.log[0].locked && locked_transfers(0) == 5);
	CHECK(!adapter_lock(&door.client)->holder);
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_a_door_that_does_not_read_answers_the_errno_of_its_read(void)
{
	struct nxs_door_commit request = asked_request(0x31, 1);
	struct nxs_door_commit answer;

	begin("a door joined unread whose device does not answer returns the read's errno, and no window runs");
	probe_unread();
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == -ENXIO);
	CHECK(door.log_count > 0 && locked_transfers(0) == 0 && answer.state == 0);
	request.addr = 0x30;
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == -ENXIO);
	CHECK(locked_transfers(0) == 0 && !adapter_core(&door.client)->read);
	CHECK(!adapter_lock(&door.client)->holder);
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_a_door_whose_read_is_dropped_is_read_again_at_the_next_request(void)
{
	struct nxs_door_commit request = asked_request(0x31, 1);
	struct nxs_door_commit answer;
	unsigned int from;

	begin("a door whose read is cut after the header answers the bus errno, and the next request reads it again");
	probe_unread();
	door.silent = false;
	/* The STREAM row's LIVE cell, row 4 of the LIVE array: the status read after the core's read. */
	door.cut_read = 0x1000 + 4 * 4;
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == -EIO);
	CHECK(!adapter_core(&door.client)->read && !adapter_core(&door.client)->door.layout.read);
	CHECK(locked_transfers(0) == 0 && answer.state == 0);
	from = door.log_count;
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == 0);
	/* The door's read again, each transfer locking the bus, then the window's five under the held bus. */
	CHECK(door.log_count > from + 5 && !door.log[from].locked && locked_transfers(from) == 5);
	CHECK(adapter_core(&door.client)->read && adapter_core(&door.client)->param_count > 0);
	CHECK(answer.state == NXS_MAP_STATE_READY && fake_door_cell(&door, 0, 2) == 1200);
	CHECK(adapter_core(&door.client)->rows[2].live == 1200);
	CHECK(!adapter_lock(&door.client)->holder);
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_a_door_the_driver_does_not_serve_never_answers_enodev(void)
{
	struct nxs_door_commit request = asked_request(0x31, 1);
	struct nxs_door_commit answer;

	begin("a door joined unread whose device serves another MAJOR answers EPROTONOSUPPORT, at each request");
	probe_unread();
	door.silent = false;
	door.map[NXS_MAP_REG_RELEASE] = OWN_MAJOR + 1;
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == -EPROTONOSUPPORT);
	CHECK(door.log_count > 0 && locked_transfers(0) == 0 && answer.state == 0);
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == -EPROTONOSUPPORT);
	CHECK(locked_transfers(0) == 0 && !adapter_core(&door.client)->read);
	CHECK(!adapter_lock(&door.client)->holder);
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_no_window_runs_at_a_pod_of_an_earlier_major(void)
{
	struct nxs_door_commit request = asked_request(0x31, 1);
	struct nxs_door_commit answer;
	unsigned int i;

	begin("a device of an earlier MAJOR takes no window at either door and no write, until it was updated");
	probe_unread();
	door.silent = false;
	serve_an_earlier_major(true);
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == -EPROTONOSUPPORT);
	request.addr = 0x30;
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == -EPROTONOSUPPORT);
	CHECK(door.log_count > 0 && locked_transfers(0) == 0 && answer.state == 0);
	for (i = 0; i < door.log_count; i++)
		CHECK(door.log[i].read);
	CHECK(!adapter_core(&door.client)->read);
	serve_an_earlier_major(false);
	request.addr = 0x31;
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == 0);
	CHECK(answer.state == NXS_MAP_STATE_READY && fake_door_cell(&door, 0, 2) == 1200);
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_a_pods_main_door_takes_a_window_while_its_camera_door_serves_no_personality(void)
{
	struct nxs_door_commit request = asked_request(0x30, 1);
	struct nxs_door_commit answer;
	unsigned int from;
	unsigned int i;

	begin("an NXS Pod's main door takes a window while its camera door serves no personality");
	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_MODULE_KIND] = NXS_MODULE_KIND_POD;
	door.map[NXS_MAP_REG_PERSONALITY_COUNT] = 0;
	kstub_properties_clear();
	kstub_property_set("aliensense,modes", declared_mode, ARRAY_SIZE(declared_mode));
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(!adapter_core(&door.client)->read && !adapter_core(&door.client)->door.layout.read);
	fake_door_clear_log(&door);
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == 0);
	CHECK(answer.state == NXS_MAP_STATE_READY && fake_door_cell(&door, 0, 2) == 1200);
	/* The camera door's read first, then the window's five at the main door, the bus held. */
	CHECK(door.log_count > 5 && !door.log[0].locked && locked_transfers(0) == 5);
	for (i = 0; i < door.log_count; i++)
		CHECK(!door.log[i].locked || door.log[i].addr == 0x30);
	CHECK(!adapter_core(&door.client)->read && door.apply_count == 1);

	/* At the camera door's own address the read's errno stands. */
	request.addr = 0x31;
	from = door.log_count;
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == -ENOENT);
	CHECK(door.log_count > from && locked_transfers(from) == 0 && answer.state == 0);
	CHECK(!adapter_lock(&door.client)->holder);
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

/* Where the other thread's reread ended in the door's log, and its runs. */
static unsigned int reread_end;
static unsigned int rereads;

/* A format ask on a door whose description moved: another thread's reread under the handler's lock. */
static void another_thread_rereads(void)
{
	struct v4l2_mbus_framefmt fmt = { };

	rereads++;
	CHECK(adapter_get_fmt(&door.client, &fmt) == 0);
	reread_end = door.log_count;
}

static void test_a_request_during_a_reread_finds_the_door_read(void)
{
	struct nxs_door_commit request = asked_request(0x31, 1);
	struct nxs_door_commit answer;

	begin("a request during a reread waits for the handler's lock and finds the door read");
	adapter_serve_moved();
	/* The reread has begun: nxs_core_init() published the door unread and holds the handler's lock. */
	adapter_core(&door.client)->door.layout.read = false;
	kstub_mutex_held_elsewhere(adapter_lock(&door.client), another_thread_rereads);
	fake_door_clear_log(&door);
	rereads = 0;
	reread_end = 0;
	request.epoch = door.epoch;
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == 0);
	CHECK(rereads == 1 && adapter_core(&door.client)->read &&
	      adapter_core(&door.client)->param_count == IMX900_ROWS + 2);
	/* The reread's transfers, then the window's five: the request read nothing of its own. */
	CHECK(reread_end > 0 && locked_transfers(0) == 5 && locked_transfers(reread_end) == 5);
	CHECK(answer.state == NXS_MAP_STATE_READY && fake_door_cell(&door, 0, 2) == 1200);
	kstub_mutex_held_elsewhere(NULL, NULL);
	adapter_remove(&door.client);
	check_lock();
}

/* ---- the passive node ---------------------------------------------------- */

/* The door's first and third modes, 1032x776 RAW10 and 2064x1552 RAW12. */
static const u32 passive_modes[] = {
	1032, 776, 10, 2, 2376, 4,
	2064, 1552, 12, 0, 2376, 4,
};

/* Mode 0's rows as serve() paints the door's cells and its line, then mode 1's at a longer line. */
static const u32 passive_rows[] = {
	0, NXS_PARAM_ID_EXPOSURE_US, 4, 19000, 1, 4216,
	0, NXS_PARAM_ID_FRAME_RATE_MFPS, 12, 215843, 1, 215843,
	0, NXS_PARAM_ID_GAIN_MDB, 0, 48000, 100, 0,
	0, NXS_PARAM_ID_LINE_TIME_NS, 4902, 4902, 0, 4902,
	1, NXS_PARAM_ID_EXPOSURE_US, 8, 33000, 1, 8000,
	1, NXS_PARAM_ID_FRAME_RATE_MFPS, 12, 72067, 1, 72067,
	1, NXS_PARAM_ID_GAIN_MDB, 0, 30000, 100, 0,
	1, NXS_PARAM_ID_LINE_TIME_NS, 8215, 8215, 0, 8215,
};

static const u32 range_cids[] = { V4L2_CID_EXPOSURE, V4L2_CID_VBLANK, V4L2_CID_ANALOGUE_GAIN };

/* A passive node of @modes on the door's client, with @rows when @nr_rows. */
static void serve_passive_tree(const u32 *modes, size_t nr_modes, const u32 *rows, size_t nr_rows)
{
	serve(0x1000, 256, 0, 0, false);
	kstub_properties_clear();
	kstub_property_set("aliensense,passive", NULL, 0);
	kstub_property_set("aliensense,modes", modes, nr_modes);
	if (nr_rows)
		kstub_property_set("aliensense,rows", rows, nr_rows);
	fake_door_clear_log(&door);
}

/* A passive node of passive_modes on the door's client, with passive_rows when @rows. */
static void serve_passive(bool rows)
{
	serve_passive_tree(passive_modes, ARRAY_SIZE(passive_modes), passive_rows,
			   rows ? ARRAY_SIZE(passive_rows) : 0);
}

static void test_passive_rows_take_a_doors_controls(void)
{
	struct v4l2_ctrl at_door[ARRAY_SIZE(range_cids)];
	struct v4l2_ctrl *ctrl;
	unsigned int i;

	begin("a passive node's tree rows take EXPOSURE, VBLANK and ANALOGUE_GAIN in lines as a door's rows do");
	serve(0x1000, 256, 0, 0, false);
	CHECK(adapter_probe(&door.client) == 0);
	for (i = 0; i < ARRAY_SIZE(range_cids); i++) {
		ctrl = adapter_ctrl(&door.client, range_cids[i]);
		CHECK(ctrl);
		if (ctrl)
			at_door[i] = *ctrl;
	}
	adapter_remove(&door.client);

	serve_passive(true);
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(adapter_line_ns(&door.client) == 4902);
	for (i = 0; i < ARRAY_SIZE(range_cids); i++) {
		ctrl = adapter_ctrl(&door.client, range_cids[i]);
		CHECK(ctrl);
		if (!ctrl)
			continue;
		CHECK(ctrl->minimum == at_door[i].minimum && ctrl->maximum == at_door[i].maximum);
		CHECK(ctrl->step == at_door[i].step && ctrl->default_value == at_door[i].default_value);
		CHECK(!(ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));
	}
	/* 4 us to 19000 us in lines of 4902 ns, 4216 us the nearest 860; 215843 mfps down to 12 less 776 lines. */
	ctrl = adapter_ctrl(&door.client, V4L2_CID_EXPOSURE);
	CHECK(ctrl && ctrl->minimum == 1 && ctrl->maximum == 3875 && ctrl->default_value == 860);
	ctrl = adapter_ctrl(&door.client, V4L2_CID_VBLANK);
	CHECK(ctrl && ctrl->minimum == 170 && ctrl->maximum == 16999088 && ctrl->default_value == 170);
	ctrl = adapter_ctrl(&door.client, V4L2_CID_ANALOGUE_GAIN);
	CHECK(ctrl && ctrl->minimum == 0 && ctrl->maximum == 48000 && ctrl->step == 100);
	/* One row per id across both modes; the line row, the fourth, is the core's read-only control. */
	CHECK(adapter_core(&door.client)->param_count == 4 && adapter_line_row(&door.client) == 3);
	ctrl = adapter_ctrl(&door.client, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, 3));
	CHECK(ctrl && (ctrl->flags & V4L2_CTRL_FLAG_READ_ONLY) && ctrl->cur.val == 4902);
	CHECK(door.log_count == 0);
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_passive_set_transfers_nothing_and_raises_one_event(void)
{
	static const s32 values[] = { 900, 4000, 1200 };
	unsigned int i;

	begin("a set on a passive node transfers nothing and raises one control event per change");
	serve_passive(true);
	CHECK(adapter_probe(&door.client) == 0);
	for (i = 0; i < ARRAY_SIZE(range_cids); i++)
		CHECK(adapter_subscribe(&door.client, range_cids[i], true) == 0);
	for (i = 0; i < ARRAY_SIZE(range_cids); i++) {
		struct v4l2_ctrl *ctrl = adapter_ctrl(&door.client, range_cids[i]);

		CHECK(ctrl);
		if (!ctrl)
			continue;
		kstub_events_clear();
		CHECK(adapter_set_ctrl(&door.client, range_cids[i], values[i]) == 0);
		CHECK(ctrl->cur.val == values[i]);
		CHECK(kstub_event_count == 1);
		CHECK(kstub_events[0].id == range_cids[i] && kstub_events[0].value == values[i]);
		CHECK(kstub_events[0].changes == V4L2_EVENT_CTRL_CH_VALUE);
		/* The same value again changes nothing: no event. */
		CHECK(adapter_set_ctrl(&door.client, range_cids[i], values[i]) == 0);
		CHECK(kstub_event_count == 1);
	}
	/* A client that unsubscribed hears no more. */
	CHECK(adapter_subscribe(&door.client, V4L2_CID_EXPOSURE, false) == 0);
	kstub_events_clear();
	CHECK(adapter_set_ctrl(&door.client, V4L2_CID_EXPOSURE, 901) == 0);
	CHECK(kstub_event_count == 0);
	CHECK(door.log_count == 0 && door.commit_count == 0);
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_passive_without_rows_offers_the_line_and_the_bus(void)
{
	begin("a passive node without aliensense,rows offers the line's and the bus's controls alone");
	serve_passive(false);
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(adapter_ctrl_count(&door.client) == 3);
	CHECK(adapter_ctrl(&door.client, V4L2_CID_HBLANK) && adapter_ctrl(&door.client, V4L2_CID_PIXEL_RATE) &&
	      adapter_ctrl(&door.client, V4L2_CID_LINK_FREQ));
	CHECK(!adapter_ctrl(&door.client, V4L2_CID_EXPOSURE) && !adapter_ctrl(&door.client, V4L2_CID_VBLANK) &&
	      !adapter_ctrl(&door.client, V4L2_CID_ANALOGUE_GAIN));
	CHECK(adapter_subscribe(&door.client, V4L2_CID_HBLANK, true) == 0);
	CHECK(door.log_count == 0);
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_door_controls_commit_and_raise_their_events(void)
{
	begin("a door node's controls commit a set and raise its event, its list as the rows give it");
	serve(0x1000, 256, 0, 0, false);
	CHECK(adapter_probe(&door.client) == 0);
	/* EXPOSURE, VBLANK, ANALOGUE_GAIN, the trigger, the line row, HBLANK, PIXEL_RATE, LINK_FREQ. */
	CHECK(adapter_ctrl_count(&door.client) == 8);
	CHECK(adapter_ctrl(&door.client, NXS_CSI2_CID_TRIGGER_MODE(NXS_CSI2_CID_BASE)));
	CHECK(adapter_ctrl(&door.client, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, 6)));
	CHECK(adapter_subscribe(&door.client, V4L2_CID_EXPOSURE, true) == 0);
	fake_door_clear_log(&door);
	kstub_events_clear();
	/* 900 lines of 4902 ns, 4412 us. */
	CHECK(adapter_set_ctrl(&door.client, V4L2_CID_EXPOSURE, 900) == 0);
	CHECK(door.commit_count == 1 && fake_door_cell(&door, 0, 0) == 4412);
	CHECK(kstub_event_count == 1 && kstub_events[0].id == V4L2_CID_EXPOSURE &&
	      kstub_events[0].value == 900);
	adapter_remove(&door.client);
	check_lock();
}

/* Why a door reads no map at its probe: no device answers, or the NXS Pod serves no personality. */
enum door_quiet {
	DOOR_SILENT,
	DOOR_NO_PERSONALITY,
};

static void door_quiet(enum door_quiet why, bool quiet)
{
	if (why == DOOR_SILENT)
		door.silent = quiet;
	else
		door.map[NXS_MAP_REG_PERSONALITY_COUNT] = !quiet;
}

/*
 * A door node that declares the door's first mode in aliensense,modes,
 * probed while its map does not read for @why. The map reads after it.
 */
static void serve_quiet_probe(enum door_quiet why)
{
	serve(0x1000, 256, 0, 0, false);
	kstub_properties_clear();
	/* The first of passive_modes, the door's mode 0: six cells. */
	kstub_property_set("aliensense,modes", passive_modes, 6);
	door_quiet(why, true);
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(!adapter_core(&door.client)->read);
	CHECK(!adapter_ctrl(&door.client, V4L2_CID_EXPOSURE));
	/* HBLANK, PIXEL_RATE and LINK_FREQ. */
	CHECK(adapter_ctrl_count(&door.client) == 3);
	door_quiet(why, false);
	fake_door_clear_log(&door);
}

/*
 * The door's row controls stand, each on its row and in its cluster, with
 * the lock released: the exposure takes a subscription, and a set commits.
 */
static void check_door_row_ctrls(void)
{
	struct nxs_csi2_core *c = adapter_core(&door.client);
	struct v4l2_ctrl *exposure = adapter_ctrl(&door.client, V4L2_CID_EXPOSURE);
	struct v4l2_ctrl *gain = adapter_ctrl(&door.client, V4L2_CID_ANALOGUE_GAIN);

	CHECK(!adapter_lock(&door.client)->holder);
	CHECK(c->read && c->param_count == IMX900_ROWS);
	if (!c->read || c->param_count != IMX900_ROWS)
		return;
	CHECK(adapter_ctrl_count(&door.client) == 8);
	CHECK(exposure && exposure->priv == &c->rows[0] && c->rows[0].ctrl == exposure);
	CHECK(gain && gain->priv == &c->rows[2] && c->rows[2].ctrl == gain);
	CHECK(exposure && exposure->ncontrols == 2 && exposure->cluster[1] == gain);
	CHECK(c->rows[1].ctrl && c->rows[1].ctrl == adapter_ctrl(&door.client, V4L2_CID_VBLANK));
	CHECK(c->rows[3].ctrl && c->rows[3].ctrl ==
	      adapter_ctrl(&door.client, NXS_CSI2_CID_TRIGGER_MODE(NXS_CSI2_CID_BASE)));
	CHECK(c->rows[6].ctrl && c->rows[6].ctrl ==
	      adapter_ctrl(&door.client, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, 6)));
	CHECK(exposure && !(exposure->flags & V4L2_CTRL_FLAG_INACTIVE));
	CHECK(adapter_subscribe(&door.client, V4L2_CID_EXPOSURE, true) == 0);
	fake_door_clear_log(&door);
	kstub_events_clear();
	/* 900 lines of 4902 ns, 4412 us. */
	CHECK(adapter_set_ctrl(&door.client, V4L2_CID_EXPOSURE, 900) == 0);
	CHECK(door.commit_count == 1 && fake_door_cell(&door, 0, 0) == 4412);
	CHECK(kstub_event_count == 1 && kstub_events[0].id == V4L2_CID_EXPOSURE);
}

static void test_door_quiet_at_probe_makes_its_row_controls_at_the_open(void)
{
	static const enum door_quiet whys[] = { DOOR_SILENT, DOOR_NO_PERSONALITY };
	unsigned int i;

	begin("a door unread at probe makes its row controls at the first open that reads it");
	for (i = 0; i < ARRAY_SIZE(whys); i++) {
		serve_quiet_probe(whys[i]);
		CHECK(adapter_open(&door.client) == 0);
		check_door_row_ctrls();
		/* A second open makes none. */
		CHECK(adapter_open(&door.client) == 0);
		CHECK(adapter_ctrl_count(&door.client) == 8);
		adapter_remove(&door.client);
		check_lock();
	}
	kstub_properties_clear();
}

static void test_door_read_at_a_format_ask_makes_its_row_controls_at_the_open(void)
{
	struct v4l2_mbus_framefmt fmt = { };

	begin("a format ask reads the map under the state lock, the next open makes the controls");
	serve_quiet_probe(DOOR_SILENT);
	CHECK(adapter_get_fmt(&door.client, &fmt) == 0);
	CHECK(fmt.width == 1032 && fmt.height == 776);
	CHECK(adapter_core(&door.client)->read && !adapter_ctrl(&door.client, V4L2_CID_EXPOSURE));
	CHECK(adapter_open(&door.client) == 0);
	check_door_row_ctrls();
	adapter_remove(&door.client);
	check_lock();
	kstub_properties_clear();
}

static void test_door_quiet_at_probe_makes_its_row_controls_at_the_stream_start(void)
{
	begin("a door unread at probe makes its row controls at the stream start that reads it");
	serve_quiet_probe(DOOR_SILENT);
	CHECK(adapter_s_stream(&door.client, true) == 0);
	CHECK(adapter_streaming(&door.client) && fake_door_cell(&door, 0, 4) == 1);
	check_door_row_ctrls();
	CHECK(adapter_s_stream(&door.client, false) == 0);
	adapter_remove(&door.client);
	check_lock();
	kstub_properties_clear();
}

/* What a client met while the build made custom_0's control, the last of the door's rows. */
static struct {
	bool met;
	int fmt;
	struct v4l2_mbus_framefmt format;
	int exposure;
	int custom;
	unsigned int commits;
	unsigned int rows;
} build_met;

/*
 * Another client, at custom_0's creation: the NXS Pod takes another
 * personality of three more rows, and the client asks the format, sets
 * the exposure the build made and sets custom_0.
 */
static void build_meets_a_client(struct v4l2_ctrl *ctrl)
{
	if (build_met.met || ctrl->id != NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, IMX900_ROWS))
		return;
	build_met.met = true;
	memset(&d2, 0, sizeof(d2));
	camera_trailer(&d2, 0, 3, NULL);
	serve_next(&d2, IMX900_ROWS + 3);
	fake_door_clear_log(&door);
	build_met.fmt = adapter_get_fmt(&door.client, &build_met.format);
	build_met.exposure = adapter_set_ctrl(&door.client, V4L2_CID_EXPOSURE, 900);
	build_met.custom = kstub_ctrl_set(ctrl, 7);
	build_met.commits = door.commit_count;
	build_met.rows = adapter_core(&door.client)->param_count;
}

static void test_door_build_holds_the_rows_still_for_another_client(void)
{
	struct v4l2_mbus_framefmt fmt = { };
	struct nxs_csi2_core *c;
	struct v4l2_ctrl *exposure;

	begin("a format ask and a set that meet the build read no door and commit nothing");
	serve(0x1000, 256, 0, 1, false);
	kstub_properties_clear();
	kstub_property_set("aliensense,modes", passive_modes, 6);
	door.silent = true;
	CHECK(adapter_probe(&door.client) == 0);
	door.silent = false;
	memset(&build_met, 0, sizeof(build_met));
	kstub_ctrl_added = build_meets_a_client;
	CHECK(adapter_open(&door.client) == 0);
	kstub_ctrl_added = NULL;
	CHECK(build_met.met && build_met.fmt == 0);
	CHECK(build_met.format.width == 1032 && build_met.format.height == 776);
	CHECK(build_met.exposure == 0 && build_met.custom == 0 && build_met.commits == 0);
	CHECK(build_met.rows == IMX900_ROWS + 1);
	c = adapter_core(&door.client);
	exposure = adapter_ctrl(&door.client, V4L2_CID_EXPOSURE);
	CHECK(exposure && exposure->priv == &c->rows[0] && c->rows[0].ctrl == exposure);

	/* The next ask reads the door again, and the controls follow its rows. */
	CHECK(adapter_get_fmt(&door.client, &fmt) == 0);
	CHECK(c->param_count == IMX900_ROWS + 3 && exposure && exposure->priv == &c->rows[0]);
	fake_door_clear_log(&door);
	CHECK(adapter_set_ctrl(&door.client, V4L2_CID_EXPOSURE, 800) == 0);
	CHECK(door.commit_count == 1);
	adapter_remove(&door.client);
	check_lock();
	kstub_properties_clear();
}

/* What an asked window met while the build made custom_0's control. */
static struct {
	bool met;
	int err;
	struct nxs_door_commit answer;
	unsigned int xfers;
} build_asked;

/*
 * Another committer, at custom_0's creation: a READY window at the door's
 * own address moves the gain row while the build makes the row controls.
 */
static void build_meets_an_asked_window(struct v4l2_ctrl *ctrl)
{
	static const struct nxs_door_row gain[] = { { .index = 2, .value = 1200 } };
	struct nxs_door_commit request = asked_request(0x31, 1);
	unsigned int before;

	if (build_asked.met || ctrl->id != NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, IMX900_ROWS))
		return;
	build_asked.met = true;
	before = door.log_count;
	build_asked.err = nxs_csi2_core_door_commit(&request, gain, &build_asked.answer);
	build_asked.xfers = door.log_count - before;
}

static void test_an_asked_window_during_the_row_controls_build_reads_no_row(void)
{
	struct v4l2_ctrl *gain;
	s32 val = -1;

	begin("a READY asked window while the build makes the row controls reads no row");
	serve(0x1000, 256, 0, 1, false);
	kstub_properties_clear();
	kstub_property_set("aliensense,modes", passive_modes, 6);
	door.silent = true;
	CHECK(adapter_probe(&door.client) == 0);
	door.silent = false;
	memset(&build_asked, 0, sizeof(build_asked));
	kstub_ctrl_added = build_meets_an_asked_window;
	CHECK(adapter_open(&door.client) == 0);
	kstub_ctrl_added = NULL;
	CHECK(build_asked.met && build_asked.err == 0);
	CHECK(build_asked.answer.state == NXS_MAP_STATE_READY);
	CHECK(fake_door_cell(&door, 0, 2) == 1200);
	/* The window's five transfers, its first read to its verdict, and no row read after. */
	CHECK(build_asked.xfers == 5);
	CHECK(!adapter_lock(&door.client)->holder);

	/* The stream start reads the rows, and the gain control follows the window's value. */
	CHECK(adapter_s_stream(&door.client, true) == 0);
	gain = adapter_ctrl(&door.client, V4L2_CID_ANALOGUE_GAIN);
	CHECK(gain && gain->priv == &adapter_core(&door.client)->rows[2]);
	CHECK(adapter_get_ctrl(&door.client, V4L2_CID_ANALOGUE_GAIN, &val) == 0 && val == 1200);
	CHECK(adapter_s_stream(&door.client, false) == 0);
	adapter_remove(&door.client);
	check_lock();
	kstub_properties_clear();
}

static void test_a_camera_of_an_earlier_major_binds_and_streams_once_it_was_updated(void)
{
	struct v4l2_mbus_framefmt fmt;
	unsigned int i;

	begin("a camera door of an earlier MAJOR binds on its declared mode, streams nothing, and streams once it was updated");
	probe_unread();
	adapter_remove(&door.client);
	door.silent = false;
	serve_an_earlier_major(true);
	fake_door_clear_log(&door);
	kstub_log_clear();
	if (adapter_probe(&door.client)) {
		CHECK(!"a camera door of an earlier MAJOR binds");
		kstub_properties_clear();
		return;
	}
	CHECK(kstub_log_holds("is of an earlier release: the declared mode 1032x776 until it is updated"));
	CHECK(!adapter_core(&door.client)->read);
	CHECK(adapter_get_fmt(&door.client, &fmt) == 0);
	CHECK(fmt.width == 1032 && fmt.height == 776);
	CHECK(adapter_s_stream(&door.client, true) == -ENODEV && !adapter_streaming(&door.client));
	CHECK(kstub_log_holds("the device at 0x31 is of an earlier release: update it with nxs compose"));
	CHECK(!kstub_log_holds("no NXS Pod answers"));
	for (i = 0; i < door.log_count; i++)
		CHECK(door.log[i].read);
	serve_an_earlier_major(false);
	CHECK(adapter_s_stream(&door.client, true) == 0 && adapter_streaming(&door.client));
	CHECK(adapter_core(&door.client)->read && adapter_core(&door.client)->param_count > 0);
	CHECK(adapter_s_stream(&door.client, false) == 0);

	begin("a camera door read once whose device then answers as an earlier MAJOR keeps its mode, and streams nothing");
	serve_an_earlier_major(true);
	door.epoch++;
	door.map[NXS_MAP_REG_DESCRIPTOR_EPOCH] = door.epoch;
	fake_door_clear_log(&door);
	CHECK(adapter_get_fmt(&door.client, &fmt) == 0 && fmt.width == 1032 && fmt.height == 776);
	CHECK(!adapter_core(&door.client)->read);
	CHECK(adapter_s_stream(&door.client, true) == -ENODEV && !adapter_streaming(&door.client));
	for (i = 0; i < door.log_count; i++)
		CHECK(door.log[i].read);
	serve_an_earlier_major(false);
	CHECK(adapter_s_stream(&door.client, true) == 0 && adapter_streaming(&door.client));
	CHECK(adapter_s_stream(&door.client, false) == 0);
	adapter_remove(&door.client);
	kstub_properties_clear();

	begin("a camera door of an earlier MAJOR with no declared mode defers its probe, one of a later MAJOR is refused");
	serve(0x1000, 256, 0, 0, false);
	serve_an_earlier_major(true);
	CHECK(adapter_probe(&door.client) == -EPROBE_DEFER);
	door.map[NXS_MAP_REG_RELEASE] = OWN_MAJOR + 1;
	CHECK(adapter_probe(&door.client) == -ENODEV);
	check_lock();
}

static void test_door_silent_at_the_open_makes_its_row_controls_at_the_next(void)
{
	begin("an open while no NXS Pod answers makes no control, the open after it does");
	serve_quiet_probe(DOOR_SILENT);
	door.silent = true;
	CHECK(adapter_open(&door.client) == 0);
	CHECK(!adapter_core(&door.client)->read && adapter_ctrl_count(&door.client) == 3);
	door.silent = false;
	CHECK(adapter_open(&door.client) == 0);
	check_door_row_ctrls();
	adapter_remove(&door.client);
	check_lock();
	kstub_properties_clear();
}

/* The reads the door logged in its CELLS region: a row's LIVE, MIN, MAX or STEP. */
static unsigned int cell_reads(void)
{
	unsigned int n = 0;
	unsigned int i;

	for (i = 0; i < door.log_count; i++)
		if (door.log[i].read && door.log[i].reg >= door.cells &&
		    door.log[i].reg < door.window)
			n++;

	return n;
}

static void test_a_window_at_a_moved_epoch_reads_no_row_again(void)
{
	static const struct nxs_door_row gain[] = { { .index = 2, .value = 1200 } };
	struct nxs_door_commit request = asked_request(0x31, 1);
	struct nxs_door_commit answer;
	s32 val = -1;

	begin("a READY window at an epoch the driver did not read raises no value event and reads no row");
	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_MODULE_KIND] = NXS_MODULE_KIND_POD;
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(adapter_subscribe(&door.client, V4L2_CID_ANALOGUE_GAIN, true) == 0);
	/* Another description moved the epoch: the asker read it, the driver did not. */
	door.epoch++;
	request.epoch = door.epoch;
	fake_door_clear_log(&door);
	kstub_events_clear();
	CHECK(nxs_csi2_core_door_commit(&request, gain, &answer) == 0);
	CHECK(answer.state == NXS_MAP_STATE_READY && fake_door_cell(&door, 0, 2) == 1200);
	CHECK(kstub_event_count == 0 && cell_reads() == 0);
	CHECK(adapter_get_ctrl(&door.client, V4L2_CID_ANALOGUE_GAIN, &val) == 0 && val == 0);
	CHECK(!adapter_lock(&door.client)->holder);
	adapter_remove(&door.client);
	check_lock();
}

/* What the stream's stop met, another thread blocked on the bus at an asked window's COMMIT. */
static struct {
	bool armed;
	bool ran;
	int err;
	unsigned int from;
} window_stop;

static void stop_after_the_window(struct i2c_adapter *adap)
{
	window_stop.ran = true;
	window_stop.from = door.log_count;
	window_stop.err = adapter_s_stream(&door.client, false);
}

/* At the asked window's COMMIT, the stream's stop takes the bus lock and waits for the release. */
static void stop_arrives_at_commit(struct fake_door *d)
{
	const struct fake_xfer *x = &d->log[d->log_count - 1];

	if (window_stop.armed || x->read || x->reg != NXS_MAP_REG_COMMIT)
		return;
	window_stop.armed = true;
	d->adapter.released = stop_after_the_window;
}

static void test_a_stop_that_arrives_in_an_asked_window_gates_after_it(void)
{
	static const struct nxs_door_row stream_off[] = { { .index = 4, .value = 0 } };
	struct nxs_door_commit request = asked_request(0x31, 1);
	struct nxs_door_commit answer;
	const struct fake_xfer *first;
	unsigned int applied;

	begin("a stream stop that arrives at an asked window's COMMIT gates after its verdict");
	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_MODULE_KIND] = NXS_MODULE_KIND_POD;
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(adapter_s_stream(&door.client, true) == 0 && fake_door_cell(&door, 0, 4) == 1);
	memset(&window_stop, 0, sizeof(window_stop));
	applied = door.apply_count;
	fake_door_clear_log(&door);
	door.between = stop_arrives_at_commit;
	CHECK(nxs_csi2_core_door_commit(&request, stream_off, &answer) == 0);
	door.between = NULL;
	CHECK(answer.state == NXS_MAP_STATE_READY);
	/* The window's five transfers, its verdict read last, then the stop's own window. */
	CHECK(window_stop.armed && window_stop.ran && window_stop.from == 5);
	CHECK(door.log[4].read && door.log[4].reg == NXS_MAP_REG_STATE);
	first = &door.log[window_stop.from];
	CHECK(door.log_count > window_stop.from && first->read && first->reg == NXS_MAP_REG_STATE);
	/* The stop read a terminal state and its gate committed: no EBUSY, no FAULT. */
	CHECK(window_stop.err == 0 && !adapter_streaming(&door.client));
	CHECK(fake_door_cell(&door, 0, 4) == 0 && door.fault_count == 0 &&
	      door.apply_count == applied + 2);
	CHECK(!adapter_lock(&door.client)->holder);
	adapter_remove(&door.client);
	check_lock();
}

/* A probed NXS Pod's camera door, streaming, with another committer's run of @run_ms just begun. */
static u64 stream_into_a_run(unsigned int run_ms)
{
	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_MODULE_KIND] = NXS_MODULE_KIND_POD;
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(adapter_s_stream(&door.client, true) == 0 && fake_door_cell(&door, 0, 4) == 1);
	door.busy_until_us = door.now_us + (u64)run_ms * 1000;
	fake_door_clear_log(&door);

	return door.busy_until_us;
}

static void test_a_stream_stop_at_a_busy_door_waits_the_run_out(void)
{
	u64 until;

	begin("a stream stop at a door in another committer's run waits it out once, then gates");
	until = stream_into_a_run(100);
	CHECK(adapter_s_stream(&door.client, false) == 0);
	CHECK(!adapter_streaming(&door.client) && fake_door_cell(&door, 0, 4) == 0);
	/* STATE read BUSY with RUN_MS 100; the next STATE read comes at the run's end. */
	CHECK(door.log_count > 2 && door.log[0].read && door.log[0].reg == NXS_MAP_REG_STATE);
	CHECK(door.log[1].read && door.log[1].reg == NXS_MAP_REG_STATE);
	CHECK(door.log[1].at_us >= until && door.log[1].at_us < until + 1000);
	CHECK(door.fault_count == 0 && door.commit_count == 1 &&
	      door.commits[0] == NXS_COMMIT_APPLY);
	CHECK(!adapter_lock(&door.client)->holder);
	adapter_remove(&door.client);
	check_lock();
}

static void test_a_stream_stop_at_a_door_busy_past_its_stated_run_fails(void)
{
	u64 until;

	begin("a stream stop at a door BUSY past the run it stated answers EBUSY, nothing written");
	until = stream_into_a_run(100);
	/* RUN_MS reads 60 where 100 ms are left: the door runs past what it states. */
	door.late_ms = 40;
	kstub_log_clear();
	CHECK(adapter_s_stream(&door.client, false) == -EBUSY);
	CHECK(fake_door_cell(&door, 0, 4) == 1 && door.commit_count == 0);
	/* The two STATE reads 60 ms apart, and no third. */
	CHECK(door.log_count == 2 && door.log[1].read && door.log[1].reg == NXS_MAP_REG_STATE);
	CHECK(door.log[1].at_us - door.log[0].at_us == 60000 && door.log[1].at_us < until);
	CHECK(kstub_log_holds("stream off: the door stayed busy after a wait of 60 ms, its run stating 60 ms"));
	CHECK(!adapter_lock(&door.client)->holder);
	adapter_remove(&door.client);
	check_lock();
}

static void test_a_stream_stop_waits_no_longer_than_its_bound(void)
{
	begin("a stream stop at a door that states a run past the bound waits the bound alone");
	stream_into_a_run(4096);
	kstub_log_clear();
	CHECK(adapter_s_stream(&door.client, false) == -EBUSY);
	CHECK(door.log_count == 2 && door.log[1].read && door.log[1].reg == NXS_MAP_REG_STATE);
	CHECK(door.log[1].at_us - door.log[0].at_us == 1024000);
	CHECK(kstub_log_holds("stream off: the door stayed busy after a wait of 1024 ms, its run stating 4096 ms"));
	CHECK(fake_door_cell(&door, 0, 4) == 1 && door.commit_count == 0);
	CHECK(!adapter_lock(&door.client)->holder);
	adapter_remove(&door.client);
	check_lock();
}

/*
 * A stop that fails at the gate leaves the sensor streaming and the node
 * stopped, as the subdev core marks it. The next start gates the sensor on
 * and its stop gates it off.
 */
static void test_a_failed_stream_stop_leaves_the_next_start_and_stop_whole(void)
{
	begin("after a stream stop that failed at a busy door, the next start and stop gate the sensor");
	stream_into_a_run(4096);
	CHECK(adapter_s_stream(&door.client, false) == -EBUSY);
	CHECK(!adapter_streaming(&door.client) && fake_door_cell(&door, 0, 4) == 1);
	door.busy_until_us = 0;
	fake_door_clear_log(&door);
	CHECK(adapter_s_stream(&door.client, true) == 0);
	CHECK(adapter_streaming(&door.client) && fake_door_cell(&door, 0, 4) == 1);
	CHECK(adapter_s_stream(&door.client, false) == 0);
	CHECK(!adapter_streaming(&door.client) && fake_door_cell(&door, 0, 4) == 0);
	CHECK(door.fault_count == 0 && door.commit_count == 2);
	adapter_remove(&door.client);
	check_lock();
}

/* No write, no commit and no sleep since the clock read @at_us and the log was cleared. */
static bool answered_at_once(u64 at_us)
{
	unsigned int i;

	for (i = 0; i < door.log_count; i++)
		if (!door.log[i].read)
			return false;

	return door.now_us == at_us && door.commit_count == 0;
}

static void test_a_stream_start_at_a_busy_door_answers_at_once(void)
{
	u64 at;

	begin("a stream start at a door in another committer's run answers EBUSY at once");
	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_MODULE_KIND] = NXS_MODULE_KIND_POD;
	CHECK(adapter_probe(&door.client) == 0);
	door.busy_until_us = door.now_us + 100000;
	fake_door_clear_log(&door);
	at = door.now_us;
	CHECK(adapter_s_stream(&door.client, true) == -EBUSY);
	CHECK(answered_at_once(at));
	CHECK(!adapter_streaming(&door.client) && fake_door_cell(&door, 0, 4) == 0);
	CHECK(!adapter_lock(&door.client)->holder);
	adapter_remove(&door.client);
	check_lock();
}

static void test_a_mode_run_at_a_busy_door_answers_at_once(void)
{
	u64 at;

	begin("a mode run at a door in another committer's run answers EBUSY at once");
	ready();
	door.busy_until_us = door.now_us + 100000;
	at = door.now_us;
	CHECK(nxs_csi2_core_run_mode(&core, nxs_csi2_core_find_mode(&core, 2)) == -EBUSY);
	CHECK(answered_at_once(at) && fake_door_cell(&door, 0, 5) == 0);
	check_lock();

	begin("a mode run's park of a streaming sensor at a busy door waits the run out");
	ready();
	fake_door_row(&door, 4, NXS_PARAM_KIND_GATE, 1, 0, 1, 1);
	door.busy_until_us = door.now_us + 100000;
	CHECK(nxs_csi2_core_run_mode(&core, nxs_csi2_core_find_mode(&core, 2)) == 0);
	CHECK(door.commit_count == 2 && door.now_us >= door.busy_until_us);
	CHECK(fake_door_cell(&door, 0, 4) == 0 && fake_door_cell(&door, 0, 5) == 2);
	check_lock();
}

static void test_a_gain_another_committer_committed_reads_at_the_nodes_control(void)
{
	static const struct nxs_door_row gain[] = { { .index = 2, .value = 1200 } };
	static const struct nxs_door_row main_row[] = { { .index = 2, .value = 2400 } };
	struct nxs_door_commit request = asked_request(0x31, 1);
	struct nxs_door_commit answer;
	s32 val = -1;

	begin("a gain another committer committed at the door reads at the node's control, with one value event");
	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_MODULE_KIND] = NXS_MODULE_KIND_POD;
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(adapter_subscribe(&door.client, V4L2_CID_ANALOGUE_GAIN, true) == 0);
	kstub_events_clear();
	CHECK(nxs_csi2_core_door_commit(&request, gain, &answer) == 0);
	CHECK(answer.state == NXS_MAP_STATE_READY && fake_door_cell(&door, 0, 2) == 1200);
	CHECK(adapter_get_ctrl(&door.client, V4L2_CID_ANALOGUE_GAIN, &val) == 0 && val == 1200);
	CHECK(kstub_event_count == 1 && kstub_events[0].id == V4L2_CID_ANALOGUE_GAIN &&
	      (kstub_events[0].changes & V4L2_EVENT_CTRL_CH_VALUE) && kstub_events[0].value == 1200);
	CHECK(!adapter_lock(&door.client)->holder);

	begin("a window at the NXS Pod's main door raises no event at the camera door's controls");
	kstub_events_clear();
	request.addr = 0x30;
	CHECK(nxs_csi2_core_door_commit(&request, main_row, &answer) == 0);
	CHECK(answer.state == NXS_MAP_STATE_READY && fake_door_cell(&door, 0, 2) == 2400);
	CHECK(adapter_get_ctrl(&door.client, V4L2_CID_ANALOGUE_GAIN, &val) == 0 && val == 1200);
	CHECK(kstub_event_count == 0);
	adapter_remove(&door.client);
	request.addr = 0x31;
	CHECK(nxs_csi2_core_door_commit(&request, gain, &answer) == -ENODEV);
	check_lock();
}

/* ---- a row's value in effect, for an adapter whose framework owns the row -- */

#define GAIN_IN_EFFECT	NXS_CSI2_CID_GAIN_IN_EFFECT(NXS_CSI2_CID_BASE)

/* The handler of an adapter whose framework owns the gain, and that framework's gain control. */
static struct v4l2_ctrl_handler effect_hdl;
static struct v4l2_ctrl *stack_gain;

/* The adapter's call after another committer's window: the refresh under the handler's lock. */
static void effect_rows_moved(struct nxs_csi2_core *c)
{
	mutex_lock(effect_hdl.lock);
	CHECK(nxs_csi2_core_refresh(c) == 0);
	mutex_unlock(effect_hdl.lock);
}

/*
 * An NXS Pod's camera door read and joined, the gain's LIVE at 600, and the
 * core's controls on the handler of an adapter that names @in_effect, beside
 * the framework's own gain control at 0.
 */
static void effect_ready(u32 in_effect)
{
	serve(0x1000, 256, 0, 0, false);
	door.map[NXS_MAP_REG_MODULE_KIND] = NXS_MODULE_KIND_POD;
	fake_door_row(&door, 2, NXS_PARAM_KIND_APPLY, 600, 0, 48000, 100);
	core.in_effect = in_effect;
	core.rows_moved = effect_rows_moved;
	CHECK(nxs_csi2_core_init(&core, &door.client) == 0);
	memset(&effect_hdl, 0, sizeof(effect_hdl));
	stack_gain = v4l2_ctrl_new_std(&effect_hdl, NULL, V4L2_CID_ANALOGUE_GAIN, 0, 48000, 100, 0);
	CHECK(nxs_csi2_core_init_controls(&core, &effect_hdl, NXS_CSI2_CID_BASE) == 0);
	nxs_csi2_core_join(&core);
	fake_door_clear_log(&door);
}

static void effect_done(void)
{
	nxs_csi2_core_leave(&core);
	kstub_ctrl_handler_free(&effect_hdl);
	stack_gain = NULL;
	check_lock();
}

static void test_an_adapter_that_names_the_gain_row_holds_its_value_in_effect(void)
{
	struct nxs_door_commit request = asked_request(0x31, 1);
	struct nxs_door_commit answer;
	struct v4l2_ctrl *ctrl;
	s32 val = -1;

	begin("an adapter that names the gain row gets a read-only control of its own at the row's LIVE");
	effect_ready(BIT(NXS_CSI2_EFFECT_GAIN));
	ctrl = kstub_ctrl_find(&effect_hdl, GAIN_IN_EFFECT);
	CHECK(ctrl && !strcmp(ctrl->name, "Gain In Effect") &&
	      ctrl->type == V4L2_CTRL_TYPE_INTEGER);
	CHECK(ctrl && (ctrl->flags & V4L2_CTRL_FLAG_READ_ONLY) &&
	      !(ctrl->flags & (V4L2_CTRL_FLAG_VOLATILE | V4L2_CTRL_FLAG_INACTIVE)));
	/* The row's bounds with a step of 1: a value in effect is not rounded to the row's step. */
	CHECK(ctrl && ctrl->minimum == 0 && ctrl->maximum == 48000 && ctrl->step == 1);
	CHECK(ctrl && ctrl->cur.val == 600);

	begin("an asked window that commits another gain and ends READY: the control reads it, with one value event");
	if (ctrl)
		ctrl->subscribed = true;
	stack_gain->subscribed = true;
	kstub_events_clear();
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == 0);
	CHECK(answer.state == NXS_MAP_STATE_READY && fake_door_cell(&door, 0, 2) == 1200);
	CHECK(kstub_event_count == 1 && kstub_events[0].id == GAIN_IN_EFFECT &&
	      kstub_events[0].changes == V4L2_EVENT_CTRL_CH_VALUE && kstub_events[0].value == 1200);
	/* The read is the control's copy: no transfer. */
	fake_door_clear_log(&door);
	CHECK(ctrl && kstub_ctrl_get(ctrl, &val) == 0 && val == 1200 && door.log_count == 0);
	/* The framework's gain is the stack's: nothing writes it. */
	CHECK(stack_gain->cur.val == 0 && !(stack_gain->flags & V4L2_CTRL_FLAG_INACTIVE));
	CHECK(!effect_hdl.lock->holder);

	begin("a set of the gain in effect from user space is refused, and nothing is transferred");
	kstub_events_clear();
	CHECK(ctrl && kstub_ctrl_set(ctrl, 2400) == -EACCES);
	CHECK(ctrl && ctrl->cur.val == 1200 && door.log_count == 0 && kstub_event_count == 0);
	effect_done();
}

/* The ids of the controls on effect_hdl, oldest first, into @ids. */
static unsigned int effect_ids(u32 *ids, unsigned int max)
{
	const struct v4l2_ctrl *ctrl;
	unsigned int n = kstub_ctrl_count(&effect_hdl);
	unsigned int i = n;

	for (ctrl = effect_hdl.ctrls; ctrl && i; ctrl = ctrl->next)
		if (--i < max)
			ids[i] = ctrl->id;

	return n;
}

static void test_an_adapter_that_names_no_row_gets_the_base_controls(void)
{
	/* The framework's gain, then the core's: the trigger and the line row, as before. */
	static const u32 base[] = {
		V4L2_CID_ANALOGUE_GAIN, NXS_CSI2_CID_TRIGGER_MODE(NXS_CSI2_CID_BASE),
		NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, 6),
	};
	struct nxs_door_commit request = asked_request(0x31, 1);
	struct nxs_door_commit answer;
	u32 ids[8];

	begin("an adapter that names no row gets no control of a value in effect, and the base's list");
	effect_ready(0);
	CHECK(effect_ids(ids, ARRAY_SIZE(ids)) == ARRAY_SIZE(base) &&
	      !memcmp(ids, base, sizeof(base)));
	CHECK(!kstub_ctrl_find(&effect_hdl, GAIN_IN_EFFECT));
	kstub_events_clear();
	CHECK(nxs_csi2_core_door_commit(&request, unread_gain, &answer) == 0);
	CHECK(answer.state == NXS_MAP_STATE_READY && kstub_event_count == 0);
	effect_done();

	begin("the gain row named, the list is the base's and the gain in effect after it");
	effect_ready(BIT(NXS_CSI2_EFFECT_GAIN));
	CHECK(effect_ids(ids, ARRAY_SIZE(ids)) == ARRAY_SIZE(base) + 1 &&
	      !memcmp(ids, base, sizeof(base)) && ids[ARRAY_SIZE(base)] == GAIN_IN_EFFECT);
	effect_done();
}

static void test_the_adapters_own_commit_sets_the_gain_in_effect(void)
{
	struct v4l2_ctrl *ctrl;
	s32 val = -1;

	begin("the adapter's own commit of the gain sets the gain in effect, with one value event and no transfer");
	effect_ready(BIT(NXS_CSI2_EFFECT_GAIN));
	ctrl = kstub_ctrl_find(&effect_hdl, GAIN_IN_EFFECT);
	if (ctrl)
		ctrl->subscribed = true;
	kstub_events_clear();
	mutex_lock(effect_hdl.lock);
	nxs_csi2_core_set_in_effect(&core, 2, 1800);
	mutex_unlock(effect_hdl.lock);
	CHECK(ctrl && kstub_ctrl_get(ctrl, &val) == 0 && val == 1800);
	CHECK(kstub_event_count == 1 && kstub_events[0].id == GAIN_IN_EFFECT &&
	      kstub_events[0].changes == V4L2_EVENT_CTRL_CH_VALUE && kstub_events[0].value == 1800);
	CHECK(door.log_count == 0 && stack_gain->cur.val == 0);

	begin("a row no control in effect holds, or past the door's rows, sets nothing");
	kstub_events_clear();
	mutex_lock(effect_hdl.lock);
	nxs_csi2_core_set_in_effect(&core, 0, 20000);
	nxs_csi2_core_set_in_effect(&core, core.param_count, 20000);
	mutex_unlock(effect_hdl.lock);
	CHECK(ctrl && ctrl->cur.val == 1800 && kstub_event_count == 0 && door.log_count == 0);
	effect_done();
}

static void test_the_gain_in_effect_reads_a_live_off_the_rows_step(void)
{
	static const struct nxs_door_row gain[] = { { .index = 2, .value = 1250 } };
	struct nxs_door_commit request = asked_request(0x31, 1);
	struct nxs_door_commit answer;
	struct v4l2_ctrl *ctrl;
	s32 val = -1;

	begin("a LIVE of 1250 on a gain row of step 100 reads 1250 at the gain in effect");
	effect_ready(BIT(NXS_CSI2_EFFECT_GAIN));
	ctrl = kstub_ctrl_find(&effect_hdl, GAIN_IN_EFFECT);
	CHECK(nxs_csi2_core_door_commit(&request, gain, &answer) == 0);
	CHECK(answer.state == NXS_MAP_STATE_READY && fake_door_cell(&door, 0, 2) == 1250);
	CHECK(ctrl && kstub_ctrl_get(ctrl, &val) == 0 && val == 1250);
	CHECK(ctrl && ctrl->step == 1);
	effect_done();
}

static void test_the_gain_in_effect_follows_its_rows_range_and_activation(void)
{
	static const struct nxs_door_row gain[] = { { .index = 2, .value = 52000 } };
	struct nxs_door_commit request = asked_request(0x31, 1);
	struct nxs_door_commit answer;
	struct v4l2_ctrl *ctrl;

	begin("the gain row's range moves at the door and an asked window ends READY: the gain in effect follows");
	effect_ready(BIT(NXS_CSI2_EFFECT_GAIN));
	ctrl = kstub_ctrl_find(&effect_hdl, GAIN_IN_EFFECT);
	/* The door's next range holds the value the window commits; the range before does not. */
	fake_door_row(&door, 2, NXS_PARAM_KIND_APPLY, 600, 1000, 60000, 100);
	CHECK(nxs_csi2_core_door_commit(&request, gain, &answer) == 0);
	CHECK(answer.state == NXS_MAP_STATE_READY);
	CHECK(ctrl && ctrl->minimum == 1000 && ctrl->maximum == 60000);
	CHECK(ctrl && ctrl->step == 1);
	CHECK(ctrl && ctrl->cur.val == 52000 && !(ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));

	begin("a door read again with no gain row leaves the gain in effect inactive");
	memset(&d2, 0, sizeof(d2));
	camera_trailer(&d2, 0, 0, NULL);
	put16(d2.buf + ROWS_AT + 2 * NXS_ROW_SIZE + NXS_ROW_FIELD_ID, NXS_PARAM_ID_CUSTOM);
	serve_next(&d2, IMX900_ROWS);
	CHECK(nxs_csi2_core_reread(&core) == 0);
	CHECK(nxs_csi2_core_row(&core, NXS_PARAM_ID_GAIN_MDB) < 0);
	effect_rows_moved(&core);
	CHECK(ctrl && (ctrl->flags & V4L2_CTRL_FLAG_INACTIVE));
	effect_done();
}

/*
 * passive_modes the other way round, the door's third mode first, with
 * their rows as the overlay writes them: the exposure, the gain and the
 * line of each mode, no rate.
 */
static const u32 select_modes[] = {
	2064, 1552, 12, 0, 2376, 4,
	1032, 776, 10, 2, 2376, 4,
};

static const u32 select_rows[] = {
	0, NXS_PARAM_ID_EXPOSURE_US, 8, 33000, 1, 8000,
	0, NXS_PARAM_ID_GAIN_MDB, 0, 30000, 100, 0,
	0, NXS_PARAM_ID_LINE_TIME_NS, 8215, 8215, 0, 8215,
	1, NXS_PARAM_ID_EXPOSURE_US, 4, 19000, 1, 4216,
	1, NXS_PARAM_ID_GAIN_MDB, 0, 48000, 100, 0,
	1, NXS_PARAM_ID_LINE_TIME_NS, 4902, 4902, 0, 4902,
};

/* The media bus code of a tree mode of @depth bits and Bayer order @phase, unflipped. */
static u32 tree_code(u8 depth, u8 phase)
{
	struct nxs_csi2_mode mode = {
		.bit_depth = depth,
		.data_type = depth == 10 ? NXS_CSI2_DATA_TYPE_RAW10 : NXS_CSI2_DATA_TYPE_RAW12,
		.phase = phase,
	};

	return nxs_csi2_core_mbus_code(&mode, 0);
}

/* A format of @width x @height on @code. */
static struct v4l2_mbus_framefmt tree_fmt(u32 width, u32 height, u32 code)
{
	struct v4l2_mbus_framefmt fmt = { .width = width, .height = height, .code = code };

	return fmt;
}

static void test_passive_format_set_selects_its_mode_and_its_rows(void)
{
	const u32 raw12 = tree_code(12, 0);
	const u32 raw10 = tree_code(10, 2);
	struct v4l2_mbus_framefmt fmt;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;

	begin("a passive node's format set selects its mode and that mode's rows");
	serve_passive_tree(select_modes, ARRAY_SIZE(select_modes), select_rows,
			   ARRAY_SIZE(select_rows));
	CHECK(adapter_probe(&door.client) == 0);
	exposure = adapter_ctrl(&door.client, V4L2_CID_EXPOSURE);
	gain = adapter_ctrl(&door.client, V4L2_CID_ANALOGUE_GAIN);
	CHECK(exposure && gain);
	if (!exposure || !gain)
		goto out;
	CHECK(adapter_get_fmt(&door.client, &fmt) == 0);
	CHECK(fmt.width == 2064 && fmt.height == 1552 && fmt.code == raw12);
	/* 8 us to 33000 us in lines of 8215 ns. */
	CHECK(adapter_line_ns(&door.client) == 8215);
	CHECK(exposure->minimum == 1 && exposure->maximum == 4017 && gain->maximum == 30000);

	/* The second mode's size and code: the second mode and its rows. */
	fmt = tree_fmt(1032, 776, raw10);
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(fmt.width == 1032 && fmt.height == 776 && fmt.code == raw10);
	CHECK(adapter_get_fmt(&door.client, &fmt) == 0);
	CHECK(fmt.width == 1032 && fmt.height == 776 && fmt.code == raw10);
	/* 4 us to 19000 us in lines of 4902 ns; 4902 ns at 950.4 Mpixel/s is 4659 pixels. */
	CHECK(adapter_line_ns(&door.client) == 4902);
	CHECK(exposure->minimum == 1 && exposure->maximum == 3875 && gain->maximum == 48000);
	CHECK(adapter_ctrl(&door.client, V4L2_CID_HBLANK)->minimum == 4659 - 1032);
	CHECK(adapter_ctrl(&door.client, V4L2_CID_PIXEL_RATE)->val64 == 950400000);

	/* A size no mode has, and a mode's size on another code: the mode stays. */
	fmt = tree_fmt(1920, 1080, raw10);
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(fmt.width == 1032 && fmt.height == 776 && fmt.code == raw10);
	fmt = tree_fmt(2064, 1552, raw10);
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(fmt.width == 1032 && adapter_line_ns(&door.client) == 4902);

	/* A try reports the mode in effect and changes nothing. */
	fmt = tree_fmt(2064, 1552, raw12);
	CHECK(adapter_try_fmt(&door.client, &fmt) == 0);
	CHECK(fmt.width == 1032 && fmt.code == raw10 && adapter_line_ns(&door.client) == 4902);

	/* Under a stream another mode is refused; the mode in effect is answered. */
	CHECK(adapter_s_stream(&door.client, true) == 0);
	fmt = tree_fmt(2064, 1552, raw12);
	CHECK(adapter_set_fmt(&door.client, &fmt) == -EBUSY);
	CHECK(adapter_get_fmt(&door.client, &fmt) == 0);
	CHECK(fmt.width == 1032 && adapter_line_ns(&door.client) == 4902);
	fmt = tree_fmt(1032, 776, raw10);
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(fmt.width == 1032);
	CHECK(adapter_s_stream(&door.client, false) == 0);

	/* The first mode again, and its rows. */
	fmt = tree_fmt(2064, 1552, raw12);
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(fmt.width == 2064 && adapter_line_ns(&door.client) == 8215);
	CHECK(exposure->minimum == 1 && exposure->maximum == 4017 && gain->maximum == 30000);
	CHECK(adapter_ctrl(&door.client, V4L2_CID_PIXEL_RATE)->val64 == 792000000);
	CHECK(door.log_count == 0 && door.commit_count == 0);
out:
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

/*
 * select_modes with the black level on both modes, at another range each,
 * and the gain on the first mode alone.
 */
static const u32 follow_rows[] = {
	0, NXS_PARAM_ID_EXPOSURE_US, 8, 33000, 1, 8000,
	0, NXS_PARAM_ID_GAIN_MDB, 0, 30000, 100, 0,
	0, NXS_PARAM_ID_BLACK_LEVEL_DN, 0, 4095, 1, 240,
	0, NXS_PARAM_ID_LINE_TIME_NS, 8215, 8215, 0, 8215,
	1, NXS_PARAM_ID_EXPOSURE_US, 4, 19000, 1, 4216,
	1, NXS_PARAM_ID_BLACK_LEVEL_DN, 0, 1023, 1, 64,
	1, NXS_PARAM_ID_LINE_TIME_NS, 4902, 4902, 0, 4902,
};

/* Whether a subscriber heard an event of @id whose changes hold @changes. */
static bool event_heard(u32 id, u32 changes)
{
	unsigned int i;

	for (i = 0; i < kstub_event_count; i++)
		if (kstub_events[i].id == id && (kstub_events[i].changes & changes) == changes)
			return true;

	return false;
}

/* What the line row's control reads, as user space reads it; -1 for no control. */
static s32 line_row_reads(void)
{
	s32 val = -1;

	if (adapter_get_ctrl(&door.client,
			     NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, adapter_line_row(&door.client)),
			     &val))
		return -1;

	return val;
}

static void test_passive_format_set_repaints_the_core_controls(void)
{
	const u32 black_cid = NXS_CSI2_CID_BLACK_LEVEL(NXS_CSI2_CID_BASE);
	struct v4l2_mbus_framefmt fmt;
	struct v4l2_ctrl *black;

	begin("a passive node's format set repaints the core's controls: the line row and the black level");
	serve_passive_tree(select_modes, ARRAY_SIZE(select_modes), follow_rows,
			   ARRAY_SIZE(follow_rows));
	CHECK(adapter_probe(&door.client) == 0);
	black = adapter_ctrl(&door.client, black_cid);
	CHECK(black);
	if (!black)
		goto out;
	CHECK(line_row_reads() == 8215);
	CHECK(black->minimum == 0 && black->maximum == 4095 && black->default_value == 240);

	/* The second mode: its line and its black level's range. */
	fmt = tree_fmt(1032, 776, tree_code(10, 2));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(adapter_line_ns(&door.client) == 4902);
	CHECK(line_row_reads() == 4902);
	CHECK(black->minimum == 0 && black->maximum == 1023 && black->default_value == 64);

	/* The first again. */
	fmt = tree_fmt(2064, 1552, tree_code(12, 0));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(line_row_reads() == 8215);
	CHECK(black->maximum == 4095 && black->default_value == 240);
	CHECK(door.log_count == 0 && door.commit_count == 0);
out:
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_passive_format_set_activates_the_modes_rows(void)
{
	struct v4l2_mbus_framefmt fmt;
	struct v4l2_ctrl *gain;

	begin("a passive node's format set activates the rows the mode lists, each with its flags event");
	serve_passive_tree(select_modes, ARRAY_SIZE(select_modes), follow_rows,
			   ARRAY_SIZE(follow_rows));
	CHECK(adapter_probe(&door.client) == 0);
	gain = adapter_ctrl(&door.client, V4L2_CID_ANALOGUE_GAIN);
	CHECK(gain);
	if (!gain)
		goto out;
	CHECK(!(gain->flags & V4L2_CTRL_FLAG_INACTIVE));
	CHECK(adapter_subscribe(&door.client, V4L2_CID_ANALOGUE_GAIN, true) == 0);

	/* The second mode lists no gain: the gain reads inactive. */
	kstub_events_clear();
	fmt = tree_fmt(1032, 776, tree_code(10, 2));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(gain->flags & V4L2_CTRL_FLAG_INACTIVE);
	CHECK(event_heard(V4L2_CID_ANALOGUE_GAIN, V4L2_EVENT_CTRL_CH_FLAGS));

	/* The first mode lists it: active again. */
	kstub_events_clear();
	fmt = tree_fmt(2064, 1552, tree_code(12, 0));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(!(gain->flags & V4L2_CTRL_FLAG_INACTIVE));
	CHECK(event_heard(V4L2_CID_ANALOGUE_GAIN, V4L2_EVENT_CTRL_CH_FLAGS));
	CHECK(door.log_count == 0 && door.commit_count == 0);
out:
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

/* select_modes and a second mode of the first's size and code after them, at its own line. */
static const u32 twin_modes[] = {
	2064, 1552, 12, 0, 2376, 4,
	1032, 776, 10, 2, 2376, 4,
	1032, 776, 10, 2, 2376, 4,
};

static const u32 twin_rows[] = {
	0, NXS_PARAM_ID_EXPOSURE_US, 8, 33000, 1, 8000,
	0, NXS_PARAM_ID_LINE_TIME_NS, 8215, 8215, 0, 8215,
	1, NXS_PARAM_ID_EXPOSURE_US, 4, 19000, 1, 4216,
	1, NXS_PARAM_ID_LINE_TIME_NS, 4902, 4902, 0, 4902,
	2, NXS_PARAM_ID_EXPOSURE_US, 6, 25000, 1, 5000,
	2, NXS_PARAM_ID_LINE_TIME_NS, 6000, 6000, 0, 6000,
};

static void test_passive_format_set_takes_the_first_of_two_modes_of_one_format(void)
{
	struct v4l2_mbus_framefmt fmt;
	struct v4l2_ctrl *exposure;

	begin("two modes of one size and code are one format, and a set takes the first's rows");
	serve_passive_tree(twin_modes, ARRAY_SIZE(twin_modes), twin_rows, ARRAY_SIZE(twin_rows));
	CHECK(adapter_probe(&door.client) == 0);
	exposure = adapter_ctrl(&door.client, V4L2_CID_EXPOSURE);
	CHECK(exposure);
	if (!exposure)
		goto out;
	fmt = tree_fmt(1032, 776, tree_code(10, 2));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(fmt.width == 1032 && fmt.height == 776);
	/* The first twin's line and exposure: 4 us to 19000 us in lines of 4902 ns. */
	CHECK(adapter_line_ns(&door.client) == 4902);
	CHECK(exposure->minimum == 1 && exposure->maximum == 3875);
out:
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

/* The line row's control, NULL for none. */
static struct v4l2_ctrl *line_row_ctrl(void)
{
	int row = adapter_line_row(&door.client);

	return row >= 0 ? adapter_ctrl(&door.client, NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, row)) : NULL;
}

/* Whether the line row's control reads @line, its minimum, maximum and default @line too. */
static bool line_row_is(s32 line)
{
	const struct v4l2_ctrl *ctrl = line_row_ctrl();

	return ctrl && line_row_reads() == line && ctrl->minimum == line && ctrl->maximum == line &&
	       ctrl->default_value == line;
}

/* passive_modes with a tree line under the first mode's shortest, and the second's line. */
static const u32 short_line_rows[] = {
	0, NXS_PARAM_ID_EXPOSURE_US, 4, 19000, 1, 4216,
	0, NXS_PARAM_ID_LINE_TIME_NS, 500, 500, 0, 500,
	1, NXS_PARAM_ID_EXPOSURE_US, 8, 33000, 1, 8000,
	1, NXS_PARAM_ID_LINE_TIME_NS, 8215, 8215, 0, 8215,
};

static void test_passive_line_row_reads_the_line_in_effect_on_that_one_value(void)
{
	struct v4l2_mbus_framefmt fmt;

	begin("a passive node's line row reads the line in effect, its range that one value");
	serve_passive_tree(passive_modes, ARRAY_SIZE(passive_modes), short_line_rows,
			   ARRAY_SIZE(short_line_rows));
	CHECK(adapter_probe(&door.client) == 0);
	/* A tree line of 500 ns under 1032 pixels at 950.4 Mpixel/s, 1086 ns rounded up. */
	CHECK(adapter_line_ns(&door.client) == 1086);
	CHECK(line_row_is(1086));
	fmt = tree_fmt(2064, 1552, tree_code(12, 0));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(adapter_line_ns(&door.client) == 8215 && line_row_is(8215));
	fmt = tree_fmt(1032, 776, tree_code(10, 2));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(adapter_line_ns(&door.client) == 1086 && line_row_is(1086));
	CHECK(door.log_count == 0);
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

/* select_modes with the line on the first mode alone. */
static const u32 one_line_rows[] = {
	0, NXS_PARAM_ID_EXPOSURE_US, 8, 33000, 1, 8000,
	0, NXS_PARAM_ID_LINE_TIME_NS, 8215, 8215, 0, 8215,
	1, NXS_PARAM_ID_EXPOSURE_US, 4, 19000, 1, 4216,
};

static void test_passive_line_row_is_active_where_the_mode_lists_it(void)
{
	struct v4l2_mbus_framefmt fmt;
	struct v4l2_ctrl *row;

	begin("a passive node's line row is active where the mode lists it and reads the line in effect");
	serve_passive_tree(select_modes, ARRAY_SIZE(select_modes), one_line_rows,
			   ARRAY_SIZE(one_line_rows));
	CHECK(adapter_probe(&door.client) == 0);
	row = line_row_ctrl();
	CHECK(row);
	if (!row)
		goto out;
	CHECK(!(row->flags & V4L2_CTRL_FLAG_INACTIVE) && line_row_is(8215));

	/* The second mode lists no line: inactive, reading the mode's shortest, 1086 ns. */
	fmt = tree_fmt(1032, 776, tree_code(10, 2));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(adapter_line_ns(&door.client) == 1086);
	CHECK((row->flags & V4L2_CTRL_FLAG_INACTIVE) && line_row_is(1086));

	/* The first again: active on its line. */
	fmt = tree_fmt(2064, 1552, tree_code(12, 0));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(!(row->flags & V4L2_CTRL_FLAG_INACTIVE) && line_row_is(8215));
	CHECK(door.log_count == 0);
out:
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

/* A passive node's owner controls, in their cluster's order. */
static const u32 owner_cids[] = {
	NXS_CSI2_CID_OWNER_LINE_NS(NXS_CSI2_CID_BASE),
	NXS_CSI2_CID_OWNER_EXPOSURE_MIN_US(NXS_CSI2_CID_BASE),
	NXS_CSI2_CID_OWNER_EXPOSURE_MAX_US(NXS_CSI2_CID_BASE),
};

/* The paint the product's scripted node takes as well: a line of 14815 ns, 30 us to 33100 us. */
static const s32 owner_paint[] = { 14815, 30, 33100 };

/* Whether the owner controls hold @line, @min and @max. */
static bool owner_reads(s32 line, s32 min, s32 max)
{
	const s32 want[] = { line, min, max };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(owner_cids); i++) {
		const struct v4l2_ctrl *ctrl = adapter_ctrl(&door.client, owner_cids[i]);

		if (!ctrl || ctrl->cur.val != want[i])
			return false;
	}

	return true;
}

static void test_passive_owner_paints_the_line_and_the_exposure_bounds(void)
{
	const s32 above[] = { 14815, 40000, 35000 };
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hblank;
	unsigned int i;

	begin("a passive node's owner paints the line and the exposure's bounds");
	serve_passive(true);
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(adapter_ctrl(&door.client, NXS_CSI2_CID_OWNER_LINE_NS(NXS_CSI2_CID_BASE)));
	exposure = adapter_ctrl(&door.client, V4L2_CID_EXPOSURE);
	hblank = adapter_ctrl(&door.client, V4L2_CID_HBLANK);
	CHECK(exposure && hblank);
	if (!adapter_ctrl(&door.client, owner_cids[0]) || !exposure || !hblank)
		goto out;
	CHECK(adapter_subscribe(&door.client, V4L2_CID_EXPOSURE, true) == 0);
	CHECK(adapter_subscribe(&door.client, V4L2_CID_ANALOGUE_GAIN, true) == 0);
	kstub_events_clear();
	CHECK(adapter_set_ctrls(&door.client, owner_cids, owner_paint, 3) == 0);
	CHECK(owner_reads(14815, 30, 33100));
	/* 30 us rounds up to 3 lines of 14815 ns and 33100 us down to 2234. */
	CHECK(adapter_line_ns(&door.client) == 14815);
	CHECK(exposure->minimum == 3 && exposure->maximum == 2234);
	/* 14815 ns at 950.4 Mpixel/s is 14080 pixels, 1032 of them active. */
	CHECK(hblank->minimum == 14080 - 1032 && hblank->maximum == hblank->minimum &&
	      hblank->cur.val == hblank->minimum);
	/* The exposure's 860 lines stand inside: one range event, the gain's range unmoved. */
	CHECK(exposure->cur.val == 860);
	CHECK(kstub_event_count == 1 && kstub_events[0].id == V4L2_CID_EXPOSURE &&
	      kstub_events[0].changes == V4L2_EVENT_CTRL_CH_RANGE);
	/* The same paint again moves nothing. */
	kstub_events_clear();
	CHECK(adapter_set_ctrls(&door.client, owner_cids, owner_paint, 3) == 0);
	CHECK(kstub_event_count == 0);
	/* A minimum above the maximum is refused, alone or with the maximum, and the paint stands. */
	CHECK(adapter_set_ctrl(&door.client, owner_cids[1], 33101) == -EINVAL);
	CHECK(adapter_set_ctrls(&door.client, owner_cids, above, 3) == -EINVAL);
	CHECK(owner_reads(14815, 30, 33100));
	CHECK(exposure->minimum == 3 && exposure->maximum == 2234 && kstub_event_count == 0);
	CHECK(door.log_count == 0 && door.commit_count == 0);
out:
	adapter_remove(&door.client);

	/* A door offers none of the three. */
	kstub_properties_clear();
	serve(0x1000, 256, 0, 0, false);
	CHECK(adapter_probe(&door.client) == 0);
	for (i = 0; i < ARRAY_SIZE(owner_cids); i++)
		CHECK(!adapter_ctrl(&door.client, owner_cids[i]));
	adapter_remove(&door.client);
	check_lock();
}

static void test_passive_owner_controls_read_the_tree_before_a_paint(void)
{
	unsigned int i;

	begin("a passive node's owner controls read the tree's line and exposure bounds before a paint");
	serve_passive(true);
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(owner_reads(4902, 4, 19000));
	for (i = 0; i < ARRAY_SIZE(owner_cids); i++) {
		const struct v4l2_ctrl *ctrl = adapter_ctrl(&door.client, owner_cids[i]);

		CHECK(ctrl && ctrl->type == V4L2_CTRL_TYPE_INTEGER &&
		      ctrl->maximum == (i == 0 ? NSEC_PER_SEC : S32_MAX));
		CHECK(ctrl && !(ctrl->flags & (V4L2_CTRL_FLAG_READ_ONLY | V4L2_CTRL_FLAG_VOLATILE)));
	}
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_passive_paint_clamps_the_exposure_into_its_range(void)
{
	const s32 high[] = { 14815, 30000, 33100 };
	struct v4l2_ctrl *exposure;

	begin("a paint clamps an exposure outside its new range and raises its value and range events");
	serve_passive(true);
	CHECK(adapter_probe(&door.client) == 0);
	exposure = adapter_ctrl(&door.client, V4L2_CID_EXPOSURE);
	CHECK(exposure && adapter_ctrl(&door.client, owner_cids[0]));
	if (!exposure || !adapter_ctrl(&door.client, owner_cids[0]))
		goto out;
	CHECK(adapter_subscribe(&door.client, V4L2_CID_EXPOSURE, true) == 0);
	CHECK(adapter_subscribe(&door.client, V4L2_CID_ANALOGUE_GAIN, true) == 0);
	CHECK(adapter_set_ctrl(&door.client, V4L2_CID_EXPOSURE, 3000) == 0);
	kstub_events_clear();
	/* 3000 lines past the painted 2234: the exposure's maximum, its cluster told of a range. */
	CHECK(adapter_set_ctrls(&door.client, owner_cids, owner_paint, 3) == 0);
	CHECK(exposure->cur.val == 2234);
	CHECK(kstub_event_count == 2);
	CHECK(kstub_events[0].id == V4L2_CID_EXPOSURE && kstub_events[0].value == 2234 &&
	      kstub_events[0].changes == (V4L2_EVENT_CTRL_CH_VALUE | V4L2_EVENT_CTRL_CH_RANGE));
	CHECK(kstub_events[1].id == V4L2_CID_ANALOGUE_GAIN &&
	      kstub_events[1].changes == V4L2_EVENT_CTRL_CH_RANGE);
	/* 100 lines under a painted 30000 us, 2025 lines: the exposure's minimum. */
	CHECK(adapter_set_ctrl(&door.client, V4L2_CID_EXPOSURE, 100) == 0);
	kstub_events_clear();
	CHECK(adapter_set_ctrls(&door.client, owner_cids, high, 3) == 0);
	CHECK(exposure->minimum == 2025 && exposure->cur.val == 2025);
	CHECK(kstub_event_count == 2 && kstub_events[0].value == 2025 &&
	      kstub_events[0].changes == (V4L2_EVENT_CTRL_CH_VALUE | V4L2_EVENT_CTRL_CH_RANGE));
	CHECK(door.log_count == 0 && door.commit_count == 0);
out:
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_passive_owner_paints_while_the_node_streams(void)
{
	struct v4l2_ctrl *exposure;

	begin("a passive node's owner paints while the node streams");
	serve_passive(true);
	CHECK(adapter_probe(&door.client) == 0);
	exposure = adapter_ctrl(&door.client, V4L2_CID_EXPOSURE);
	CHECK(exposure);
	CHECK(adapter_s_stream(&door.client, true) == 0 && adapter_streaming(&door.client));
	CHECK(adapter_set_ctrls(&door.client, owner_cids, owner_paint, 3) == 0);
	CHECK(owner_reads(14815, 30, 33100) && adapter_line_ns(&door.client) == 14815);
	CHECK(exposure && exposure->minimum == 3 && exposure->maximum == 2234);
	CHECK(adapter_set_ctrl(&door.client, V4L2_CID_EXPOSURE, 2000) == 0);
	CHECK(adapter_s_stream(&door.client, false) == 0);
	CHECK(door.log_count == 0 && door.commit_count == 0);
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_passive_format_set_returns_the_modes_tree_rows(void)
{
	struct v4l2_mbus_framefmt fmt;
	struct v4l2_ctrl *exposure;

	begin("a format set of another mode returns that mode's tree rows over a paint, with a range event");
	serve_passive(true);
	CHECK(adapter_probe(&door.client) == 0);
	exposure = adapter_ctrl(&door.client, V4L2_CID_EXPOSURE);
	CHECK(exposure && adapter_ctrl(&door.client, owner_cids[0]));
	if (!exposure || !adapter_ctrl(&door.client, owner_cids[0]))
		goto out;
	CHECK(adapter_subscribe(&door.client, V4L2_CID_EXPOSURE, true) == 0);
	CHECK(adapter_set_ctrls(&door.client, owner_cids, owner_paint, 3) == 0);
	/* The mode in effect again: the paint stands. */
	kstub_events_clear();
	fmt = tree_fmt(1032, 776, tree_code(10, 2));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(owner_reads(14815, 30, 33100) && adapter_line_ns(&door.client) == 14815);
	CHECK(exposure->minimum == 3 && exposure->maximum == 2234 && kstub_event_count == 0);
	/* Mode 1: its tree's line and bounds, 8 us to 33000 us in lines of 8215 ns. */
	fmt = tree_fmt(2064, 1552, tree_code(12, 0));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(owner_reads(8215, 8, 33000) && adapter_line_ns(&door.client) == 8215);
	CHECK(exposure->minimum == 1 && exposure->maximum == 4017);
	CHECK(kstub_event_count >= 1 && kstub_events[0].id == V4L2_CID_EXPOSURE &&
	      (kstub_events[0].changes & V4L2_EVENT_CTRL_CH_RANGE));
	/* Mode 0 again: its tree's, not the paint made under it. */
	fmt = tree_fmt(1032, 776, tree_code(10, 2));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(owner_reads(4902, 4, 19000) && adapter_line_ns(&door.client) == 4902);
	CHECK(exposure->minimum == 1 && exposure->maximum == 3875);
	CHECK(door.log_count == 0 && door.commit_count == 0);
out:
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_passive_paint_repaints_the_core_controls(void)
{
	const u32 black_cid = NXS_CSI2_CID_BLACK_LEVEL(NXS_CSI2_CID_BASE);
	struct v4l2_mbus_framefmt fmt;
	struct v4l2_ctrl *black;

	begin("after a paint and after a format set the line row reads the line in effect on that one value, the black level the mode's range");
	serve_passive_tree(select_modes, ARRAY_SIZE(select_modes), follow_rows,
			   ARRAY_SIZE(follow_rows));
	CHECK(adapter_probe(&door.client) == 0);
	black = adapter_ctrl(&door.client, black_cid);
	CHECK(black && adapter_ctrl(&door.client, owner_cids[0]));
	if (!black || !adapter_ctrl(&door.client, owner_cids[0]))
		goto out;
	CHECK(adapter_set_ctrls(&door.client, owner_cids, owner_paint, 3) == 0);
	CHECK(adapter_line_ns(&door.client) == 14815);
	CHECK(line_row_is(14815));
	CHECK(black->minimum == 0 && black->maximum == 4095 && black->default_value == 240);

	/* The second mode: its tree's line, its black level's range. */
	fmt = tree_fmt(1032, 776, tree_code(10, 2));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(line_row_is(4902));
	CHECK(black->maximum == 1023 && black->default_value == 64);

	/* A paint under it. */
	CHECK(adapter_set_ctrls(&door.client, owner_cids, owner_paint, 3) == 0);
	CHECK(line_row_is(14815));
	CHECK(black->maximum == 1023 && black->default_value == 64);
	CHECK(door.log_count == 0 && door.commit_count == 0);
out:
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

/* Whether the node offers none of the owner controls. */
static bool no_owner_controls(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(owner_cids); i++)
		if (adapter_ctrl(&door.client, owner_cids[i]))
			return false;

	return true;
}

/* passive_modes' first mode with the exposure and the gain, no line. */
static const u32 no_line_rows[] = {
	0, NXS_PARAM_ID_EXPOSURE_US, 4, 19000, 1, 4216,
	0, NXS_PARAM_ID_GAIN_MDB, 0, 48000, 100, 0,
};

/* passive_modes' first mode with the gain and the line, no exposure. */
static const u32 no_exposure_rows[] = {
	0, NXS_PARAM_ID_GAIN_MDB, 0, 48000, 100, 0,
	0, NXS_PARAM_ID_LINE_TIME_NS, 4902, 4902, 0, 4902,
};

static void test_passive_without_the_line_row_offers_no_owner(void)
{
	begin("a passive node whose rows name the exposure and no line probes and offers no owner control");
	serve_passive_tree(passive_modes, ARRAY_SIZE(passive_modes), no_line_rows,
			   ARRAY_SIZE(no_line_rows));
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(adapter_ctrl(&door.client, V4L2_CID_EXPOSURE));
	CHECK(no_owner_controls());
	CHECK(door.log_count == 0);
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_passive_without_the_exposure_row_offers_no_owner(void)
{
	begin("a passive node whose rows name the line and no exposure probes and offers no owner control");
	serve_passive_tree(passive_modes, ARRAY_SIZE(passive_modes), no_exposure_rows,
			   ARRAY_SIZE(no_exposure_rows));
	CHECK(adapter_probe(&door.client) == 0);
	CHECK(adapter_ctrl(&door.client, V4L2_CID_ANALOGUE_GAIN));
	CHECK(no_owner_controls());
	CHECK(door.log_count == 0);
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_passive_owner_try_and_set_refuse_a_minimum_above_the_maximum(void)
{
	const s32 above[] = { 14815, 40000, 35000 };
	const s32 narrow[] = { 14815, 1, 5 };
	struct v4l2_mbus_framefmt fmt;

	begin("a try and a set of the owner controls alike refuse a minimum above the maximum");
	serve_passive(true);
	CHECK(adapter_probe(&door.client) == 0);
	if (!adapter_ctrl(&door.client, owner_cids[0])) {
		CHECK(adapter_ctrl(&door.client, owner_cids[0]));
		goto out;
	}
	CHECK(adapter_try_ctrls(&door.client, owner_cids, above, 3) == -EINVAL);
	CHECK(adapter_try_ctrls(&door.client, &owner_cids[1], &above[1], 1) == -EINVAL);
	CHECK(adapter_set_ctrls(&door.client, owner_cids, above, 3) == -EINVAL);
	CHECK(owner_reads(4902, 4, 19000));
	/* A try of a good paint answers 0 and changes nothing. */
	CHECK(adapter_try_ctrls(&door.client, owner_cids, owner_paint, 3) == 0);
	CHECK(owner_reads(4902, 4, 19000) && adapter_line_ns(&door.client) == 4902);

	/* The driver's own sync passes through a minimum above the maximum: 8 us over a painted 5 us. */
	CHECK(adapter_set_ctrls(&door.client, owner_cids, narrow, 3) == 0);
	fmt = tree_fmt(2064, 1552, tree_code(12, 0));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(owner_reads(8215, 8, 33000));
out:
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_passive_owner_line_is_never_shorter_than_the_modes_shortest(void)
{
	const s32 short_paint[] = { 1, 30, 33100 };
	struct v4l2_mbus_framefmt fmt;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *line;

	begin("Owner Line Time's minimum is the mode's shortest line, and a paint under it reads that line");
	serve_passive(true);
	CHECK(adapter_probe(&door.client) == 0);
	line = adapter_ctrl(&door.client, owner_cids[0]);
	hblank = adapter_ctrl(&door.client, V4L2_CID_HBLANK);
	CHECK(line && hblank);
	if (!line || !hblank)
		goto out;
	/* 1032 pixels at 950.4 Mpixel/s take 1086 ns, rounded up. */
	CHECK(line->minimum == 1086);
	CHECK(adapter_set_ctrls(&door.client, owner_cids, short_paint, 3) == 0);
	CHECK(line->cur.val == 1086 && adapter_line_ns(&door.client) == 1086);
	CHECK(line_row_reads() == 1086);
	/* 1086 ns at 950.4 Mpixel/s is 1032 pixels, every one active. */
	CHECK(hblank->minimum == 0 && hblank->cur.val == 0);

	/* 2064 pixels at 792 Mpixel/s take 2607 ns: the minimum follows the mode. */
	fmt = tree_fmt(2064, 1552, tree_code(12, 0));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(line->minimum == 2607 && line->cur.val == 8215);
	CHECK(adapter_set_ctrls(&door.client, owner_cids, short_paint, 3) == 0);
	CHECK(line->cur.val == 2607 && adapter_line_ns(&door.client) == 2607);
	/* 2607 ns at 792 Mpixel/s is 2065 pixels, 1 past the active 2064. */
	CHECK(hblank->minimum == 1 && hblank->cur.val == 1);
out:
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_passive_paint_activates_no_line_row_the_mode_does_not_list(void)
{
	struct v4l2_mbus_framefmt fmt;
	struct v4l2_ctrl *row;

	begin("a paint activates no line row the mode does not list, and the row reads the painted line");
	serve_passive_tree(select_modes, ARRAY_SIZE(select_modes), one_line_rows,
			   ARRAY_SIZE(one_line_rows));
	CHECK(adapter_probe(&door.client) == 0);
	row = line_row_ctrl();
	CHECK(row && adapter_ctrl(&door.client, owner_cids[0]));
	if (!row || !adapter_ctrl(&door.client, owner_cids[0]))
		goto out;
	CHECK(adapter_subscribe(&door.client, row->id, true) == 0);
	fmt = tree_fmt(1032, 776, tree_code(10, 2));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(row->flags & V4L2_CTRL_FLAG_INACTIVE);

	/* The second mode lists no line: the paint moves the line and leaves the row inactive. */
	kstub_events_clear();
	CHECK(adapter_set_ctrls(&door.client, owner_cids, owner_paint, 3) == 0);
	CHECK(adapter_line_ns(&door.client) == 14815);
	CHECK(!event_heard(row->id, V4L2_EVENT_CTRL_CH_FLAGS));
	CHECK((row->flags & V4L2_CTRL_FLAG_INACTIVE) && line_row_is(14815));

	/* The first mode lists it: active on its tree line. */
	fmt = tree_fmt(2064, 1552, tree_code(12, 0));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(!(row->flags & V4L2_CTRL_FLAG_INACTIVE) && line_row_is(8215));
	CHECK(door.log_count == 0 && door.commit_count == 0);
out:
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

/* Whether event @i names @id with exactly @changes and carries @value. */
static bool event_is(unsigned int i, u32 id, u32 changes, s32 value)
{
	return i < kstub_event_count && kstub_events[i].id == id &&
	       kstub_events[i].changes == changes && kstub_events[i].value == value;
}

static void test_passive_format_set_tells_the_owner_the_line_in_effect_and_the_moved_bounds(void)
{
	const s32 paint[] = { 1500, 30, 33100 };
	struct v4l2_mbus_framefmt fmt;
	unsigned int i;

	begin("a format set tells Owner Line Time's subscriber the line in effect once and a bound's where it moved");
	serve_passive_tree(select_modes, ARRAY_SIZE(select_modes), follow_rows,
			   ARRAY_SIZE(follow_rows));
	CHECK(adapter_probe(&door.client) == 0);
	if (!adapter_ctrl(&door.client, owner_cids[0])) {
		CHECK(adapter_ctrl(&door.client, owner_cids[0]));
		goto out;
	}
	fmt = tree_fmt(1032, 776, tree_code(10, 2));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	for (i = 0; i < ARRAY_SIZE(owner_cids); i++)
		CHECK(adapter_subscribe(&door.client, owner_cids[i], true) == 0);
	/* 1500 ns, above this mode's shortest of 1086 ns. */
	CHECK(adapter_set_ctrls(&door.client, owner_cids, paint, 3) == 0);
	CHECK(adapter_line_ns(&door.client) == 1500);

	/* The first mode's shortest, 2607 ns, passes 1500: its line 8215 first, then the range. */
	kstub_events_clear();
	fmt = tree_fmt(2064, 1552, tree_code(12, 0));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(kstub_event_count == 4);
	CHECK(event_is(0, owner_cids[0], V4L2_EVENT_CTRL_CH_VALUE, 8215));
	CHECK(event_is(1, owner_cids[0], V4L2_EVENT_CTRL_CH_RANGE, 8215));
	CHECK(event_is(2, owner_cids[1], V4L2_EVENT_CTRL_CH_VALUE, 8));
	CHECK(event_is(3, owner_cids[2], V4L2_EVENT_CTRL_CH_VALUE, 33000));

	/* Back: the minimum falls under the line in effect, then the mode's line and bounds. */
	kstub_events_clear();
	fmt = tree_fmt(1032, 776, tree_code(10, 2));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(kstub_event_count == 4);
	CHECK(event_is(0, owner_cids[0], V4L2_EVENT_CTRL_CH_RANGE, 8215));
	CHECK(event_is(1, owner_cids[0], V4L2_EVENT_CTRL_CH_VALUE, 4902));
	CHECK(event_is(2, owner_cids[1], V4L2_EVENT_CTRL_CH_VALUE, 4));
	CHECK(event_is(3, owner_cids[2], V4L2_EVENT_CTRL_CH_VALUE, 19000));
	CHECK(door.log_count == 0 && door.commit_count == 0);
out:
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

/*
 * Whether event @i is the line row's, with @changes, and carries @line as
 * its value, its minimum, its maximum and its default.
 */
static bool line_row_heard(unsigned int i, u32 changes, s32 line)
{
	const struct v4l2_ctrl *ctrl = line_row_ctrl();

	return ctrl && event_is(i, ctrl->id, changes, line) && kstub_events[i].minimum == line &&
	       kstub_events[i].maximum == line && kstub_events[i].default_value == line;
}

/* Whether the line row's stored value is @line, what a read gives, inside its range. */
static bool line_row_holds(s32 line)
{
	const struct v4l2_ctrl *ctrl = line_row_ctrl();

	return ctrl && line_row_is(line) && ctrl->cur.val == line && ctrl->cur.val >= ctrl->minimum &&
	       ctrl->cur.val <= ctrl->maximum;
}

static void test_passive_line_row_tells_its_subscriber_the_line_in_effect(void)
{
	const u32 moved = V4L2_EVENT_CTRL_CH_VALUE | V4L2_EVENT_CTRL_CH_RANGE;
	const s32 longer[] = { 20000, 30, 33100 };
	const s32 bounds[] = { 20000, 40, 33100 };
	struct v4l2_mbus_framefmt fmt;
	struct v4l2_ctrl *row;

	begin("each paint and each format set that moves the line tells the line row's subscriber that line once");
	serve_passive_tree(select_modes, ARRAY_SIZE(select_modes), follow_rows,
			   ARRAY_SIZE(follow_rows));
	CHECK(adapter_probe(&door.client) == 0);
	row = line_row_ctrl();
	CHECK(row && adapter_ctrl(&door.client, owner_cids[0]));
	if (!row || !adapter_ctrl(&door.client, owner_cids[0]))
		goto out;
	CHECK(adapter_subscribe(&door.client, row->id, true) == 0);
	CHECK(line_row_holds(8215));

	/* Each paint of another line: one event, the line as value and range. */
	kstub_events_clear();
	CHECK(adapter_set_ctrls(&door.client, owner_cids, owner_paint, 3) == 0);
	CHECK(kstub_event_count == 1 && line_row_heard(0, moved, 14815));
	CHECK(line_row_holds(14815));
	kstub_events_clear();
	CHECK(adapter_set_ctrls(&door.client, owner_cids, longer, 3) == 0);
	CHECK(kstub_event_count == 1 && line_row_heard(0, moved, 20000));
	CHECK(line_row_holds(20000));

	/* The same line again, alone and with another bound: no event. */
	kstub_events_clear();
	CHECK(adapter_set_ctrls(&door.client, owner_cids, longer, 3) == 0);
	CHECK(adapter_set_ctrls(&door.client, owner_cids, bounds, 3) == 0);
	CHECK(kstub_event_count == 0 && line_row_holds(20000));

	/* A subscription that asks for the initial event hears the line in effect on its range. */
	CHECK(adapter_subscribe_initial(&door.client, row->id) == 0);
	CHECK(kstub_event_count == 1 &&
	      line_row_heard(0, V4L2_EVENT_CTRL_CH_FLAGS | V4L2_EVENT_CTRL_CH_VALUE, 20000));

	/* The second mode: its tree line, 4902 ns, in one event. */
	kstub_events_clear();
	fmt = tree_fmt(1032, 776, tree_code(10, 2));
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(kstub_event_count == 1 && line_row_heard(0, moved, 4902));
	CHECK(line_row_holds(4902));

	/* The mode in effect again moves no line. */
	kstub_events_clear();
	CHECK(adapter_set_fmt(&door.client, &fmt) == 0);
	CHECK(kstub_event_count == 0 && line_row_holds(4902));
	CHECK(door.log_count == 0 && door.commit_count == 0);
out:
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

/* 320x240 RAW8 on 4 lanes at 2376 Mbps, 1188 Mpixel/s: the shortest line is 270 ns. */
static const u32 fast_modes[] = {
	320, 240, 8, 0, 2376, 4,
};

/* The exposure, a rate down to 1 mfps and the line. */
static const u32 fast_rows[] = {
	0, NXS_PARAM_ID_EXPOSURE_US, 4, 19000, 1, 4216,
	0, NXS_PARAM_ID_FRAME_RATE_MFPS, 1, 30000, 1, 30000,
	0, NXS_PARAM_ID_LINE_TIME_NS, 1000, 1000, 0, 1000,
};

/*
 * Whether every control of the node's lines and bounds has its range inside
 * 32 bits and reads a value inside its range.
 */
static bool ranges_inside_32_bits(void)
{
	const u32 cids[] = {
		V4L2_CID_EXPOSURE, V4L2_CID_VBLANK, V4L2_CID_HBLANK, owner_cids[0], owner_cids[1],
		owner_cids[2], NXS_CSI2_CID_ROW(NXS_CSI2_CID_BASE, adapter_line_row(&door.client)),
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cids); i++) {
		const struct v4l2_ctrl *ctrl = adapter_ctrl(&door.client, cids[i]);
		s32 val;

		if (!ctrl || adapter_get_ctrl(&door.client, cids[i], &val))
			return false;
		if (ctrl->minimum < 0 || ctrl->maximum > S32_MAX || ctrl->minimum > ctrl->maximum ||
		    ctrl->default_value < ctrl->minimum || ctrl->default_value > ctrl->maximum)
			return false;
		if (val < ctrl->minimum || val > ctrl->maximum)
			return false;
	}

	return true;
}

static void test_passive_paint_keeps_every_range_inside_32_bits(void)
{
	const s32 longest[] = { S32_MAX, 0, 1000 };
	const s32 widest[] = { 1, S32_MAX - 1, S32_MAX };
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;

	begin("a paint at either extreme leaves no range past 32 bits and no control reading outside its range");
	serve_passive_tree(fast_modes, ARRAY_SIZE(fast_modes), fast_rows, ARRAY_SIZE(fast_rows));
	CHECK(adapter_probe(&door.client) == 0);
	exposure = adapter_ctrl(&door.client, V4L2_CID_EXPOSURE);
	vblank = adapter_ctrl(&door.client, V4L2_CID_VBLANK);
	CHECK(exposure && vblank && adapter_ctrl(&door.client, owner_cids[0]));
	if (!exposure || !vblank || !adapter_ctrl(&door.client, owner_cids[0]))
		goto out;
	CHECK(ranges_inside_32_bits());

	/* The longest line is one second: 1188000000 pixels, 320 of them active. */
	CHECK(adapter_set_ctrls(&door.client, owner_cids, longest, 3) == 0);
	CHECK(ranges_inside_32_bits());
	CHECK(adapter_line_ns(&door.client) == NSEC_PER_SEC);
	CHECK(adapter_ctrl(&door.client, V4L2_CID_HBLANK)->minimum == 1188000000 - 320);

	/* The widest bounds at the shortest line: the exposure's lines end at S32_MAX. */
	CHECK(adapter_set_ctrls(&door.client, owner_cids, widest, 3) == 0);
	CHECK(ranges_inside_32_bits());
	CHECK(adapter_line_ns(&door.client) == 270);
	CHECK(exposure->minimum == S32_MAX && exposure->maximum == S32_MAX &&
	      exposure->cur.val == S32_MAX);
	/* 1 mfps is a frame of 1000 s, past S32_MAX lines of 270 ns: the blanking ends there. */
	CHECK(vblank->maximum == S32_MAX);
	CHECK(door.log_count == 0 && door.commit_count == 0);
out:
	adapter_remove(&door.client);
	kstub_properties_clear();
	check_lock();
}

static void test_module_version_names_the_layout(void)
{
	begin("the module version names the layout and the release");
	CHECK(!strcmp(kstub_module_version, "layout 1.4, release " NXS_VERSION));
}

int main(int argc, char **argv)
{
	kstub_verbose = argc > 1 && !strcmp(argv[1], "-v");
	test_probe_reads_the_header_and_the_description();
	test_probe_writes_nothing_for_one_page();
	test_probe_gates_the_door();
	test_probe_takes_a_later_minor();
	test_probe_refuses_a_later_major();
	test_a_door_of_an_earlier_major_is_read_again_once_it_was_updated();
	test_probe_skips_a_record_of_a_type_it_does_not_know();
	test_probe_refuses_a_stray_record_past_the_description();
	test_probe_skips_a_stray_record_of_length_0_by_its_head();
	test_probe_line_counts_the_modes();
	test_modes_take_their_depth_from_the_data_type();
	test_a_yuv_mode_is_left_out();
	test_a_mode_of_an_unnamed_data_type_is_left_out();
	test_probe_is_ready_on_a_description_and_a_personality();
	test_rows_by_family();
	test_probe_finds_the_cells_by_the_region_table();
	test_probe_reads_a_description_of_two_pages();
	test_probe_resets_a_page_left_set();
	test_probe_takes_a_list_before_its_rows();
	test_probe_reads_again_when_the_epoch_moved();
	test_probe_reads_in_the_adapters_pieces();
	test_probe_refuses_an_adapter_short_of_the_header();
	test_rows_past_255_and_a_list();
	test_commit_is_maskless();
	test_commit_writes_adjacent_rows_at_once();
	test_commit_leaves_out_a_row_that_takes_no_value();
	test_commit_refuses_a_run_ms_of_0();
	test_commit_splits_the_kinds();
	test_a_row_of_the_retired_kind_3();
	test_commit_reports_the_fault();
	test_commit_runs_under_the_epoch();
	test_commit_discards_a_cut_staging_write();
	test_commit_tells_a_cut_commit_by_the_counts();
	test_commit_waits_for_a_session();
	test_commit_ends_busy_at_step_1();
	test_commit_holds_at_an_inert_door();
	test_commit_ends_busy_past_run_ms();
	test_commit_discards_a_cut_run_ms_read();
	test_commit_held_commits_the_trigger_first();
	test_commit_translates_the_devices_errnos();
	test_an_asked_window_holds_the_bus_from_its_first_read_to_its_verdict();
	test_a_transfer_of_another_client_never_lands_in_an_asked_window();
	test_an_asked_window_runs_at_the_pods_main_door();
	test_an_asked_window_stages_nothing_at_a_busy_an_inert_or_a_moved_door();
	test_an_asked_window_tells_a_commit_the_door_never_took();
	test_an_asked_window_refuses_rows_out_of_order_and_a_staged_address_not_the_doors();
	test_the_empty_set_waits_its_floor();
	test_the_request_is_32_bytes_and_a_row_8();
	test_the_device_copies_a_request_in_and_its_answer_out();
	test_mode_run();
	test_mode_run_while_streaming();
	test_status_reads_the_stream_and_the_mode_in_the_rows();
	test_tree_modes_against_the_map();
	test_unreached_map_modes_are_named();
	test_a_tree_mode_belongs_to_the_camera_it_names();
	test_a_session_on_another_cameras_mode_is_warned_of();
	test_controls_follow_their_rows_by_name();
	test_controls_follow_a_standard_row_by_its_id();
	test_controls_refuse_a_row_of_another_shape();
	test_controls_follow_rows_that_moved_to_a_larger_array();
	test_inline_enum_values_are_unsigned();
	test_a_row_with_no_reading_yet();
	test_controls_of_a_row_that_takes_no_value();
	test_controls_leave_their_rows_without_memory();
	test_reread_takes_the_handlers_lock_itself();
	test_test_pattern_menu_past_256();
	test_controls_made_under_no_lock_activate_under_the_handlers();
	test_a_core_control_on_no_row_yet_sets_and_reads_nothing();
	test_adapter_finds_the_line_by_its_id();
	test_adapter_flips_follow_a_reread();
	test_adapter_get_fmt_rereads_under_the_held_lock();
	test_adapter_set_fmt_rereads_under_the_held_lock();
	test_adapter_stream_on_rereads_under_its_lock();
	test_adapter_reads_a_door_emptied_mid_upload_under_the_held_lock();
	test_a_door_joined_unread_is_read_at_the_request_that_names_it();
	test_a_door_that_does_not_read_answers_the_errno_of_its_read();
	test_a_door_whose_read_is_dropped_is_read_again_at_the_next_request();
	test_a_door_the_driver_does_not_serve_never_answers_enodev();
	test_no_window_runs_at_a_pod_of_an_earlier_major();
	test_a_pods_main_door_takes_a_window_while_its_camera_door_serves_no_personality();
	test_a_request_during_a_reread_finds_the_door_read();
	test_passive_rows_take_a_doors_controls();
	test_passive_set_transfers_nothing_and_raises_one_event();
	test_passive_without_rows_offers_the_line_and_the_bus();
	test_door_controls_commit_and_raise_their_events();
	test_door_quiet_at_probe_makes_its_row_controls_at_the_open();
	test_door_read_at_a_format_ask_makes_its_row_controls_at_the_open();
	test_door_quiet_at_probe_makes_its_row_controls_at_the_stream_start();
	test_a_camera_of_an_earlier_major_binds_and_streams_once_it_was_updated();
	test_door_silent_at_the_open_makes_its_row_controls_at_the_next();
	test_door_build_holds_the_rows_still_for_another_client();
	test_an_asked_window_during_the_row_controls_build_reads_no_row();
	test_a_window_at_a_moved_epoch_reads_no_row_again();
	test_a_gain_another_committer_committed_reads_at_the_nodes_control();
	test_a_stop_that_arrives_in_an_asked_window_gates_after_it();
	test_a_stream_stop_at_a_busy_door_waits_the_run_out();
	test_a_stream_stop_at_a_door_busy_past_its_stated_run_fails();
	test_a_stream_stop_waits_no_longer_than_its_bound();
	test_a_failed_stream_stop_leaves_the_next_start_and_stop_whole();
	test_a_stream_start_at_a_busy_door_answers_at_once();
	test_a_mode_run_at_a_busy_door_answers_at_once();
	test_an_adapter_that_names_the_gain_row_holds_its_value_in_effect();
	test_an_adapter_that_names_no_row_gets_the_base_controls();
	test_the_adapters_own_commit_sets_the_gain_in_effect();
	test_the_gain_in_effect_reads_a_live_off_the_rows_step();
	test_the_gain_in_effect_follows_its_rows_range_and_activation();
	test_passive_format_set_selects_its_mode_and_its_rows();
	test_passive_format_set_repaints_the_core_controls();
	test_passive_format_set_activates_the_modes_rows();
	test_passive_format_set_takes_the_first_of_two_modes_of_one_format();
	test_passive_line_row_reads_the_line_in_effect_on_that_one_value();
	test_passive_line_row_is_active_where_the_mode_lists_it();
	test_passive_owner_paints_the_line_and_the_exposure_bounds();
	test_passive_owner_controls_read_the_tree_before_a_paint();
	test_passive_paint_clamps_the_exposure_into_its_range();
	test_passive_owner_paints_while_the_node_streams();
	test_passive_format_set_returns_the_modes_tree_rows();
	test_passive_paint_repaints_the_core_controls();
	test_passive_without_the_line_row_offers_no_owner();
	test_passive_without_the_exposure_row_offers_no_owner();
	test_passive_owner_try_and_set_refuse_a_minimum_above_the_maximum();
	test_passive_owner_line_is_never_shorter_than_the_modes_shortest();
	test_passive_paint_activates_no_line_row_the_mode_does_not_list();
	test_passive_format_set_tells_the_owner_the_line_in_effect_and_the_moved_bounds();
	test_passive_line_row_tells_its_subscriber_the_line_in_effect();
	test_passive_paint_keeps_every_range_inside_32_bits();
	test_module_version_names_the_layout();
	kstub_devm_release(&door.client.dev);
	if (failures) {
		fprintf(stderr, "%d checks failed\n", failures);
		return 1;
	}
	printf("test-core: every check passed\n");

	return 0;
}
