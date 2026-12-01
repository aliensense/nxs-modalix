// SPDX-License-Identifier: GPL-2.0-only
/*
 * test-receiver.c - the Modalix CSI-2 receiver starts each capture's camera door
 *
 * Copyright (C) 2026 Aliensense
 *
 * build/test-receiver.sh copies the receiver's stream ops out of the patched
 * kernel tree into receiver-ops.inc: dwc-mipi-csi2.c's dwc_csi_enable_streams()
 * and dwc_csi_disable_streams(), with the helpers kernel/patches/ gives them,
 * and v4l2-subdev.c's v4l2_subdev_state_xlate_streams(). It takes
 * kernel/patches/ off a copy of dwc-mipi-csi2.c again and copies the same two
 * ops, SiMa's as shipped, into vendor-ops.inc. This file stands in for what
 * they call. The receiver's routing is its default, IPI n behind source pad
 * 2n + 1 on stream n. Its one source is an NXS Hub's routing node, which
 * serves link A on virtual channel 1, stream 1, and link B on virtual channel
 * 0, stream 0. A start or stop of an empty mask returns 0 and reaches no op,
 * as the kernel's v4l2_subdev_enable_streams() does.
 *
 * The patched ops start and stop each capture's own stream of the source.
 * Their count of the started streams, the receiver's own starts and stops
 * and its runtime references are SiMa's: every sequence of captures runs on
 * both, and each step leaves both in the same state.
 */

#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

typedef unsigned short u16;
typedef unsigned int u32;
typedef unsigned long long u64;

#define BIT_ULL(n) (1ULL << (n))
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define ENOIOCTLCMD 515

struct device {
	const char *name;
	/* The runtime references taken and put. */
	unsigned int pm_gets;
	unsigned int pm_puts;
};

#define dev_err(dev, ...) say((dev), "err", __VA_ARGS__)
#define dev_warn(dev, ...) say((dev), "warn", __VA_ARGS__)
#define dev_dbg(dev, ...) ((void)(dev))

/* The receiver's warnings, the last one's text kept. */
static unsigned int warnings;
static char said[256];

#define say(dev, level, ...) do { \
	snprintf(said, sizeof(said), __VA_ARGS__); \
	warnings++; \
	fprintf(stderr, "  %s %s: %s", (dev)->name, level, said); \
} while (0)

struct v4l2_subdev_route {
	u32 sink_pad;
	u32 sink_stream;
	u32 source_pad;
	u32 source_stream;
	u32 flags;
};

#define V4L2_SUBDEV_ROUTE_FL_ACTIVE 1

struct v4l2_subdev_krouting {
	unsigned int num_routes;
	struct v4l2_subdev_route *routes;
};

struct v4l2_subdev_state {
	struct v4l2_subdev_krouting routing;
};

static struct v4l2_subdev_route *next_active_route(const struct v4l2_subdev_krouting *routing,
						   struct v4l2_subdev_route *route)
{
	route = route ? route + 1 : routing->routes;
	for (; route < routing->routes + routing->num_routes; route++)
		if (route->flags & V4L2_SUBDEV_ROUTE_FL_ACTIVE)
			return route;

	return NULL;
}

#define for_each_active_route(routing, route) \
	for ((route) = NULL; ((route) = next_active_route((routing), (route)));)

#define V4L2_FRAME_DESC_ENTRY_MAX 8

struct v4l2_mbus_frame_desc_entry {
	u32 stream;
	u32 pixelcode;
	union {
		struct {
			u32 vc;
			u32 dt;
		} csi2;
	} bus;
};

struct v4l2_mbus_frame_desc {
	int type;
	struct v4l2_mbus_frame_desc_entry entry[V4L2_FRAME_DESC_ENTRY_MAX];
	unsigned short num_entries;
};

/* The routing node, as the receiver's one source. */
struct v4l2_subdev {
	const char *name;
	/* It serves a frame descriptor: a source without one answers ENOIOCTLCMD. */
	bool has_frame_desc;
	struct v4l2_mbus_frame_desc fd;
	/* Its streams the receiver started, and the starts and stops it heard. */
	u64 enabled;
	unsigned int starts;
	unsigned int stops;
	u64 last;
	/* The starts and stops of each stream. */
	unsigned int starts_of[4];
	unsigned int stops_of[4];
};

/* A start or stop of @streams, counted on each of them. */
static void count_streams(unsigned int *count, u64 streams)
{
	unsigned int i;

	for (i = 0; i < 4; i++)
		if (streams & BIT_ULL(i))
			count[i]++;
}

static int source_pad_get_frame_desc(struct v4l2_subdev *sd, u32 pad,
				     struct v4l2_mbus_frame_desc *fd)
{
	if (!sd->has_frame_desc)
		return -ENOIOCTLCMD;
	*fd = sd->fd;

	return 0;
}

#define v4l2_subdev_call(sd, o, f, ...) source_##o##_##f((sd), __VA_ARGS__)

/* As the kernel's: an empty mask returns 0 at once, a started stream EALREADY. */
static int v4l2_subdev_enable_streams(struct v4l2_subdev *sd, u32 pad, u64 streams_mask)
{
	if (!streams_mask)
		return 0;
	if (sd->enabled & streams_mask)
		return -EALREADY;
	sd->enabled |= streams_mask;
	sd->starts++;
	sd->last = streams_mask;
	count_streams(sd->starts_of, streams_mask);

	return 0;
}

static int v4l2_subdev_disable_streams(struct v4l2_subdev *sd, u32 pad, u64 streams_mask)
{
	if (!streams_mask)
		return 0;
	if ((sd->enabled & streams_mask) != streams_mask)
		return -EALREADY;
	sd->enabled &= ~streams_mask;
	sd->stops++;
	sd->last = streams_mask;
	count_streams(sd->stops_of, streams_mask);

	return 0;
}

struct v4l2_ctrl_handler {
	int unused;
};

struct work_struct {
	int unused;
};

enum {
	DWC_POLL_INACTIVE,
	DWC_POLL_SCHEDULED,
	DWC_POLL_ACTIVE,
	DWC_POLL_SUCCESS,
	DWC_POLL_TIMEOUT,
};

#define DWC_CSI2RX_PAD_SINK 0
#define DWC_CSI2RX_PAD_SOURCE 1

struct dwc_csi_device {
	struct device *dev;
	struct v4l2_subdev *source_sd;
	struct v4l2_ctrl_handler ctrl_handler;
	u16 remote_pad;
	u64 enabled_streams;
	struct work_struct work;
	int poll_state;
	/* The receiver's own starts and stops. */
	unsigned int hw_starts;
	unsigned int hw_stops;
};

/* The patched receiver and its routing node. */
static struct device dev = { "40c3000.csi" };
static struct v4l2_subdev route = { .name = "nxs-cam0-route" };
static struct dwc_csi_device csi = { .dev = &dev, .source_sd = &route, .remote_pad = 4 };

/* SiMa's receiver as shipped, with a routing node of its own. */
static struct device vendor_dev = { "40c3000.csi as shipped" };
static struct v4l2_subdev vendor_route = { .name = "nxs-cam0-route" };
static struct dwc_csi_device vendor_csi = {
	.dev = &vendor_dev, .source_sd = &vendor_route, .remote_pad = 4,
};

/* The receiver the ops run on. */
static struct dwc_csi_device *cur = &csi;

#define sd_to_dwc_csi_device(sd) ((void)(sd), cur)

static int pm_runtime_resume_and_get(struct device *d)
{
	d->pm_gets++;

	return 0;
}

static void pm_runtime_put(struct device *d)
{
	d->pm_puts++;
}

static int v4l2_ctrl_handler_setup(struct v4l2_ctrl_handler *hdl)
{
	return 0;
}

static void dwc_csi_clear_counters(struct dwc_csi_device *csidev)
{
}

static void dwc_csi_dump_regs(struct dwc_csi_device *csidev)
{
}

static void dwc_csi_log_counters(struct dwc_csi_device *csidev)
{
}

static void flush_work(struct work_struct *work)
{
}

static void cancel_work_sync(struct work_struct *work)
{
}

static int dwc_csi_start_stream(struct dwc_csi_device *csidev, struct v4l2_subdev_state *state)
{
	csidev->hw_starts++;
	csidev->poll_state = DWC_POLL_SUCCESS;

	return 0;
}

static void dwc_csi_stop_stream(struct dwc_csi_device *csidev)
{
	csidev->hw_stops++;
}

#include "receiver-ops.inc"

/* SiMa's two ops as shipped, under names of their own. */
#define dwc_csi_enable_streams vendor_enable_streams
#define dwc_csi_disable_streams vendor_disable_streams
#include "vendor-ops.inc"
#undef dwc_csi_enable_streams
#undef dwc_csi_disable_streams

static int failures;
static const char *current;

#define CHECK(cond) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL %s: %s:%d: %s\n", current, __FILE__, __LINE__, #cond); \
		failures++; \
	} \
} while (0)

/* The receiver's default routing: sink 2n/0 to source 2n+1/n. */
static struct v4l2_subdev_route routes[4] = {
	{ 0, 0, 1, 0, V4L2_SUBDEV_ROUTE_FL_ACTIVE },
	{ 2, 0, 3, 1, V4L2_SUBDEV_ROUTE_FL_ACTIVE },
	{ 4, 0, 5, 2, V4L2_SUBDEV_ROUTE_FL_ACTIVE },
	{ 6, 0, 7, 3, V4L2_SUBDEV_ROUTE_FL_ACTIVE },
};

static struct v4l2_subdev_state state = { { 4, routes } };

/* IPI n's source pad and its stream. */
#define PAD(n) (DWC_CSI2RX_PAD_SOURCE + 2 * (n))
#define STREAM(n) BIT_ULL(n)

/* A routing node of a Hub with link B on channel 0 and link A on channel 1. */
static void fresh_route(struct v4l2_subdev *sd, bool frame_desc)
{
	memset(sd, 0, sizeof(*sd));
	sd->name = "nxs-cam0-route";
	sd->has_frame_desc = frame_desc;
	sd->fd.num_entries = 2;
	sd->fd.entry[0].stream = 0;
	sd->fd.entry[0].bus.csi2.vc = 0;
	sd->fd.entry[1].stream = 1;
	sd->fd.entry[1].bus.csi2.vc = 1;
}

static void fresh_receiver(struct dwc_csi_device *csidev)
{
	csidev->enabled_streams = 0;
	csidev->poll_state = DWC_POLL_INACTIVE;
	csidev->hw_starts = 0;
	csidev->hw_stops = 0;
	csidev->dev->pm_gets = 0;
	csidev->dev->pm_puts = 0;
}

static void begin(const char *name, bool frame_desc)
{
	current = name;
	fresh_route(&route, frame_desc);
	fresh_route(&vendor_route, frame_desc);
	fresh_receiver(&csi);
	fresh_receiver(&vendor_csi);
	cur = &csi;
	warnings = 0;
	said[0] = '\0';
}

static void test_link_a_starts_and_stops_its_own_stream(void)
{
	begin("link A's capture, on virtual channel 1, starts and stops the route's stream 1",
	      true);
	CHECK(dwc_csi_enable_streams(NULL, &state, PAD(1), STREAM(1)) == 0);
	CHECK(route.starts == 1 && route.last == BIT_ULL(1) && route.enabled == BIT_ULL(1));
	CHECK(dwc_csi_disable_streams(NULL, &state, PAD(1), STREAM(1)) == 0);
	CHECK(route.stops == 1 && route.last == BIT_ULL(1) && route.enabled == 0);
	CHECK(csi.hw_starts == 1 && csi.hw_stops == 1);
}

static void test_link_b_starts_and_stops_its_own_stream(void)
{
	begin("link B's capture, on virtual channel 0, starts and stops the route's stream 0",
	      true);
	CHECK(dwc_csi_enable_streams(NULL, &state, PAD(0), STREAM(0)) == 0);
	CHECK(route.starts == 1 && route.last == BIT_ULL(0) && route.enabled == BIT_ULL(0));
	CHECK(dwc_csi_disable_streams(NULL, &state, PAD(0), STREAM(0)) == 0);
	CHECK(route.stops == 1 && route.enabled == 0);
}

/* One capture's start or stop: the capture node of virtual channel @vc. */
struct step {
	bool start;
	unsigned int vc;
};

#define START_A { true, 1 }
#define START_B { true, 0 }
#define STOP_A { false, 1 }
#define STOP_B { false, 0 }

/* What a step leaves in a receiver: its answer, its own starts and stops, its count. */
struct seen {
	int ret;
	unsigned int hw_starts;
	unsigned int hw_stops;
	unsigned int pm_gets;
	unsigned int pm_puts;
	u64 enabled_streams;
};

static struct seen run_step(struct dwc_csi_device *csidev, bool vendor, const struct step *step)
{
	struct seen seen;

	cur = csidev;
	if (step->start)
		seen.ret = vendor ? vendor_enable_streams(NULL, &state, PAD(step->vc),
							  STREAM(step->vc))
				  : dwc_csi_enable_streams(NULL, &state, PAD(step->vc),
							   STREAM(step->vc));
	else
		seen.ret = vendor ? vendor_disable_streams(NULL, &state, PAD(step->vc),
							   STREAM(step->vc))
				  : dwc_csi_disable_streams(NULL, &state, PAD(step->vc),
							    STREAM(step->vc));
	cur = &csi;
	seen.hw_starts = csidev->hw_starts;
	seen.hw_stops = csidev->hw_stops;
	seen.pm_gets = csidev->dev->pm_gets;
	seen.pm_puts = csidev->dev->pm_puts;
	seen.enabled_streams = csidev->enabled_streams;

	return seen;
}

/* A value of the patched receiver beside SiMa's, after step @at of the sequence. */
#define SAME(what, got, want) do { \
	long long ours_ = (got), sima_ = (want); \
	if (ours_ != sima_) { \
		fprintf(stderr, "FAIL %s: %s:%d: pass %u, step %u, %s link %c: ", \
			current, __FILE__, __LINE__, pass + 1, at + 1, \
			steps[at].start ? "start" : "stop", steps[at].vc ? 'A' : 'B'); \
		fprintf(stderr, "%s %lld, SiMa's %lld\n", what, ours_, sima_); \
		failures++; \
	} \
} while (0)

/*
 * A sequence of capture starts and stops on the patched receiver and on
 * SiMa's, twice over, as a port brought down and up inside one boot. Each
 * step leaves the patched receiver's answer, its own starts and stops, its
 * runtime references and its count as SiMa's. The patched receiver's routing
 * node hears each link's start and each link's stop once, when it is asked.
 */
static void run_sequence(const char *name, const struct step *steps, unsigned int count)
{
	unsigned int starts[2] = { 0, 0 }, stops[2] = { 0, 0 };
	unsigned int pass, at;
	u64 running = 0;

	begin(name, true);
	for (pass = 0; pass < 2; pass++) {
		for (at = 0; at < count; at++) {
			const struct step *step = &steps[at];
			struct seen ours = run_step(&csi, false, step);
			struct seen sima = run_step(&vendor_csi, true, step);

			SAME("it answers", ours.ret, sima.ret);
			SAME("the receiver's starts", ours.hw_starts, sima.hw_starts);
			SAME("the receiver's stops", ours.hw_stops, sima.hw_stops);
			SAME("the runtime references taken", ours.pm_gets, sima.pm_gets);
			SAME("the runtime references put", ours.pm_puts, sima.pm_puts);
			SAME("the mask of counted streams", ours.enabled_streams,
			     sima.enabled_streams);
			if (step->start) {
				starts[step->vc]++;
				running |= BIT_ULL(step->vc);
			} else {
				stops[step->vc]++;
				running &= ~BIT_ULL(step->vc);
			}
			CHECK(route.enabled == running);
			CHECK(route.starts_of[0] == starts[0] && route.starts_of[1] == starts[1]);
			CHECK(route.stops_of[0] == stops[0] && route.stops_of[1] == stops[1]);
		}
	}
	CHECK(warnings == 0);
}

#define RUN_SEQUENCE(name, ...) do { \
	static const struct step steps[] = { __VA_ARGS__ }; \
	run_sequence(name, steps, ARRAY_SIZE(steps)); \
} while (0)

static void test_two_links_count_and_start_the_receiver_as_shipped(void)
{
	RUN_SEQUENCE("link A starts, then link B, and A stops first",
		     START_A, START_B, STOP_A, STOP_B);
	RUN_SEQUENCE("link A starts, then link B, and B stops first",
		     START_A, START_B, STOP_B, STOP_A);
	RUN_SEQUENCE("link B starts, then link A, and A stops first",
		     START_B, START_A, STOP_A, STOP_B);
	RUN_SEQUENCE("link B starts, then link A, and B stops first",
		     START_B, START_A, STOP_B, STOP_A);
	RUN_SEQUENCE("link A's session, then link B's",
		     START_A, STOP_A, START_B, STOP_B);
	RUN_SEQUENCE("link B's session, then link A's",
		     START_B, STOP_B, START_A, STOP_A);
	RUN_SEQUENCE("link A alone", START_A, STOP_A);
	RUN_SEQUENCE("link B alone", START_B, STOP_B);
}

static void test_a_source_without_a_frame_descriptor_starts_its_one_stream(void)
{
	begin("a source with no frame descriptor starts its one stream from the first pad", false);
	CHECK(dwc_csi_enable_streams(NULL, &state, PAD(0), STREAM(0)) == 0);
	CHECK(route.starts == 1 && route.last == BIT_ULL(0));
	CHECK(dwc_csi_disable_streams(NULL, &state, PAD(0), STREAM(0)) == 0);
	CHECK(route.stops == 1 && route.enabled == 0);
}

static void test_a_channel_the_source_does_not_serve_starts_nothing(void)
{
	static const struct step start = { true, 2 };
	struct seen ours, sima;

	begin("a capture on a channel the source serves no stream on starts none and says so",
	      true);
	ours = run_step(&csi, false, &start);
	sima = run_step(&vendor_csi, true, &start);
	CHECK(ours.ret == sima.ret && ours.hw_starts == sima.hw_starts);
	CHECK(ours.enabled_streams == sima.enabled_streams);
	CHECK(route.starts == 0);
	CHECK(warnings == 1 && strstr(said, "virtual channel 2"));
}

int main(void)
{
	test_link_a_starts_and_stops_its_own_stream();
	test_link_b_starts_and_stops_its_own_stream();
	test_two_links_count_and_start_the_receiver_as_shipped();
	test_a_source_without_a_frame_descriptor_starts_its_one_stream();
	test_a_channel_the_source_does_not_serve_starts_nothing();
	if (failures) {
		fprintf(stderr, "%d checks failed\n", failures);
		return 1;
	}
	printf("test-receiver: every check passed\n");

	return 0;
}
