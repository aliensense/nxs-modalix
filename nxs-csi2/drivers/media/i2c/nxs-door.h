/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * nxs-door.h - one commit window on an NXS door, asked of the door driver
 *
 * Copyright (C) 2026 Aliensense
 *
 * The door driver runs its own commit windows on an NXS Pod's two doors
 * and each one a program asks for with NXS_DOOR_COMMIT on /dev/nxs-door.
 * The driver holds the bus from the window's first read to its verdict
 * read, so no other transfer lands inside it. The window is §8 of the NXS
 * Device Interface manual: the STATE and epoch read, the staging writes,
 * the RUN_MS read, COMMIT 1, the silence and the verdict. The silence lasts
 * RUN_MS or the request's floor, whichever is longer. The floor is the
 * least the bus stays silent after COMMIT, which a host states for an empty
 * set, in one byte of milliseconds. The request is 32 bytes and a row 8 on
 * every architecture.
 */

#ifndef NXS_DOOR_H
#define NXS_DOOR_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* The most rows one request commits. */
#define NXS_DOOR_ROWS_MAX	64

/* One row of a request. */
struct nxs_door_row {
	__u16 index;		/* the row as the asked door numbers it */
	__u16 reserved;		/* 0 */
	__u32 value;		/* in the row's unit */
};

/* One commit window: what the asker sends and what the driver answers. */
struct nxs_door_commit {
	__u64 rows;		/* in: count rows, ascending by index, none twice */
	__u16 bus;		/* in: the I2C adapter's number */
	__u16 addr;		/* in: the door's address */
	__u16 staged;		/* in: the address of the door's STAGED cell of row 0 */
	__u8 count;		/* in: rows, 0 for the empty set, NXS_DOOR_ROWS_MAX at most */
	__u8 epoch;		/* in: the DESCRIPTOR_EPOCH the indices were read at */
	__u8 floor_ms;		/* in: the least the bus stays silent after COMMIT, in ms */
	__u8 reserved1;		/* 0 */
	__u16 run_ms;		/* out: RUN_MS as the door painted it */
	__u32 held_ms;		/* out: from the COMMIT write to the verdict read */
	__u8 state;		/* out: STATE at the end, 0 where no COMMIT was written */
	__u8 error;		/* out: ERROR at the end, in the device's numbering */
	__u8 reserved[6];	/* 0 */
};

#define NXS_DOOR_COMMIT		_IOWR('Y', 1, struct nxs_door_commit)

#endif /* NXS_DOOR_H */
