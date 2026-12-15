/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * F21 NanoHub protocol, derived from the MediaTek 4.19 sensorHub
 * inc_v1/SCP_sensorHub.h and SCP_nanoHub/SCP_nanoHub.c.
 */
#ifndef MT6761_SCP_SENSOR_H
#define MT6761_SCP_SENSOR_H

#include <linux/errno.h>
#include <linux/types.h>

#define CM4_SENSOR_PACKET	48
#define CM4_SENSOR_RECORD	44
#define CM4_FIFO_HEADER		16
#define CM4_FIFO_BYTES		((0x100000 - CM4_FIFO_HEADER) / CM4_SENSOR_RECORD * CM4_SENSOR_RECORD)
#define CM4_SENSOR_CONFIG	4
#define CM4_SENSOR_GET		2

/* Each notification supplies a byte offset relative to the first record.
 * A pointer equal to the capacity denotes the end of the last record.
 */
static inline int cm4_fifo_count(u32 read_offset, u32 write_offset)
{
	if (read_offset > CM4_FIFO_BYTES || write_offset > CM4_FIFO_BYTES ||
	    read_offset % CM4_SENSOR_RECORD || write_offset % CM4_SENSOR_RECORD)
		return -EINVAL;
	if (write_offset < read_offset)
		write_offset += CM4_FIFO_BYTES;
	return (write_offset - read_offset) / CM4_SENSOR_RECORD;
}

static inline bool cm4_sensor_response(u32 length, u32 first_word, u32 type, u32 action)
{
	return length == CM4_SENSOR_PACKET && (first_word & 0xff) == type &&
	       ((first_word >> 8) & 0xff) == action && !(first_word & 0xff0000);
}

#endif
