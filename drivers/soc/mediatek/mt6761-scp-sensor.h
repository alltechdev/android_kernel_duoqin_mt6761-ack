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
#define CM4_SENSOR_NOTIFY	6
#define CM4_FIFO_FULL		1
#define CM4_DIRECT_PUSH		4
#define CM4_LIGHT_HANDLE	4
#define CM4_PROX_HANDLE		7

/* currWp, scp_timestamp and arch_counter occupy bytes 8 through 31. */
static inline bool cm4_fifo_notification(u32 length, u32 first)
{
	u8 event = first >> 16;

	return length >= 32 && length <= CM4_SENSOR_PACKET &&
	       ((first >> 8) & 0xff) == CM4_SENSOR_NOTIFY &&
	       (event == CM4_FIFO_FULL || event == CM4_DIRECT_PUSH);
}

/* Only DATA_ACTION carries a sample. Preserve the raw proximity ADC
 * count separately from the near/far result used by stock alspshub.
 */
static inline int cm4_sample_index(u32 first)
{
	switch (first & 0xffff) {
	case CM4_LIGHT_HANDLE:
		return 0;
	case CM4_PROX_HANDLE:
		return 1;
	default:
		return -EINVAL;
	}
}

static inline u32 cm4_fifo_next(u32 offset)
{
	return offset == CM4_FIFO_BYTES - CM4_SENSOR_RECORD ?
		0 : offset + CM4_SENSOR_RECORD;
}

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

/* Stock sensor_get_data_from_hub() identifies GET_DATA by its envelope.
 * Only FIFO events use the inner handle and action for routing. The light
 * field follows a four-byte header and twelve bytes of data_unit_t.
 */
static inline int cm4_light_snapshot(const u32 *reply, u32 length, int *value)
{
	if (length != CM4_SENSOR_PACKET ||
	    !cm4_sensor_response(length, reply[0], CM4_LIGHT_HANDLE, CM4_SENSOR_GET))
		return -EPROTO;
	if ((int)reply[4] < 0)
		return -ENODATA;
	*value = reply[4];
	return 0;
}

#endif
