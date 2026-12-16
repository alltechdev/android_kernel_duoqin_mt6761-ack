/* SPDX-License-Identifier: GPL-2.0-only */
/* NanoHub CHRE framing from MediaTek 4.19 sensorHub/nanohub/comms.{c,h}. */
#ifndef MT6761_SCP_CHRE_H
#define MT6761_SCP_CHRE_H

#include <linux/string.h>
#include <linux/types.h>

#define CM4_CHRE_HEADER	10U
#define CM4_CHRE_TRAILER	4
#define CM4_CHRE_SYNC	0x31
#define CM4_CHRE_WRITE	0x1091

/* The hub feeds zero-padded little-endian words to an MSB-first CRC unit.
 * The padding is virtual. The trailer immediately follows the payload.
 */
static inline u32 cm4_chre_crc(const u8 *buf, unsigned int len)
{
	u32 crc = ~0U;
	unsigned int i;

	while (len) {
		for (i = 0; i < 4 && len; i++, len--)
			crc ^= (u32)*buf++ << (8 * i);
		for (i = 0; i < 32; i++)
			crc = (crc << 1) ^ ((crc >> 31) * 0x04c11db7U);
	}
	return crc;
}

static inline u32 cm4_chre_read(const u8 *p)
{
	return p[0] | (u32)p[1] << 8 | (u32)p[2] << 16 | (u32)p[3] << 24;
}

static inline bool cm4_chre_valid(const u8 *buf, unsigned int len, u32 sequence)
{
	if (len < CM4_CHRE_HEADER + CM4_CHRE_TRAILER ||
	    len != CM4_CHRE_HEADER + buf[9] + CM4_CHRE_TRAILER ||
	    buf[0] != CM4_CHRE_SYNC || cm4_chre_read(buf + 1) != sequence)
		return false;

	len -= CM4_CHRE_TRAILER;
	return cm4_chre_crc(buf, len) == cm4_chre_read(buf + len);
}

#define CM4_CONFIG_SIZE		20U
#define CM4_CONFIG_PACKET	(CM4_CHRE_HEADER + CM4_CONFIG_SIZE + CM4_CHRE_TRAILER)

static inline void cm4_chre_store(u8 *p, u32 value)
{
	p[0] = value;
	p[1] = value >> 8;
	p[2] = value >> 16;
	p[3] = value >> 24;
}

/* ConfigCmd is packed. CHRE takes Android types, unlike the zero-based
 * handles used for the SENSOR mailbox. Request immediate event delivery.
 */
static inline void cm4_chre_config(u8 *packet, u32 sequence, u8 type,
				    bool enabled, u32 rate)
{
	u8 *cmd = packet + CM4_CHRE_HEADER;

	memset(packet, 0, CM4_CONFIG_PACKET);
	packet[0] = CM4_CHRE_SYNC;
	cm4_chre_store(packet + 1, sequence);
	cm4_chre_store(packet + 5, CM4_CHRE_WRITE);
	packet[9] = CM4_CONFIG_SIZE;
	cm4_chre_store(cmd, 0x300);
	cm4_chre_store(cmd + 12, rate);
	cmd[16] = type;
	cmd[17] = enabled;
	cm4_chre_store(cmd + CM4_CONFIG_SIZE,
		       cm4_chre_crc(packet, CM4_CHRE_HEADER + CM4_CONFIG_SIZE));
}

#endif
