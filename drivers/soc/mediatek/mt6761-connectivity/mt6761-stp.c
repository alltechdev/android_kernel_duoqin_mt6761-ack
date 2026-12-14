// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016 MediaTek Inc.
 * F21 4.19 reference 032680ae0e12609682d8338738559392d79cbb1b.
 * Adapted from drivers/misc/mediatek/connectivity/wmt/common_main/
 * core/{stp_core,wmt_core,wmt_ic_soc}.c and linux/{osal,stp_btif}.c.
 */
#ifdef __KERNEL__
#include <linux/crc16.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#endif

#include "mt6761-stp.h"

#define STP_HEADER	4
#define STP_TRAILER	2
#define STP_OVERHEAD	(STP_HEADER + STP_TRAILER)
#define STP_SEQ_MASK	7
#define STP_SYNC	0x80
#define STP_RESYNC	0x7f
#define STP_COEX_OP	0x16

/* MT6761 starts in mandatory mode. WMT negotiates full mode after PDA
 * patch download. The caller owns the switch and the BSP's 10 ms delay.
 */
void mt6761_stp_reset(struct mt6761_stp *stp, bool full)
{
	stp->full = full;
	stp->gps_l5 = false;
	stp->have = 0;
	stp->need = STP_HEADER;
	stp->markers = 0;
	stp->resync = false;
	stp->tx_next = 0;
	stp->tx_acked = STP_SEQ_MASK;
	stp->rx_acked = STP_SEQ_MASK;
}

static u8 stp_sum(const u8 *header)
{
	return header[0] + header[1] + header[2];
}

static unsigned int stp_outstanding(const struct mt6761_stp *stp)
{
	return (stp->tx_next - stp->tx_acked - 1) & STP_SEQ_MASK;
}

/* Reserve a queue slot before encoding. A successful encode assigns a
 * sequence number once, even if the transport accepts only a prefix.
 */
int mt6761_stp_encode(struct mt6761_stp *stp, u8 channel, const u8 *data,
		      unsigned int len, u8 *frame, unsigned int capacity)
{
	u16 crc = 0;

	if (!stp || !stp->need || !frame || !data || !len || channel > MT6761_STP_ANT)
		return -EINVAL;
	if (len > MT6761_STP_TX_MAX - STP_OVERHEAD)
		return -EMSGSIZE;
	if (capacity < len + STP_OVERHEAD)
		return -ENOSPC;
	if (stp->full && stp_outstanding(stp) == STP_SEQ_MASK)
		return -EAGAIN;

	frame[0] = STP_SYNC;
	frame[1] = (channel << 4) | (len >> 8);
	frame[2] = len;
	frame[3] = 0;
	if (stp->full) {
		frame[0] |= (stp->tx_next << 3) | stp->rx_acked;
		frame[3] = stp_sum(frame);
		crc = crc16(0, data, len);
		stp->tx_next = (stp->tx_next + 1) & STP_SEQ_MASK;
	}
	memcpy(frame + STP_HEADER, data, len);
	put_unaligned_le16(crc, frame + STP_HEADER + len);
	return len + STP_OVERHEAD;
}

static void stp_ack(struct mt6761_stp *stp, const struct mt6761_stp_ops *ops, void *ctx)
{
	u8 ack = stp->frame[0] & STP_SEQ_MASK;
	unsigned int count = (ack - stp->tx_acked) & STP_SEQ_MASK;

	if (count && count <= stp_outstanding(stp)) {
		stp->tx_acked = ack;
		ops->retire(ctx, count);
	}
}

/* Validate the whole WMT aggregate before dispatching even its first event. */
static bool stp_valid_wmt(const u8 *data, unsigned int len)
{
	while (len) {
		unsigned int size;

		if (len < 4)
			return false;
		size = 4 + get_unaligned_le16(data + 2);
		if (size > len)
			return false;
		data += size;
		len -= size;
	}
	return true;
}

static bool stp_firmware(const struct mt6761_stp *stp, u8 channel)
{
	return channel == MT6761_STP_FW || (channel == MT6761_STP_INFO && !stp->gps_l5);
}

static int stp_dispatch(struct mt6761_stp *stp, const struct mt6761_stp_ops *ops, void *ctx)
{
	const u8 *data = stp->frame + STP_HEADER;
	u8 channel = (stp->frame[1] >> 4) & 7;
	u8 seq = (stp->frame[0] >> 3) & STP_SEQ_MASK;
	unsigned int len;
	u16 crc;

	if (stp->need == STP_HEADER) {
		if (stp_firmware(stp, channel))
			ops->packet(ctx, channel, data, 0);
		else if (stp->full)
			stp_ack(stp, ops, ctx);
		return 0;
	}
	len = stp->need - STP_OVERHEAD;
	/* Firmware dump/info frames bypass sequencing and CRC in stp_core.c. */
	if (stp_firmware(stp, channel)) {
		ops->packet(ctx, channel, data, len);
		return 0;
	}
	crc = get_unaligned_le16(data + len);
	if (crc != (stp->full ? crc16(0, data, len) : 0))
		return -EBADMSG;
	if (channel == MT6761_STP_WMT && !stp_valid_wmt(data, len))
		return -EBADMSG;

	if (stp->full) {
		bool expected = seq == ((stp->rx_acked + 1) & STP_SEQ_MASK);
		u8 reply[MT6761_STP_ACK_SIZE] = {};

		if (expected) {
			stp->rx_acked = seq;
			stp_ack(stp, ops, ctx);
		}
		/* Repeat the previous ACK on a duplicate or a gap. NAK is off. */
		reply[0] = STP_SYNC | stp->rx_acked;
		reply[3] = reply[0];
		ops->reply(ctx, reply);
		if (!expected)
			return 0;
	}
	if (channel != MT6761_STP_WMT) {
		ops->packet(ctx, channel, data, len);
		return 0;
	}
	while (len) {
		unsigned int size = 4 + get_unaligned_le16(data + 2);

		ops->packet(ctx, data[1] == STP_COEX_OP ? MT6761_STP_COEX : MT6761_STP_WMT,
			    data, size);
		data += size;
		len -= size;
	}
	return 0;
}

/* A damaged full-mode header loses the frame boundary. Require the BSP
 * sequence of four consecutive 0x7f bytes before accepting a fresh header.
 */
static bool stp_sync(struct mt6761_stp *stp, u8 byte)
{
	if (!stp->full)
		return byte == STP_SYNC;
	if (byte == STP_RESYNC) {
		stp->resync = true;
		if (stp->markers < 4)
			stp->markers++;
		return false;
	}
	if (stp->resync && stp->markers < 4) {
		stp->markers = 0;
		return false;
	}
	stp->resync = false;
	stp->markers = 0;
	return (byte & 0xc0) == STP_SYNC;
}

/* Consume the entire chunk, reporting corruption even if later frames
 * were delivered. An incomplete frame stays buffered across BTIF IRQs.
 */
int mt6761_stp_receive(struct mt6761_stp *stp, const u8 *data, unsigned int len,
		       const struct mt6761_stp_ops *ops, void *ctx)
{
	int ret = 0;

	if (!stp || !stp->need || (!data && len) || !ops || !ops->packet ||
	    (stp->full && (!ops->reply || !ops->retire)))
		return -EINVAL;
	while (len--) {
		u8 byte = *data++;

		if (!stp->have && !stp_sync(stp, byte))
			continue;
		stp->frame[stp->have++] = byte;
		if (stp->have == 3) {
			unsigned int size = ((stp->frame[1] & 15) << 8) | byte;

			if (size > (stp->full ? MT6761_STP_RX_MAX : 1999))
				goto bad_header;
			if (size)
				stp->need += size + STP_TRAILER;
		}
		if (stp->have == STP_HEADER && byte != (stp->full ? stp_sum(stp->frame) : 0))
			goto bad_header;
		if (stp->have != stp->need)
			continue;
		if (stp_dispatch(stp, ops, ctx))
			ret = -EBADMSG;
		goto next_frame;

bad_header:
		stp->resync = stp->full;
		ret = -EBADMSG;
next_frame:
		stp->have = 0;
		stp->need = STP_HEADER;
	}
	return ret;
}
