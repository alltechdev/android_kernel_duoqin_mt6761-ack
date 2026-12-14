/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016 MediaTek Inc.
 * F21 CONNAC RXD V1, adapted from kernel-f21
 * 9e222acca6c03c28372ff303dbb2b50cb412dbe5 gen4m/include/nic/nic_rx.h
 * and gen4m/nic/nic_rxd_v1.c.
 */
#ifndef MT6761_WIFI_BSS_H
#define MT6761_WIFI_BSS_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#endif

struct mt6761_wifi_bss {
	const u8 *frame;
	u16 length;
	u8 channel;
	u8 rcpi;
};

/* RCPI has half-dBm resolution. cfg80211 expects hundredths of a dBm. */
static inline int mt6761_wifi_rcpi_mbm(u8 rcpi)
{
	return (int)rcpi * 50 - 11000;
}

static inline int mt6761_wifi_unicast(const u8 *addr)
{
	return !(addr[0] & 1) &&
	       (addr[0] | addr[1] | addr[2] | addr[3] | addr[4] | addr[5]);
}

/* Frame lifetime ends when the caller returns the descriptor to PDMA. */
static inline int mt6761_wifi_bss_decode(const u8 *buf, size_t bytes,
					 struct mt6761_wifi_bss *result)
{
	u16 count, type, groups, fc;
	size_t off = 16;
	u8 rcpi;

	if (!buf || !result || bytes < off)
		return -EINVAL;
	count = get_unaligned_le16(buf);
	if (count > bytes || count < off)
		return -EMSGSIZE;
	type = get_unaligned_le16(buf + 2);
	if ((type & 0xe00f) != 0xe001)
		return -ENOMSG;
	if ((buf[6] & 0x80) || (get_unaligned_le16(buf + 10) & 2))
		return -EBADMSG;

	/* Status groups are packed in the order 4, 1, 2, 3. */
	groups = (type >> 9) & 15;
	if (groups & 8)
		off += 16;
	if (groups & 1)
		off += 16;
	if (groups & 2)
		off += 8;
	if (!(groups & 4))
		return -ENODATA;
	if (off + 24 > count)
		return -EMSGSIZE;
	rcpi = buf[off + 12]; /* RX vector DWORD 3, chain zero */
	off += 24 + ((buf[6] & 0x40) ? 2 : 0);
	if (count < off + 36)
		return -EMSGSIZE;
	fc = get_unaligned_le16(buf + off);
	if ((fc & 0xff) != 0x80 && (fc & 0xff) != 0x50)
		return -ENOMSG;
	if ((fc & 0xc700) || (buf[off + 22] & 0x0f) ||
	    !mt6761_wifi_unicast(buf + off + 10) ||
	    !mt6761_wifi_unicast(buf + off + 16) ||
	    !buf[5] || buf[5] > 14 || rcpi > 220)
		return -EBADMSG;

	/* Only accept complete information elements, excluding DMA padding. */
	for (size_t pos = off + 36; pos < count; ) {
		if (count - pos < 2 || buf[pos + 1] > count - pos - 2)
			return -EMSGSIZE;
		pos += 2 + buf[pos + 1];
	}
	result->frame = buf + off;
	result->length = count - off;
	result->channel = buf[5];
	result->rcpi = rcpi;
	return 0;
}

#endif
