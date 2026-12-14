/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016 MediaTek Inc.
 * Adapted from kernel-f21 9e222acca6c03c28372ff303dbb2b50cb412dbe5
 * gen4m/include/{chips/connac.h,nic/nic_rx.h,nic_cmd_event.h}, nic/nic_rx.c.
 */
#ifndef MT6761_WIFI_EVENT_H
#define MT6761_WIFI_EVENT_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#endif

struct mt6761_wifi_event {
	const u8 *payload;
	u16 len;
	u8 id;
	u8 seq;
	u8 version;
	u8 ext;
};

/* CONNAC IP set 1. Payload is borrowed until PDMA reposts this slot. */
static inline int mt6761_wifi_event_decode(const u8 *frame, size_t bytes,
					  struct mt6761_wifi_event *event)
{
	const u8 *header;
	u16 count, length;

	if (!frame || !event || bytes < 16 + 12)
		return -EINVAL;
	count = get_unaligned_le16(frame);
	if (count < 16 + 12 || count > bytes)
		return -EMSGSIZE;
	if ((get_unaligned_le16(frame + 2) & 0xe00f) != 0xe000)
		return -ENOMSG;
	header = frame + 16;
	length = get_unaligned_le16(header);
	if (length < 12 || length > count - 16)
		return -EMSGSIZE;
	if (get_unaligned_le16(header + 2) != 0xe000)
		return -EPROTO;

	event->id = header[4];
	event->seq = header[5];
	event->version = header[6];
	event->ext = header[8];
	event->payload = header + 12;
	event->len = length - 12;
	return 0;
}

/* gen4m include/wsys_cmd_handler_fw.h EVENT_CH_PRIVILEGE, same revision. */
static inline int mt6761_wifi_roc_grant(const struct mt6761_wifi_event *event,
					  u8 token, u8 channel, u32 requested)
{
	const u8 *grant = event->payload;
	u32 duration;

	if (event->id != 0x10 || !channel)
		return -ENOMSG;
	if (event->len < 16)
		return -EMSGSIZE;
	if (grant[0] || grant[1] != token || grant[9] != 1)
		return -ENOENT;
	if (grant[2] || grant[3] != channel || grant[5] != 1)
		return -EIO;
	duration = get_unaligned_le32(grant + 12);
	if (!duration || duration > requested)
		return -ERANGE;
	return duration;
}

/*
 * gen4m include/wsys_cmd_handler_fw.h EVENT_SCAN_DONE and
 * include/mgmt/scan.h ENUM_FW_SCAN_STATE, same revision as above.
 * Match the request token, independent of the TX command sequence.
 */
static inline int mt6761_wifi_scan_result(const struct mt6761_wifi_event *event,
					  u8 token, u8 requested)
{
	if (!requested || event->id != 0x0d)
		return -ENOMSG;
	if (event->len < 12)
		return -EMSGSIZE;
	if (event->payload[0] != token)
		return -ENOENT;
	if (event->payload[5] != 7 || event->payload[4] != requested)
		return -EIO;
	return 0;
}

#endif
