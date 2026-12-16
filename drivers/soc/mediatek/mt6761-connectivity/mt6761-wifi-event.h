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
#include <linux/string.h>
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

/*
 * gen4m mgmt/cnm_mem.c cnmStaRecHandleEventPkt, EVENT_ACTIVATE_STA_REC.
 * Only check a pending STA_STATE_3 update after AP acceptance. Sequence
 * zero is valid after rollover. This station uses STA 0 and BSS 0.
 */
static inline int mt6761_wifi_peer_active(const struct mt6761_wifi_event *event,
					    u8 seq, const u8 *bssid)
{
	if (!event || !bssid || !event->payload)
		return -EINVAL;
	if (event->id != 0x0c)
		return -ENOMSG;
	if (event->len < 8)
		return -EMSGSIZE;
	if (event->seq != seq || event->payload[6] || event->payload[7] ||
	    memcmp(event->payload, bssid, 6))
		return -ENOENT;
	return 0;
}

/*
 * gen4m nic/nic_tx.c and include/nic_cmd_event.h EVENT_TX_DONE.
 * This is unsolicited. Match the outstanding management packet ID
 * and the unicast station's WTBL index, not the N9 command sequence.
 * A successful transmission is not an association response.
 */
static inline int mt6761_wifi_mgmt_done(const struct mt6761_wifi_event *event,
					 u8 pid)
{
	const u8 *done;

	if (!event || !event->payload || !pid || pid > 127)
		return -EINVAL;
	if (event->id != 0x0f)
		return -ENOMSG;
	if (event->len < 8)
		return -EMSGSIZE;
	done = event->payload;
	if (done[0] != pid || done[4] != 3)
		return -ENOENT;
	return done[1] ? -EIO : 0;
}

/* gen4m include/wsys_cmd_handler_fw.h EVENT_CH_PRIVILEGE, same revision. */
/* gen4m include/{nic/wlan_def.h,mgmt/ais_fsm.h} */
#define MT6761_CH_JOIN 0
#define MT6761_CH_ROC 1
#define MT6761_JOIN_MS 4000
/* gen4m include/nic/{wlan_def,p2p}.h, mgmt/p2p_role_state.c */
#define MT6761_CH_GO_START_BSS 3
#define MT6761_SAP_MS 5000

static inline int mt6761_wifi_channel_grant(const struct mt6761_wifi_event *event,
					    u8 token, u8 channel, u32 requested, u8 type)
{
	const u8 *grant = event->payload;
	u32 duration;

	if (event->id != 0x10 || !channel)
		return -ENOMSG;
	if (event->len < 16)
		return -EMSGSIZE;
	if (grant[0] || grant[1] != token || grant[9] != type)
		return -ENOENT;
	if (grant[2] || grant[3] != channel || grant[5] != 1)
		return -EIO;
	duration = get_unaligned_le32(grant + 12);
	if (!duration || duration > requested)
		return -ERANGE;
	return duration;
}

static inline int mt6761_wifi_roc_grant(const struct mt6761_wifi_event *event,
					  u8 token, u8 channel, u32 requested)
{
	return mt6761_wifi_channel_grant(event, token, channel, requested, MT6761_CH_ROC);
}

static inline int mt6761_wifi_join_grant(const struct mt6761_wifi_event *event,
					 u8 token, u8 channel)
{
	return mt6761_wifi_channel_grant(event, token, channel, MT6761_JOIN_MS, MT6761_CH_JOIN);
}

/*
 * F21 N9 can send EVENT_SCHED_SCAN_DONE without echoing the token.
 * Require fresh cfg80211 entries for such reports, including at token wrap.
 */
static inline int mt6761_wifi_pno_result(const struct mt6761_wifi_event *event, u8 token,
					 u32 new_bss)
{
	if (!event || event->id != 0x23)
		return -ENOMSG;
	if (!event->payload || event->len < 4)
		return -EMSGSIZE;
	if (event->payload[0] && event->payload[0] != token)
		return -ENOENT;
	if (!event->payload[0] && !new_bss)
		return -ENOENT;
	return event->payload[1] ? -EIO : 0;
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
