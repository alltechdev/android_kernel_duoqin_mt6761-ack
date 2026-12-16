/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016 MediaTek Inc.
 * F21 AP template encoding adapted from kernel-f21
 * 9e222acca6c03c28372ff303dbb2b50cb412dbe5 drivers/misc/mediatek/connectivity/
 * wlan/gen4m/{include/{nic_cmd_event,wsys_cmd_handler_fw,nic/wlan_def,mgmt/bss}.h,
 * mgmt/{bss,p2p_func,p2p_role_fsm}.c,nic/nic.c}.
 *
 * Include after n9_header() in mt6761-wifi-fwdl.c. Expose the data and
 * prototypes to the cfg80211 side by including this header there too.
 */
#ifndef MT6761_WIFI_AP_BEACON_H
#define MT6761_WIFI_AP_BEACON_H

#include "mt6761-wifi-bss.h"

struct mt6761_wifi_pdma;

struct mt6761_ap_beacon {
	u16 interval;
	u16 capability;
	u16 len;
	u16 tim_offset;
	u8 dtim;
	u8 ies[600]; /* gen4m MAX_IE_LENGTH */
};

/* Validate each part independently so no IE straddles the generated TIM. */
static inline int mt6761_ap_check_ies(const u8 *p, size_t len, bool head)
{
	bool ssid = false;

	while (len) {
		if (len < 2 || p[1] > len - 2)
			return -EMSGSIZE;
		if (p[0] == 5)
			return -EINVAL;
		if (!p[0]) {
			if (!head || ssid || p[1] > 32)
				return -EINVAL;
			ssid = true;
		}
		len -= 2 + p[1];
		p += 2 + p[1];
	}
	return head && !ssid ? -EINVAL : 0;
}

/*
 * cfg80211 supplies a full head and optional IE tail, excluding the TIM.
 * Preserve omitted parts on change_beacon. Non-NULL empty tail clears it.
 * Build into separate storage. Commit only after successful submission.
 */
static inline int
mt6761_ap_beacon_prepare(struct mt6761_ap_beacon *out, const struct mt6761_ap_beacon *old,
			 const u8 *local, const u8 *head, size_t head_len,
			 const u8 *tail, size_t tail_len, unsigned int interval,
			 unsigned int dtim)
{
	static const u8 broadcast[6] = { 255, 255, 255, 255, 255, 255 };
	/* gen4m reserves ceil(CFG_STA_REC_NUM / 8) = 4 bitmap octets. */
	u8 tim[] = { 5, 7, 0, 0, 0, 0, 0, 0, 0 };
	const size_t limit = sizeof(out->ies) - sizeof(tim);
	const u8 *prefix;
	size_t prefix_len;
	u16 cap;
	int ret;

	if (!out || out == old || !local || !mt6761_wifi_unicast(local) ||
	    (!head && head_len) || (!tail && tail_len) || (!head && !old))
		return -EINVAL;
	if (old) {
		if (old->len > sizeof(old->ies) ||
		    old->tim_offset + sizeof(tim) > old->len)
			return -EINVAL;
		if ((interval && interval != old->interval) || (dtim && dtim != old->dtim))
			return -EOPNOTSUPP;
		interval = old->interval;
		dtim = old->dtim;
		if (!tail) {
			tail = old->ies + old->tim_offset + sizeof(tim);
			tail_len = old->len - old->tim_offset - sizeof(tim);
		}
	}
	if (!interval || interval > 65535 || !dtim || dtim > 255)
		return -EINVAL;
	if (head) {
		/* 24-byte MAC header, TSF, interval, capability. */
		if (head_len < 36 || get_unaligned_le16(head) != 0x80 ||
		    memcmp(head + 4, broadcast, 6) || memcmp(head + 10, local, 6) ||
		    memcmp(head + 16, local, 6) || get_unaligned_le16(head + 32) != interval)
			return -EINVAL;
		cap = get_unaligned_le16(head + 34);
		if ((cap & 3) != 1) /* ESS, not IBSS */
			return -EINVAL;
		prefix = head + 36;
		prefix_len = head_len - 36;
	} else {
		cap = old->capability;
		prefix = old->ies;
		prefix_len = old->tim_offset;
	}
	if (prefix_len > limit || tail_len > limit - prefix_len)
		return -EMSGSIZE;
	ret = mt6761_ap_check_ies(prefix, prefix_len, true);
	if (ret)
		return ret;
	ret = mt6761_ap_check_ies(tail, tail_len, false);
	if (ret)
		return ret;

	tim[3] = dtim;
	memset(out, 0, sizeof(*out));
	out->interval = interval;
	out->dtim = dtim;
	out->capability = cap;
	out->tim_offset = prefix_len;
	out->len = prefix_len + sizeof(tim) + tail_len;
	memcpy(out->ies, prefix, prefix_len);
	memcpy(out->ies + prefix_len, tim, sizeof(tim));
	if (tail_len)
		memcpy(out->ies + prefix_len + sizeof(tim), tail, tail_len);
	return 0;
}

int mt6761_ap_beacon_update(struct mt6761_wifi_pdma *p, u8 *seq, u8 bss,
			    const struct mt6761_ap_beacon *b);
int mt6761_ap_beacon_start(struct mt6761_wifi_pdma *p, u8 *seq, u8 bss,
			   const struct mt6761_ap_beacon *b);
int mt6761_ap_beacon_stop(struct mt6761_wifi_pdma *p, u8 *seq, u8 bss);

#endif

#if defined(N9_HEADER) && !defined(MT6761_WIFI_AP_BEACON_IMPL)
#define MT6761_WIFI_AP_BEACON_IMPL

/* Call under transport serialization, after BSS activation and CMD_SET_BSS_INFO.
 * The AP owner supplies an allocated hardware BSS index. No command ACK.
 */
static int mt6761_ap_submit(struct mt6761_wifi_pdma *p, u8 *seq, u8 *cmd,
			    u16 len, u8 cid)
{
	int ret;

	if (!p || !seq)
		return -EINVAL;
	if (!p->running || !p->caps.valid)
		return -EHOSTDOWN;
	n9_header(cmd, len, cid, true, *seq + 1);
	ret = mt6761_wifi_pdma_command(p, false, cmd, len);
	if (!ret)
		*seq = cmd[39];
	return ret;
}

int mt6761_ap_beacon_update(struct mt6761_wifi_pdma *p, u8 *seq, u8 bss,
			    const struct mt6761_ap_beacon *b)
{
	u8 cmd[N9_HEADER + 8 + sizeof(b->ies)] = {};
	u8 *body = cmd + N9_HEADER;

	if (!b || !b->interval || !b->dtim || !b->len || b->len > sizeof(b->ies))
		return -EINVAL;
	body[0] = 1; /* IE_UPD_METHOD_UPDATE_ALL */
	body[1] = bss;
	put_unaligned_le16(b->capability, body + 4);
	put_unaligned_le16(b->len, body + 6);
	memcpy(body + 8, b->ies, b->len);
	return mt6761_ap_submit(p, seq, cmd, N9_HEADER + 8 + b->len, 0x18);
}

int mt6761_ap_beacon_start(struct mt6761_wifi_pdma *p, u8 *seq, u8 bss,
			   const struct mt6761_ap_beacon *b)
{
	u8 cmd[N9_HEADER + 8] = {};
	int ret;

	ret = mt6761_ap_beacon_update(p, seq, bss, b);
	if (ret)
		return ret;
	cmd[N9_HEADER] = bss;
	cmd[N9_HEADER + 1] = b->dtim;
	put_unaligned_le16(b->interval, cmd + N9_HEADER + 2);
	/* ATIM and reserved bytes zero. Unwind the BSS if submission fails. */
	return mt6761_ap_submit(p, seq, cmd, sizeof(cmd), 0x15);
}

int mt6761_ap_beacon_stop(struct mt6761_wifi_pdma *p, u8 *seq, u8 bss)
{
	u8 cmd[N9_HEADER + 4] = {};

	/* p2pFuncStopComplete aborts PM before RLM teardown and deactivation. */
	cmd[N9_HEADER] = bss;
	return mt6761_ap_submit(p, seq, cmd, sizeof(cmd), 0x17);
}

#endif
