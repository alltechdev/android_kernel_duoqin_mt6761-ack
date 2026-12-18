/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016 MediaTek Inc.
 * F21 SAP client commands adapted from kernel-f21
 * 9e222acca6c03c28372ff303dbb2b50cb412dbe5 drivers/misc/mediatek/connectivity/
 * wlan/gen4m/{include/{wsys_cmd_handler_fw,nic/wlan_def,mgmt/bss}.h,
 * mgmt/{p2p_func,assoc,aaa_fsm,p2p_role_fsm,cnm_mem,privacy}.c}.
 * Exclusive BSS 0. Reserve WTBL 2 for broadcast, 3..29 for unicast.
 * Serialize operations under the transport lock. Firmware activation does
 * not authorize the controlled port.
 */
#ifndef MT6761_AP_PEER_H
#define MT6761_AP_PEER_H
#include "mt6761-wifi-bss.h"
#include "mt6761-wifi-event.h"
#include "mt6761-ap-ht20.h"

enum mt6761_ap_peer_phase {
	MT6761_PEER_FREE,
	MT6761_PEER_AUTH_TX,
	MT6761_PEER_AUTHENTICATED,
	MT6761_PEER_ASSOC_TX,
	MT6761_PEER_ACTIVATING,
	MT6761_PEER_ACTIVE,
	MT6761_PEER_REMOVING,
};

struct mt6761_ap_peer {
	u64 connected_at;
	u64 rx_bytes;
	u32 rx_packets;
	struct mt6761_wifi_rates rates;
	u16 listen, aid;
	u8 addr[6], index, rcpi, seq, phase;
	bool qos, authorized, short_preamble;
	struct mt6761_ht20 ht;
};

#define MT6761_SAP_PEERS 27
struct mt6761_ap_clients {
	struct mt6761_ap_peer slots[MT6761_SAP_PEERS];
};

/* Management frames only. This includes pre-association clients. */
static inline u8 mt6761_ap_peer_wtbl(const struct mt6761_ap_clients *clients, const u8 *da)
{
	if (!clients || !da)
		return 0;
	for (unsigned int i = 0; i < MT6761_SAP_PEERS; i++) {
		const struct mt6761_ap_peer *p = &clients->slots[i];

		if (p->phase != MT6761_PEER_FREE && p->phase != MT6761_PEER_REMOVING &&
		    !memcmp(p->addr, da, 6))
			return i + 3;
	}
	return 0;
}

/* Synchronous submitter copies data and advances shared N9 seq on success. */
typedef int (*mt6761_peer_submit)(void *ctx, u8 *seq, u8 cid, const u8 *data, u16 len);

static inline int mt6761_ap_peer_record(const struct mt6761_ap_peer *p, bool assoc,
					mt6761_peer_submit submit, void *ctx, u8 *seq)
{
	u8 sta[168] = {};

	sta[0] = p->index;
	/* p2pFuncValidateAuth allocates a P2P GC. assocProcessRxAssocReqFrame
	 * converts the ordinary (non-P2P) client to STA_TYPE_LEGACY_CLIENT.
	 */
	sta[1] = assoc ? 0x21 : 0x22;
	memcpy(sta + 2, p->addr, 6);
	if (assoc) {
		if (!p->aid || p->aid > 31)
			return -EINVAL;
		put_unaligned_le16(p->aid, sta + 8);
		put_unaligned_le16(p->listen, sta + 10);
		sta[18] = p->qos;
		sta[20] = 2; /* STA_STATE_3 */
		sta[51] = 1; /* activation required */
	}
	sta[13] = p->rates.phy;
	if (assoc && p->ht.mcs) {
		if (!p->qos || !(p->rates.phy & 2))
			return -EINVAL;
		mt6761_ht20_peer(sta, &p->ht);
	}
	put_unaligned_le16(p->rates.supported, sta + 14);
	put_unaligned_le16(p->rates.basic, sta + 16);
	sta[50] = p->rcpi;
	sta[54] = p->index + 3;
	sta[55] = 0xff;
	sta[68] = 3;
	put_unaligned_le16(p->rates.fixed, sta + 74);
	put_unaligned_le16(0xffff, sta + 96);
	return submit(ctx, seq, 0x13, sta, sizeof(sta));
}

/* Caller checks auth request subtype, DA/BSSID and transaction. Use the
 * validated legacy BSS rates instead of gen4m's HT defaults.
 */
static inline int
mt6761_ap_peer_auth(struct mt6761_ap_clients *clients, const u8 *local, const u8 *addr,
		    u8 rcpi, const struct mt6761_wifi_rates *rates,
		    mt6761_peer_submit submit, void *ctx, u8 *seq, struct mt6761_ap_peer **out)
{
	struct mt6761_ap_peer next = {};
	struct mt6761_ap_peer *slot = NULL;
	int ret;

	if (!clients || !local || !addr || !rates || !submit || !seq || !out ||
	    !mt6761_wifi_unicast(local) || !mt6761_wifi_unicast(addr) ||
	    !memcmp(local, addr, 6) || rcpi > 220 || !rates->basic ||
	    (rates->basic & ~rates->supported) || (rates->supported & ~0x3fcf) ||
	    !rates->phy || (rates->phy & ~3))
		return -EINVAL;
	for (unsigned int i = 0; i < MT6761_SAP_PEERS; i++) {
		struct mt6761_ap_peer *p = &clients->slots[i];

		if (p->phase == MT6761_PEER_FREE) {
			if (!slot)
				slot = p;
		} else if (!memcmp(p->addr, addr, 6)) {
			return -EALREADY;
		}
	}
	if (!slot)
		return -ENOSPC;
	next.rates = *rates;
	next.index = slot - clients->slots;
	next.rcpi = rcpi;
	memcpy(next.addr, addr, 6);
	next.phase = MT6761_PEER_AUTH_TX;
	ret = mt6761_ap_peer_record(&next, false, submit, ctx, seq);
	if (!ret) {
		*slot = next;
		*out = slot;
	}
	return ret;
}

/* Positive auth response TX confirmation only. State 2 is host-only. */
static inline int mt6761_ap_peer_authenticated(struct mt6761_ap_peer *p)
{
	if (!p || p->phase != MT6761_PEER_AUTH_TX)
		return -EINVAL;
	p->phase = MT6761_PEER_AUTHENTICATED;
	return 0;
}

/* Caller validates SSID, RSN, QoS negotiation and ACL before admission. */
static inline int
mt6761_ap_peer_assoc(struct mt6761_ap_peer *p, const u8 *ies, size_t len, u16 listen,
		     u8 rcpi, bool qos)
{
	struct mt6761_wifi_rates rates;
	int ret;

	if (!p || p->phase != MT6761_PEER_AUTHENTICATED || !listen || rcpi > 220)
		return -EINVAL;
	ret = mt6761_wifi_rates_parse(ies, len, &rates);
	if (ret)
		return ret;
	if (p->rates.basic & ~rates.supported)
		return -EOPNOTSUPP;
	p->rates.supported &= rates.supported;
	p->rates.phy = (p->rates.supported & 15 ? 1 : 0) | (p->rates.supported & 0x3fc0 ? 2 : 0);
	p->listen = listen;
	p->rcpi = rcpi;
	p->qos = qos;
	p->phase = MT6761_PEER_ASSOC_TX;
	return 0;
}

/*
 * Stock gen4m include/mgmt/bss.h bssAssignAssocID uses slot + 1. With
 * userspace MLME, hostapd assigns the wire AID in hostapd_get_aid()
 * independently of the N9 record allocated during authentication.
 * The F21 TIM has four bitmap bytes. Bit zero is reserved for group data.
 */
static inline int mt6761_ap_admit(struct mt6761_ap_clients *clients,
				  struct mt6761_ap_peer *peer, u16 aid)
{
	if (!peer || !clients || peer->index >= MT6761_SAP_PEERS ||
	    peer != &clients->slots[peer->index] || !aid || aid > 31)
		return -EINVAL;
	if (peer->aid)
		return -EEXIST;
	if (peer->phase != MT6761_PEER_ASSOC_TX)
		return -EINVAL;
	for (unsigned int i = 0; i < MT6761_SAP_PEERS; i++)
		if (clients->slots[i].aid == aid)
			return -EADDRINUSE;
	peer->aid = aid;
	return 0;
}

/* Positive association response TX confirmation only. Failures and
 * timeouts at any step require removal.
 */
static inline int
mt6761_ap_peer_associated(struct mt6761_ap_peer *p, mt6761_peer_submit submit, void *ctx, u8 *seq)
{
	int ret;

	if (!p || p->phase != MT6761_PEER_ASSOC_TX || !submit || !seq)
		return -EINVAL;
	ret = mt6761_ap_peer_record(p, true, submit, ctx, seq);
	if (!ret) {
		p->seq = *seq;
		p->phase = MT6761_PEER_ACTIVATING;
	}
	return ret;
}

static inline int
mt6761_ap_peer_activate(struct mt6761_ap_clients *clients, const struct mt6761_wifi_event *ev)
{
	struct mt6761_ap_peer *p;

	if (!clients || !ev || !ev->payload)
		return -EINVAL;
	if (ev->id != 0x0c)
		return -ENOMSG;
	if (ev->len < 8)
		return -EMSGSIZE;
	if (ev->payload[7] || ev->payload[6] >= MT6761_SAP_PEERS)
		return -ENOENT;
	p = &clients->slots[ev->payload[6]];
	if (p->phase != MT6761_PEER_ACTIVATING || ev->seq != p->seq ||
	    memcmp(p->addr, ev->payload, 6))
		return -ENOENT;
	p->phase = MT6761_PEER_ACTIVE;
	return 0;
}

/* Stop traffic and retire TX callbacks before reuse. Failed removal
 * quarantines the slot until successful retry or firmware reset.
 */
static inline int
mt6761_ap_peer_remove(struct mt6761_ap_peer *p, mt6761_peer_submit submit, void *ctx, u8 *seq)
{
	u8 body[4] = {};
	int ret;

	if (!p || !submit || !seq || p->phase == MT6761_PEER_FREE)
		return -EINVAL;
	body[1] = p->index; /* STA_REC_CMD_ACTION_STA on BSS 0 */
	p->authorized = false;
	p->phase = MT6761_PEER_REMOVING;
	ret = submit(ctx, seq, 0x14, body, sizeof(body));
	if (!ret)
		memset(p, 0, sizeof(*p));
	return ret;
}
#endif
