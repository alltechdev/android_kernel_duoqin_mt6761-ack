/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016 MediaTek Inc.
 * F21 legacy SAP data path adapted from kernel-f21
 * 9e222acca6c03c28372ff303dbb2b50cb412dbe5 gen4m/include/nic/{nic_rx,nic_tx}.h,
 * nic/{nic_rxd_v1,nic_txd_v1,nic_tx}.c and the station RX/TX path
 * at android_kernel_duoqin_mt6761-ack 37af98675bdb30d397a8e84ef6532319d0ae5709.
 *
 * Single local Ethernet endpoint, no bridging, VLANs or aggregation.
 * Hold the transport lock. Set pairwise/group only on successful key
 * installation. Clear state on key retirement and peer removal. Never
 * reset RX counters on a duplicate install of the same key.
 */
#ifndef MT6761_AP_DATA_H
#define MT6761_AP_DATA_H

#include "mt6761-ap-peer.h"

struct mt6761_ap_data {
	struct mt6761_wifi_port ports[MT6761_SAP_PEERS];
	u8 qos_pn[MT6761_SAP_PEERS][8][6];
	bool group;
};

static inline void mt6761_ap_data_remove(struct mt6761_ap_data *data, u8 index)
{
	if (data && index < MT6761_SAP_PEERS) {
		memset(&data->ports[index], 0, sizeof(data->ports[index]));
		memset(data->qos_pn[index], 0, sizeof(data->qos_pn[index]));
	}
}

static inline int mt6761_ap_eth_check(const u8 *eth, size_t len)
{
	size_t payload;

	if (len < 14 || len > 1514)
		return -EMSGSIZE;
	if (eth[12] < 6 || (eth[12] == 0x81 && !eth[13]) ||
	    (eth[12] == 0x88 && eth[13] == 0xa8))
		return -EOPNOTSUPP;
	if (eth[12] != 0x88 || eth[13] != 0x8e)
		return 0;
	if (len < 18 || (eth[0] & 1))
		return -EBADMSG;
	payload = ((size_t)eth[16] << 8) | eth[17];
	if (payload > len - 18 || (eth[15] == 3 && payload < 3))
		return -EBADMSG;
	return 1;
}

static inline int
mt6761_ap_data_tx(const struct mt6761_ap_clients *clients, const struct mt6761_ap_data *data,
		  const u8 *local, const u8 *eth, size_t len, struct mt6761_wifi_peer *out)
{
	struct mt6761_wifi_peer route = { .own_mac = 1 };
	bool group;
	int control;

	if (!clients || !data || !local || !eth || !out || !mt6761_wifi_unicast(local))
		return -EINVAL;
	control = mt6761_ap_eth_check(eth, len);
	if (control < 0)
		return control;
	if (memcmp(eth + 6, local, 6))
		return -EACCES;
	group = eth[0] & 1;
	if (group && !data->group)
		return -EACCES;
	for (unsigned int i = 0; i < MT6761_SAP_PEERS; i++) {
		const struct mt6761_ap_peer *p = &clients->slots[i];
		const struct mt6761_wifi_port *port = &data->ports[i];

		if (p->phase != MT6761_PEER_ACTIVE || p->index != i ||
		    (!group && memcmp(eth, p->addr, 6)))
			continue;
		if (!control && (!p->authorized || !port->pairwise))
			continue;
		route.wlan_idx = group ? 2 : i + 3;
		/* Match the station path for clear pairwise EAPOL. Group-key
		 * EAPOL is unicast to an individual client under its PTK.
		 */
		if (control && eth[15] == 3 && !(eth[20] & 8)) {
			if (!port->pairwise)
				return -EACCES;
			route.protected_frame = true;
		} else {
			route.protected_frame = !control;
		}
		*out = route;
		return 0;
	}
	return -EACCES;
}

/* In ToDS traffic the receiver is the AP, even when Ethernet DA is
 * multicast. Validate the transmitter and use the pairwise PN in both cases.
 */
static inline int
mt6761_ap_data_rx(const struct mt6761_ap_clients *clients, struct mt6761_ap_data *data,
		  const u8 *local, u8 channel, const u8 *buf, size_t bytes,
		  struct mt6761_wifi_msdu *out)
{
	const struct mt6761_ap_peer *p;
	struct mt6761_wifi_port *port;
	u16 count, type, status, fc;
	size_t off = 32, vector;
	const u8 *eth;
	u8 index, tid;
	int control;

	if (!clients || !data || !local || !buf || !out || !mt6761_wifi_unicast(local))
		return -EINVAL;
	if (bytes < 16)
		return -EMSGSIZE;
	count = get_unaligned_le16(buf);
	type = get_unaligned_le16(buf + 2);
	if ((type >> 13) != 2)
		return -ENOMSG;
	if (count > bytes || count < off)
		return -EMSGSIZE;
	status = get_unaligned_le16(buf + 10);
	if (!(type & 0x1000) || !(buf[6] & 0x80) || (buf[7] & 3) || !(status & 0x8000))
		return -EOPNOTSUPP;
	if (!channel || channel > 13 || buf[5] != channel || (status & 0x3ffa))
		return -EBADMSG;
	fc = get_unaligned_le16(buf + 16);
	if ((fc & 0x877f) != 0x0108 || (buf[24] & 15) ||
	    buf[8] < 3 || buf[8] >= 3 + MT6761_SAP_PEERS)
		return -EBADMSG;
	index = buf[8] - 3;
	p = &clients->slots[index];
	port = &data->ports[index];
	if (p->phase != MT6761_PEER_ACTIVE || p->index != index || memcmp(p->addr, buf + 18, 6))
		return -EACCES;
	tid = buf[9] & 15;
	if ((fc & 0x80) && (!p->qos || tid > 7 || (buf[26] & 0x8f) != tid))
		return -EBADMSG;
	if (type & 0x200)
		off += 16;
	if (type & 0x400)
		off += 8;
	vector = off;
	if (type & 0x800)
		off += 24;
	if (buf[6] & 0x40)
		off += 2;
	if (count < off)
		return -EMSGSIZE;
	eth = buf + off;
	control = mt6761_ap_eth_check(eth, count - off);
	if (control < 0)
		return control;
	if (memcmp(eth + 6, p->addr, 6) || (!(eth[0] & 1) && memcmp(eth, local, 6)))
		return -EACCES;
	if (!control && !p->authorized)
		return -EACCES;
	if (!control || (fc & 0x4000) || (buf[9] & 0xf0)) {
		struct mt6761_wifi_port check = { .pairwise = port->pairwise };
		u8 *pn = (fc & 0x80) ? data->qos_pn[index][tid] : port->pn[0];
		int ret;

		if (status & 4)
			return -EBADMSG;
		memcpy(check.pn[0], pn, 6);
		ret = mt6761_wifi_ccmp_rx(&check, buf, local, type, fc);
		if (ret)
			return ret;
		memcpy(pn, check.pn[0], 6);
	}
	out->sap_index = index;
	out->ethernet = eth;
	out->length = count - off;
	out->legacy_rate = type & 0x800 ? mt6761_wifi_rx_rate(get_unaligned_le16(buf + vector)) : 0;
	return 0;
}
#endif
