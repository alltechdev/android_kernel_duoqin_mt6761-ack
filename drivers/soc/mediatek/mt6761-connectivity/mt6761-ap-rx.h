/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * F21 single-BSS SAP management RX. Stock references: MediaTek gen4m
 * mgmt/{aaa_fsm,auth,assoc,rsn}.c at kernel-f21
 * 9e222acca6c03c28372ff303dbb2b50cb412dbe5. Android hostapd reference:
 * external/wpa_supplicant_8/src/ap/{ieee802_11,wpa_auth_ie}.c.
 *
 * Validate a complete, FCS-free frame from the active channel. The caller
 * owns peer state, duplicate handling, admission policy and TX completion.
 * All pointers borrow the RX buffer. Do not retain them after repost.
 */
#ifndef MT6761_AP_RX_H
#define MT6761_AP_RX_H
#include "mt6761-ap-settings.h"

struct mt6761_ap_rx {
	const u8 *addr, *ies;
	size_t ies_len;
	u16 listen, reason, capability;
	u8 subtype;
	bool qos;
	struct mt6761_ht20 ht;
};

/* One CCMP pairwise suite, CCMP group, one PSK AKM. Optional PMKIDs are
 * length-checked only. Their interpretation belongs to hostapd. A peer
 * can advertise optional PMF, but this AP cannot negotiate required PMF.
 */
static inline int mt6761_ap_rx_rsn(const u8 *v, size_t len)
{
	static const u8 suites[] = { 1, 0, 0, 15, 172, 4, 1, 0, 0, 15, 172, 4,
				     1, 0, 0, 15, 172, 2 };
	u16 caps, count;

	if (len < sizeof(suites) || memcmp(v, suites, sizeof(suites)))
		return -EOPNOTSUPP;
	if (len == 18)
		return 0;
	if (len < 20)
		return -EBADMSG;
	caps = get_unaligned_le16(v + 18);
	if (caps & 0x42) /* MFPR or no pairwise cipher */
		return -EOPNOTSUPP;
	if (len == 20)
		return 0;
	if (len < 22)
		return -EBADMSG;
	count = get_unaligned_le16(v + 20);
	len -= 22;
	if (count > len / 16)
		return -EBADMSG;
	len -= count * 16;
	if (len && (len != 4 || !(caps & 0x80) ||
		    memcmp(v + 22 + count * 16, "\x00\x0f\xac\x06", 4)))
		return -EOPNOTSUPP;
	return 0;
}

static inline bool mt6761_ap_rx_wmm_enabled(const struct mt6761_ap_beacon *b)
{
	const u8 *ie = b->ies;
	size_t n = b->len;

	if (n > sizeof(b->ies))
		return false;
	while (n >= 2 && ie[1] <= n - 2) {
		if (ie[0] == 221 && ie[1] == 24 &&
		    !memcmp(ie + 2, "\x00\x50\xf2\x02\x01\x01", 6))
			return true;
		n -= 2 + ie[1];
		ie += 2 + ie[1];
	}
	return false;
}

static inline int mt6761_ap_rx_assoc_ies(struct mt6761_ap_rx *rx,
					 const struct mt6761_ap_settings *ap)
{
	struct mt6761_wifi_rates rates;
	const u8 *ie = rx->ies;
	size_t len = rx->ies_len;
	bool ssid = false, rsn = false, wmm = false;
	int ret;

	while (len) {
		const u8 *v;
		u8 n;

		if (len < 2 || ie[1] > len - 2)
			return -EMSGSIZE;
		n = ie[1];
		v = ie + 2;
		switch (ie[0]) {
		case 0:
			if (ssid || !n || n != ap->ssid_len || n > sizeof(ap->ssid) ||
			    memcmp(v, ap->ssid, n))
				return -EBADMSG;
			ssid = true;
			break;
		case 48:
			if (rsn)
				return -EBADMSG;
			ret = mt6761_ap_rx_rsn(v, n);
			if (ret)
				return ret;
			rsn = true;
			break;
		case 221:
			if (n < 3)
				return -EBADMSG;
			if (n >= 4 && !memcmp(v, "\x00\x50\xf2\x01", 4))
				return -EOPNOTSUPP; /* WPA1 */
			if (n >= 4 && !memcmp(v, "\x00\x50\xf2\x02", 4)) {
				if (wmm || n != 7 || v[4] || v[5] != 1)
					return -EBADMSG;
				wmm = true;
			}
			break;
		}
		len -= n + 2;
		ie += n + 2;
	}
	if (!ssid || !rsn)
		return -EBADMSG;
	ret = mt6761_wifi_rates_parse(rx->ies, rx->ies_len, &rates);
	if (ret)
		return ret;
	if (!ap->rates.basic || (ap->rates.basic & ~rates.supported))
		return -EOPNOTSUPP;
	rx->qos = wmm && mt6761_ap_rx_wmm_enabled(&ap->beacon);
	if (ap->ht.mcs)
		return mt6761_ap_ht20_parse(rx->ies, rx->ies_len, ap->channel,
					    rx->qos, &ap->ht, &rx->ht);
	return 0;
}

static inline int
mt6761_ap_rx_validate(struct mt6761_ap_rx *out, const struct mt6761_ap_settings *ap,
		      const u8 *local, const u8 *frame, size_t len)
{
	struct mt6761_ap_rx rx = {};
	size_t off;
	u16 fc;
	int ret;

	if (!out || !ap || !local || !frame || !mt6761_wifi_unicast(local))
		return -EINVAL;
	if (len < 24 || len > 24 + 2304)
		return -EMSGSIZE;
	fc = get_unaligned_le16(frame);
	if ((fc & 0xc70f) || (frame[22] & 15))
		return -EBADMSG;
	rx.addr = frame + 10;
	if (memcmp(frame + 4, local, 6) || memcmp(frame + 16, local, 6) ||
	    !mt6761_wifi_unicast(rx.addr) || !memcmp(rx.addr, local, 6))
		return -ENOENT;
	rx.subtype = (fc >> 4) & 15;
	switch (rx.subtype) {
	case 11: /* open system request, transaction 1 */
		off = 30;
		if (len < off)
			return -EMSGSIZE;
		if (get_unaligned_le16(frame + 24) || get_unaligned_le16(frame + 26) != 1 ||
		    get_unaligned_le16(frame + 28))
			return -EOPNOTSUPP;
		break;
	case 0:
	case 2:
		off = rx.subtype == 2 ? 34 : 28;
		if (len < off)
			return -EMSGSIZE;
		rx.capability = get_unaligned_le16(frame + 24);
		rx.listen = get_unaligned_le16(frame + 26);
		if (!rx.listen || (rx.capability & 2) ||
		    (rx.subtype == 2 && !mt6761_wifi_unicast(frame + 28)))
			return -EBADMSG;
		break;
	case 10:
	case 12:
		off = 26;
		if (len < off)
			return -EMSGSIZE;
		rx.reason = get_unaligned_le16(frame + 24);
		if (!rx.reason)
			return -EBADMSG;
		break;
	default:
		return -ENOMSG;
	}
	rx.ies = frame + off;
	rx.ies_len = len - off;
	if (rx.subtype == 0 || rx.subtype == 2) {
		ret = mt6761_ap_rx_assoc_ies(&rx, ap);
		if (ret)
			return ret;
	} else if (!mt6761_wifi_ies_valid(frame, off, len)) {
		return -EMSGSIZE;
	}
	*out = rx;
	return 0;
}
#endif
