/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * F21 single-BSS AP settings. Stock reference: MediaTek gen4m
 * os/linux/gl_p2p_cfg80211.c mtk_p2p_cfg80211_start_ap and mgmt/p2p_func.c
 * at kernel-f21 9e222acca6c03c28372ff303dbb2b50cb412dbe5.
 * The role owner checks cfg80211 regulatory permission before activation.
 */
#ifndef MT6761_AP_SETTINGS_H
#define MT6761_AP_SETTINGS_H

#ifdef __KERNEL__
#include <net/cfg80211.h>
#endif
#include "mt6761-wifi-ap-beacon.h"

struct mt6761_ap_settings {
	struct mt6761_ap_beacon beacon;
	struct mt6761_wifi_rates rates;
	u8 ssid[32], ssid_len, channel, replay_caps;
};

static inline int mt6761_ap_validate_template(struct mt6761_ap_settings *ap)
{
	/* RSN v1, group CCMP, one pairwise CCMP suite, one PSK AKM. */
	static const u8 rsn[] = {
		1, 0, 0, 15, 172, 4, 1, 0, 0, 15, 172, 4, 1, 0, 0, 15, 172, 2
	};
	const u8 *ie = ap->beacon.ies;
	size_t len = ap->beacon.len;
	unsigned int rate_count = 0;
	bool have_ds = false, have_rsn = false, have_ssid = false;
	int ret;

	if ((ap->beacon.capability & 0x13) != 0x11 || len > sizeof(ap->beacon.ies))
		return -EINVAL;
	while (len) {
		const u8 *v;
		u8 n;

		if (len < 2 || ie[1] > len - 2)
			return -EMSGSIZE;
		n = ie[1];
		v = ie + 2;
		switch (ie[0]) {
		case 0:
			if (have_ssid || n != ap->ssid_len || n > sizeof(ap->ssid) ||
			    memcmp(v, ap->ssid, n))
				return -EINVAL;
			have_ssid = true;
			break;
		case 1:
		case 50:
			rate_count += n;
			break;
		case 3:
			if (have_ds || n != 1 || v[0] != ap->channel)
				return -EINVAL;
			have_ds = true;
			break;
		case 48:
			/* Only PTKSA/GTKSA replay counter bits may be set. */
			if (have_rsn || (n != 18 && n != 20) || memcmp(v, rsn, 18) ||
			    (n == 20 && (get_unaligned_le16(v + 18) & ~0x3c)))
				return -EOPNOTSUPP;
			ap->replay_caps = n == 20 ? v[18] : 0;
			have_rsn = true;
			break;
		case 37: /* channel switch */
		case 45: /* HT capabilities */
		case 60: /* extended channel switch */
		case 61: /* HT operation */
		case 71: /* multiple BSSID */
		case 191: /* VHT capabilities */
		case 192: /* VHT operation */
		case 244: /* RSNX */
		case 255: /* HE and newer extensions */
			return -EOPNOTSUPP;
		case 221:
			if (n < 4 || !memcmp(v, "\x00\x50\xf2\x01", 4))
				return -EOPNOTSUPP;
			break;
		}
		ie += 2 + n;
		len -= 2 + n;
	}
	if (!have_ssid || !have_ds || !have_rsn)
		return -EINVAL;
	ret = mt6761_wifi_rates_parse(ap->beacon.ies, ap->beacon.len, &ap->rates);
	if (ret)
		return ret;
	/* The shared station parser ignores unknown optional rates and
	 * collapses duplicates. Neither is acceptable in our own beacon.
	 */
	for (u16 bits = ap->rates.supported; bits; bits &= bits - 1)
		rate_count--;
	if (!ap->rates.basic || rate_count)
		return -EOPNOTSUPP;
	return 0;
}

static inline int
mt6761_ap_merge(struct mt6761_ap_settings *ap, const struct mt6761_ap_settings *old,
		const struct cfg80211_beacon_data *b, const u8 *local, int interval, int dtim)
{
	int ret;

	if (b->link_id || b->mbssid_ies || b->rnr_ies || b->beacon_ies_len)
		return -EOPNOTSUPP;
	ret = mt6761_ap_beacon_prepare(&ap->beacon, old ? &old->beacon : NULL, local,
				       b->head, b->head_len, b->tail, b->tail_len, interval, dtim);
	return ret ? ret : mt6761_ap_validate_template(ap);
}

static inline int
mt6761_ap_translate(struct mt6761_ap_settings *out, const struct cfg80211_ap_settings *s,
		    const u8 *local)
{
	const struct ieee80211_channel *ch;
	const struct cfg80211_crypto_settings *crypto;
	struct mt6761_ap_settings next = {};
	int ret;

	if (!out || !s || !s->ssid || !s->ssid_len || s->ssid_len > sizeof(next.ssid) ||
	    !s->chandef.chan || s->beacon_interval < 10 || s->beacon_interval > 65535 ||
	    s->dtim_period < 1 || s->dtim_period > 255)
		return -EINVAL;
	if (!memcmp(s->ssid, next.ssid, s->ssid_len))
		return -EINVAL;
	ch = s->chandef.chan;
	if (ch->band != NL80211_BAND_2GHZ || ch->hw_value < 1 || ch->hw_value > 13 ||
	    ch->center_freq != 2407 + 5 * ch->hw_value ||
	    ch->flags & (IEEE80211_CHAN_DISABLED | IEEE80211_CHAN_NO_IR |
			 IEEE80211_CHAN_RADAR | IEEE80211_CHAN_NO_20MHZ) ||
	    s->chandef.width != NL80211_CHAN_WIDTH_20_NOHT ||
	    s->chandef.center_freq1 != ch->center_freq || s->chandef.center_freq2 ||
	    s->hidden_ssid != NL80211_HIDDEN_SSID_NOT_IN_USE ||
	    s->ht_cap || s->vht_cap || s->he_cap || s->eht_cap ||
	    s->ht_required || s->vht_required || s->he_required || s->pbss ||
	    s->p2p_ctwindow || s->p2p_opp_ps || s->acl)
		return -EOPNOTSUPP;
	crypto = &s->crypto;
	if (!s->privacy || (s->auth_type != NL80211_AUTHTYPE_AUTOMATIC &&
			    s->auth_type != NL80211_AUTHTYPE_OPEN_SYSTEM) ||
	    crypto->wpa_versions != NL80211_WPA_VERSION_2 ||
	    crypto->cipher_group != WLAN_CIPHER_SUITE_CCMP ||
	    crypto->n_ciphers_pairwise != 1 || crypto->ciphers_pairwise[0] != WLAN_CIPHER_SUITE_CCMP ||
	    crypto->n_akm_suites != 1 || crypto->akm_suites[0] != WLAN_AKM_SUITE_PSK ||
	    crypto->psk || crypto->sae_pwd)
		return -EOPNOTSUPP;
	next.channel = ch->hw_value;
	next.ssid_len = s->ssid_len;
	memcpy(next.ssid, s->ssid, s->ssid_len);
	ret = mt6761_ap_merge(&next, NULL, &s->beacon, local, s->beacon_interval, s->dtim_period);
	if (!ret)
		*out = next;
	return ret;
}

static inline int
mt6761_ap_change(struct mt6761_ap_settings *out, const struct mt6761_ap_settings *old,
		 const struct cfg80211_ap_update *update, const u8 *local)
{
	struct mt6761_ap_settings next;
	int ret;

	if (!out || !old || !update || out == old)
		return -EINVAL;
	next = *old;
	ret = mt6761_ap_merge(&next, old, &update->beacon, local, 0, 0);
	if (ret)
		return ret;
	if (next.replay_caps != old->replay_caps || next.rates.basic != old->rates.basic ||
	    next.rates.supported != old->rates.supported ||
	    next.beacon.capability != old->beacon.capability)
		return -EOPNOTSUPP;
	*out = next;
	return 0;
}
#endif
