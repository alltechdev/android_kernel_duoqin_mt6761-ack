/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016 MediaTek Inc.
 * F21 rates and channels adapted from gen4m/os/linux/gl_init.c at
 * kernel-f21 9e222acca6c03c28372ff303dbb2b50cb412dbe5.
 */
#ifndef MT6761_WIFI_CFG80211_H
#define MT6761_WIFI_CFG80211_H

#include <net/cfg80211.h>
#include "mt6761-wifi-bss.h"

struct f21_phy {
	struct f21_conn *conn;
	u8 alpha2[2];
	struct wireless_dev station;
	struct ieee80211_supported_band band;
	struct ieee80211_channel channels[13];
	struct ieee80211_rate rates[12];
};

static void f21_reg_notify(struct wiphy *wiphy, struct regulatory_request *req);

static struct wiphy *f21_phy_register(struct device *dev, const u8 *addr,
				      struct f21_conn *conn, const struct cfg80211_ops *ops)
{
	static const struct ieee80211_txrx_stypes mgmt[NUM_NL80211_IFTYPES] = {
		[NL80211_IFTYPE_AP] = {
			.rx = BIT(IEEE80211_STYPE_PROBE_REQ >> 4) |
			      BIT(IEEE80211_STYPE_ACTION >> 4) |
			      BIT(IEEE80211_STYPE_ASSOC_REQ >> 4) |
			      BIT(IEEE80211_STYPE_REASSOC_REQ >> 4) |
			      BIT(IEEE80211_STYPE_DISASSOC >> 4) |
			      BIT(IEEE80211_STYPE_AUTH >> 4) |
			      BIT(IEEE80211_STYPE_DEAUTH >> 4),
			.tx = BIT(IEEE80211_STYPE_ASSOC_RESP >> 4) |
			      BIT(IEEE80211_STYPE_REASSOC_RESP >> 4) |
			      BIT(IEEE80211_STYPE_PROBE_RESP >> 4) |
			      BIT(IEEE80211_STYPE_DISASSOC >> 4) |
			      BIT(IEEE80211_STYPE_AUTH >> 4) |
			      BIT(IEEE80211_STYPE_DEAUTH >> 4) |
			      BIT(IEEE80211_STYPE_ACTION >> 4),
		},
	};
	/* As gen4m os/linux/gl_init.c. Android asks for the magic packet trigger. */
	static const struct wiphy_wowlan_support wowlan = {
		.flags = WIPHY_WOWLAN_MAGIC_PKT | WIPHY_WOWLAN_DISCONNECT | WIPHY_WOWLAN_ANY,
	};
	static const u32 ciphers[] = { WLAN_CIPHER_SUITE_CCMP };
	static const int rates[] = { 10, 20, 55, 110, 60, 90, 120, 180, 240, 360, 480, 540 };
	struct f21_phy *phy;
	struct wiphy *wiphy;
	int ret;

	wiphy = wiphy_new(ops, sizeof(*phy));
	if (!wiphy)
		return ERR_PTR(-ENOMEM);
	set_wiphy_dev(wiphy, dev);
	phy = wiphy_priv(wiphy);
	phy->conn = conn;
	phy->station.wiphy = wiphy;
	phy->station.iftype = NL80211_IFTYPE_STATION;
	for (unsigned int i = 0; i < ARRAY_SIZE(phy->channels); i++) {
		struct ieee80211_channel *ch = &phy->channels[i];

		ch->band = NL80211_BAND_2GHZ;
		ch->hw_value = i + 1;
		ch->center_freq = ieee80211_channel_to_frequency(i + 1, ch->band);
		ch->max_power = 30;
	}
	for (unsigned int i = 0; i < ARRAY_SIZE(rates); i++) {
		phy->rates[i].bitrate = rates[i];
		phy->rates[i].hw_value = i < 4 ? 0x1000 + i : 0x2000 + i - 4;
	}
	if (IS_ENABLED(CONFIG_MTK_MT6761_AP_HT20)) {
		phy->band.ht_cap.ht_supported = true;
		phy->band.ht_cap.cap = IEEE80211_HT_CAP_SM_PS;
		phy->band.ht_cap.mcs.rx_mask[0] = 0xff;
		phy->band.ht_cap.mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;
	}
	phy->band.channels = phy->channels;
	phy->band.n_channels = ARRAY_SIZE(phy->channels);
	phy->band.bitrates = phy->rates;
	phy->band.n_bitrates = ARRAY_SIZE(phy->rates);
	wiphy->mgmt_stypes = mgmt;
	wiphy->cipher_suites = ciphers;
	wiphy->n_cipher_suites = ARRAY_SIZE(ciphers);
	wiphy->reg_notifier = f21_reg_notify;
	wiphy->wowlan = &wowlan;
	wiphy->bands[NL80211_BAND_2GHZ] = &phy->band;
	wiphy->flags |= WIPHY_FLAG_HAS_REMAIN_ON_CHANNEL | WIPHY_FLAG_REPORTS_OBSS;
	wiphy->max_remain_on_channel_duration = 4000;
	wiphy->max_scan_ssids = 1;
	wiphy->max_sched_scan_reqs = 1;
	wiphy->max_sched_scan_ssids = 10;
	wiphy->max_match_sets = 16;
	wiphy->signal_type = CFG80211_SIGNAL_TYPE_MBM;
	wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION) | BIT(NL80211_IFTYPE_AP);
	memcpy(wiphy->perm_addr, addr, ETH_ALEN);
	ret = wiphy_register(wiphy);
	if (ret) {
		wiphy_free(wiphy);
		return ERR_PTR(ret);
	}
	return wiphy;
}

/* The caller holds the transport mutex until cfg80211 copies the IEs. */
static bool f21_phy_inform(struct wiphy *wiphy, const struct mt6761_wifi_bss *rx)
{
	struct cfg80211_inform_bss data = {
		.signal = mt6761_wifi_rcpi_mbm(rx->rcpi),
		.boottime_ns = ktime_get_boottime_ns(),
	};
	const u8 *frame = rx->frame;
	struct cfg80211_bss *bss;
	int freq = ieee80211_channel_to_frequency(rx->channel, NL80211_BAND_2GHZ);

	data.chan = ieee80211_get_channel(wiphy, freq);
	if (!data.chan || data.chan->flags & IEEE80211_CHAN_DISABLED)
		return false;
	bss = cfg80211_inform_bss_data(wiphy, &data,
			frame[0] == 0x80 ? CFG80211_BSS_FTYPE_BEACON : CFG80211_BSS_FTYPE_PRESP,
			frame + 16, get_unaligned_le64(frame + 24),
			get_unaligned_le16(frame + 34), get_unaligned_le16(frame + 32),
			frame + 36, rx->length - 36, GFP_KERNEL);
	if (!bss)
		return false;
	cfg80211_put_bss(wiphy, bss);
	return true;
}

#endif
