/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_WIFI_FWDL_H
#define MT6761_WIFI_FWDL_H

#include "mt6761-wifi-pdma.h"
#include "mt6761-ap-ht20.h"

struct mt6761_wmt_wifi;

/* After acquiring AXI driver ownership, before starting PDMA. */
int mt6761_wifi_scheduler(struct mt6761_wifi_pdma *p);

/*
 * Sleepable, serialized WMT transition that starts PDMA. The caller passes
 * its command sequence counter (initially zero) and the negotiated delay-cal
 * capability (false on a cold start). Stop PDMA before unwinding a failure.
 */
int mt6761_wifi_fwdl(struct mt6761_wifi_pdma *p, struct mt6761_wmt_wifi *wifi,
		      u8 *sequence, bool delay_cal);

/* Request WLAN-only shutdown, then wait with ownership returned to firmware. */
int mt6761_wifi_power_off(struct mt6761_wifi_pdma *p, u8 *seq);
int mt6761_wifi_wait_off(struct mt6761_wifi_hif *h);

int mt6761_wifi_nvram(struct mt6761_wifi_pdma *p, u8 *seq, const u8 *record, size_t len);

/* Ordered 2.4 GHz entries from the current cfg80211 regulatory domain. */
struct mt6761_wifi_channel {
	u8 channel;
	int max_dbm;
	u32 flags;
};

int mt6761_wifi_domain(struct mt6761_wifi_pdma *p, u8 *seq, const u8 *alpha2,
		       const struct mt6761_wifi_channel *channels, size_t count);

/* Channel 0 releases the outstanding firmware privilege. */
int mt6761_wifi_roc(struct mt6761_wifi_pdma *p, u8 *seq, u8 token, u8 channel, u32 duration);
int mt6761_wifi_peer_submit(void *ctx, u8 *seq, u8 cid, const u8 *body, u16 len);
int mt6761_wifi_sap_tx(struct mt6761_wifi_pdma *p, u8 pid, u8 peer_wtbl,
		       const u8 *local, const u8 *frame, size_t len, u16 rate, bool no_ack);
int mt6761_wifi_sap_channel(struct mt6761_wifi_pdma *p, u8 *seq, u8 token, u8 channel);
int mt6761_wifi_join_channel(struct mt6761_wifi_pdma *p, u8 *seq, u8 token, u8 channel);

int mt6761_wifi_sap_ccmp(struct mt6761_wifi_pdma *p, u8 *seq, const u8 *addr,
			  u8 wtbl, u8 index, const u8 *key, size_t len);
int mt6761_wifi_sap_default(struct mt6761_wifi_pdma *p, u8 *seq, u8 index);
int mt6761_wifi_station_ccmp(struct mt6761_wifi_pdma *p, u8 *seq, const u8 *ap,
			      bool pairwise, u8 index, const u8 *key, size_t len);
/* 2.4 GHz WPA2 Personal SAP on BSS 0. Inputs borrowed for submission. */
struct mt6761_sap_bss {
	const u8 *local;
	const u8 *ssid;
	const u8 *ies;
	size_t ies_len;
	u8 ssid_len;
	u8 channel;
	bool qbss;
	bool short_preamble;
	bool short_slot;
	bool erp_protection;
	bool clients;
	struct mt6761_ht20 ht;
};

int mt6761_wifi_sap_info(struct mt6761_wifi_pdma *p, u8 *seq,
			 const struct mt6761_sap_bss *sap);

/* Queue the exclusive AIS or SAP BSS with AXI ownership and transport lock. */
int mt6761_wifi_set_bss_active(struct mt6761_wifi_pdma *p, u8 *seq,
			       const u8 *addr, bool active, bool sap);

/* Legacy AIS peer, with the AP's beacon IEs. AID zero means pre-auth. */
struct mt6761_wifi_ap {
	const u8 *ies;
	size_t ies_len;
	u8 bssid[6];
	u8 rcpi;
	u16 aid;
	u16 listen_interval;
};

/* NULL removes station zero. A queued update does not establish a link. */
int mt6761_wifi_station_peer(struct mt6761_wifi_pdma *p, u8 *seq,
			     const struct mt6761_wifi_ap *peer);

/* After a join grant, with a pending peer on the selected channel. */
int mt6761_wifi_station_auth(struct mt6761_wifi_pdma *p, u8 pid, const u8 *local,
			     const struct mt6761_wifi_ap *ap);

/* Supported Operating Classes and Extended Capabilities, each with ID and length. */
#define MT6761_ASSOC_EXTRA_MAX (2 * (2 + 255))

#define MT6761_WIFI_GROUP_MAX 32

struct mt6761_wifi_groups {
	bool broadcast;
	bool multicast;
	bool all;
	u8 count;
	u8 addr[MT6761_WIFI_GROUP_MAX][6];
};

int mt6761_wifi_station_groups(struct mt6761_wifi_pdma *p, u8 *seq,
			       const struct mt6761_wifi_groups *groups);

/* gen4m include/config.h, CFG_PF_ARP_NS_MAX_NUM */
#define MT6761_WIFI_INET_MAX 3

/* Both members are in network order. */
struct mt6761_wifi_inet {
	u8 addr[4];
	u8 mask[4];
};

int mt6761_wifi_arp_filter(struct mt6761_wifi_pdma *p, u8 *seq,
			   const struct mt6761_wifi_inet *inet, u8 count);
int mt6761_wifi_suspend_mode(struct mt6761_wifi_pdma *p, u8 *seq, bool on);
int mt6761_wifi_pm_link(struct mt6761_wifi_pdma *p, u8 *seq, u16 aid,
			 u16 beacon_interval, u8 dtim);
/* gen4m include/wlan_oid.h, ENUM_PARAM_POWER_MODE */
enum mt6761_wifi_ps {
	MT6761_WIFI_CAM,
	MT6761_WIFI_MAX_PSP,
	MT6761_WIFI_FAST_PSP,
};

int mt6761_wifi_pm_profile(struct mt6761_wifi_pdma *p, u8 *seq, enum mt6761_wifi_ps mode);

/* Parameters negotiated with a legacy 2.4 GHz infrastructure AP. */
struct mt6761_wifi_link {
	const struct mt6761_wifi_ap *ap;
	const u8 *ssid;
	u8 ssid_len;
	u8 channel;
	bool short_preamble;
	bool short_slot;
	bool erp_protection;
	u32 akm; /* Selected RSN suite selector, zero on an open link. */
	u16 extra_len;
	u8 extra[MT6761_ASSOC_EXTRA_MAX];
};

int mt6761_wifi_assoc_extra(const u8 *ies, size_t len, u32 akm);

int mt6761_wifi_station_assoc(struct mt6761_wifi_pdma *p, u8 pid, const u8 *local,
			      const struct mt6761_wifi_link *link);

/* NULL clears the connection. This command does not install traffic keys. */
int mt6761_wifi_station_link(struct mt6761_wifi_pdma *p, u8 *seq,
			     const struct mt6761_wifi_link *link);

struct mt6761_pno_ssid {
	const u8 *data;
	u8 len;
	int rssi;
};

struct mt6761_pno {
	struct mt6761_pno_ssid hidden[10];
	struct mt6761_pno_ssid match[16];
	u8 channels[14];
	u8 n_hidden;
	u8 n_match;
	u8 n_channels;
	u8 token;
	u32 interval;
	u32 delay;
};

int mt6761_wifi_pno_request(struct mt6761_wifi_pdma *p, u8 *seq, const struct mt6761_pno *scan);
int mt6761_wifi_pno_enable(struct mt6761_wifi_pdma *p, u8 *seq, bool enable);

/*
 * Serialize with PDMA service while the host owns AXI. Pass permitted
 * 2.4 GHz channels. Success means queued only. Match EVENT_SCAN_DONE
 * by scan_id, independent of the command sequence.
 */
int mt6761_wifi_scan(struct mt6761_wifi_pdma *p, u8 *seq, u8 scan_id,
		     const u8 *channels, size_t count, bool active);

#endif
