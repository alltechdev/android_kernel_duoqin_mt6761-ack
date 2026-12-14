/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_WIFI_FWDL_H
#define MT6761_WIFI_FWDL_H

#include "mt6761-wifi-pdma.h"

struct mt6761_wmt_wifi;

/* After acquiring AXI driver ownership, before starting PDMA. */
int mt6761_wifi_scheduler(struct mt6761_wifi_pdma *p);

/*
 * Sleepable, serialized WMT transition after PDMA start. The caller passes
 * its command sequence counter (initially zero) and the negotiated delay-cal
 * capability (false on a cold start). Stop PDMA before unwinding a failure.
 */
int mt6761_wifi_fwdl(struct mt6761_wifi_pdma *p, struct mt6761_wmt_wifi *wifi,
		      u8 *sequence, bool delay_cal);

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

/* Queue the first AIS BSS while holding AXI ownership and the transport lock. */
int mt6761_wifi_station_bss(struct mt6761_wifi_pdma *p, u8 *seq,
			    const u8 *addr, bool active);

/*
 * Serialize with PDMA service while the host owns AXI. Pass permitted
 * 2.4 GHz channels. Success means queued only. Match EVENT_SCAN_DONE
 * by scan_id, independent of the command sequence.
 */
int mt6761_wifi_passive_scan(struct mt6761_wifi_pdma *p, u8 *seq, u8 scan_id,
			     const u8 *channels, size_t count);

#endif
