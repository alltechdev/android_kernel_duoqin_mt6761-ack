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

#endif
