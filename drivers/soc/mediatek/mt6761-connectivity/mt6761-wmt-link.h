/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_WMT_LINK_H
#define MT6761_WMT_LINK_H

#include "mt6761-btif-platform.h"
#include "mt6761-consys-power.h"

/*
 * Lifecycle calls are serialized outside transport workers. The caller owns
 * the BTIF supplier device link and keeps the upper callbacks valid until
 * stop succeeds. A failed unwind must be retried before dropping resources.
 */
struct mt6761_wmt_link {
	struct mt6761_consys_power power;
	struct mt6761_wmt_session session;
	struct mt6761_btif_port *port;
	struct mt6761_stp_transport *transport;
	struct mt6761_stp_client upper;
	bool negotiated;
	int unwind_error;
};

int mt6761_wmt_link_start(struct mt6761_wmt_link *w, struct mt6761_btif_port *port,
			   const struct mt6761_stp_client *upper, bool dma);
int mt6761_wmt_link_stop(struct mt6761_wmt_link *w);

#endif
