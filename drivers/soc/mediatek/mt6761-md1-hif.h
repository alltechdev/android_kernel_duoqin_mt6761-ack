/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 MD6293 host interface lifetime. */
#ifndef MT6761_MD1_HIF_H
#define MT6761_MD1_HIF_H

#ifdef __KERNEL__
#include <linux/mutex.h>
#include "mt6761-md1-power.h"
#endif

/*
 * IRQ callbacks run on a serialized threaded IRQ. Copy packets before
 * returning, queue control work, and never re-enter HIF or power operations
 * from these callbacks. flush joins external users after IRQ shutdown.
 */
struct mt6761_md1_hif_ops {
	void (*ccif)(void *data, u32 pending);
	void (*packet)(void *data, u32 netif, const u8 *payload, u32 bytes);
	void (*fault)(void *data, int line, int error);
	void (*flush)(void *data);
	int (*power_budget)(void *data, bool on);
};

struct mt6761_md1_dma;

struct mt6761_md1_hif {
	struct mutex lock;
	struct mt6761_md1_resources *res;
	struct mt6761_md1_dma *dma;
	const struct mt6761_md1_hif_ops *ops;
	void *data;
	u32 enabled;
	bool running;
	int error;
	struct mt6761_cldma_events events;
};

extern const struct mt6761_md1_power_ops mt6761_md1_hif_power_ops;

int mt6761_md1_hif_bind(struct mt6761_md1_hif *h, struct mt6761_md1_resources *res,
			const struct mt6761_md1_hif_ops *ops, void *data);
int mt6761_md1_hif_quiesce_dma(struct mt6761_md1_hif *h);
bool mt6761_md1_hif_ready(struct mt6761_md1_hif *h);

/* Sleepable sender. Supply the CCMNI payload without the CCCI header. */
int mt6761_md1_hif_tx(struct mt6761_md1_hif *h, u32 q, u32 netif, bool uid_mark,
		      const u8 *payload, u32 bytes);
#endif
