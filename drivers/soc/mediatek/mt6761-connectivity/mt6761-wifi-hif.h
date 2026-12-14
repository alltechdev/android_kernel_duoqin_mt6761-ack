/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_WIFI_HIF_H
#define MT6761_WIFI_HIF_H

#ifdef __KERNEL__
#include <linux/interrupt.h>
#include <linux/types.h>
#endif

struct mt6761_consys_power;
struct platform_device;

enum mt6761_wifi_bank {
	WIFI_PDMA,
	WIFI_DMASHDL,
	WIFI_HOST_CSR,
	WIFI_PLE,
	WIFI_PSE,
	WIFI_PP,
	WIFI_PHY,
	WIFI_LMAC,
	WIFI_WTBL,
	WIFI_RAM,
	WIFI_MAILBOX,
	WIFI_ON,
	WIFI_BANKS
};

struct mt6761_wifi_hif {
	struct device *dev;
	const struct mt6761_consys_power *power;
	void __iomem *bank[WIFI_BANKS];
	void *pool[2];
	dma_addr_t dma[2];
	size_t used;
	int irq;
	void *cookie;
	bool fault;
	bool driver_owned;
};

/* Probe with a zeroed object. No power changes, IRQ registration or MMIO. */
int mt6761_wifi_hif_get(struct platform_device *pdev, struct mt6761_wifi_hif *h);
int mt6761_wifi_hif_alloc(struct mt6761_wifi_hif *h, size_t len, void **cpu, dma_addr_t *dma);

/*
 * WMT owns the power lock and serializes all access. Start only after RF
 * calibration and EMI protection. Stop PDMA and synchronize IRQ
 * before dropping the WMT vote or invalidating the CONSYS pointer.
 */
int mt6761_wifi_hif_start(struct mt6761_wifi_hif *h, const struct mt6761_consys_power *power);
int mt6761_wifi_hif_stop(struct mt6761_wifi_hif *h);
int mt6761_wifi_hif_request_irq(struct mt6761_wifi_hif *h, irq_handler_t handler, void *cookie);
int mt6761_wifi_hif_free_irq(struct mt6761_wifi_hif *h);
int mt6761_wifi_hif_own(struct mt6761_wifi_hif *h, bool driver);
int mt6761_wifi_hif_read(struct mt6761_wifi_hif *h, u32 reg, u32 *val);
int mt6761_wifi_hif_write(struct mt6761_wifi_hif *h, u32 reg, u32 val);

#endif
