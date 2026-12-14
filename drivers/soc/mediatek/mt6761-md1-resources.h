/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2016-2019 MediaTek Inc.
 * Adapted from F21 Pro Linux 4.19 at 032680ae0e12609682d8338738559392d79cbb1b,
 * arch/arm64/boot/dts/mediatek/mt6761.dts and drivers/misc/mediatek/eccci/
 * mt6761/{md_sys1_platform.c,modem_reg_base.h}, hif/ccci_hif_{ccif,cldma}.c.
 */
#ifndef MT6761_MD1_RESOURCES_H
#define MT6761_MD1_RESOURCES_H

#ifdef __KERNEL__
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include "mt6761-ccif-io.h"
#include "mt6761-cldma-io.h"
#include "mt6761-md1-access.h"
#endif

enum mt6761_md1_irq {
	MD1_IRQ_CLDMA,
	MD1_IRQ_CCIF0,
	MD1_IRQ_CCIF1,
	MD1_IRQ_WDT,
	MD1_IRQ_COUNT,
};

static const char * const mt6761_md1_irq_names[] = {
	[MD1_IRQ_CLDMA] = "cldma",
	[MD1_IRQ_CCIF0] = "ccif0",
	[MD1_IRQ_CCIF1] = "ccif1",
	[MD1_IRQ_WDT] = "md-wdt",
};

static const char * const mt6761_md1_clock_names[] = {
	"infra-cldma-bclk", "infra-ccif-ap", "infra-ccif-md",
	"infra-ccif1-ap", "infra-ccif1-md", "infra-ccif2-ap", "infra-ccif2-md",
};

struct mt6761_md1_resources {
	struct device *dev;
	struct mt6761_md1_access access;
	struct mt6761_cldma_io cldma;
	struct mt6761_ccif_io ccif;
	struct regmap *md_ccif;
	struct clk_bulk_data clocks[ARRAY_SIZE(mt6761_md1_clock_names)];
	struct regulator *vmodem;
	struct regulator *vcore;
	int irq[MD1_IRQ_COUNT];
};

/* Debugfs register dumps must never read a powered-down modem window. */
static inline bool mt6761_md1_precious(struct device *dev, unsigned int reg)
{
	(void)dev;
	(void)reg;
	return true;
}

/* Match both the DT name and AP-visible address before claiming the range. */
static inline int mt6761_md1_map(struct platform_device *pdev, struct mt6761_md1_resources *r)
{
	const struct {
		const char *name;
		u32 base;
		u32 size;
		void __iomem **mmio;
		struct regmap **map;
	} ports[] = {
		{ "cldma-ao", 0x10014000, 0x1000, &r->cldma.ao, NULL },
		{ "cldma-pdn", 0x1021b000, 0x1000, &r->cldma.pd, NULL },
		{ "ap-ccif", 0x10209000, 0x1000, NULL, &r->ccif.ap },
		{ "md-ccif", 0x1020a000, 0x1000, NULL, &r->md_ccif },
		{ "md-boot", 0x20000024, 4, NULL, &r->access.boot },
		{ "md-rgu", 0x200f0100, 0x300, NULL, &r->access.rgu },
		{ "md-pll", 0x20140000, 0x1000, NULL, &r->access.pll },
		{ "md-clksw", 0x20150000, 0x1000, NULL, &r->access.sw },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ports); i++) {
		const struct regmap_config cfg = {
			.name = ports[i].name,
			.reg_bits = 32,
			.val_bits = 32,
			.val_format_endian = REGMAP_ENDIAN_LITTLE,
			.reg_stride = 4,
			.max_register = ports[i].size - 4,
			.max_register_is_0 = ports[i].size == 4,
			.cache_type = REGCACHE_NONE,
			.precious_reg = mt6761_md1_precious,
			.use_raw_spinlock = true,
		};
		struct resource *res;
		void __iomem *base;
		struct regmap *map;

		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, ports[i].name);
		if (!res || res->start != ports[i].base || resource_size(res) != ports[i].size)
			return -EINVAL;
		base = devm_ioremap_resource(&pdev->dev, res);
		if (IS_ERR(base))
			return PTR_ERR(base);
		if (ports[i].mmio) {
			*ports[i].mmio = base;
			continue;
		}
		map = devm_regmap_init_mmio(&pdev->dev, base, &cfg);
		if (IS_ERR(map))
			return PTR_ERR(map);
		*ports[i].map = map;
	}
	return 0;
}

/*
 * Use zeroed, device-lifetime storage. Probe failure unwinds through devres.
 * Clock prepare, domain power, regulator votes and IRQ enable belong to start.
 */
static inline int mt6761_md1_get_resources(struct platform_device *pdev,
					  struct mt6761_md1_resources *r)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	unsigned int i, j;
	u32 val;
	int ret;

	if (r->dev)
		return -EBUSY;
	if (of_property_read_u32(np, "mediatek,md_generation", &val) || val != 6293 ||
	    of_property_read_u32(np, "mediatek,mdhif_type", &val) || val != 3 ||
	    of_property_read_u32(np, "mediatek,md_id", &val) || val != 0 ||
	    of_property_read_u32(np, "mediatek,ap_plat_info", &val) || val != 6761)
		return -ENODEV;
	ret = mt6761_md1_map(pdev, r);
	if (ret)
		return ret;
	r->access.infra = syscon_regmap_lookup_by_phandle(np, "mediatek,infracfg");
	if (IS_ERR(r->access.infra))
		return PTR_ERR(r->access.infra);
	r->access.topckgen = syscon_regmap_lookup_by_phandle(np, "mediatek,topckgen");
	if (IS_ERR(r->access.topckgen))
		return PTR_ERR(r->access.topckgen);
	r->access.mixed = syscon_regmap_lookup_by_phandle(np, "mediatek,apmixedsys");
	if (IS_ERR(r->access.mixed))
		return PTR_ERR(r->access.mixed);

	for (i = 0; i < MD1_IRQ_COUNT; i++) {
		ret = platform_get_irq_byname(pdev, mt6761_md1_irq_names[i]);
		if (ret < 0)
			return ret;
		if (!ret)
			return -EINVAL;
		for (j = 0; j < i; j++)
			if (r->irq[j] == ret)
				return -EINVAL;
		r->irq[i] = ret;
	}
	for (i = 0; i < ARRAY_SIZE(r->clocks); i++)
		r->clocks[i].id = mt6761_md1_clock_names[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(r->clocks), r->clocks);
	if (ret)
		return ret;
	/* The optional lookup variant rejects dummy supplies. Both are mandatory. */
	r->vmodem = devm_regulator_get_optional(dev, "vmodem");
	if (IS_ERR(r->vmodem))
		return PTR_ERR(r->vmodem);
	r->vcore = devm_regulator_get_optional(dev, "vcore");
	if (IS_ERR(r->vcore))
		return PTR_ERR(r->vcore);
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(36));
	if (ret)
		return ret;
	r->dev = dev;
	return 0;
}

/* Probe only. Preserve DT trigger types and leave every line disabled. */
static inline int mt6761_md1_request_irqs(struct mt6761_md1_resources *r,
					 const irq_handler_t handlers[MD1_IRQ_COUNT], void *data)
{
	unsigned int i;
	int ret;

	if (!r->dev || !handlers || !data)
		return -EINVAL;
	for (i = 0; i < MD1_IRQ_COUNT; i++)
		if (!handlers[i])
			return -EINVAL;
	for (i = 0; i < MD1_IRQ_COUNT; i++) {
		ret = devm_request_threaded_irq(r->dev, r->irq[i], NULL, handlers[i],
						IRQF_NO_AUTOEN | IRQF_ONESHOT,
						mt6761_md1_irq_names[i], data);
		if (ret)
			return ret;
	}
	return 0;
}
#endif
