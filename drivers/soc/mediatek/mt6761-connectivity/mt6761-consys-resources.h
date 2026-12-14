/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_CONSYS_RESOURCES_H
#define MT6761_CONSYS_RESOURCES_H

#ifdef __KERNEL__
#include <linux/types.h>
#endif

struct device;
struct platform_device;
struct regmap;
struct regulator;

enum mt6761_consys_rail {
	MT6761_VCN18,
	MT6761_VCN28,
	MT6761_VCN33_BT,
	MT6761_VCN33_WIFI,
	MT6761_VCN_COUNT
};

struct mt6761_consys_resources {
	struct device *dev;
	struct regmap *infra;
	struct regmap *spm;
	struct regmap *rgu;
	struct regmap *pmic;
	struct regulator *rails[MT6761_VCN_COUNT];
	void __iomem *mcu;
	void __iomem *misc_off;
	phys_addr_t emi_base;
	size_t emi_size;
	bool emi_lock_requested;
};

struct mt6761_consys_version {
	u32 ip;
	u16 hw;
	u16 rom;
};

/* Probe-time acquisition only. No rail changes, reset writes or EMI mapping. */
int mt6761_consys_get_resources(struct platform_device *pdev,
				struct mt6761_consys_resources *r);

/*
 * Call while holding the power sequence lock and runtime PM reference,
 * after pinmux, XO_WCN and initial rail votes, CPU reset assertion and
 * CONN domain power-up. The BSP waits 10 us before checking the IP.
 */
int mt6761_consys_read_version(struct mt6761_consys_resources *r,
			       struct mt6761_consys_version *version);
#endif
