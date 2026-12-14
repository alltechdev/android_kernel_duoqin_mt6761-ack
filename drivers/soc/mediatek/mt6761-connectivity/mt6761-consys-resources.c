// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2019 MediaTek Inc.
 * Adapted from F21 4.19 at 032680ae0e12609682d8338738559392d79cbb1b,
 * arch/arm64/boot/dts/mediatek/mt6761.dts and drivers/misc/mediatek/
 * connectivity/wmt/common_main/platform/{mt6761.c,mtk_wcn_consys_hw.c,
 * include/mt6761.h,include/mtk_wcn_consys_hw.h}.
 */
#ifdef __KERNEL__
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>
#endif

#include "mt6761-consys-resources.h"

/* LK preserves the BSP's ten positional entries. RGU, INFRACFG and SPM
 * belong to shared system controllers. Never claim or remap those entries.
 */
enum consys_bank {
	CONN_MCU,
	CONN_RGU,
	CONN_INFRA,
	CONN_SPM,
	CONN_HIF_ON,
	CONN_MISC_OFF,
	CONN_CFG_ON,
	CONN_CIRQ,
	CONN_MISC_ON,
	CONN_HIF_PDMA,
};

static const struct {
	u32 base;
	u32 size;
} banks[] = {
	[CONN_MCU]	= { 0x18002000, 0x1000 },
	[CONN_RGU]	= { 0x10007000, 0x0100 },
	[CONN_INFRA]	= { 0x10001000, 0x1000 },
	[CONN_SPM]	= { 0x10006000, 0x1000 },
	[CONN_HIF_ON]	= { 0x18007000, 0x1000 },
	[CONN_MISC_OFF]	= { 0x180b1000, 0x1000 },
	[CONN_CFG_ON]	= { 0x180a3000, 0x1000 },
	[CONN_CIRQ]	= { 0x180a5000, 0x0800 },
	[CONN_MISC_ON]	= { 0x180c1000, 0x1000 },
	[CONN_HIF_PDMA]	= { 0x18004000, 0x1000 },
};

static int consys_emi(struct device_node *np, struct mt6761_consys_resources *r)
{
	struct device_node *node;
	struct reserved_mem *mem;
	int ret = -EINVAL;

	node = of_parse_phandle(np, "memory-region", 0);
	if (!node)
		return -EINVAL;
	if (!of_device_is_available(node) ||
	    !of_device_is_compatible(node, "mediatek,consys-reserve-memory") ||
	    !of_property_read_bool(node, "no-map") || of_property_read_bool(node, "reusable"))
		goto out;
	mem = of_reserved_mem_lookup(node);
	if (!mem)
		goto out;
	/* Use the resolved allocation, never the size-only DT template. The
	 * 0x380 remap drops 24 low bits. Reserve the F21's own 4 MiB only.
	 */
	if (mem->size != SZ_4M || !IS_ALIGNED(mem->base, SZ_16M) ||
	    mem->base < 0x40000000ULL || mem->base > 0xc0000000ULL - SZ_4M) {
		ret = -ERANGE;
		goto out;
	}
	r->emi_base = mem->base;
	r->emi_size = mem->size;
	ret = 0;
out:
	of_node_put(node);
	return ret;
}

static struct regmap *consys_syscon(struct device_node *np, const char *name,
				    enum consys_bank bank)
{
	struct device_node *node;
	struct resource res;
	int ret;

	node = of_parse_phandle(np, name, 0);
	if (!node)
		return ERR_PTR(-EINVAL);
	ret = of_address_to_resource(node, 0, &res);
	of_node_put(node);
	if (ret)
		return ERR_PTR(ret);
	if (res.start != banks[bank].base || resource_size(&res) < banks[bank].size)
		return ERR_PTR(-EINVAL);
	return syscon_regmap_lookup_by_phandle(np, name);
}

static int consys_domain(struct device *dev)
{
	struct of_phandle_args args;
	struct device_node *child;
	int ret;

	/* Platform probe auto-powers a single domain before our rails.
	 * Only the unbound AFE child may reference it.
	 */
	if (dev->pm_domain || of_property_read_bool(dev->of_node, "power-domains"))
		return -EINVAL;
	child = of_get_child_by_name(dev->of_node, "power-sequencer");
	if (!child)
		return -EINVAL;
	ret = of_parse_phandle_with_args(child, "power-domains", "#power-domain-cells", 0, &args);
	of_node_put(child);
	if (ret)
		return ret;
	if (!of_device_is_compatible(args.np, "mediatek,mt6761-power-controller") ||
	    args.args_count != 1 || args.args[0] != 1)
		ret = -EINVAL;
	of_node_put(args.np);
	return ret;
}

int mt6761_consys_get_resources(struct platform_device *pdev,
				struct mt6761_consys_resources *r)
{
	static const char * const supply[] = {
		[MT6761_VCN18] = "vcn18",
		[MT6761_VCN28] = "vcn28",
		[MT6761_VCN33_BT] = "vcn33-bt",
		[MT6761_VCN33_WIFI] = "vcn33-wifi",
	};
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	unsigned int i;
	int ret;

	if (!of_device_is_compatible(np, "mediatek,mt6761-consys"))
		return -ENODEV;
	for (i = 0; i < ARRAY_SIZE(banks); i++) {
		struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, i);

		if (!res || res->start != banks[i].base || resource_size(res) != banks[i].size)
			return -EINVAL;
	}
	ret = consys_domain(dev);
	if (ret)
		return dev_err_probe(dev, ret, "CONSYS power domain description\n");
	ret = consys_emi(np, r);
	if (ret)
		return dev_err_probe(dev, ret, "CONSYS EMI reservation\n");
	r->infra = consys_syscon(np, "mediatek,infracfg", CONN_INFRA);
	if (IS_ERR(r->infra))
		return dev_err_probe(dev, PTR_ERR(r->infra), "CONSYS infra resource\n");
	r->spm = consys_syscon(np, "mediatek,spm", CONN_SPM);
	if (IS_ERR(r->spm))
		return dev_err_probe(dev, PTR_ERR(r->spm), "CONSYS spm resource\n");
	r->rgu = consys_syscon(np, "mediatek,toprgu", CONN_RGU);
	if (IS_ERR(r->rgu))
		return dev_err_probe(dev, PTR_ERR(r->rgu), "CONSYS rgu resource\n");
	for (i = 0; i < MT6761_VCN_COUNT; i++) {
		r->rails[i] = devm_regulator_get_optional(dev, supply[i]);
		if (IS_ERR(r->rails[i]))
			return dev_err_probe(dev, PTR_ERR(r->rails[i]), "CONSYS %s rail\n",
					     supply[i]);
	}
	r->pmic = regulator_get_regmap(r->rails[MT6761_VCN28]);
	if (IS_ERR_OR_NULL(r->pmic))
		return r->pmic ? PTR_ERR(r->pmic) : -ENODEV;

	r->mcu = devm_platform_ioremap_resource(pdev, CONN_MCU);
	if (IS_ERR(r->mcu))
		return dev_err_probe(dev, PTR_ERR(r->mcu), "CONSYS mcu resource\n");
	r->misc_off = devm_platform_ioremap_resource(pdev, CONN_MISC_OFF);
	if (IS_ERR(r->misc_off))
		return dev_err_probe(dev, PTR_ERR(r->misc_off), "CONSYS misc_off resource\n");
	r->dev = dev;
	return 0;
}

static int consys_check_power(struct mt6761_consys_resources *r)
{
	/* VCN28 is temporarily enabled for efuse even in co-clock mode.
	 * VCN33_WIFI is independent and shared with the IR transmitter.
	 */
	const struct {
		struct regmap *map;
		u32 reg;
		u32 mask;
		u32 expected;
	} checks[] = {
		{ r->rgu, 0x018, BIT(12), BIT(12) },
		{ r->spm, 0x180, BIT(1), BIT(1) },
		{ r->spm, 0x184, BIT(1), BIT(1) },
		/* clk-mt6761-pg.c only polls ACK when isolating. On
		 * release check PROTECTEN, as STA1 can retain bit 18.
		 */
		{ r->infra, 0x220, BIT(13) | BIT(14), 0 },
		{ r->infra, 0x250, BIT(18) | BIT(21), 0 },
	};
	unsigned int i, val;
	int ret;

	for (i = 0; i <= MT6761_VCN33_BT; i++) {
		ret = regulator_is_enabled(r->rails[i]);
		if (ret <= 0) {
			dev_err(r->dev, "CONSYS rail %u status %d\n", i, ret);
			return ret ?: -EHOSTDOWN;
		}
	}
	for (i = 0; i < ARRAY_SIZE(checks); i++) {
		ret = regmap_read(checks[i].map, checks[i].reg, &val);
		if (ret)
			return ret;
		if ((val & checks[i].mask) != checks[i].expected) {
			dev_err(r->dev, "CONSYS power check %#x got %#x expected %#x\n",
				checks[i].reg, val & checks[i].mask, checks[i].expected);
			return -EHOSTDOWN;
		}
	}
	return 0;
}

int mt6761_consys_read_version(struct mt6761_consys_resources *r,
			       struct mt6761_consys_version *version)
{
	unsigned int i;
	int ret;

	ret = pm_runtime_get_if_in_use(r->dev);
	if (ret <= 0) {
		dev_err(r->dev, "CONSYS runtime reference %d\n", ret);
		return ret ?: -EHOSTDOWN;
	}
	for (i = 0; i < 10; i++) {
		ret = consys_check_power(r);
		if (ret)
			break;
		/* MCU_TOP_MISC_OFF_BASE_INDEX + 0x10, not the stale
		 * 0x18070008 address in polling_consys_chipid's comment.
		 */
		if (readl(r->misc_off + 0x10) == 0x10020300) {
			version->ip = 0x10020300;
			version->hw = readl(r->mcu);
			version->rom = readl(r->mcu + 4);
			break;
		}
		ret = -ETIMEDOUT;
		if (i < 9)
			msleep(20);
	}
	pm_runtime_put(r->dev);
	return ret;
}
