// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 DVFSRC VCORE performance domain
 * Based on the MediaTek DVFSRC, SPM and DRAMC drivers.
 * Copyright (c) 2019 MediaTek Inc.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/log2.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

#include "mt6761-dvfsrc.h"

#define DVFSRC_BASIC_CONTROL	0x000
#define DVFSRC_ENABLE		BIT(0)
#define DRAMC_SHUFFLE		0x0e4
#define DRAMC_SHUFFLE_MASK	GENMASK(2, 1)
#define DDRPHY_PLL_SELECT	0x510
#define DDRPHY_PLL_INDEX	BIT(31)
#define DDRPHY_CLK_DIV		0xd18
#define DDRPHY_PLL1_PCW		0xd94
#define DDRPHY_PLL0_PCW		0xd9c
#define DDRPHY_PLL1_DIV		0xda0
#define DDRPHY_PLL0_DIV		0xda8

#define MT6761_SPM_ARGS		MTK_SIP_SMC_CMD(0x22a)
#define MT6761_SPMFW_LP3_1CH	2
#define MT6761_VCORE_GEARS	4

enum mt6761_vcorefs_cmd {
	VCOREFS_INIT = 0,
	VCOREFS_KICK = 1,
	VCOREFS_GET_OPP_TYPE = 2,
	VCOREFS_GET_FW_TYPE = 3,
	VCOREFS_GET_VCORE_UV = 4,
	VCOREFS_SET_FREQ = 16,
};

struct mt6761_dvfsrc {
	struct generic_pm_domain pd;
	struct device *dev;
	void __iomem *base;
};

static int mt6761_sip(u32 service, u32 cmd, u32 arg, u32 value, u32 *reply)
{
	struct arm_smccc_res res;

	arm_smccc_smc(service, cmd, arg, value, 0, 0, 0, 0, &res);
	switch ((int)res.a0) {
	case SIP_SVC_E_SUCCESS:
		if (reply) {
			if (res.a1 > U32_MAX)
				return -ERANGE;
			*reply = res.a1;
		}
		return 0;
	case SIP_SVC_E_NOT_SUPPORTED:
		return -EOPNOTSUPP;
	case SIP_SVC_E_INVALID_PARAMS:
		return -EINVAL;
	case SIP_SVC_E_INVALID_RANGE:
		return -ERANGE;
	case SIP_SVC_E_PERMISSION_DENIED:
		return -EACCES;
	default:
		return -EIO;
	}
}

static int mt6761_vcorefs(u32 cmd, u32 arg, u32 value, u32 *reply)
{
	return mt6761_sip(MTK_SIP_DVFSRC_VCOREFS_CONTROL, cmd, arg, value, reply);
}

/* LK supplies these values on the legacy EMI and DRAMC nodes. */
static int mt6761_lp3_config(u32 *slow_rate)
{
	struct device_node *np;
	u32 type, channels, lp3_1333;
	int ret;

	np = of_find_compatible_node(NULL, NULL, "mediatek,emi");
	if (!np)
		return -ENODEV;
	ret = of_property_read_u32(np, "emi_info,dram_type", &type);
	if (!ret)
		ret = of_property_read_u32(np, "emi_info,ch_num", &channels);
	of_node_put(np);
	if (ret)
		return ret;
	if ((type & 0xf) != 1 || channels != 1)
		return -ENODEV;

	np = of_find_compatible_node(NULL, NULL, "mediatek,dramc");
	if (!np)
		return -ENODEV;
	ret = of_property_read_u32(np, "enable_lp3_1333", &lp3_1333);
	of_node_put(np);
	if (ret)
		return ret;
	if (lp3_1333 > 1)
		return -EINVAL;
	*slow_rate = lp3_1333 ? 1333 : 1466;
	return 0;
}

/* Only shuffle zero describes the maximum LPDDR3 rate at handoff. */
static int mt6761_lp3_rate(void __iomem *dramc, void __iomem *phy, u32 *rate)
{
	u32 pll, div, pcw, pre, post, ckdiv4;

	if (readl(dramc + DRAMC_SHUFFLE) & DRAMC_SHUFFLE_MASK)
		return -EBUSY;
	pll = readl(phy + DDRPHY_PLL_SELECT) & DDRPHY_PLL_INDEX;
	pcw = readl(phy + (pll ? DDRPHY_PLL1_PCW : DDRPHY_PLL0_PCW)) >> 24;
	div = readl(phy + (pll ? DDRPHY_PLL1_DIV : DDRPHY_PLL0_DIV));
	pre = FIELD_GET(GENMASK(19, 18), div);
	post = FIELD_GET(GENMASK(2, 0), div);
	ckdiv4 = FIELD_GET(BIT(27), readl(phy + DDRPHY_CLK_DIV));
	if ((readl(phy + DDRPHY_PLL_SELECT) & DDRPHY_PLL_INDEX) != pll ||
	    (readl(dramc + DRAMC_SHUFFLE) & DRAMC_SHUFFLE_MASK))
		return -EBUSY;

	/* MediaTek rounds the truncated PCW result to the DRAM speed bin. */
	switch (((52 >> pre) * pcw) >> (post + ckdiv4)) {
	case 1859:
		*rate = 1866;
		break;
	case 1599:
		*rate = 1600;
		break;
	case 1534:
		*rate = 1534;
		break;
	default:
		return -ERANGE;
	}
	return 0;
}

struct mt6761_vote_status {
	u32 level;
	bool idle_seen;
};

static int mt6761_wait_level(void __iomem *base, u32 gear,
			     struct mt6761_vote_status *status)
{
	u32 level;
	int ret;

	/* Match the MT6761 4.19 driver's 1 us sampling interval. Sleeping
	 * between reads can miss an idle window during rapid vote changes.
	 */
	udelay(1);
	ret = readl_poll_timeout_atomic(base + MT6761_DVFSRC_LEVEL, level,
					!(level & 0xffff), 1, 1000);
	if (status)
		status->idle_seen = !ret;
	if (!ret) {
		udelay(1);
		ret = readl_poll_timeout_atomic(base + MT6761_DVFSRC_LEVEL, level,
						mt6761_vcore_ready(level, gear), 1, 1000);
	}
	if (status)
		status->level = level;
	return ret;
}

static int mt6761_vote(void __iomem *base, u32 gear, struct mt6761_vote_status *status)
{
	void __iomem *req = base + MT6761_DVFSRC_SW_REQ;
	u32 request;
	int ret;

	ret = mt6761_vcore_request(readl(req), gear, &request);
	if (ret)
		return ret;
	writel(request, req);
	if (FIELD_GET(MT6761_VCORE_MASK, readl(req)) != gear)
		return -EIO;
	return mt6761_wait_level(base, gear, status);
}

/* genpd serializes updates and supplies the highest outstanding vote. */
static int mt6761_set_performance_state(struct generic_pm_domain *pd,
					unsigned int state)
{
	struct mt6761_dvfsrc *d = container_of(pd, struct mt6761_dvfsrc, pd);
	struct mt6761_vote_status status = {};
	u32 previous;
	int ret;

	if (state > MT6761_VCORE_GEARS)
		return -EINVAL;
	if (!(readl(d->base + DVFSRC_BASIC_CONTROL) & DVFSRC_ENABLE))
		return -EIO;

	previous = FIELD_GET(MT6761_VCORE_MASK, readl(d->base + MT6761_DVFSRC_SW_REQ));
	/* State zero releases the floor. State one is the lowest gear. */
	ret = mt6761_vote(d->base, state ? state - 1 : 0, &status);
	if (ret && mt6761_vote(d->base, previous, NULL))
		dev_err(d->dev, "Failed to restore VCORE gear %u\n", previous);
	/* Report the original sample only after attempting rollback. */
	if (ret == -ETIMEDOUT)
		dev_err_ratelimited(d->dev,
				    "VCORE state %u from gear %u timed out waiting for %s, level %#x\n",
				    state, previous, status.idle_seen ? "voltage" : "idle",
				    status.level);
	return ret;
}

static int mt6761_init_controller(void __iomem *base, const u32 *rates)
{
	const struct mt6761_setting *table;
	u32 fw, type, uv, previous_uv = 0;
	int count, ret, i;

	for (i = 0; i < 3; i++) {
		ret = mt6761_vcorefs(VCOREFS_SET_FREQ, i, rates[i], NULL);
		if (ret)
			return ret;
	}
	ret = mt6761_sip(MT6761_SPM_ARGS, 0, MT6761_SPMFW_LP3_1CH, 0, NULL);
	if (ret)
		return ret;
	ret = mt6761_vcorefs(VCOREFS_GET_FW_TYPE, 0, 0, &fw);
	if (ret)
		return ret;
	if (fw != MT6761_SPMFW_LP3_1CH)
		return -ENODEV;
	count = mt6761_settings(fw, &table);
	if (count < 0)
		return count;
	ret = mt6761_vcorefs(VCOREFS_INIT, 0, 0, NULL);
	if (ret)
		return ret;
	for (i = 0; i < count; i++)
		writel(table[i].value, base + table[i].offset);

	if (!(readl(base + DVFSRC_BASIC_CONTROL) & DVFSRC_ENABLE))
		return -EIO;
	for (i = 0; i < MT6761_VCORE_GEARS; i++) {
		ret = mt6761_vcorefs(VCOREFS_GET_VCORE_UV, i, 0, &uv);
		if (ret)
			return ret;
		if (!uv || uv < previous_uv)
			return -ERANGE;
		previous_uv = uv;
	}
	ret = mt6761_vcorefs(VCOREFS_GET_OPP_TYPE, 0, 0, &type);
	if (ret)
		return ret;
	if (type)
		return -EINVAL;
	ret = mt6761_vcorefs(VCOREFS_GET_FW_TYPE, 0, 0, &fw);
	if (ret)
		return ret;
	if (fw != MT6761_SPMFW_LP3_1CH)
		return -ENODEV;
	ret = mt6761_vcorefs(VCOREFS_KICK, 0, 0, NULL);
	if (ret)
		return ret;
	return mt6761_wait_level(base, FIELD_GET(MT6761_VCORE_MASK,
						 readl(base + MT6761_DVFSRC_SW_REQ)), NULL);
}

static void __iomem *mt6761_map(struct platform_device *pdev, const char *name,
				resource_size_t size)
{
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res || resource_size(res) < size)
		return IOMEM_ERR_PTR(-EINVAL);
	return devm_ioremap_resource(&pdev->dev, res);
}

static int mt6761_dvfsrc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6761_dvfsrc *d;
	void __iomem *dramc, *phy;
	u32 rates[3] = { 0, 1534, 0 };
	int ret;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = dev;
	d->base = mt6761_map(pdev, "dvfsrc", 0x608);
	if (IS_ERR(d->base))
		return PTR_ERR(d->base);
	dramc = mt6761_map(pdev, "dramc", DRAMC_SHUFFLE + 4);
	if (IS_ERR(dramc))
		return PTR_ERR(dramc);
	phy = mt6761_map(pdev, "ddrphy", DDRPHY_PLL0_DIV + 4);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	ret = mt6761_lp3_config(&rates[2]);
	if (ret)
		return dev_err_probe(dev, ret, "Invalid LPDDR3 handoff\n");
	ret = mt6761_lp3_rate(dramc, phy, &rates[0]);
	if (ret)
		return dev_err_probe(dev, ret, "Invalid LPDDR3 boot clock\n");
	ret = mt6761_init_controller(d->base, rates);
	if (ret)
		return dev_err_probe(dev, ret, "DVFSRC initialization failed\n");

	d->pd.name = "mt6761-vcore";
	d->pd.flags = GENPD_FLAG_ALWAYS_ON | GENPD_FLAG_OPP_TABLE_FW;
	d->pd.set_performance_state = mt6761_set_performance_state;
	ret = pm_genpd_init(&d->pd, NULL, false);
	if (ret)
		return ret;
	ret = of_genpd_add_provider_simple(dev->of_node, &d->pd);
	if (ret)
		pm_genpd_remove(&d->pd);
	return ret;
}

static const struct of_device_id mt6761_dvfsrc_match[] = {
	{ .compatible = "mediatek,mt6761-dvfsrc" },
	{}
};

static struct platform_driver mt6761_dvfsrc_driver = {
	.probe = mt6761_dvfsrc_probe,
	.driver = {
		.name = "mt6761-dvfsrc",
		.of_match_table = mt6761_dvfsrc_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6761_dvfsrc_driver);
