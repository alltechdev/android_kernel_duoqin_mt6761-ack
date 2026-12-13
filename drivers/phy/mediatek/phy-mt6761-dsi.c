// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 MIPI D-PHY, adapted from the MediaTek BSP DSI analog sequence.
 * Register definitions/sequence: Copyright (c) 2019 MediaTek Inc.
 * ACK PHY/clock framework comparator: Copyright (c) 2015 MediaTek Inc.
 * No calibration or firmware data is embedded in this driver.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include "phy-mt6761-dsi.h"

#define DSI_REF_HZ 26000000UL
#define DSI_MIN_HZ 125000000UL
#define DSI_MAX_HZ 2500000000UL
#define DSI_LANE_CON 0x00c
#define DSI_PLL_PWR 0x028
#define DSI_PLL_PCW 0x02c
#define DSI_PLL_CON1 0x030
#define DSI_PLL_CON2 0x034
#define DSI_PLL_CON3 0x038
#define DSI_PLL_CON4 0x03c
#define DSI_ANA_CON 0x060
#define DSI_PLL_EN BIT(4)
#define DSI_PLL_POSDIV GENMASK(10, 8)
#define DSI_PCW_CHG BIT(0)
#define DSI_SSC_PRD GENMASK(31, 16)
#define DSI_SSC_EN BIT(1)
#define DSI_SSC_PH_INIT BIT(0)
#define DSI_ANA_CK_EN BIT(8)
#define DSI_CAL_WORDS 60

struct mt6761_dsi_plan {
	u32 pcw;
	u8 posdiv;
	u8 ratio;
	unsigned long rate;
	unsigned long requested_rate;
};

struct mt6761_dsi {
	struct device *dev;
	void __iomem *regs;
	struct clk *ref;
	struct clk_hw pll;
	struct mutex lock;
	struct mt6761_dsi_plan plan;
	u32 calibration[DSI_CAL_WORDS];
	bool calibration_saved;
	bool prepared;
	bool idle;
	bool ssc_disabled;
	u8 ssc_percent;
};

static int mt6761_dsi_plan(unsigned long rate, struct mt6761_dsi_plan *plan)
{
	u64 denominator, actual;

	if (rate < DSI_MIN_HZ || rate > DSI_MAX_HZ)
		return -EINVAL;
	if (rate >= 2000000000UL)
		plan->posdiv = 0;
	else if (rate >= 1000000000UL)
		plan->posdiv = 1;
	else if (rate >= 500000000UL)
		plan->posdiv = 2;
	else if (rate > 250000000UL)
		plan->posdiv = 3;
	else
		plan->posdiv = 4;
	plan->ratio = 1U << plan->posdiv;
	plan->requested_rate = rate;
	plan->pcw = div_u64(((u64)rate * plan->ratio) << 24, DSI_REF_HZ);
	denominator = (u64)plan->ratio << 24;
	actual = (u64)plan->pcw * DSI_REF_HZ;
	/* Integer-Hz ceiling of the actual fraction; error is strictly <1Hz. */
	plan->rate = DIV_ROUND_UP_ULL(actual, denominator);
	return 0;
}

static void mt6761_dsi_update(struct mt6761_dsi *dsi, unsigned int reg,
			      u32 mask, u32 value)
{
	u32 old = readl(dsi->regs + reg);

	writel((old & ~mask) | (value & mask), dsi->regs + reg);
}

static unsigned int mt6761_dsi_cal_offset(unsigned int index)
{
	unsigned int lane = index / 12, word = index % 12;

	/* Preserve all five P/N code bits plus both DEM words per physical lane. */
	return 0x100 * (lane + 1) + (word < 10 ? word * 4 : 0xc8 + (word - 10) * 4);
}

static void mt6761_dsi_save_calibration(struct mt6761_dsi *dsi)
{
	unsigned int i;

	if (dsi->calibration_saved)
		return;
	for (i = 0; i < DSI_CAL_WORDS; i++)
		dsi->calibration[i] = readl(dsi->regs + mt6761_dsi_cal_offset(i));
	dsi->calibration_saved = true;
}

static void mt6761_dsi_restore_calibration(struct mt6761_dsi *dsi)
{
	unsigned int i;

	for (i = 0; i < DSI_CAL_WORDS; i++)
		writel(dsi->calibration[i], dsi->regs + mt6761_dsi_cal_offset(i));
}

static void mt6761_dsi_program_rate(struct mt6761_dsi *dsi,
				    const struct mt6761_dsi_plan *plan, bool hopping)
{
	writel(plan->pcw, dsi->regs + DSI_PLL_PCW);
	mt6761_dsi_update(dsi, DSI_PLL_CON1, DSI_PLL_POSDIV,
			   FIELD_PREP(DSI_PLL_POSDIV, plan->posdiv));
	if (hopping) {
		u32 value = readl(dsi->regs + DSI_PLL_CON1);

		/* Stock live hopping toggles PCW_CHG and leaves SSC delta unchanged. */
		writel(value ^ DSI_PCW_CHG, dsi->regs + DSI_PLL_CON1);
	}
}

static void mt6761_dsi_program_ssc(struct mt6761_dsi *dsi)
{
	u32 delta;
	u64 numerator;

	if (!dsi->ssc_disabled) {
		mt6761_dsi_update(dsi, DSI_PLL_CON2, DSI_SSC_PH_INIT, DSI_SSC_PH_INIT);
		mt6761_dsi_update(dsi, DSI_PLL_CON2, DSI_SSC_PRD,
				   FIELD_PREP(DSI_SSC_PRD, 0x1b1));
		/* Preserve BSP whole-Mbit/s division and rounding for SSC. */
		numerator = (u64)dsi->ssc_percent * (dsi->plan.requested_rate / 2000000) *
			    dsi->plan.ratio * 262144 + 281664;
		delta = div_u64(numerator, 563329);
		mt6761_dsi_update(dsi, DSI_PLL_CON3, GENMASK(31, 16), delta << 16);
		mt6761_dsi_update(dsi, DSI_PLL_CON3, GENMASK(15, 0), delta);
	}
	mt6761_dsi_update(dsi, DSI_PLL_CON2, DSI_SSC_EN,
			   dsi->ssc_disabled ? 0 : DSI_SSC_EN);
}

static void mt6761_dsi_analog_on(struct mt6761_dsi *dsi)
{
	static const unsigned int lanes[] = { 0x200, 0x400, 0x100, 0x500, 0x300 };
	unsigned int i;

	mt6761_dsi_save_calibration(dsi);
	mt6761_dsi_update(dsi, 0x328, BIT(0), BIT(0));
	mt6761_dsi_restore_calibration(dsi);
	writel(0x00ff12e0, dsi->regs + DSI_PLL_CON4);
	writel(0x3fff0180, dsi->regs + DSI_LANE_CON);
	udelay(500);
	writel(0x3fff0080, dsi->regs + DSI_LANE_CON);
	if (!dsi->idle)
		for (i = 0; i < ARRAY_SIZE(lanes); i++)
			mt6761_dsi_update(dsi, lanes[i] + 0x44, BIT(0), 0);
	mt6761_dsi_update(dsi, DSI_PLL_PWR, BIT(0), BIT(0));
	udelay(2);
	mt6761_dsi_update(dsi, DSI_PLL_PWR, BIT(1), 0);
	mt6761_dsi_program_rate(dsi, &dsi->plan, false);
	mt6761_dsi_program_ssc(dsi);
	mt6761_dsi_update(dsi, DSI_PLL_CON1, DSI_PLL_EN, DSI_PLL_EN);
	udelay(50);
	mt6761_dsi_update(dsi, DSI_ANA_CON, DSI_ANA_CK_EN, DSI_ANA_CK_EN);
}

static void mt6761_dsi_analog_off(struct mt6761_dsi *dsi)
{
	static const unsigned int lanes[] = { 0x200, 0x400, 0x100, 0x500, 0x300 };
	unsigned int lane, reg;

	mt6761_dsi_update(dsi, DSI_PLL_CON1, DSI_PLL_EN, 0);
	mt6761_dsi_update(dsi, DSI_ANA_CON, DSI_ANA_CK_EN, 0);
	mt6761_dsi_update(dsi, DSI_PLL_PWR, BIT(1), BIT(1));
	mt6761_dsi_update(dsi, DSI_PLL_PWR, BIT(0), 0);
	if (!dsi->idle) {
		/* Stock full power-off drives LP00 before tying lanes low. */
		for (lane = 0x100; lane <= 0x500; lane += 0x100)
			for (reg = 0x48; reg <= 0x54; reg += 4)
				mt6761_dsi_update(dsi, lane + reg, BIT(0), 0);
		for (lane = 0; lane < ARRAY_SIZE(lanes); lane++)
			mt6761_dsi_update(dsi, lanes[lane] + 0x44, BIT(0), BIT(0));
	}
	writel(0x3fff0180, dsi->regs + DSI_LANE_CON);
	if (!dsi->idle)
		writel(0x3fff0100, dsi->regs + DSI_LANE_CON);
}

static int mt6761_dsi_pll_prepare(struct clk_hw *hw)
{
	struct mt6761_dsi *dsi = container_of(hw, struct mt6761_dsi, pll);
	int ret;

	/* Hold the ref gate even during .prepare, before CCF's .enable phase. */
	ret = clk_prepare_enable(dsi->ref);
	if (ret)
		return ret;
	mutex_lock(&dsi->lock);
	if (!dsi->plan.rate || clk_get_rate(dsi->ref) != DSI_REF_HZ) {
		ret = -EINVAL;
		goto unlock;
	}
	mt6761_dsi_analog_on(dsi);
	dsi->prepared = true;
unlock:
	mutex_unlock(&dsi->lock);
	if (ret)
		clk_disable_unprepare(dsi->ref);
	return ret;
}

static void mt6761_dsi_pll_unprepare(struct clk_hw *hw)
{
	struct mt6761_dsi *dsi = container_of(hw, struct mt6761_dsi, pll);

	mutex_lock(&dsi->lock);
	mt6761_dsi_analog_off(dsi);
	dsi->prepared = false;
	mutex_unlock(&dsi->lock);
	clk_disable_unprepare(dsi->ref);
}

static int mt6761_dsi_pll_set_rate(struct clk_hw *hw, unsigned long rate,
				   unsigned long parent_rate)
{
	struct mt6761_dsi *dsi = container_of(hw, struct mt6761_dsi, pll);
	struct mt6761_dsi_plan plan;
	int ret;

	if (parent_rate != DSI_REF_HZ)
		return -EINVAL;
	ret = mt6761_dsi_plan(rate, &plan);
	if (ret)
		return ret;
	mutex_lock(&dsi->lock);
	if (dsi->prepared)
		mt6761_dsi_program_rate(dsi, &plan, true);
	dsi->plan = plan;
	mutex_unlock(&dsi->lock);
	return 0;
}

static long mt6761_dsi_pll_round_rate(struct clk_hw *hw, unsigned long rate,
				     unsigned long *parent_rate)
{
	if (*parent_rate != DSI_REF_HZ)
		return -EINVAL;
	/* Keep nominal divider boundary requests intact; recalc reports fraction. */
	return clamp_val(rate, DSI_MIN_HZ, DSI_MAX_HZ);
}

static unsigned long mt6761_dsi_pll_recalc_rate(struct clk_hw *hw,
					      unsigned long parent_rate)
{
	struct mt6761_dsi *dsi = container_of(hw, struct mt6761_dsi, pll);

	return READ_ONCE(dsi->plan.rate);
}

static const struct clk_ops mt6761_dsi_clk_ops = {
	.prepare = mt6761_dsi_pll_prepare,
	.unprepare = mt6761_dsi_pll_unprepare,
	.set_rate = mt6761_dsi_pll_set_rate,
	.round_rate = mt6761_dsi_pll_round_rate,
	.recalc_rate = mt6761_dsi_pll_recalc_rate,
};

static int mt6761_dsi_power_on(struct phy *phy)
{
	struct mt6761_dsi *dsi = phy_get_drvdata(phy);

	return clk_prepare_enable(dsi->pll.clk);
}

static int mt6761_dsi_power_off(struct phy *phy)
{
	struct mt6761_dsi *dsi = phy_get_drvdata(phy);

	clk_disable_unprepare(dsi->pll.clk);
	return 0;
}

static int mt6761_dsi_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	struct mt6761_dsi *dsi = phy_get_drvdata(phy);

	if (mode != PHY_MODE_MIPI_DPHY ||
	    (submode != MT6761_DSI_PHY_FULL_OFF && submode != MT6761_DSI_PHY_IDLE))
		return -EINVAL;
	mutex_lock(&dsi->lock);
	dsi->idle = submode == MT6761_DSI_PHY_IDLE;
	mutex_unlock(&dsi->lock);
	return 0;
}

static const struct phy_ops mt6761_dsi_phy_ops = {
	.power_on = mt6761_dsi_power_on,
	.power_off = mt6761_dsi_power_off,
	.set_mode = mt6761_dsi_set_mode,
	.owner = THIS_MODULE,
};

static int mt6761_dsi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6761_dsi *dsi;
	struct phy *phy;
	struct phy_provider *provider;
	struct clk_init_data init = { .ops = &mt6761_dsi_clk_ops, .num_parents = 1 };
	struct clk_parent_data parent = {};
	u32 percent = 2;
	int ret;

	dsi = devm_kzalloc(dev, sizeof(*dsi), GFP_KERNEL);
	if (!dsi)
		return -ENOMEM;
	dsi->dev = dev;
	mutex_init(&dsi->lock);
	dsi->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dsi->regs))
		return PTR_ERR(dsi->regs);
	dsi->ref = devm_clk_get(dev, "ref");
	if (IS_ERR(dsi->ref))
		return dev_err_probe(dev, PTR_ERR(dsi->ref), "reference clock unavailable\n");
	dsi->ssc_disabled = of_property_read_bool(dev->of_node, "mediatek,ssc-disable");
	if (of_property_present(dev->of_node, "mediatek,ssc-range-percent")) {
		if (of_property_count_u32_elems(dev->of_node, "mediatek,ssc-range-percent") != 1 ||
		    of_property_read_u32(dev->of_node, "mediatek,ssc-range-percent", &percent) ||
		    !percent || percent > 8)
			return -EINVAL;
	}
	dsi->ssc_percent = percent;
	if (of_property_count_strings(dev->of_node, "clock-output-names") != 1 ||
	    of_property_read_string(dev->of_node, "clock-output-names", &init.name))
		return -EINVAL;
	parent.hw = __clk_get_hw(dsi->ref);
	init.parent_data = &parent;
	dsi->pll.init = &init;
	ret = devm_clk_hw_register(dev, &dsi->pll);
	if (ret)
		return ret;
	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &dsi->pll);
	if (ret)
		return ret;
	phy = devm_phy_create(dev, NULL, &mt6761_dsi_phy_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	phy_set_drvdata(phy, dsi);
	platform_set_drvdata(pdev, dsi);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id mt6761_dsi_matches[] = {
	{ .compatible = "mediatek,mt6761-mipi-tx" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6761_dsi_matches);

static struct platform_driver mt6761_dsi_driver = {
	.probe = mt6761_dsi_probe,
	.driver = {
		.name = "mt6761-dsi-phy",
		.of_match_table = mt6761_dsi_matches,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mt6761_dsi_driver);
MODULE_DESCRIPTION("MediaTek MT6761 DSI D-PHY and PLL");
MODULE_LICENSE("GPL");
