// SPDX-License-Identifier: GPL-2.0-only
/* Copyright 2026 alltechdev. MediaTek MT6761 ULPOSC1 root clock. */
#include <linux/clk-provider.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include "mt6761-ulposc.h"

struct mt6761_ulposc {
	struct clk_hw hw;
	struct mt6761_osc osc;
	struct device *dev;
	unsigned long rate;
};

#define to_ulposc(_hw) container_of(_hw, struct mt6761_ulposc, hw)

static int mt6761_ulposc_prepare(struct clk_hw *hw)
{
	return mt6761_osc_get(&to_ulposc(hw)->osc);
}

static void mt6761_ulposc_unprepare(struct clk_hw *hw)
{
	struct mt6761_ulposc *clk = to_ulposc(hw);
	int ret;

	ret = mt6761_osc_put(&clk->osc);
	if (ret)
		dev_err_ratelimited(clk->dev, "ULPOSC1 release failed (%d)\n", ret);
}

static unsigned long mt6761_ulposc_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	/* CCF caches the root and its fixed factor descendants. Never run a
	 * measurement in recalc_rate, which may run before the first prepare.
	 */
	return to_ulposc(hw)->rate;
}

static const struct clk_ops mt6761_ulposc_ops = {
	.prepare = mt6761_ulposc_prepare,
	.unprepare = mt6761_ulposc_unprepare,
	.recalc_rate = mt6761_ulposc_rate,
};

static int mt6761_ulposc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_init_data init = {
		.name = "ulposc1",
		.ops = &mt6761_ulposc_ops,
	};
	struct mt6761_ulposc *clk;
	int ret, release;

	if (!dev->parent || !of_device_is_compatible(dev->parent->of_node,
						     "mediatek,mt6761-scpsys"))
		return -ENODEV;
	clk = devm_kzalloc(dev, sizeof(*clk), GFP_KERNEL);
	if (!clk)
		return -ENOMEM;
	clk->dev = dev;
	clk->osc.spm = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(clk->osc.spm))
		return dev_err_probe(dev, PTR_ERR(clk->osc.spm), "missing SPM\n");
	clk->osc.top = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,topckgen");
	if (IS_ERR(clk->osc.top))
		return dev_err_probe(dev, PTR_ERR(clk->osc.top), "missing TOPCKGEN\n");

	ret = mt6761_osc_get(&clk->osc);
	if (ret)
		return dev_err_probe(dev, ret, "cannot start ULPOSC1\n");
	ret = mt6761_osc_measure(clk->osc.top, &clk->rate);
	release = mt6761_osc_put(&clk->osc);
	if (release)
		return dev_err_probe(dev, release, "cannot restore SPM oscillator state\n");
	if (ret)
		return dev_err_probe(dev, ret, "cannot measure ULPOSC1\n");
	clk->hw.init = &init;
	ret = devm_clk_hw_register(dev, &clk->hw);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register ULPOSC1\n");
	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &clk->hw);
}

static const struct of_device_id mt6761_ulposc_match[] = {
	{ .compatible = "mediatek,mt6761-ulposc" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6761_ulposc_match);

static struct platform_driver mt6761_ulposc_driver = {
	.probe = mt6761_ulposc_probe,
	.driver = {
		.name = "mt6761-ulposc",
		.of_match_table = mt6761_ulposc_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6761_ulposc_driver);

MODULE_DESCRIPTION("MediaTek MT6761 SPM ultra-low-power oscillator");
MODULE_LICENSE("GPL");
