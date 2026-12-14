// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6761 AFE platform integration. */
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#include "mt6761-afe-clk.h"
#include "mt6761-afe-mtkaif.h"
#include "mt6761-afe-pcm.h"
#include "mt6761-afe-pm.h"

static int mt6761_runtime_resume(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);

	return mt6761_afe_power_up(afe->platform_priv);
}

static int mt6761_runtime_suspend(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);

	return mt6761_afe_power_down(afe->platform_priv);
}

/* Registered before PCM devres so the card and IRQ are released first. */
static void mt6761_disable_pm(void *data)
{
	struct device *dev = data;
	int ret;

	pm_runtime_disable(dev);
	ret = mt6761_runtime_suspend(dev);
	if (ret)
		dev_err(dev, "Failed to shut down AFE: %d\n", ret);
	else
		pm_runtime_set_suspended(dev);
}

static int mt6761_afe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6761_afe_power *power;
	struct mtk_base_afe *afe;
	struct regmap *map;
	int ret;

	/* Audsys is shared with the clock gates. The AFE node's own resource
	 * is SRAM and must never be mapped as the control register bank.
	 */
	map = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,audsys");
	if (IS_ERR(map))
		return dev_err_probe(dev, PTR_ERR(map), "Missing audsys regmap\n");
	if (regmap_might_sleep(map))
		return dev_err_probe(dev, -EINVAL, "AFE IRQ requires atomic MMIO\n");

	afe = devm_kzalloc(dev, sizeof(*afe), GFP_KERNEL);
	power = devm_kzalloc(dev, sizeof(*power), GFP_KERNEL);
	if (!afe || !power)
		return -ENOMEM;

	power->map = map;
	power->dev = dev;
	power->clks = mt6761_afe_clk_init(dev, map);
	if (IS_ERR(power->clks))
		return dev_err_probe(dev, PTR_ERR(power->clks), "AFE clock lookup failed\n");

	afe->dev = dev;
	afe->regmap = map;
	afe->platform_priv = power;
	afe->runtime_resume = mt6761_runtime_resume;
	afe->runtime_suspend = mt6761_runtime_suspend;
	INIT_LIST_HEAD(&afe->sub_dais);
	platform_set_drvdata(pdev, afe);

	/* ASoC takes runtime references on PCM open. Probe alone must not
	 * start the converter, enable IRQs or leave the audio clocks running.
	 */
	ret = pm_runtime_set_suspended(dev);
	if (ret)
		return ret;
	pm_runtime_enable(dev);
	ret = devm_add_action_or_reset(dev, mt6761_disable_pm, dev);
	if (ret)
		return ret;
	if (!pm_runtime_enabled(dev))
		return dev_err_probe(dev, -ENODEV, "Runtime PM unavailable\n");

	ret = mt6761_mtkaif_register(afe);
	if (ret)
		return dev_err_probe(dev, ret, "MTKAIF registration failed\n");

	return mt6761_afe_pcm_register(pdev, afe);
}

static const struct dev_pm_ops mt6761_afe_pm_ops = {
	RUNTIME_PM_OPS(mt6761_runtime_suspend, mt6761_runtime_resume, NULL)
};

static const struct of_device_id mt6761_afe_of_match[] = {
	{ .compatible = "mediatek,mt6761-afe" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6761_afe_of_match);

static struct platform_driver mt6761_afe_driver = {
	.probe = mt6761_afe_probe,
	.driver = {
		.name = "mt6761-afe",
		.of_match_table = mt6761_afe_of_match,
		.pm = pm_ptr(&mt6761_afe_pm_ops),
	},
};
module_platform_driver(mt6761_afe_driver);

MODULE_DESCRIPTION("MediaTek MT6761 audio front end");
MODULE_LICENSE("GPL");
