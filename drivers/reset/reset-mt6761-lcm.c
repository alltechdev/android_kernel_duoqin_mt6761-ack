// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 video-mode LCM reset, reconstructed from the supplied MediaTek
 * lcm_set_reset_pin and display clock sequence. Copyright (c) 2019 MediaTek Inc.
 * Native reset-controller adaptation Copyright (c) 2026 alltechdev.
 */
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/reset-controller.h>

#define MT6761_LCM_RST_B 0x150
#define MT6761_LCM_CLOCKS 7

struct mt6761_lcm_reset {
	struct reset_controller_dev rcdev;
	struct device *dev;
	struct regmap *mmsys;
	struct clk_bulk_data clocks[MT6761_LCM_CLOCKS];
	struct mutex lock;
	bool stopped;
};

static int mt6761_lcm_write(struct reset_controller_dev *rcdev,
			     unsigned long id, unsigned int value)
{
	struct mt6761_lcm_reset *reset = container_of(rcdev, struct mt6761_lcm_reset, rcdev);
	int ret, cleanup;

	if (id || value > 1)
		return -EINVAL;
	mutex_lock(&reset->lock);
	if (reset->stopped) {
		ret = -ESHUTDOWN;
		goto out;
	}
	ret = pm_runtime_resume_and_get(reset->dev);
	if (ret < 0)
		goto out;
	ret = clk_bulk_prepare_enable(MT6761_LCM_CLOCKS, reset->clocks);
	if (ret)
		goto put;
	/* This dedicated register is a full word, not a SW_RST bank bit. */
	ret = regmap_write(reset->mmsys, MT6761_LCM_RST_B, value);
	if (!ret)
		/* Match the original synchronous write before gating clocks. */
		mb();
	clk_bulk_disable_unprepare(MT6761_LCM_CLOCKS, reset->clocks);
put:
	cleanup = pm_runtime_put_sync_suspend(reset->dev);
	if (cleanup < 0) {
		if (!ret)
			ret = cleanup;
		else
			dev_err(reset->dev, "LCM reset PM cleanup failed: %d\n", cleanup);
	}
out:
	mutex_unlock(&reset->lock);
	return ret;
}

static int mt6761_lcm_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	return mt6761_lcm_write(rcdev, id, 0);
}

static int mt6761_lcm_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	return mt6761_lcm_write(rcdev, id, 1);
}

static int mt6761_lcm_xlate(struct reset_controller_dev *rcdev,
			    const struct of_phandle_args *spec)
{
	return spec->args_count ? -EINVAL : 0;
}

static const struct reset_control_ops mt6761_lcm_ops = {
	.assert = mt6761_lcm_assert,
	.deassert = mt6761_lcm_deassert,
};

static int mt6761_lcm_probe(struct platform_device *pdev)
{
	static const char * const clock_names[MT6761_LCM_CLOCKS] = {
		"smi-common", "gals0", "gals1", "larb0", "26m", "dsi-mm", "dsi-if",
	};
	struct device *dev = &pdev->dev;
	struct mt6761_lcm_reset *reset;
	struct device_node *mmsys;
	int ret, i;

	/* A functional MM domain is required before touching powered registers. */
	if (!device_property_present(dev, "power-domains"))
		return dev_err_probe(dev, -EINVAL, "Missing MM power domain\n");
	if (!dev->pm_domain)
		return dev_err_probe(dev, -EPROBE_DEFER, "MM power domain not attached\n");
	mmsys = of_parse_phandle(dev->of_node, "mediatek,mmsys", 0);
	if (!mmsys)
		return dev_err_probe(dev, -EINVAL, "Missing MMSYS syscon\n");
	ret = of_device_is_compatible(mmsys, "mediatek,mt6761-mmsys_config") ||
		of_device_is_compatible(mmsys, "mediatek,mt6761-mmsys");
	of_node_put(mmsys);
	if (!ret)
		return dev_err_probe(dev, -ENODEV, "MMSYS is not MT6761\n");
	reset = devm_kzalloc(dev, sizeof(*reset), GFP_KERNEL);
	if (!reset)
		return -ENOMEM;
	reset->dev = dev;
	mutex_init(&reset->lock);
	reset->mmsys = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,mmsys");
	if (IS_ERR(reset->mmsys))
		return dev_err_probe(dev, PTR_ERR(reset->mmsys), "MMSYS syscon not ready\n");
	for (i = 0; i < MT6761_LCM_CLOCKS; i++)
		reset->clocks[i].id = clock_names[i];
	ret = devm_clk_bulk_get(dev, MT6761_LCM_CLOCKS, reset->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "Missing display reset clocks\n");
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	reset->rcdev.owner = THIS_MODULE;
	reset->rcdev.dev = dev;
	reset->rcdev.of_node = dev->of_node;
	reset->rcdev.of_reset_n_cells = 0;
	reset->rcdev.of_xlate = mt6761_lcm_xlate;
	reset->rcdev.nr_resets = 1;
	reset->rcdev.ops = &mt6761_lcm_ops;
	platform_set_drvdata(pdev, reset);
	/* Probe does not alter an inherited panel reset level. */
	return devm_reset_controller_register(dev, &reset->rcdev);
}

static void mt6761_lcm_stop(struct platform_device *pdev)
{
	struct mt6761_lcm_reset *reset = platform_get_drvdata(pdev);

	mutex_lock(&reset->lock);
	reset->stopped = true;
	mutex_unlock(&reset->lock);
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6761_lcm_pm_ops,
				pm_runtime_force_suspend, pm_runtime_force_resume);

static const struct of_device_id mt6761_lcm_match[] = {
	{ .compatible = "mediatek,mt6761-lcm-reset" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6761_lcm_match);

static struct platform_driver mt6761_lcm_driver = {
	.probe = mt6761_lcm_probe,
	.remove = mt6761_lcm_stop,
	.shutdown = mt6761_lcm_stop,
	.driver = {
		.name = "mt6761-lcm-reset",
		.of_match_table = mt6761_lcm_match,
		.pm = pm_sleep_ptr(&mt6761_lcm_pm_ops),
	},
};
module_platform_driver(mt6761_lcm_driver);

MODULE_DESCRIPTION("MT6761 video-mode panel reset controller");
MODULE_AUTHOR("alltechdev <github@alltech.dev>");
MODULE_LICENSE("GPL");
