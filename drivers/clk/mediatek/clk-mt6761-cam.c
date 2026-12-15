// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 camera clock gates. Hardware descriptions from MediaTek's
 * clk-mt6761-cam.c, Copyright (c) 2019 MediaTek Inc., Owen Chen.
 * ACK power-state interlock Copyright (c) 2026 alltechdev.
 */
#include <linux/clk-provider.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <dt-bindings/clock/mt6761-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"

struct mt6761_cam_clocks {
	struct regmap *spm;
	struct clk_hw_onecell_data *data;
};

/*
 * The domain needs LARB2 and CAM before it can bring SRAM out of isolation.
 * Do not link the clock controller to the domain it helps power. Both the
 * parent MM and child CAM must acknowledge power before any CAMSYS access,
 * including is_enabled() during registration and unused clock scans.
 */
static int mt6761_cam_ready(struct clk_hw *hw)
{
	struct mt6761_cam_clocks *cam = dev_get_drvdata(clk_hw_get_dev(hw));
	static const unsigned int offsets[] = { 0x180, 0x184, 0x30c, 0x344 };
	unsigned int i, value, mask, expected;
	int ret;

	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		ret = regmap_read(cam->spm, offsets[i], &value);
		if (ret)
			return ret;
		if (i < 2) {
			mask = BIT(3) | BIT(25);
			expected = mask;
		} else {
			mask = GENMASK(4, 0);
			expected = BIT(0) | BIT(2) | BIT(3);
		}
		if ((value & mask) != expected)
			return -EHOSTDOWN;
	}
	return 0;
}

static int mt6761_cam_enabled(struct clk_hw *hw)
{
	return mt6761_cam_ready(hw) ? 0 : mtk_clk_gate_ops_setclr.is_enabled(hw);
}

static int mt6761_cam_enable(struct clk_hw *hw)
{
	return mt6761_cam_ready(hw) ?: mtk_clk_gate_ops_setclr.enable(hw);
}

static void mt6761_cam_disable(struct clk_hw *hw)
{
	if (!mt6761_cam_ready(hw))
		mtk_clk_gate_ops_setclr.disable(hw);
}

static const struct clk_ops mt6761_cam_ops = {
	.enable = mt6761_cam_enable,
	.disable = mt6761_cam_disable,
	.is_enabled = mt6761_cam_enabled,
};

static const struct mtk_gate_regs mt6761_cam_regs = {
	.sta_ofs = 0x0,
	.set_ofs = 0x4,
	.clr_ofs = 0x8,
};

#define CAM_GATE(id, name, shift) \
	GATE_MTK(id, name, "mm_ck", &mt6761_cam_regs, shift, &mt6761_cam_ops)

static const struct mtk_gate mt6761_cam_gates[] = {
	CAM_GATE(CLK_CAM_LARB2, "cam_larb2", 0),
	CAM_GATE(CLK_CAM, "cam", 6),
	CAM_GATE(CLK_CAMTG, "camtg", 7),
	CAM_GATE(CLK_CAM_SENINF, "cam_seninf", 8),
	CAM_GATE(CLK_CAMSV0, "camsv0", 9),
	CAM_GATE(CLK_CAMSV1, "camsv1", 10),
	CAM_GATE(CLK_CAM_FDVT, "cam_fdvt", 11),
};

static void mt6761_cam_unregister(void *arg)
{
	struct mt6761_cam_clocks *cam = arg;

	mtk_clk_unregister_gates(mt6761_cam_gates, ARRAY_SIZE(mt6761_cam_gates), cam->data);
	mtk_free_clk_data(cam->data);
}

static int mt6761_cam_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6761_cam_clocks *cam;
	int ret;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	cam->spm = syscon_regmap_lookup_by_compatible("mediatek,mt6761-scpsys");
	if (IS_ERR(cam->spm))
		return dev_err_probe(dev, PTR_ERR(cam->spm), "missing SPM status\n");

	cam->data = mtk_alloc_clk_data(CLK_CAM_NR_CLK);
	if (!cam->data)
		return -ENOMEM;
	platform_set_drvdata(pdev, cam);
	ret = mtk_clk_register_gates(dev, dev->of_node, mt6761_cam_gates,
				     ARRAY_SIZE(mt6761_cam_gates), cam->data);
	if (ret) {
		mtk_free_clk_data(cam->data);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, mt6761_cam_unregister, cam);
	if (ret)
		return ret;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, cam->data);
}

static const struct of_device_id mt6761_cam_match[] = {
	{ .compatible = "mediatek,mt6761-camsys" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6761_cam_match);

static struct platform_driver mt6761_cam_driver = {
	.probe = mt6761_cam_probe,
	.driver = {
		.name = "clk-mt6761-cam",
		.of_match_table = mt6761_cam_match,
	},
};
module_platform_driver(mt6761_cam_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6761 camera clocks");
