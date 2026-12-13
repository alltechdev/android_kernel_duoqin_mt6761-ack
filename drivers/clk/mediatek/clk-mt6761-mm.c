// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2019 MediaTek Inc.
 * Author: Owen Chen <owen.chen@mediatek.com>
 * Copyright (c) 2022 MediaTek Inc.
 * Author: Chun-Jie Chen <chun-jie.chen@mediatek.com>
 */

#include <linux/clk-provider.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/platform_device.h>

#include "clk-mtk.h"
#include "clk-gate.h"

#include <dt-bindings/clock/mt6761-clk.h>

#define MT6761_SPM_STATUS	0x180
#define MT6761_SPM_STATUS2	0x184
#define MT6761_SPM_MM_PWR_CON	0x30c
#define MT6761_SPM_MM		BIT(3)
#define MT6761_MM_ON		(BIT(0) | BIT(2) | BIT(3))

struct mt6761_mm_clocks {
	struct regmap *spm;
	struct clk_hw_onecell_data *data;
};

/*
 * The MM power domain consumes four of these gates during transitions.
 * Attaching the provider to that domain would introduce a dependency cycle.
 * Check the always-on SPM before touching a gate, including CCF boot scans.
 * SRAM may still be isolated when genpd enables the SMI subclocks.
 */
static int mt6761_mm_ready(struct clk_hw *hw)
{
	struct mt6761_mm_clocks *mm = dev_get_drvdata(clk_hw_get_dev(hw));
	unsigned int status, status2, control;
	int ret;

	ret = regmap_read(mm->spm, MT6761_SPM_STATUS, &status);
	if (ret)
		return ret;
	ret = regmap_read(mm->spm, MT6761_SPM_STATUS2, &status2);
	if (ret)
		return ret;
	if (!(status & status2 & MT6761_SPM_MM))
		return -EHOSTDOWN;

	ret = regmap_read(mm->spm, MT6761_SPM_MM_PWR_CON, &control);
	if (ret)
		return ret;
	/* Reset released, both power requests set, no isolation or clock stop. */
	return (control & GENMASK(4, 0)) == MT6761_MM_ON ? 0 : -EHOSTDOWN;
}

static int mt6761_mm_gate_is_enabled(struct clk_hw *hw)
{
	if (mt6761_mm_ready(hw))
		return 0;

	return mtk_clk_gate_ops_setclr.is_enabled(hw);
}

static int mt6761_mm_gate_enable(struct clk_hw *hw)
{
	int ret = mt6761_mm_ready(hw);

	return ret ?: mtk_clk_gate_ops_setclr.enable(hw);
}

static void mt6761_mm_gate_disable(struct clk_hw *hw)
{
	if (!mt6761_mm_ready(hw))
		mtk_clk_gate_ops_setclr.disable(hw);
}

static const struct clk_ops mt6761_mm_gate_ops = {
	.is_enabled = mt6761_mm_gate_is_enabled,
	.enable = mt6761_mm_gate_enable,
	.disable = mt6761_mm_gate_disable,
};

static const struct mtk_gate_regs mm_cg_regs = {
	.set_ofs = 0x104,
	.clr_ofs = 0x108,
	.sta_ofs = 0x100,
};

#define GATE_MM(_id, _name, _parent, _shift) \
	GATE_MTK(_id, _name, _parent, &mm_cg_regs, _shift, &mt6761_mm_gate_ops)

static const struct mtk_gate mm_clks[] = {
	/* MM */
	GATE_MM(CLK_MM_MDP_RDMA0, "mm_mdp_rdma0", "mm_ck", 0),
	GATE_MM(CLK_MM_MDP_CCORR0, "mm_mdp_ccorr0", "mm_ck", 1),
	GATE_MM(CLK_MM_MDP_RSZ0, "mm_mdp_rsz0", "mm_ck", 2),
	GATE_MM(CLK_MM_MDP_RSZ1, "mm_mdp_rsz1", "mm_ck", 3),
	GATE_MM(CLK_MM_MDP_TDSHP0, "mm_mdp_tdshp0", "mm_ck", 4),
	GATE_MM(CLK_MM_MDP_WROT0, "mm_mdp_wrot0", "mm_ck", 5),
	GATE_MM(CLK_MM_MDP_WDMA0, "mm_mdp_wdma0", "mm_ck", 6),
	GATE_MM(CLK_MM_DISP_OVL0, "mm_disp_ovl0", "mm_ck", 7),
	GATE_MM(CLK_MM_DISP_OVL0_2L, "mm_disp_ovl0_2l", "mm_ck", 8),
	GATE_MM(CLK_MM_DISP_RSZ0, "mm_disp_rsz0", "mm_ck", 9),
	GATE_MM(CLK_MM_DISP_RDMA0, "mm_disp_rdma0", "mm_ck", 10),
	GATE_MM(CLK_MM_DISP_WDMA0, "mm_disp_wdma0", "mm_ck", 11),
	GATE_MM(CLK_MM_DISP_COLOR0, "mm_disp_color0", "mm_ck", 12),
	GATE_MM(CLK_MM_DISP_CCORR0, "mm_disp_ccorr0", "mm_ck", 13),
	GATE_MM(CLK_MM_DISP_AAL0, "mm_disp_aal0", "mm_ck", 14),
	GATE_MM(CLK_MM_DISP_GAMMA0, "mm_disp_gamma0", "mm_ck", 15),
	GATE_MM(CLK_MM_DISP_DITHER0, "mm_disp_dither0", "mm_ck", 16),
	GATE_MM(CLK_MM_DSI0, "mm_dsi0", "mm_ck", 17),
	GATE_MM(CLK_MM_FAKE_ENG, "mm_fake_eng", "mm_ck", 18),
	GATE_MM(CLK_MM_SMI_COMMON, "mm_smi_common", "mm_ck", 19),
	GATE_MM(CLK_MM_SMI_LARB0, "mm_smi_larb0", "mm_ck", 20),
	GATE_MM(CLK_MM_SMI_COMM0, "mm_smi_comm0", "mm_ck", 21),
	GATE_MM(CLK_MM_SMI_COMM1, "mm_smi_comm1", "mm_ck", 22),
	GATE_MM(CLK_MM_CAM_MDP, "mm_cam_mdp_ck", "mm_ck", 23),
	GATE_MM(CLK_MM_SMI_IMG, "mm_smi_img_ck", "mm_ck", 24),
	GATE_MM(CLK_MM_SMI_CAM, "mm_smi_cam_ck", "mm_ck", 25),
	GATE_MM(CLK_MM_IMG_DL_RELAY, "mm_img_dl_relay", "mm_ck", 26),
	GATE_MM(CLK_MM_IMG_DL_ASYNC_TOP, "mm_imgdl_async", "mm_ck", 27),
	GATE_MM(CLK_MM_DIG_DSI, "mm_dig_dsi_ck", "mm_ck", 28),
	GATE_MM(CLK_MM_F26M_HRTWT, "mm_hrtwt", "f_f26m_ck", 29),
};

static int clk_mt6761_mm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->parent->of_node;
	struct mt6761_mm_clocks *mm;
	int ret;

	mm = devm_kzalloc(dev, sizeof(*mm), GFP_KERNEL);
	if (!mm)
		return -ENOMEM;
	mm->spm = syscon_regmap_lookup_by_compatible("mediatek,mt6761-scpsys");
	if (IS_ERR(mm->spm))
		return dev_err_probe(dev, PTR_ERR(mm->spm), "Missing SPM status registers\n");

	mm->data = mtk_alloc_clk_data(ARRAY_SIZE(mm_clks));
	if (!mm->data)
		return -ENOMEM;
	/* clk_hw_register() can immediately query the boot state. */
	platform_set_drvdata(pdev, mm);
	ret = mtk_clk_register_gates(dev, node, mm_clks, ARRAY_SIZE(mm_clks), mm->data);
	if (ret)
		goto free_data;

	ret = of_clk_add_hw_provider(node, of_clk_hw_onecell_get, mm->data);
	if (!ret)
		return 0;

	mtk_clk_unregister_gates(mm_clks, ARRAY_SIZE(mm_clks), mm->data);
free_data:
	mtk_free_clk_data(mm->data);
	return ret;
}

static void clk_mt6761_mm_remove(struct platform_device *pdev)
{
	struct mt6761_mm_clocks *mm = platform_get_drvdata(pdev);

	of_clk_del_provider(pdev->dev.parent->of_node);
	mtk_clk_unregister_gates(mm_clks, ARRAY_SIZE(mm_clks), mm->data);
	mtk_free_clk_data(mm->data);
}

static struct platform_driver clk_mt6761_mm_drv = {
	.probe = clk_mt6761_mm_probe,
	.remove = clk_mt6761_mm_remove,
	.driver = {
		.name = "clk-mt6761-mm",
	},
};
module_platform_driver(clk_mt6761_mm_drv);

MODULE_ALIAS("platform:clk-mt6761-mm");
MODULE_DESCRIPTION("MediaTek MT6761 MultiMedia clocks driver");
MODULE_LICENSE("GPL");
