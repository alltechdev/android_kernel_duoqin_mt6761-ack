// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021 MediaTek Inc.
 * MT6761 adaptation Copyright 2026 alltechdev.
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/module.h>
#include <linux/math64.h>
#include <linux/notifier.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/mtk-cmdq.h>

#include "mtk_crtc.h"
#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"
#include "mt6761_color.h"
#include "mt6761_color_math.h"
#include "mt6761_color_io.h"

#define DISP_CCORR_EN				0x0000
#define CCORR_EN					BIT(0)
#define DISP_CCORR_CFG				0x0020
#define CCORR_RELAY_MODE				BIT(0)
#define CCORR_ENGINE_EN					BIT(1)
#define CCORR_GAMMA_OFF					BIT(2)
#define CCORR_WGAMUT_SRC_CLIP				BIT(3)
#define DISP_CCORR_SIZE				0x0030
#define DISP_CCORR_COEF_0			0x0080
#define DISP_CCORR_COEF_1			0x0084
#define DISP_CCORR_COEF_2			0x0088
#define DISP_CCORR_COEF_3			0x008C
#define DISP_CCORR_COEF_4			0x0090

struct mtk_disp_ccorr_data {
	u32 matrix_bits;
	bool mt6761;
};

struct mt6761_ccorr_state;

struct mtk_disp_ccorr {
	struct mt6761_ccorr_state __rcu *f21;
	bool cmdq_valid;
	struct clk *clk;
	void __iomem *regs;
	struct cmdq_client_reg cmdq_reg;
	const struct mtk_disp_ccorr_data	*data;
};

#include "mt6761_picture.h"
#include "mt6761_ccorr_impl.h"

int mtk_ccorr_mt6761_run(struct device *dev, bool start)
{
	return mt6761_ccorr_start_stop(dev, start);
}

int mtk_ccorr_clk_enable(struct device *dev)
{
	struct mtk_disp_ccorr *ccorr = dev_get_drvdata(dev);

	if (ccorr->data->mt6761)
		return mt6761_ccorr_clock_enable(dev);

	return clk_prepare_enable(ccorr->clk);
}

void mtk_ccorr_clk_disable(struct device *dev)
{
	struct mtk_disp_ccorr *ccorr = dev_get_drvdata(dev);

	if (ccorr->data->mt6761) {
		int error = mtk_ccorr_mt6761_clock_disable(dev);

		if (error)
			dev_err_ratelimited(dev, "CCORR clock release rejected (%d)\n", error);
		return;
	}

	clk_disable_unprepare(ccorr->clk);
}

void mtk_ccorr_config(struct device *dev, unsigned int w,
		      unsigned int h, unsigned int vrefresh,
			     unsigned int bpc, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_disp_ccorr *ccorr = dev_get_drvdata(dev);

	if (ccorr->data->mt6761) {
		int error = mtk_ccorr_mt6761_config(dev, w, h, cmdq_pkt);

		if (error)
			dev_err_ratelimited(dev, "CCORR config rejected (%d)\n", error);
		return;
	}

	mtk_ddp_write(cmdq_pkt, w << 16 | h, &ccorr->cmdq_reg, ccorr->regs,
		      DISP_CCORR_SIZE);
	mtk_ddp_write(cmdq_pkt, CCORR_ENGINE_EN, &ccorr->cmdq_reg, ccorr->regs,
		      DISP_CCORR_CFG);
}

void mtk_ccorr_start(struct device *dev)
{
	struct mtk_disp_ccorr *ccorr = dev_get_drvdata(dev);

	if (ccorr->data->mt6761) {
		int error = mt6761_ccorr_start_stop(dev, true);

		if (error)
			dev_err_ratelimited(dev, "CCORR start/stop rejected (%d)\n", error);
		return;
	}

	writel(CCORR_EN, ccorr->regs + DISP_CCORR_EN);
}

void mtk_ccorr_stop(struct device *dev)
{
	struct mtk_disp_ccorr *ccorr = dev_get_drvdata(dev);

	if (ccorr->data->mt6761) {
		int error = mt6761_ccorr_start_stop(dev, false);

		if (error)
			dev_err_ratelimited(dev, "CCORR start/stop rejected (%d)\n", error);
		return;
	}

	writel_relaxed(0x0, ccorr->regs + DISP_CCORR_EN);
}

void mtk_ccorr_ctm_set(struct device *dev, struct drm_crtc_state *state)
{
	struct mtk_disp_ccorr *ccorr = dev_get_drvdata(dev);
	struct drm_property_blob *blob = state->ctm;
	struct drm_color_ctm *ctm;
	const u64 *input;
	u16 coeffs[9] = { 0 };
	int i;
	struct cmdq_pkt *cmdq_pkt = NULL;
	u32 matrix_bits = ccorr->data->matrix_bits;

	if (ccorr->data->mt6761) {
		struct mtk_ccorr_mt6761_update *update;
		int error = mtk_ccorr_mt6761_prepare(dev, state, &update);

		if (!error) {
			error = mtk_ccorr_mt6761_append(update, NULL);
			mtk_ccorr_mt6761_complete(update, !error);
		}
		if (error)
			dev_err_ratelimited(dev, "CCORR CTM rejected (%d)\n", error);
		return;
	}

	if (!blob)
		return;

	ctm = (struct drm_color_ctm *)blob->data;
	input = ctm->matrix;

	for (i = 0; i < ARRAY_SIZE(coeffs); i++)
		coeffs[i] = drm_color_ctm_s31_32_to_qm_n(input[i], 2, matrix_bits);

	mtk_ddp_write(cmdq_pkt, coeffs[0] << 16 | coeffs[1],
		      &ccorr->cmdq_reg, ccorr->regs, DISP_CCORR_COEF_0);
	mtk_ddp_write(cmdq_pkt, coeffs[2] << 16 | coeffs[3],
		      &ccorr->cmdq_reg, ccorr->regs, DISP_CCORR_COEF_1);
	mtk_ddp_write(cmdq_pkt, coeffs[4] << 16 | coeffs[5],
		      &ccorr->cmdq_reg, ccorr->regs, DISP_CCORR_COEF_2);
	mtk_ddp_write(cmdq_pkt, coeffs[6] << 16 | coeffs[7],
		      &ccorr->cmdq_reg, ccorr->regs, DISP_CCORR_COEF_3);
	mtk_ddp_write(cmdq_pkt, coeffs[8] << 16,
		      &ccorr->cmdq_reg, ccorr->regs, DISP_CCORR_COEF_4);
}

static int mtk_disp_ccorr_bind(struct device *dev, struct device *master,
			       void *data)
{
	return 0;
}

static void mtk_disp_ccorr_unbind(struct device *dev, struct device *master,
				  void *data)
{
}

static const struct component_ops mtk_disp_ccorr_component_ops = {
	.bind	= mtk_disp_ccorr_bind,
	.unbind	= mtk_disp_ccorr_unbind,
};

static int mtk_disp_ccorr_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_disp_ccorr *priv;
	struct mt6761_ccorr_state *f21 = NULL;
	bool runtime_enabled = false;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to get ccorr clk\n");

	priv->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->regs))
		return dev_err_probe(dev, PTR_ERR(priv->regs),
				     "failed to ioremap ccorr\n");

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	ret = cmdq_dev_get_client_reg(dev, &priv->cmdq_reg, 0);
	if (ret == -EPROBE_DEFER)
		return ret;
	priv->cmdq_valid = !ret;
	if (ret)
		dev_dbg(dev, "get mediatek,gce-client-reg fail!\n");
#endif

	priv->data = of_device_get_match_data(dev);
	if (priv->data->mt6761) {
		struct resource *resource = platform_get_resource(pdev, IORESOURCE_MEM, 0);
		int irq;

		if (!dev->pm_domain)
			return dev_err_probe(dev, -EPROBE_DEFER,
					     "CCORR power domain is not attached\n");
		if (!resource || resource_size(resource) < 0x1000)
			return -EINVAL;
		f21 = mt6761_ccorr_create(dev, priv->clk, priv->regs);
		if (!f21)
			return -ENOMEM;
		f21->io.cmdq = priv->cmdq_reg;
		f21->io.cmdq_valid = priv->cmdq_valid;
		irq = platform_get_irq(pdev, 0);
		if (irq < 0) {
			ret = irq;
			goto free_state;
		}
		f21->io.irq = irq;
		ret = devm_request_irq(dev, irq, mt6761_ccorr_irq, IRQF_NO_AUTOEN,
				       dev_name(dev), f21);
		if (ret)
			goto free_state;
		rcu_assign_pointer(priv->f21, f21);
		pm_runtime_enable(dev);
		runtime_enabled = true;
	}
	if (f21)
		rcu_assign_pointer(dev->driver_data, priv);
	else
		platform_set_drvdata(pdev, priv);
	ret = component_add(dev, &mtk_disp_ccorr_component_ops);
	if (ret) {
		if (f21) {
			RCU_INIT_POINTER(priv->f21, NULL);
			WRITE_ONCE(dev->driver_data, NULL);
			synchronize_rcu();
			goto free_state;
		}
		return dev_err_probe(dev, ret, "Failed to add component\n");
	}
	return 0;
free_state:
	mt6761_ccorr_remove_state(f21);
	if (runtime_enabled)
		pm_runtime_disable(dev);
	return ret;
}

static void mtk_disp_ccorr_remove(struct platform_device *pdev)
{
	struct mtk_disp_ccorr *priv = platform_get_drvdata(pdev);
	struct mt6761_ccorr_state *f21 = rcu_access_pointer(priv->f21);

	component_del(&pdev->dev, &mtk_disp_ccorr_component_ops);
	if (f21) {
		RCU_INIT_POINTER(priv->f21, NULL);
		WRITE_ONCE(pdev->dev.driver_data, NULL);
		synchronize_rcu();
		mt6761_ccorr_remove_state(f21);
		pm_runtime_disable(&pdev->dev);
	}
}

static const struct mtk_disp_ccorr_data mt8183_ccorr_driver_data = {
	.matrix_bits = 10,
};

static const struct mtk_disp_ccorr_data mt8192_ccorr_driver_data = {
	.matrix_bits = 11,
};

static const struct mtk_disp_ccorr_data mt6761_ccorr_driver_data = {
	.matrix_bits = 10,
	.mt6761 = true,
};

static const struct of_device_id mtk_disp_ccorr_driver_dt_match[] = {
	{ .compatible = "mediatek,mt6761-disp-ccorr",
	  .data = &mt6761_ccorr_driver_data },
	{ .compatible = "mediatek,mt8183-disp-ccorr",
	  .data = &mt8183_ccorr_driver_data},
	{ .compatible = "mediatek,mt8192-disp-ccorr",
	  .data = &mt8192_ccorr_driver_data},
	{},
};
MODULE_DEVICE_TABLE(of, mtk_disp_ccorr_driver_dt_match);

struct platform_driver mtk_disp_ccorr_driver = {
	.probe		= mtk_disp_ccorr_probe,
	.remove		= mtk_disp_ccorr_remove,
	.driver		= {
		.name	= "mediatek-disp-ccorr",
		.of_match_table = mtk_disp_ccorr_driver_dt_match,
	},
};
