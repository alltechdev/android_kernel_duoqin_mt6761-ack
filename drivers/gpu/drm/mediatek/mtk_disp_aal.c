// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021 MediaTek Inc.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox/mtk-cmdq-mailbox.h>
#include <linux/mutex.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/component.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/soc/mediatek/mtk-cmdq.h>

#include "mtk_crtc.h"
#include "mt6761_aal.h"
#include "mt6761_aal_policy.h"
#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"

#define DISP_AAL_EN				0x0000
#define AAL_EN						BIT(0)
#define DISP_AAL_CFG				0x0020
#define AAL_RELAY_MODE					BIT(0)
#define AAL_GAMMA_LUT_EN				BIT(1)
#define DISP_AAL_SIZE				0x0030
#define DISP_AAL_SIZE_HSIZE				GENMASK(28, 16)
#define DISP_AAL_SIZE_VSIZE				GENMASK(12, 0)
#define DISP_AAL_OUTPUT_SIZE			0x04d8
#define DISP_AAL_GAMMA_LUT			0x0700
#define DISP_AAL_GAMMA_LUT_R				GENMASK(29, 20)
#define DISP_AAL_GAMMA_LUT_G				GENMASK(19, 10)
#define DISP_AAL_GAMMA_LUT_B				GENMASK(9, 0)
#define DISP_AAL_LUT_BITS			10
#define DISP_AAL_LUT_SIZE			512

struct mtk_disp_aal_data {
	bool mt6761;
	bool has_gamma;
};

 /**
  * struct mtk_disp_aal - Display Adaptive Ambient Light driver structure
  * @clk:      clock for DISP_AAL controller
  * @regs:     MMIO registers base
  * @cmdq_reg: CMDQ Client register
  * @data:     platform specific data for DISP_AAL
  */
struct mtk_disp_aal {
	struct device *dev;
	struct pwm_device *backlight;
	struct mutex lock;
	spinlock_t irq_lock, hist_lock;
	wait_queue_head_t hist_wq;
	unsigned int users;
	int irq;
	bool configured, running, faulted, irq_enabled, dying, cmdq_valid;
	bool ops_bound, event_requested, dirty_retrieved, init_valid, force_irq, force_relay;
	bool hist_available, backup_valid;
	u64 hist_generation;
	u32 panel_type, command_id[3], command[3];
	s32 last_notified, allow_partial;
	struct mt6761_aal_ops ops;
	const struct mt6761_aal_listener *listener;
	struct mt6761_aal_hist hist;
	struct mt6761_aal_config config, pending_config;
	struct mt6761_aal_init_regs init, pending_init;
	struct mt6761_aal_param param, pending_param;
	struct mt6761_aal_write backup[25];
	unsigned int backup_count;
	struct cmdq_pkt *pending_packet;
	u32 pending_flags;
	struct clk *clk;
	void __iomem *regs;
	struct cmdq_client_reg cmdq_reg;
	const struct mtk_disp_aal_data *data;
};

#include "mt6761_aal_native.h"
#include "mt6761_crtc_video.h"

struct pwm_device *mtk_aal_pwm_f21(struct device *dev)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);

	if (!a || !a->data || !a->data->mt6761 || READ_ONCE(a->dying) || !a->backlight)
		return ERR_PTR(-ENODEV);
	return a->backlight;
}

int mtk_aal_clk_enable(struct device *dev)
{
	struct mtk_disp_aal *aal = dev_get_drvdata(dev);

	if (aal->data && aal->data->mt6761)
		return mt6761_aal_clk_enable(aal);
	return clk_prepare_enable(aal->clk);
}

void mtk_aal_clk_disable(struct device *dev)
{
	struct mtk_disp_aal *aal = dev_get_drvdata(dev);

	if (aal->data && aal->data->mt6761) {
		WARN_ON(mtk_aal_clk_disable_f21(dev));
		return;
	}
	clk_disable_unprepare(aal->clk);
}

void mtk_aal_config(struct device *dev, unsigned int w,
			   unsigned int h, unsigned int vrefresh,
			   unsigned int bpc, struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_disp_aal *aal = dev_get_drvdata(dev);
	u32 sz;

	if (aal->data && aal->data->mt6761) {
		dev_err(dev, "F21 requires typed AAL configuration\n");
		return;
	}
	sz = FIELD_PREP(DISP_AAL_SIZE_HSIZE, w);
	sz |= FIELD_PREP(DISP_AAL_SIZE_VSIZE, h);

	mtk_ddp_write(cmdq_pkt, sz, &aal->cmdq_reg, aal->regs, DISP_AAL_SIZE);
	mtk_ddp_write(cmdq_pkt, sz, &aal->cmdq_reg, aal->regs, DISP_AAL_OUTPUT_SIZE);
}

/**
 * mtk_aal_gamma_get_lut_size() - Get gamma LUT size for AAL
 * @dev: Pointer to struct device
 *
 * Return: 0 if gamma control not supported in AAL or gamma LUT size
 */
unsigned int mtk_aal_gamma_get_lut_size(struct device *dev)
{
	struct mtk_disp_aal *aal = dev_get_drvdata(dev);

	if (aal->data && aal->data->has_gamma)
		return DISP_AAL_LUT_SIZE;
	return 0;
}

void mtk_aal_gamma_set(struct device *dev, struct drm_crtc_state *state)
{
	struct mtk_disp_aal *aal = dev_get_drvdata(dev);
	struct drm_color_lut *lut;
	unsigned int i;
	u32 cfg_val;

	/* If gamma is not supported in AAL, go out immediately */
	if (!(aal->data && aal->data->has_gamma))
		return;

	/* Also, if there's no gamma lut there's nothing to do here. */
	if (!state->gamma_lut)
		return;

	lut = (struct drm_color_lut *)state->gamma_lut->data;
	for (i = 0; i < DISP_AAL_LUT_SIZE; i++) {
		struct drm_color_lut hwlut = {
			.red = drm_color_lut_extract(lut[i].red, DISP_AAL_LUT_BITS),
			.green = drm_color_lut_extract(lut[i].green, DISP_AAL_LUT_BITS),
			.blue = drm_color_lut_extract(lut[i].blue, DISP_AAL_LUT_BITS)
		};
		u32 word;

		word = FIELD_PREP(DISP_AAL_GAMMA_LUT_R, hwlut.red);
		word |= FIELD_PREP(DISP_AAL_GAMMA_LUT_G, hwlut.green);
		word |= FIELD_PREP(DISP_AAL_GAMMA_LUT_B, hwlut.blue);
		writel(word, aal->regs + DISP_AAL_GAMMA_LUT + i * 4);
	}

	cfg_val = readl(aal->regs + DISP_AAL_CFG);

	/* Enable the gamma table */
	cfg_val |= FIELD_PREP(AAL_GAMMA_LUT_EN, 1);

	/* Disable RELAY mode to pass the processed image */
	cfg_val &= ~AAL_RELAY_MODE;

	writel(cfg_val, aal->regs + DISP_AAL_CFG);
}

void mtk_aal_start(struct device *dev)
{
	struct mtk_disp_aal *aal = dev_get_drvdata(dev);

	if (aal->data && aal->data->mt6761) {
		WARN_ON(mtk_aal_start_f21(dev));
		return;
	}
	writel(AAL_EN, aal->regs + DISP_AAL_EN);
}

void mtk_aal_stop(struct device *dev)
{
	struct mtk_disp_aal *aal = dev_get_drvdata(dev);

	if (aal->data && aal->data->mt6761) {
		WARN_ON(mtk_aal_stop_f21(dev));
		return;
	}
	writel_relaxed(0x0, aal->regs + DISP_AAL_EN);
}

static int mtk_disp_aal_bind(struct device *dev, struct device *master,
			       void *data)
{
	return 0;
}

static void mtk_disp_aal_unbind(struct device *dev, struct device *master,
				  void *data)
{
}

static const struct component_ops mtk_disp_aal_component_ops = {
	.bind	= mtk_disp_aal_bind,
	.unbind = mtk_disp_aal_unbind,
};

static int mt6761_aal_validate_dt(struct platform_device *pdev)
{
	static const char * const names[] = { "clocks", "power-domains" };
	static const char * const cells[] = { "#clock-cells", "#power-domain-cells" };
	static const u32 ids[] = { 14, 3 };
	struct device *dev = &pdev->dev;
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	struct of_phandle_args args;
	unsigned int i;
	int ret;

	if (!res || res->start != 0x14011000 || resource_size(res) != 0x1000 ||
	    !dev->pm_domain || of_irq_count(dev->of_node) != 1)
		return -EINVAL;
	ret = of_irq_parse_one(dev->of_node, 0, &args);
	if (ret)
		return ret;
	ret = args.args_count == 3 && args.args[0] == 0 && args.args[1] == 166 &&
		args.args[2] == 8 ? 0 : -EINVAL;
	of_node_put(args.np);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		if (of_count_phandle_with_args(dev->of_node, names[i], cells[i]) != 1)
			return -EINVAL;
		ret = of_parse_phandle_with_args(dev->of_node, names[i], cells[i], 0, &args);
		if (ret)
			return ret;
		ret = args.args_count == 1 && args.args[0] == ids[i] ? 0 : -EINVAL;
		of_node_put(args.np);
		if (ret)
			return ret;
	}
	if (of_find_property(dev->of_node, "mediatek,gce-client-reg", NULL)) {
		ret = of_parse_phandle_with_fixed_args(dev->of_node, "mediatek,gce-client-reg",
						     3, 0, &args);
		if (ret)
			return ret;
		/* Captured GCE disp_dither_base covers the 0x1401xxxx window. */
		ret = args.args[0] == 2 && args.args[1] == 0x1000 && args.args[2] == 0x1000 ?
			0 : -EINVAL;
		of_node_put(args.np);
		if (ret)
			return ret;
	}
	return 0;
}

static int mtk_disp_aal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_disp_aal *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->data = of_device_get_match_data(dev);
	priv->dev = dev;
	if (priv->data && priv->data->mt6761) {
		ret = mt6761_aal_validate_dt(pdev);
		if (ret)
			return ret;
		priv->irq = platform_get_irq(pdev, 0);
		if (priv->irq < 0)
			return priv->irq;
		mutex_init(&priv->lock);
		spin_lock_init(&priv->irq_lock);
		spin_lock_init(&priv->hist_lock);
		init_waitqueue_head(&priv->hist_wq);
		priv->last_notified = 1023;
		priv->dirty_retrieved = true;
		priv->hist.backlight = -1;
		priv->hist.essStrengthIndex = priv->hist.ess_enable = priv->hist.dre_enable = 0xffff;
		priv->command[0] = priv->command[1] = priv->command[2] = 0xffff;
	}
	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to get aal clk\n");

	priv->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->regs))
		return dev_err_probe(dev, PTR_ERR(priv->regs),
				     "failed to ioremap aal\n");

#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	ret = cmdq_dev_get_client_reg(dev, &priv->cmdq_reg, 0);
	if (ret && priv->data && priv->data->mt6761 &&
	    of_find_property(dev->of_node, "mediatek,gce-client-reg", NULL))
		return ret;
	priv->cmdq_valid = !ret;
	if (ret)
		dev_dbg(dev, "get mediatek,gce-client-reg fail!\n");
#endif

	priv->data = of_device_get_match_data(dev);
	if (priv->data && priv->data->mt6761) {
		priv->backlight = devm_pwm_get(dev, "backlight");
		if (IS_ERR(priv->backlight))
			return dev_err_probe(dev, PTR_ERR(priv->backlight),
					     "Failed to acquire display PWM\n");
		ret = devm_request_irq(dev, priv->irq, mt6761_aal_irq, IRQF_NO_AUTOEN,
				       dev_name(dev), priv);
		if (ret)
			return ret;
		pm_runtime_enable(dev);
	}
	platform_set_drvdata(pdev, priv);
	ret = component_add(dev, &mtk_disp_aal_component_ops);
	if (ret) {
		if (priv->data && priv->data->mt6761)
			pm_runtime_disable(dev);
		platform_set_drvdata(pdev, NULL);
		return dev_err_probe(dev, ret, "Failed to add component\n");
	}

	return 0;
}

static void mtk_disp_aal_remove(struct platform_device *pdev)
{
	struct mtk_disp_aal *a = platform_get_drvdata(pdev);

	/* Wake service readers before component_del can wait for parent users. */
	if (a->data && a->data->mt6761) {
		WRITE_ONCE(a->dying, true);
		wake_up_interruptible(&a->hist_wq);
	}
	component_del(&pdev->dev, &mtk_disp_aal_component_ops);
	if (a->data && a->data->mt6761) {
		mtk_aal_unbind_ops_f21(&pdev->dev);
		pm_runtime_disable(&pdev->dev);
		wake_up_interruptible(&a->hist_wq);
	}
}

static const struct mtk_disp_aal_data mt8173_aal_driver_data = {
	.has_gamma = true,
};

static const struct of_device_id mtk_disp_aal_driver_dt_match[] = {
	{ .compatible = "mediatek,mt8173-disp-aal", .data = &mt8173_aal_driver_data },
	{ .compatible = "mediatek,mt8183-disp-aal" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_disp_aal_driver_dt_match);

struct platform_driver mtk_disp_aal_driver = {
	.probe		= mtk_disp_aal_probe,
	.remove		= mtk_disp_aal_remove,
	.driver		= {
		.name	= "mediatek-disp-aal",
		.of_match_table = mtk_disp_aal_driver_dt_match,
	},
};

static int mt6761_aal_suspend(struct device *dev)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&a->lock);
	ret = a->users || a->running || a->pending_packet ? -EBUSY : 0;
	mutex_unlock(&a->lock);
	return ret ? ret : pm_runtime_force_suspend(dev);
}
static const struct dev_pm_ops mt6761_aal_pm_ops = {
	SET_LATE_SYSTEM_SLEEP_PM_OPS(mt6761_aal_suspend, pm_runtime_force_resume)
};
static const struct mtk_disp_aal_data mt6761_aal_data = { .mt6761 = true };
static const struct of_device_id mt6761_disp_aal_dt_match[] = {
	{ .compatible = "mediatek,mt6761-disp-aal", .data = &mt6761_aal_data },
	{}
};
MODULE_DEVICE_TABLE(of, mt6761_disp_aal_dt_match);
struct platform_driver mt6761_disp_aal_driver = {
	.probe = mtk_disp_aal_probe,
	.remove = mtk_disp_aal_remove,
	.driver = {
		.name = "mt6761-disp-aal",
		.of_match_table = mt6761_disp_aal_dt_match,
		.pm = &mt6761_aal_pm_ops,
		.suppress_bind_attrs = true,
	},
};
