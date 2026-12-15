// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015 MediaTek Inc.
 */

#include <drm/drm_fourcc.h>

#include <linux/clk.h>
#include <linux/iopoll.h>
#include <linux/mutex.h>
#include <linux/math64.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox/mtk-cmdq-mailbox.h>
#include <linux/spinlock.h>
#include <linux/component.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/wait.h>

#include "mtk_crtc.h"
#include "mt6761_rdma.h"
#include "mt6761_rdma_golden.h"
#include "mtk_ddp_comp.h"
#include "mtk_disp_drv.h"
#include "mtk_drm_drv.h"

#define DISP_REG_RDMA_INT_ENABLE		0x0000
#define DISP_REG_RDMA_INT_STATUS		0x0004
#define RDMA_TARGET_LINE_INT				BIT(5)
#define RDMA_FIFO_UNDERFLOW_INT				BIT(4)
#define RDMA_EOF_ABNORMAL_INT				BIT(3)
#define RDMA_FRAME_END_INT				BIT(2)
#define RDMA_FRAME_START_INT				BIT(1)
#define RDMA_REG_UPDATE_INT				BIT(0)
#define DISP_REG_RDMA_GLOBAL_CON		0x0010
#define RDMA_ENGINE_EN					BIT(0)
#define RDMA_MODE_MEMORY				BIT(1)
#define DISP_REG_RDMA_SIZE_CON_0		0x0014
#define RDMA_MATRIX_ENABLE				BIT(17)
#define RDMA_MATRIX_INT_MTX_SEL				GENMASK(23, 20)
#define RDMA_MATRIX_INT_MTX_BT601_to_RGB		(6 << 20)
#define DISP_REG_RDMA_SIZE_CON_1		0x0018
#define DISP_REG_RDMA_TARGET_LINE		0x001c
#define DISP_RDMA_MEM_CON			0x0024
#define MEM_MODE_INPUT_FORMAT_RGB565			(0x000 << 4)
#define MEM_MODE_INPUT_FORMAT_RGB888			(0x001 << 4)
#define MEM_MODE_INPUT_FORMAT_RGBA8888			(0x002 << 4)
#define MEM_MODE_INPUT_FORMAT_ARGB8888			(0x003 << 4)
#define MEM_MODE_INPUT_FORMAT_UYVY			(0x004 << 4)
#define MEM_MODE_INPUT_FORMAT_YUYV			(0x005 << 4)
#define MEM_MODE_INPUT_SWAP				BIT(8)
#define DISP_RDMA_MEM_SRC_PITCH			0x002c
#define DISP_RDMA_MEM_GMC_SETTING_0		0x0030
#define DISP_REG_RDMA_FIFO_CON			0x0040
#define RDMA_FIFO_UNDERFLOW_EN				BIT(31)
#define RDMA_FIFO_PSEUDO_SIZE(bytes)			(((bytes) / 16) << 16)
#define RDMA_OUTPUT_VALID_FIFO_THRESHOLD(bytes)		((bytes) / 16)
#define RDMA_FIFO_SIZE(rdma)			((rdma)->data->fifo_size)
#define DISP_RDMA_MEM_START_ADDR		0x0f00

#define RDMA_MEM_GMC				0x40402020

static const u32 mt8173_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_BGRX8888,
	DRM_FORMAT_BGRA8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_RGB888,
	DRM_FORMAT_BGR888,
	DRM_FORMAT_RGB565,
	DRM_FORMAT_UYVY,
	DRM_FORMAT_YUYV,
};

struct mtk_disp_rdma_data {
	bool mt6761;
	unsigned int fifo_size;
	const u32 *formats;
	size_t num_formats;
};

/*
 * struct mtk_disp_rdma - DISP_RDMA driver structure
 * @data: local driver data
 */
struct mtk_disp_rdma {
	struct device *dev;
	struct mutex lock;
	spinlock_t callback_lock;
	unsigned int users;
	int irq;
	bool configured, running, faulted, irq_enabled, vblank_enabled, cmdq_valid;
	wait_queue_head_t frame_wait;
	atomic_t first_frame;
	atomic_t underflows, abnormal, irq_events[7];
	void (*irq_callback)(u32 status, void *data);
	void *irq_callback_data;
	struct cmdq_pkt *pending_packet;
	unsigned int pending_kind;
	struct mt6761_rdma_config current_config, pending_config;
	struct clk			*clk;
	void __iomem			*regs;
	struct cmdq_client_reg		cmdq_reg;
	const struct mtk_disp_rdma_data	*data;
	void				(*vblank_cb)(void *data);
	void				*vblank_cb_data;
	u32				fifo_size;
};

#include "mt6761_rdma_native.h"

static irqreturn_t mtk_disp_rdma_irq_handler(int irq, void *dev_id)
{
	struct mtk_disp_rdma *priv = dev_id;

	if (priv->data->mt6761)
		return mt6761_rdma_irq(priv);

	/* Clear frame completion interrupt */
	writel(0x0, priv->regs + DISP_REG_RDMA_INT_STATUS);

	if (!priv->vblank_cb)
		return IRQ_NONE;

	priv->vblank_cb(priv->vblank_cb_data);

	return IRQ_HANDLED;
}

static void rdma_update_bits(struct device *dev, unsigned int reg,
			     unsigned int mask, unsigned int val)
{
	struct mtk_disp_rdma *rdma = dev_get_drvdata(dev);
	unsigned int tmp = readl(rdma->regs + reg);

	tmp = (tmp & ~mask) | (val & mask);
	writel(tmp, rdma->regs + reg);
}

void mtk_rdma_register_vblank_cb(struct device *dev,
				 void (*vblank_cb)(void *),
				 void *vblank_cb_data)
{
	struct mtk_disp_rdma *rdma = dev_get_drvdata(dev);

	if (rdma->data->mt6761) {
		unsigned long flags;

		spin_lock_irqsave(&rdma->callback_lock, flags);
		rdma->vblank_cb_data = vblank_cb_data;
		rdma->vblank_cb = vblank_cb;
		spin_unlock_irqrestore(&rdma->callback_lock, flags);
		return;
	}
	rdma->vblank_cb = vblank_cb;
	rdma->vblank_cb_data = vblank_cb_data;
}

void mtk_rdma_unregister_vblank_cb(struct device *dev)
{
	struct mtk_disp_rdma *rdma = dev_get_drvdata(dev);

	if (rdma->data->mt6761) {
		unsigned long flags;

		spin_lock_irqsave(&rdma->callback_lock, flags);
		rdma->vblank_cb = NULL;
		rdma->vblank_cb_data = NULL;
		spin_unlock_irqrestore(&rdma->callback_lock, flags);
		synchronize_irq(rdma->irq);
		return;
	}
	rdma->vblank_cb = NULL;
	rdma->vblank_cb_data = NULL;
}

void mtk_rdma_enable_vblank(struct device *dev)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);

	if (r->data->mt6761) {
		unsigned long flags;

		spin_lock_irqsave(&r->callback_lock, flags);
		r->vblank_enabled = true;
		spin_unlock_irqrestore(&r->callback_lock, flags);
		return;
	}
	rdma_update_bits(dev, DISP_REG_RDMA_INT_ENABLE, RDMA_FRAME_END_INT,
			 RDMA_FRAME_END_INT);
}

void mtk_rdma_disable_vblank(struct device *dev)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);

	if (r->data->mt6761) {
		unsigned long flags;

		spin_lock_irqsave(&r->callback_lock, flags);
		r->vblank_enabled = false;
		spin_unlock_irqrestore(&r->callback_lock, flags);
		synchronize_irq(r->irq);
		return;
	}
	rdma_update_bits(dev, DISP_REG_RDMA_INT_ENABLE, RDMA_FRAME_END_INT, 0);
}

const u32 *mtk_rdma_get_formats(struct device *dev)
{
	struct mtk_disp_rdma *rdma = dev_get_drvdata(dev);

	return rdma->data->formats;
}

size_t mtk_rdma_get_num_formats(struct device *dev)
{
	struct mtk_disp_rdma *rdma = dev_get_drvdata(dev);

	return rdma->data->num_formats;
}

int mtk_rdma_clk_enable(struct device *dev)
{
	struct mtk_disp_rdma *rdma = dev_get_drvdata(dev);

	if (rdma->data->mt6761)
		return mt6761_rdma_clk_enable(rdma);
	return clk_prepare_enable(rdma->clk);
}

void mtk_rdma_clk_disable(struct device *dev)
{
	struct mtk_disp_rdma *rdma = dev_get_drvdata(dev);

	if (rdma->data->mt6761) {
		WARN_ON(mtk_rdma_clk_disable_f21(dev));
		return;
	}
	clk_disable_unprepare(rdma->clk);
}

void mtk_rdma_start(struct device *dev)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);

	if (r->data->mt6761) {
		WARN_ON(mtk_rdma_start_f21(dev));
		return;
	}
	rdma_update_bits(dev, DISP_REG_RDMA_GLOBAL_CON, RDMA_ENGINE_EN,
			 RDMA_ENGINE_EN);
}

void mtk_rdma_stop(struct device *dev)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);

	if (r->data->mt6761) {
		WARN_ON(mtk_rdma_stop_f21(dev));
		return;
	}
	rdma_update_bits(dev, DISP_REG_RDMA_GLOBAL_CON, RDMA_ENGINE_EN, 0);
}

void mtk_rdma_config(struct device *dev, unsigned int width,
		     unsigned int height, unsigned int vrefresh,
		     unsigned int bpc, struct cmdq_pkt *cmdq_pkt)
{
	unsigned int threshold;
	unsigned int reg;
	struct mtk_disp_rdma *rdma = dev_get_drvdata(dev);
	u32 rdma_fifo_size;

	if (rdma->data->mt6761) {
		dev_err(dev, "F21 requires explicit mtk_rdma_config_f21 policy\n");
		return;
	}
	mtk_ddp_write_mask(cmdq_pkt, width, &rdma->cmdq_reg, rdma->regs,
			   DISP_REG_RDMA_SIZE_CON_0, 0xfff);
	mtk_ddp_write_mask(cmdq_pkt, height, &rdma->cmdq_reg, rdma->regs,
			   DISP_REG_RDMA_SIZE_CON_1, 0xfffff);

	if (rdma->fifo_size)
		rdma_fifo_size = rdma->fifo_size;
	else
		rdma_fifo_size = RDMA_FIFO_SIZE(rdma);

	/*
	 * Enable FIFO underflow since DSI and DPI can't be blocked.
	 * Keep the FIFO pseudo size reset default of 8 KiB. Set the
	 * output threshold to 70% of max fifo size to make sure the
	 * threhold will not overflow
	 */
	threshold = rdma_fifo_size * 7 / 10;
	reg = RDMA_FIFO_UNDERFLOW_EN |
	      RDMA_FIFO_PSEUDO_SIZE(rdma_fifo_size) |
	      RDMA_OUTPUT_VALID_FIFO_THRESHOLD(threshold);
	mtk_ddp_write(cmdq_pkt, reg, &rdma->cmdq_reg, rdma->regs, DISP_REG_RDMA_FIFO_CON);
}

static unsigned int rdma_fmt_convert(struct mtk_disp_rdma *rdma,
				     unsigned int fmt)
{
	/* The return value in switch "MEM_MODE_INPUT_FORMAT_XXX"
	 * is defined in mediatek HW data sheet.
	 * The alphabet order in XXX is no relation to data
	 * arrangement in memory.
	 */
	switch (fmt) {
	default:
	case DRM_FORMAT_RGB565:
		return MEM_MODE_INPUT_FORMAT_RGB565;
	case DRM_FORMAT_BGR565:
		return MEM_MODE_INPUT_FORMAT_RGB565 | MEM_MODE_INPUT_SWAP;
	case DRM_FORMAT_RGB888:
		return MEM_MODE_INPUT_FORMAT_RGB888;
	case DRM_FORMAT_BGR888:
		return MEM_MODE_INPUT_FORMAT_RGB888 | MEM_MODE_INPUT_SWAP;
	case DRM_FORMAT_RGBX8888:
	case DRM_FORMAT_RGBA8888:
		return MEM_MODE_INPUT_FORMAT_ARGB8888;
	case DRM_FORMAT_BGRX8888:
	case DRM_FORMAT_BGRA8888:
		return MEM_MODE_INPUT_FORMAT_ARGB8888 | MEM_MODE_INPUT_SWAP;
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
		return MEM_MODE_INPUT_FORMAT_RGBA8888;
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
		return MEM_MODE_INPUT_FORMAT_RGBA8888 | MEM_MODE_INPUT_SWAP;
	case DRM_FORMAT_UYVY:
		return MEM_MODE_INPUT_FORMAT_UYVY;
	case DRM_FORMAT_YUYV:
		return MEM_MODE_INPUT_FORMAT_YUYV;
	}
}

unsigned int mtk_rdma_layer_nr(struct device *dev)
{
	return 1;
}

void mtk_rdma_layer_config(struct device *dev, unsigned int idx,
			   struct mtk_plane_state *state,
			   struct cmdq_pkt *cmdq_pkt)
{
	struct mtk_disp_rdma *rdma = dev_get_drvdata(dev);
	struct mtk_plane_pending_state *pending = &state->pending;
	unsigned int addr = pending->addr;
	unsigned int pitch = pending->pitch & 0xffff;
	unsigned int fmt = pending->format;
	unsigned int con;

	if (rdma->data->mt6761) {
		dev_err(dev, "F21 requires explicit mtk_rdma_config_f21 plane policy\n");
		return;
	}
	con = rdma_fmt_convert(rdma, fmt);
	mtk_ddp_write_relaxed(cmdq_pkt, con, &rdma->cmdq_reg, rdma->regs, DISP_RDMA_MEM_CON);

	if (fmt == DRM_FORMAT_UYVY || fmt == DRM_FORMAT_YUYV) {
		mtk_ddp_write_mask(cmdq_pkt, RDMA_MATRIX_ENABLE, &rdma->cmdq_reg, rdma->regs,
				   DISP_REG_RDMA_SIZE_CON_0,
				   RDMA_MATRIX_ENABLE);
		mtk_ddp_write_mask(cmdq_pkt, RDMA_MATRIX_INT_MTX_BT601_to_RGB,
				   &rdma->cmdq_reg, rdma->regs, DISP_REG_RDMA_SIZE_CON_0,
				   RDMA_MATRIX_INT_MTX_SEL);
	} else {
		mtk_ddp_write_mask(cmdq_pkt, 0, &rdma->cmdq_reg, rdma->regs,
				   DISP_REG_RDMA_SIZE_CON_0,
				   RDMA_MATRIX_ENABLE);
	}
	mtk_ddp_write_relaxed(cmdq_pkt, addr, &rdma->cmdq_reg, rdma->regs,
			      DISP_RDMA_MEM_START_ADDR);
	mtk_ddp_write_relaxed(cmdq_pkt, pitch, &rdma->cmdq_reg, rdma->regs,
			      DISP_RDMA_MEM_SRC_PITCH);
	mtk_ddp_write(cmdq_pkt, RDMA_MEM_GMC, &rdma->cmdq_reg, rdma->regs,
		      DISP_RDMA_MEM_GMC_SETTING_0);
	mtk_ddp_write_mask(cmdq_pkt, RDMA_MODE_MEMORY, &rdma->cmdq_reg, rdma->regs,
			   DISP_REG_RDMA_GLOBAL_CON, RDMA_MODE_MEMORY);

}

static int mtk_disp_rdma_bind(struct device *dev, struct device *master,
			      void *data)
{
	return 0;

}

static void mtk_disp_rdma_unbind(struct device *dev, struct device *master,
				 void *data)
{
}

static const struct component_ops mtk_disp_rdma_component_ops = {
	.bind	= mtk_disp_rdma_bind,
	.unbind = mtk_disp_rdma_unbind,
};

static int mt6761_rdma_validate_dt(struct platform_device *pdev)
{
	static const char * const properties[] = { "clocks", "power-domains", "iommus" };
	static const char * const cell_names[] = {
		"#clock-cells", "#power-domain-cells", "#iommu-cells",
	};
	static const u32 ids[] = { 10, 3, 2 };
	struct device *dev = &pdev->dev;
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	struct of_phandle_args args;
	unsigned int i;
	int ret;

	if (!res || res->start != 0x1400d000 || resource_size(res) != 0x1000 ||
	    !dev->pm_domain ||
	    of_find_property(dev->of_node, "mediatek,rdma-fifo-size", NULL))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(properties); i++) {
		if (of_count_phandle_with_args(dev->of_node, properties[i], cell_names[i]) != 1)
			return -EINVAL;
		ret = of_parse_phandle_with_args(dev->of_node, properties[i], cell_names[i], 0,
					 &args);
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
		/* Fitted GCE mmsys_config_base maps 0x14000000 to subsystem1.
		 * Reject truncation by cmdq_dev_get_client_reg's u8/u16 fields.
		 */
		ret = args.args[0] == 1 && args.args[1] == 0xd000 &&
			args.args[2] == 0x1000 ? 0 : -EINVAL;
		of_node_put(args.np);
		if (ret)
			return ret;
	}
	return 0;
}

static int mtk_disp_rdma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_disp_rdma *priv;
	int irq;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->data = of_device_get_match_data(dev);
	priv->dev = dev;
	mutex_init(&priv->lock);
	spin_lock_init(&priv->callback_lock);
	if (priv->data->mt6761) {
		init_waitqueue_head(&priv->frame_wait);
		ret = mt6761_rdma_validate_dt(pdev);
		if (ret)
			return ret;
	}
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	priv->irq = irq;
	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to get rdma clk\n");

	priv->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->regs))
		return dev_err_probe(dev, PTR_ERR(priv->regs),
				     "failed to ioremap rdma\n");
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	ret = cmdq_dev_get_client_reg(dev, &priv->cmdq_reg, 0);
	if (ret && priv->data->mt6761 &&
	    of_find_property(dev->of_node, "mediatek,gce-client-reg", NULL))
		return ret;
	priv->cmdq_valid = !ret;
	if (ret)
		dev_dbg(dev, "get mediatek,gce-client-reg fail!\n");
#endif

	ret = of_property_read_u32(dev->of_node,
				   "mediatek,rdma-fifo-size",
				   &priv->fifo_size);
	if (ret && (ret != -EINVAL))
		return dev_err_probe(dev, ret, "Failed to get rdma fifo size\n");

	/* F21 cold probe must not access an unpowered controller. */
	if (!priv->data->mt6761) {
		writel(0x0, priv->regs + DISP_REG_RDMA_INT_ENABLE);
		writel(0x0, priv->regs + DISP_REG_RDMA_INT_STATUS);
	}

	ret = devm_request_irq(dev, irq, mtk_disp_rdma_irq_handler,
			       priv->data->mt6761 ? IRQF_NO_AUTOEN : IRQF_TRIGGER_NONE,
			       dev_name(dev), priv);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to request irq %d\n", irq);

	priv->data = of_device_get_match_data(dev);

	platform_set_drvdata(pdev, priv);

	pm_runtime_enable(dev);

	ret = component_add(dev, &mtk_disp_rdma_component_ops);
	if (ret) {
		pm_runtime_disable(dev);
		if (priv->data->mt6761)
			platform_set_drvdata(pdev, NULL);
		return dev_err_probe(dev, ret, "Failed to add component\n");
	}

	return 0;
}

static void mtk_disp_rdma_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &mtk_disp_rdma_component_ops);

	pm_runtime_disable(&pdev->dev);
}

static int mt6761_rdma_system_suspend(struct device *dev)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);
	int ret;

	if (!r->data->mt6761)
		return 0;
	mutex_lock(&r->lock);
	/* The DRM master must quiesce and release the pipeline first. */
	ret = r->users || r->running || r->pending_packet ? -EBUSY : 0;
	mutex_unlock(&r->lock);
	return ret ? ret : pm_runtime_force_suspend(dev);
}

static int mt6761_rdma_system_resume(struct device *dev)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);

	return r->data->mt6761 ? pm_runtime_force_resume(dev) : 0;
}

static const struct dev_pm_ops mt6761_rdma_pm_ops = {
	SET_LATE_SYSTEM_SLEEP_PM_OPS(mt6761_rdma_system_suspend, mt6761_rdma_system_resume)
};

static const u32 mt6761_rdma_formats[] = {
	DRM_FORMAT_RGB565, DRM_FORMAT_BGR565, DRM_FORMAT_RGB888, DRM_FORMAT_BGR888,
	DRM_FORMAT_XRGB8888, DRM_FORMAT_ARGB8888, DRM_FORMAT_XBGR8888, DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGBX8888, DRM_FORMAT_RGBA8888, DRM_FORMAT_BGRX8888, DRM_FORMAT_BGRA8888,
	DRM_FORMAT_UYVY, DRM_FORMAT_VYUY, DRM_FORMAT_YUYV, DRM_FORMAT_YVYU,
};
static const struct mtk_disp_rdma_data mt6761_rdma_driver_data = {
	.mt6761 = true,
	.fifo_size = 384 * 16,
	.formats = mt6761_rdma_formats,
	.num_formats = ARRAY_SIZE(mt6761_rdma_formats),
};

static const struct mtk_disp_rdma_data mt2701_rdma_driver_data = {
	.fifo_size = SZ_4K,
	.formats = mt8173_formats,
	.num_formats = ARRAY_SIZE(mt8173_formats),
};

static const struct mtk_disp_rdma_data mt8173_rdma_driver_data = {
	.fifo_size = SZ_8K,
	.formats = mt8173_formats,
	.num_formats = ARRAY_SIZE(mt8173_formats),
};

static const struct mtk_disp_rdma_data mt8183_rdma_driver_data = {
	.fifo_size = 5 * SZ_1K,
	.formats = mt8173_formats,
	.num_formats = ARRAY_SIZE(mt8173_formats),
};

static const struct mtk_disp_rdma_data mt8195_rdma_driver_data = {
	.fifo_size = 1920,
	.formats = mt8173_formats,
	.num_formats = ARRAY_SIZE(mt8173_formats),
};

static const struct of_device_id mtk_disp_rdma_driver_dt_match[] = {
	{ .compatible = "mediatek,mt2701-disp-rdma",
	  .data = &mt2701_rdma_driver_data},
	{ .compatible = "mediatek,mt8173-disp-rdma",
	  .data = &mt8173_rdma_driver_data},
	{ .compatible = "mediatek,mt8183-disp-rdma",
	  .data = &mt8183_rdma_driver_data},
	{ .compatible = "mediatek,mt8195-disp-rdma",
	  .data = &mt8195_rdma_driver_data},
	{},
};
MODULE_DEVICE_TABLE(of, mtk_disp_rdma_driver_dt_match);

struct platform_driver mtk_disp_rdma_driver = {
	.probe		= mtk_disp_rdma_probe,
	.remove		= mtk_disp_rdma_remove,
	.driver		= {
		.name	= "mediatek-disp-rdma",
		.of_match_table = mtk_disp_rdma_driver_dt_match,
	},
};

/* A fixed F21 DMA engine gets its own bind/PM policy; other SoCs keep theirs. */
static const struct of_device_id mt6761_disp_rdma_dt_match[] = {
	{ .compatible = "mediatek,mt6761-disp-rdma", .data = &mt6761_rdma_driver_data },
	{}
};
MODULE_DEVICE_TABLE(of, mt6761_disp_rdma_dt_match);

struct platform_driver mt6761_disp_rdma_driver = {
	.probe = mtk_disp_rdma_probe,
	.remove = mtk_disp_rdma_remove,
	.driver = {
		.name = "mt6761-disp-rdma",
		.of_match_table = mt6761_disp_rdma_dt_match,
		.pm = &mt6761_rdma_pm_ops,
		.suppress_bind_attrs = true,
	},
};
