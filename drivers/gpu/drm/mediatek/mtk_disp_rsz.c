// SPDX-License-Identifier: GPL-2.0
/*
 * MT6761 DISP_RSZ0 native DRM component.
 * Derived from MediaTek ddp_rsz.c, Copyright (c) 2019 MediaTek Inc.
 * Native adaptation Copyright 2026 alltechdev.
 */
#include <linux/clk.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/math64.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox/mtk-cmdq-mailbox.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk-cmdq.h>

#include "mtk_ddp_comp.h"
#include "mtk_disp_rsz.h"
#include "mt6761_rsz_math.h"

#define RSZ_ENABLE 0x000
#define RSZ_EN BIT(0)
#define RSZ_RESET BIT(16)
#define RSZ_CONTROL_1 0x004
#define RSZ_HORIZONTAL_EN BIT(0)
#define RSZ_VERTICAL_EN BIT(1)
#define RSZ_TABLE_H BIT(16)
#define RSZ_TABLE_V BIT(21)
#define RSZ_CONTROL_2 0x008
#define RSZ_POWER_SAVING BIT(9)
#define RSZ_RGB_8BIT BIT(28)
#define RSZ_INPUT_IMAGE 0x010
#define RSZ_OUTPUT_IMAGE 0x014
#define RSZ_HORIZONTAL_STEP 0x018
#define RSZ_VERTICAL_STEP 0x01c
#define RSZ_HORIZONTAL_INTEGER 0x020
#define RSZ_HORIZONTAL_SUBPIXEL 0x024
#define RSZ_VERTICAL_INTEGER 0x028
#define RSZ_VERTICAL_SUBPIXEL 0x02c
#define RSZ_DEBUG_SEL 0x044
#define RSZ_SHADOW_CTRL 0x0f0
#define RSZ_BYPASS_SHADOW BIT(0)
#define RSZ_MAX_SCALED_WIDTH 736
#define RSZ_MAX_SCALED_HEIGHT 4096

struct mtk_disp_rsz {
	struct device *dev;
	struct clk *clk;
	void __iomem *regs;
	struct cmdq_client_reg cmdq_reg;
	/* Serializes power/clock ownership, configuration and final teardown. */
	struct mutex lock;
	unsigned int users;
	bool configured;
	bool running;
	bool cmdq_valid;
};

int mtk_rsz_check_scale(u32 in_w, u32 in_h, u32 out_w, u32 out_h, unsigned int bpc)
{
	bool scaling = in_w != out_w || in_h != out_h;

	if (!in_w || !in_h || !out_w || !out_h || in_w > 65535 || in_h > 65535 ||
	    out_w > 65535 || out_h > 65535 || in_w > out_w || in_h > out_h)
		return -EINVAL;
	if (bpc != 8 && bpc != 9 && bpc != 10)
		return -EINVAL;
	if (scaling && (in_w > RSZ_MAX_SCALED_WIDTH || in_h > RSZ_MAX_SCALED_HEIGHT))
		return -ERANGE;
	return 0;
}

int mtk_rsz_clk_enable(struct device *dev)
{
	struct mtk_disp_rsz *rsz = dev_get_drvdata(dev);
	int error = 0;

	mutex_lock(&rsz->lock);
	if (rsz->users) {
		rsz->users++;
		goto unlock;
	}
	error = pm_runtime_resume_and_get(dev);
	if (error < 0)
		goto unlock;
	error = clk_prepare_enable(rsz->clk);
	if (error) {
		pm_runtime_put(dev);
		goto unlock;
	}
	/* Reset with power/clock retained across the required pulse delay. */
	writel(RSZ_RESET, rsz->regs + RSZ_ENABLE);
	usleep_range(100, 200);
	writel(0, rsz->regs + RSZ_ENABLE);
	rsz->users = 1;
	rsz->configured = false;
	rsz->running = false;
unlock:
	mutex_unlock(&rsz->lock);
	return error;
}

void mtk_rsz_clk_disable(struct device *dev)
{
	struct mtk_disp_rsz *rsz = dev_get_drvdata(dev);

	mutex_lock(&rsz->lock);
	if (WARN_ON(!rsz->users) || --rsz->users)
		goto unlock;
	writel(0, rsz->regs + RSZ_ENABLE);
	rsz->running = false;
	rsz->configured = false;
	clk_disable_unprepare(rsz->clk);
	pm_runtime_put(dev);
unlock:
	mutex_unlock(&rsz->lock);
}

int mtk_rsz_config_scale(struct device *dev, u32 in_w, u32 in_h, u32 out_w,
			 u32 out_h, unsigned int bpc, struct cmdq_pkt *packet)
{
	struct mtk_disp_rsz *rsz = dev_get_drvdata(dev);
	struct mt6761_rsz_tile horizontal[2], vertical[2];
	static const u32 offsets[] = {
		RSZ_CONTROL_1, RSZ_CONTROL_2, RSZ_INPUT_IMAGE, RSZ_OUTPUT_IMAGE,
		RSZ_HORIZONTAL_STEP, RSZ_VERTICAL_STEP, RSZ_HORIZONTAL_INTEGER,
		RSZ_HORIZONTAL_SUBPIXEL, RSZ_VERTICAL_INTEGER, RSZ_VERTICAL_SUBPIXEL,
	};
	u32 values[ARRAY_SIZE(offsets)], control = 0, color;
	size_t checkpoint = 0;
	unsigned int i;
	int error = mtk_rsz_check_scale(in_w, in_h, out_w, out_h, bpc);

	if (error)
		return error;
	error = mt6761_rsz_tile_params(in_w, out_w, false, horizontal);
	if (!error)
		error = mt6761_rsz_tile_params(in_h, out_h, false, vertical);
	if (error)
		return error;
	if (in_w != out_w)
		control |= RSZ_HORIZONTAL_EN;
	if (in_h != out_h)
		control |= RSZ_VERTICAL_EN;
	if (bpc == 10)
		control |= RSZ_TABLE_H | RSZ_TABLE_V;
	color = bpc == 10 ? 0 : RSZ_POWER_SAVING;
	if (bpc == 8)
		color |= RSZ_RGB_8BIT;

	mutex_lock(&rsz->lock);
	if (!rsz->users) {
		error = -EHOSTDOWN;
		goto unlock;
	}
	if (packet && (!IS_REACHABLE(CONFIG_MTK_CMDQ) || !rsz->cmdq_valid)) {
		error = -EOPNOTSUPP;
		goto unlock;
	}
	if (packet) {
		if (!packet->va_base || packet->cmd_buf_size > packet->buf_size ||
		    packet->cmd_buf_size % CMDQ_INST_SIZE ||
		    ARRAY_SIZE(offsets) * CMDQ_INST_SIZE >
			packet->buf_size - packet->cmd_buf_size ||
		    rsz->cmdq_reg.size < RSZ_VERTICAL_SUBPIXEL + sizeof(u32) ||
		    rsz->cmdq_reg.offset % sizeof(u32) ||
		    rsz->cmdq_reg.offset > 0xffff - RSZ_VERTICAL_SUBPIXEL) {
			error = -ENOSPC;
			goto unlock;
		}
		checkpoint = packet->cmd_buf_size;
	}
	values[0] = control;
	values[1] = color;
	values[2] = in_h << 16 | in_w;
	values[3] = out_h << 16 | out_w;
	values[4] = horizontal[0].step;
	values[5] = vertical[0].step;
	values[6] = horizontal[0].int_offset;
	values[7] = horizontal[0].sub_offset;
	values[8] = vertical[0].int_offset;
	values[9] = vertical[0].sub_offset;
	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
		if (packet)
			error = cmdq_pkt_write(packet, rsz->cmdq_reg.subsys,
					       rsz->cmdq_reg.offset + offsets[i], values[i]);
		else
#endif
			writel(values[i], rsz->regs + offsets[i]);
		if (error) {
			/* The caller owns one not-yet-submitted packet. Roll back
			 * our logical suffix; bytes past its size are not executed.
			 */
			if (packet)
				packet->cmd_buf_size = checkpoint;
			goto unlock;
		}
	}
	rsz->configured = true;
unlock:
	mutex_unlock(&rsz->lock);
	return error;
}

void mtk_rsz_config(struct device *dev, unsigned int width, unsigned int height,
		    unsigned int vrefresh, unsigned int bpc, struct cmdq_pkt *packet)
{
	int error = mtk_rsz_config_scale(dev, width, height, width, height, bpc, packet);

	if (error)
		dev_err(dev, "RSZ configuration rejected (%d)\n", error);
}

void mtk_rsz_start(struct device *dev)
{
	struct mtk_disp_rsz *rsz = dev_get_drvdata(dev);

	mutex_lock(&rsz->lock);
	if (WARN_ON(!rsz->users || !rsz->configured))
		goto unlock;
	writel(RSZ_BYPASS_SHADOW, rsz->regs + RSZ_SHADOW_CTRL);
	writel(RSZ_EN, rsz->regs + RSZ_ENABLE);
	writel(3, rsz->regs + RSZ_DEBUG_SEL);
	rsz->running = true;
unlock:
	mutex_unlock(&rsz->lock);
}

void mtk_rsz_stop(struct device *dev)
{
	struct mtk_disp_rsz *rsz = dev_get_drvdata(dev);

	mutex_lock(&rsz->lock);
	if (rsz->users)
		writel(0, rsz->regs + RSZ_ENABLE);
	rsz->running = false;
	mutex_unlock(&rsz->lock);
}

static int mtk_rsz_bind(struct device *dev, struct device *master, void *data)
{
	return 0;
}

static void mtk_rsz_unbind(struct device *dev, struct device *master, void *data)
{
}

static const struct component_ops mtk_rsz_component_ops = {
	.bind = mtk_rsz_bind,
	.unbind = mtk_rsz_unbind,
};

static int mtk_disp_rsz_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_disp_rsz *rsz;
	int error;

	if (!dev->pm_domain)
		return dev_err_probe(dev, -EPROBE_DEFER, "RSZ power domain is not attached\n");
	rsz = devm_kzalloc(dev, sizeof(*rsz), GFP_KERNEL);
	if (!rsz)
		return -ENOMEM;
	rsz->dev = dev;
	mutex_init(&rsz->lock);
	rsz->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(rsz->clk))
		return dev_err_probe(dev, PTR_ERR(rsz->clk), "Failed to get RSZ clock\n");
	rsz->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(rsz->regs))
		return PTR_ERR(rsz->regs);
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	error = cmdq_dev_get_client_reg(dev, &rsz->cmdq_reg, 0);
	if (error == -EPROBE_DEFER)
		return error;
	rsz->cmdq_valid = !error;
#endif
	platform_set_drvdata(pdev, rsz);
	pm_runtime_enable(dev);
	error = component_add(dev, &mtk_rsz_component_ops);
	if (error)
		pm_runtime_disable(dev);
	return error;
}

static void mtk_disp_rsz_remove(struct platform_device *pdev)
{
	struct mtk_disp_rsz *rsz = platform_get_drvdata(pdev);

	component_del(&pdev->dev, &mtk_rsz_component_ops);
	mutex_lock(&rsz->lock);
	if (rsz->users) {
		writel(0, rsz->regs + RSZ_ENABLE);
		rsz->users = 0;
		rsz->running = false;
		clk_disable_unprepare(rsz->clk);
		pm_runtime_put(&pdev->dev);
	}
	mutex_unlock(&rsz->lock);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id mtk_disp_rsz_match[] = {
	{ .compatible = "mediatek,mt6761-disp-rsz" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_disp_rsz_match);

struct platform_driver mtk_disp_rsz_driver = {
	.probe = mtk_disp_rsz_probe,
	.remove = mtk_disp_rsz_remove,
	.driver = {
		.name = "mediatek-disp-rsz",
		.of_match_table = mtk_disp_rsz_match,
	},
};
