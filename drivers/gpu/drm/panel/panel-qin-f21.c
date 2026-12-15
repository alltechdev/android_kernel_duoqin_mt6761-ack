// SPDX-License-Identifier: GPL-2.0
/*
 * Qin F21 Pro two-lane video panel. Timing and reset sequence adapted
 * from the F21 MediaTek nt35695B_fhd_dsi_vdo_auo_rt5081 LCM driver.
 *
 * Copyright (c) 2019 MediaTek Inc.
 * Copyright (c) 2025 Ben Grisdale <bengris32@protonmail.ch>
 */
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <soc/mediatek/mt6761-smi.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#include "panel-qin-f21-sequence.h"

#define F21_BIAS_UV 5400000

struct f21_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct reset_control *reset;
	struct regulator *positive;
	struct regulator *negative;
	bool pos_on;
	bool neg_on;
	bool initialized;
	bool resume;
};

static void f21_delay_ms(unsigned int ms)
{
	if (ms < 20)
		usleep_range(ms * 1000, ms * 1100);
	else
		msleep(ms);
}

static int f21_write(void *ctx, int generic, const unsigned char *data, unsigned int len)
{
	struct f21_panel *p = ctx;
	ssize_t ret;

	if (generic)
		ret = mipi_dsi_generic_write(p->dsi, data, len);
	else
		ret = mipi_dsi_dcs_write_buffer(p->dsi, data, len);

	/* mtk_dsi_host_transfer returns zero for a completed write. */
	if (ret < 0)
		return ret;
	return ret && ret != len ? -EIO : 0;
}

static int f21_bias_off(struct f21_panel *p)
{
	int ret;

	/* Keep the positive rail if the negative rail cannot be removed. */
	if (p->neg_on) {
		ret = regulator_disable(p->negative);
		if (ret)
			return ret;
		p->neg_on = false;
	}
	if (p->pos_on) {
		ret = regulator_disable(p->positive);
		if (ret)
			return ret;
		p->pos_on = false;
	}
	return 0;
}

static int f21_bias_on(struct f21_panel *p)
{
	int ret;

	ret = regulator_set_voltage(p->positive, F21_BIAS_UV, F21_BIAS_UV);
	if (ret)
		return ret;
	ret = regulator_set_voltage(p->negative, F21_BIAS_UV, F21_BIAS_UV);
	if (ret)
		return ret;
	ret = regulator_enable(p->positive);
	if (ret)
		return ret;
	p->pos_on = true;
	ret = regulator_enable(p->negative);
	if (ret)
		return ret;
	p->neg_on = true;
	return 0;
}

static int f21_reset_sequence(struct f21_panel *p)
{
	int ret;

	ret = reset_control_deassert(p->reset);
	if (ret)
		return ret;
	f21_delay_ms(10);
	ret = reset_control_assert(p->reset);
	if (ret)
		return ret;
	msleep(50);
	ret = reset_control_deassert(p->reset);
	if (ret)
		return ret;
	msleep(120);
	return 0;
}

/*
 * LK initializes the panel before drawing the logo. A moving scanline
 * alone cannot establish that the glass is awake after the bias transfer.
 * DCS 0x0a bit 4 denotes sleep-out. Ignore reserved and booster bits.
 */
static bool f21_can_adopt(struct f21_panel *p)
{
	const u8 active = MIPI_DSI_DCS_POWER_MODE_DISPLAY |
			  MIPI_DSI_DCS_POWER_MODE_NORMAL |
			  MIPI_DSI_DCS_POWER_MODE_SLEEP;
	const u8 mask = active | MIPI_DSI_DCS_POWER_MODE_PARTIAL |
			MIPI_DSI_DCS_POWER_MODE_IDLE;
	u8 mode = 0;
	int ret;

	ret = mipi_dsi_dcs_get_power_mode(p->dsi, &mode);
	return !ret && (mode & mask) == active;
}

static int f21_prepare(struct drm_panel *panel)
{
	struct f21_panel *p = container_of(panel, struct f21_panel, panel);
	bool adopt = !p->resume && mt6761_lk_active();
	int ret, cleanup;

	/* Retry a failed rollback before acquiring any new enable counts. */
	ret = f21_bias_off(p);
	if (ret)
		return ret;
	if (p->resume) {
		ret = reset_control_assert(p->reset);
		if (ret)
			return ret;
	}
	p->resume = true;
	ret = f21_bias_on(p);
	if (ret)
		goto rollback;
	if (adopt && f21_can_adopt(p)) {
		p->initialized = true;
		return 0;
	}
	ret = f21_reset_sequence(p);
	if (ret)
		goto rollback;
	ret = f21_panel_sequence(p, f21_init_commands, ARRAY_SIZE(f21_init_commands),
				 f21_write, f21_delay_ms);
	if (ret)
		goto rollback;

	p->initialized = true;
	return 0;

rollback:
	cleanup = reset_control_assert(p->reset);
	if (cleanup)
		dev_err(panel->dev, "Panel reset failed during rollback (%d)\n", cleanup);
	cleanup = f21_bias_off(p);
	if (cleanup)
		dev_err(panel->dev, "Display bias rollback failed (%d)\n", cleanup);
	return ret;
}

static int f21_enable(struct drm_panel *panel)
{
	struct f21_panel *p = container_of(panel, struct f21_panel, panel);

	/* DRM may call enable after an unsuccessful prepare. */
	return p->initialized ? 0 : -EIO;
}

static int f21_unprepare(struct drm_panel *panel)
{
	struct f21_panel *p = container_of(panel, struct f21_panel, panel);
	int ret;

	if (p->initialized) {
		ret = f21_panel_sequence(p, f21_suspend_commands,
					 ARRAY_SIZE(f21_suspend_commands), f21_write, f21_delay_ms);
		if (ret) {
			dev_err(panel->dev, "Suspend command failed (%d), forcing reset\n", ret);
			ret = reset_control_assert(p->reset);
		} else {
			ret = reset_control_deassert(p->reset);
		}
		if (ret)
			dev_err(panel->dev, "Shutdown reset failed (%d)\n", ret);
		f21_delay_ms(10);
		p->initialized = false;
	}

	/* DRM retains the prepared state on error. Only report an incomplete
	 * power down here so a fully powered-off panel can prepare again.
	 */
	return f21_bias_off(p);
}

/* Packed videolfb requests 58.50 Hz. 548 * 680 * 58.50 = 21799440 Hz. */
static const struct drm_display_mode f21_mode = {
	.clock = 21799,
	/* Reference LCM dimensions also reported by Android on build 17. */
	.width_mm = 43,
	.height_mm = 57,
	.hdisplay = 480,
	.hsync_start = 480 + 32,
	.hsync_end = 480 + 32 + 16,
	.htotal = 480 + 32 + 16 + 20,
	.vdisplay = 640,
	.vsync_start = 640 + 12,
	.vsync_end = 640 + 12 + 8,
	.vtotal = 640 + 12 + 8 + 20,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int f21_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &f21_mode);
	if (!mode)
		return -ENOMEM;
	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);
	connector->display_info.width_mm = f21_mode.width_mm;
	connector->display_info.height_mm = f21_mode.height_mm;
	connector->display_info.bpc = 8;
	return 1;
}

static const struct drm_panel_funcs f21_funcs = {
	.prepare = f21_prepare,
	.enable = f21_enable,
	.unprepare = f21_unprepare,
	.get_modes = f21_get_modes,
};

static int f21_panel_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct f21_panel *p;
	int ret;

	p = devm_drm_panel_alloc(dev, struct f21_panel, panel, &f21_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(p))
		return PTR_ERR(p);
	p->dsi = dsi;
	p->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(p->reset))
		return dev_err_probe(dev, PTR_ERR(p->reset), "Missing MMSYS reset\n");
	p->positive = devm_regulator_get_optional(dev, "avdd");
	if (IS_ERR(p->positive))
		return dev_err_probe(dev, PTR_ERR(p->positive), "Missing positive bias\n");
	p->negative = devm_regulator_get_optional(dev, "avee");
	if (IS_ERR(p->negative))
		return dev_err_probe(dev, PTR_ERR(p->negative), "Missing negative bias\n");

	ret = drm_panel_of_backlight(&p->panel);
	if (ret)
		return ret;
	if (!p->panel.backlight)
		return dev_err_probe(dev, -EINVAL, "Missing external backlight\n");

	p->panel.prepare_prev_first = true;
	dsi->lanes = 2;
	/* Limit the link to the stock 134 MHz DDR operating point. */
	dsi->hs_rate = 268000000;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM;
	mipi_dsi_set_drvdata(dsi, p);
	drm_panel_add(&p->panel);
	ret = mipi_dsi_attach(dsi);
	if (ret)
		drm_panel_remove(&p->panel);
	return ret;
}

static void f21_panel_remove(struct mipi_dsi_device *dsi)
{
	struct f21_panel *p = mipi_dsi_get_drvdata(dsi);
	int ret;

	drm_panel_remove(&p->panel);
	if (p->panel.enabled)
		drm_panel_disable(&p->panel);
	if (p->panel.prepared)
		drm_panel_unprepare(&p->panel);
	ret = f21_bias_off(p);
	if (ret)
		dev_err(&dsi->dev, "Bias still enabled on removal (%d)\n", ret);
	ret = mipi_dsi_detach(dsi);
	if (ret)
		dev_err(&dsi->dev, "DSI detach failed (%d)\n", ret);
}

static const struct of_device_id f21_panel_match[] = {
	{ .compatible = "qin,f21-pro-panel" },
	{ }
};
MODULE_DEVICE_TABLE(of, f21_panel_match);

static struct mipi_dsi_driver f21_panel_driver = {
	.driver = {
		.name = "panel-qin-f21",
		.of_match_table = f21_panel_match,
	},
	.probe = f21_panel_probe,
	.remove = f21_panel_remove,
};
module_mipi_dsi_driver(f21_panel_driver);

MODULE_DESCRIPTION("Qin F21 Pro 480x640 DSI video panel");
MODULE_LICENSE("GPL");
