/* SPDX-License-Identifier: GPL-2.0-only */
/* Include in mtk_dsi.c after mt6761_dsi_driver_data. */
#include "mt6761_dsi_video.h"

/* Caller excludes bridge transitions, host transfers and DSI power loss. */
int mtk_dsi_check_video_f21(struct device *dev)
{
	struct mtk_dsi *dsi = dev_get_drvdata(dev);

	if (!dsi || dsi->driver_data != &mt6761_dsi_driver_data)
		return -ENODEV;
	if (dsi->refcount <= 0 || !dsi->enabled || !dsi->lanes_ready || !dsi->irq_enabled)
		return -EHOSTDOWN;
	if (!(dsi->mode_flags & MIPI_DSI_MODE_VIDEO) ||
	    !(dsi->mode_flags & MIPI_DSI_MODE_VIDEO_SYNC_PULSE) ||
	    (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_BURST))
		return -EOPNOTSUPP;
	if ((readl(dsi->regs + DSI_MODE_CTRL) & MODE) != SYNC_PULSE_MODE)
		return -EIO;

	return 0;
}
