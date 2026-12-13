/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 direct-link scanout. Copyright 2026 alltechdev. */
#ifndef MT6761_SCANOUT_H
#define MT6761_SCANOUT_H

#include <drm/drm_fourcc.h>

#include "mt6761_rdma.h"
#include "mtk_disp_ovl_mt6761.h"
#include "mtk_disp_rsz.h"
#include "mtk_plane.h"

/* No inherited fetches before DRM has installed its own buffer mappings. */
static inline int mt6761_clear_overlay(struct device *dev, bool downstream)
{
	const struct mtk_ovl_mt6761_corner corner = {};
	struct mtk_plane_state off = {};
	unsigned int i;
	int ret;

	if (downstream) {
		ret = mtk_ovl_mt6761_config_corner(dev, &corner, NULL);
		if (ret)
			return ret;
	}
	/* Extension children must be detached before the physical parent. */
	for (i = 0; i < (downstream ? 2 : 3); i++) {
		ret = mtk_ovl_mt6761_ext_config(dev, i, 0, &off, NULL);
		if (ret)
			return ret;
	}
	for (i = 0; i < (downstream ? 3 : 2); i++) {
		ret = mtk_ovl_mt6761_layer_config(dev, i, &off, NULL);
		if (ret)
			return ret;
	}
	return 0;
}

/*
 * Cold modeset only, with clocks held and fetch engines stopped. The BSP
 * disp_lowpower.c initial golden policy uses the low clock selector and
 * neither shared SRAM. The fitted panel uses RGB888 video mode.
 */
static inline int mt6761_prepare_scanout(struct device *up, struct device *rsz,
					 struct device *down, struct device *rdma,
					 u32 w, u32 h, u32 bpc)
{
	const struct mt6761_rdma_config config = {
		.width = w, .height = h, .format = DRM_FORMAT_RGB888,
		.golden = {
			.dst_width = w, .dst_height = h,
			.rdma_width = w, .rdma_height = h,
			.bpp = 24, .video = true,
		},
	};
	int ret;

	if (bpc != 8)
		return -EOPNOTSUPP;
	ret = mtk_rdma_check_f21(&config);
	if (ret)
		return ret;
	ret = mtk_rsz_check_scale(w, h, w, h, bpc);
	if (ret)
		return ret;
	ret = mt6761_clear_overlay(up, false);
	if (ret)
		return ret;
	ret = mt6761_clear_overlay(down, true);
	if (ret)
		return ret;
	ret = mtk_ovl_mt6761_config(up, w, h, bpc, true, NULL);
	if (ret)
		return ret;
	ret = mtk_rsz_config_scale(rsz, w, h, w, h, bpc, NULL);
	if (ret)
		return ret;
	ret = mtk_ovl_mt6761_config(down, w, h, bpc, true, NULL);
	if (ret)
		return ret;
	ret = mtk_ovl_mt6761_config_lc(down, true, 0, 0, w, h, NULL);
	if (ret)
		return ret;
	return mtk_rdma_config_f21(rdma, &config, NULL);
}

#endif
