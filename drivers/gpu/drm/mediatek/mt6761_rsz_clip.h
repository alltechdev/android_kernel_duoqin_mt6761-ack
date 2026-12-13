/* SPDX-License-Identifier: GPL-2.0 */
#ifndef MT6761_RSZ_CLIP_H
#define MT6761_RSZ_CLIP_H

#include <drm/drm_rect.h>

#include "mt6761_rsz_plan.h"

/*
 * Consume the rectangles after DRM clipping and rotation. The DMA address
 * already includes the crop origin. Fractional endpoints cannot be rounded
 * independently of the shared resizer phase.
 */
static inline int mt6761_rsz_clip(const struct drm_rect *src, const struct drm_rect *dst,
				   struct mt6761_rsz_layer *layer)
{
	if (src->x1 < 0 || src->y1 < 0 || dst->x1 < 0 || dst->y1 < 0 ||
	    src->x2 <= src->x1 || src->y2 <= src->y1 ||
	    dst->x2 <= dst->x1 || dst->y2 <= dst->y1 ||
	    ((src->x1 | src->x2 | src->y1 | src->y2) & 0xffff))
		return -EINVAL;

	*layer = (struct mt6761_rsz_layer) {
		.dst = { dst->x1, dst->y1, drm_rect_width(dst), drm_rect_height(dst) },
		.src_w = drm_rect_width(src) >> 16,
		.src_h = drm_rect_height(src) >> 16,
		.enabled = true,
	};
	return 0;
}

#endif
