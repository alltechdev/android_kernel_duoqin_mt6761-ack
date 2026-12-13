/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 OVL geometry contract. Copyright 2026 alltechdev. */
#ifndef MT6761_OVL_MATH_H
#define MT6761_OVL_MATH_H

struct mt6761_ovl_geometry {
	u64 addr;
	u32 pitch;
	u32 width;
	u32 height;
	u32 x;
	u32 y;
	u32 source_x;
	u32 cpp;
	u32 rotation;
	bool yuv;
};

struct mt6761_ovl_window {
	u32 addr;
	u32 width;
	u32 clip;
	u32 flips;
	u32 end;
	u32 start;
};

/* Pure checks/packing: input addr already includes the original source crop. */
static inline int mt6761_ovl_check_geometry(const struct mt6761_ovl_geometry *g,
					    struct mt6761_ovl_window *window)
{
	u32 width = g->width, source_x = g->source_x;
	u32 rotation = g->rotation, clip = 0, flips = 0;
	u64 addr = g->addr, row, end;

	if (!width || !g->height || width > 4095 || g->height > 4095 ||
	    g->x > 4095 || g->y > 4095 || g->x + width > 4095 ||
	    g->y + g->height > 4095 || !g->pitch || g->pitch > 65535 ||
	    !g->cpp || g->cpp > 4 || addr > 0xffffffffULL ||
	    rotation & ~(DRM_MODE_ROTATE_0 | DRM_MODE_ROTATE_180 |
			 DRM_MODE_REFLECT_X | DRM_MODE_REFLECT_Y))
		return -EINVAL;
	if ((rotation & DRM_MODE_ROTATE_0) && (rotation & DRM_MODE_ROTATE_180))
		return -EINVAL;
	if (g->yuv) {
		if (g->cpp != 2 || rotation & ~DRM_MODE_ROTATE_0)
			return -EINVAL;
		if (source_x & 1) {
			if (addr < g->cpp)
				return -ERANGE;
			addr -= g->cpp;
			source_x--;
			width++;
			clip = 1;
		}
		if ((source_x + width) & 1) {
			width++;
			clip |= BIT(8);
		}
		if (width > 4095)
			return -ERANGE;
	}
	row = (u64)width * g->cpp;
	if ((u64)source_x * g->cpp + row > g->pitch)
		return -ERANGE;
	end = addr + (u64)(g->height - 1) * g->pitch + row - 1;
	if (end > 0xffffffffULL)
		return -ERANGE;
	window->start = addr;
	if (rotation & DRM_MODE_ROTATE_180)
		rotation ^= DRM_MODE_REFLECT_X | DRM_MODE_REFLECT_Y;
	if (rotation & DRM_MODE_REFLECT_Y) {
		addr += (u64)(g->height - 1) * g->pitch;
		flips |= BIT(9);
	}
	if (rotation & DRM_MODE_REFLECT_X) {
		/* Stock uses the active row end, not the padded pitch end. */
		addr += row - 1;
		flips |= BIT(10);
	}
	window->addr = addr;
	window->width = width;
	window->clip = clip;
	window->flips = flips;
	window->end = end;
	return 0;
}

static inline u32 mt6761_ovl_alpha_to_u8(u16 alpha)
{
	return DIV_ROUND_CLOSEST((u32)alpha * 255, 65535);
}

#endif
