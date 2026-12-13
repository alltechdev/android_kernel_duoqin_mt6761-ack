/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MT6761 shared overlay scaling. Copyright (c) 2019 MediaTek Inc.
 * Native atomic geometry adaptation, Copyright 2026 alltechdev.
 */
#ifndef MT6761_RSZ_PLAN_H
#define MT6761_RSZ_PLAN_H

#include <linux/errno.h>
#include <linux/types.h>

struct mt6761_roi {
	u32 x, y, w, h;
};

/* Integer, already clipped plane coordinates. Crop offsets belong to DMA. */
struct mt6761_rsz_layer {
	struct mt6761_roi dst;
	u32 src_w, src_h;
	bool enabled, dim, mdp_alignment;
};

struct mt6761_rsz_plan {
	struct mt6761_roi source, lc, local[2];
	bool scaling;
};

static inline bool mt6761_ratio_ok(u32 src, u32 dst, u32 ref_src,
				   u32 ref_dst, u32 panel)
{
	/* Preserve the HWC numerator bias and its one-pixel tolerance. */
	u32 expected = (dst * ref_src + ref_src - 1) / ref_dst;

	return expected <= src + 1 && src <= expected + 1 &&
	       (dst == src || (dst - src) * 100 >= panel * 2);
}

static inline void mt6761_join_roi(struct mt6761_roi *r, struct mt6761_roi b)
{
	u32 right = r->x + r->w, bottom = r->y + r->h;

	if (!r->w) {
		*r = b;
		return;
	}
	if (b.x < r->x)
		r->x = b.x;
	if (b.y < r->y)
		r->y = b.y;
	if (b.x + b.w > right)
		right = b.x + b.w;
	if (b.y + b.h > bottom)
		bottom = b.y + b.h;
	r->w = right - r->x;
	r->h = bottom - r->y;
}

/*
 * OVL_2L0 has two physical slots and a single shared resizer. An unscaled
 * framebuffer cannot share that stage with a scaled one. The caller must
 * place it on downstream OVL0. A bottom DIM fill needs no DMA coordinates.
 * Return the complete geometry only after every active slot passes.
 */
static inline int mt6761_plan_rsz(const struct mt6761_rsz_layer layers[2],
				  u32 width, u32 height, bool rotate,
				  struct mt6761_rsz_plan *out)
{
	struct mt6761_rsz_plan p = {};
	const struct mt6761_rsz_layer *ref = NULL;
	bool relay = false;
	unsigned int i;

	/* OVL has 12-bit geometry. This also bounds all products below. */
	if (!width || !height || width > 4095 || height > 4095)
		return -EINVAL;

	for (i = 0; i < 2; i++) {
		const struct mt6761_rsz_layer *l = &layers[i];
		struct mt6761_roi d = l->dst;
		u32 w = l->src_w, h = l->src_h;

		if (!l->enabled)
			continue;
		if (l->dim) {
			if (i || d.x || d.y || d.w != width || d.h != height)
				return -EOPNOTSUPP;
			continue;
		}
		if (!w || !h || d.x >= width || d.y >= height ||
		    d.w > width - d.x || d.h > height - d.y ||
		    w > d.w || h > d.h)
			return -EINVAL;
		if (w == d.w && h == d.h) {
			if (ref)
				return -EOPNOTSUPP;
			relay = true;
			p.local[i] = d;
			continue;
		}
		if (relay || (l->mdp_alignment && (d.w - w <= 2 || d.h - h <= 2)))
			return -EOPNOTSUPP;
		if (ref && (!mt6761_ratio_ok(w, d.w, ref->src_w, ref->dst.w, width) ||
			    !mt6761_ratio_ok(h, d.h, ref->src_h, ref->dst.h, height)))
			return -EOPNOTSUPP;
		ref = l;
		p.local[i] = (struct mt6761_roi) { d.x * w / d.w, d.y * h / d.h, w, h };
		mt6761_join_roi(&p.source, p.local[i]);
		mt6761_join_roi(&p.lc, d);
		if (p.source.w > 730 || p.source.w > p.lc.w || p.source.h > p.lc.h)
			return -ERANGE;
	}

	if (!ref) {
		p.source = (struct mt6761_roi) { 0, 0, width, height };
		p.lc = p.source;
	} else {
		p.scaling = true;
		for (i = 0; i < 2; i++) {
			if (!p.local[i].w)
				continue;
			p.local[i].x -= p.source.x;
			p.local[i].y -= p.source.y;
		}
		if (rotate) {
			p.lc.x = width - p.lc.x - p.lc.w;
			p.lc.y = height - p.lc.y - p.lc.h;
		}
	}
	*out = p;
	return 0;
}

#endif
