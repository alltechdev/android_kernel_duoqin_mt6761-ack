/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MT6761 DITHER0 register sequences derived from
 * kernel/drivers/misc/mediatek/video/common/corr10/ddp_dither.c
 * Copyright (c) 2019 MediaTek Inc.
 */
#ifndef MT6761_DITHER_H
#define MT6761_DITHER_H

#include <linux/errno.h>
#include <linux/types.h>

enum mt6761_dither_op {
	MT6761_DITHER_CONFIG,
	MT6761_DITHER_SELECT,
	MT6761_DITHER_RELAY,
	MT6761_DITHER_ROI,
};

struct mt6761_dither_write {
	u32 offset;
	u32 value;
	u32 mask;
};

struct mt6761_dither_program {
	struct mt6761_dither_write writes[16];
	unsigned int count;
};

static inline void mt6761_dither_add(struct mt6761_dither_program *p,
				     u32 offset, u32 value, u32 mask)
{
	p->writes[p->count++] = (struct mt6761_dither_write){ offset, value, mask };
}

/* bpp is the total output depth. RGB565 cannot be expressed as 3 * bpc. */
static inline int mt6761_dither_plan(struct mt6761_dither_program *p,
				     enum mt6761_dither_op op, u32 width, u32 height,
				     u32 bpp, bool relay)
{
	bool select = op == MT6761_DITHER_SELECT;
	u32 enabled = 1, r, bg, i;

	p->count = 0;
	if (op == MT6761_DITHER_RELAY) {
		mt6761_dither_add(p, 0x20, relay, 1);
		return 0;
	}
	if (!select) {
		if (!width || !height || width > 0x1fff || height > 0x1fff)
			return -EINVAL;
		if (op == MT6761_DITHER_ROI) {
			mt6761_dither_add(p, 0x30, width << 16 | height, ~0U);
			return 0;
		}
		if (op != MT6761_DITHER_CONFIG)
			return -EINVAL;
	}

	for (i = 5; i <= 14; i++) {
		u32 value = 0;

		if (i == 6)
			value = select ? 0x3004 : 0x3002;
		if (i == 12)
			value = 0x11;
		mt6761_dither_add(p, 0x100 + 4 * i, value, ~0U);
	}
	if (select)
		mt6761_dither_add(p, 0x100, 0, 0x10);

	switch (bpp) {
	case 16:
		r = 0x50500001;
		bg = 0x50504040;
		break;
	case 18:
		r = 0x40400001;
		bg = 0x40404040;
		break;
	case 24:
		r = 0x20200001;
		bg = 0x20202020;
		break;
	default:
		/* Higher depths retain both coefficient registers. */
		enabled = bpp > 24;
		if (select && !enabled)
			mt6761_dither_add(p, 0x100, 0x10, 0x10);
		goto control;
	}
	mt6761_dither_add(p, 0x13c, r, ~0U);
	mt6761_dither_add(p, 0x140, bg, ~0U);
control:
	mt6761_dither_add(p, 0, enabled, 1);
	if (select) {
		mt6761_dither_add(p, 0x20, enabled << 1, 2);
		mt6761_dither_add(p, 0x20, 0, 1);
	} else {
		mt6761_dither_add(p, 0x20, enabled << 1 | relay, 3);
		mt6761_dither_add(p, 0x30, width << 16 | height, ~0U);
	}
	return 0;
}
#endif
