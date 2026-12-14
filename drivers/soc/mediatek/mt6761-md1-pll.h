/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2019 MediaTek Inc.
 * Adapted from md1_pll_init in drivers/misc/mediatek/eccci/mt6761/
 * md_sys1_platform.c at 032680ae0e12609682d8338738559392d79cbb1b.
 */
#ifndef MT6761_MD1_PLL_H
#define MT6761_MD1_PLL_H

/* Caller owns the powered domain and AP/MD register access. A failed
 * transition must be unwound by the power owner before another attempt.
 */
static inline int mt6761_md1_pll_init(struct regmap *mixed, struct regmap *pll,
				      struct regmap *sw)
{
	static const struct {
		unsigned int reg;
		unsigned int val;
	} setup[] = {
		{ 0x04, 0x02020e88 }, /* 136 cycles of the 32 kHz reference */
		{ 0x60, 0x801713b1 },
		{ 0x58, 0x80171400 },
		{ 0x50, 0x80229e00 },
		{ 0x48, 0x80204e00 },
		{ 0x40, 0x80213c00 },
	};
	unsigned int i, val;
	int ret;

	ret = regmap_read_poll_timeout(pll, 0, val, val, 20000, 1000000);
	if (ret)
		return ret;
	/* Filter the 26 MHz reference before programming the modem PLLs. */
	ret = regmap_update_bits(mixed, 0, BIT(1), BIT(1));
	if (ret)
		return ret;
	udelay(100);
	for (i = 0; i < ARRAY_SIZE(setup); i++) {
		ret = regmap_write(pll, setup[i].reg, setup[i].val);
		if (ret)
			return ret;
	}
	ret = regmap_read_poll_timeout(pll, 0xc00, val, !(val & BIT(14)), 10, 1000000);
	if (ret)
		return ret;
	ret = regmap_update_bits(pll, 0x64, BIT(7), 0);
	if (ret)
		return ret;

	/* Retry the latch every fifth sample, retaining the final settle time. */
	for (i = 0; i < 50; i++) {
		if (!(i % 5)) {
			ret = regmap_write(pll, 0x10, 0x100010);
			if (ret)
				return ret;
		}
		ret = regmap_read(pll, 0x10, &val);
		if (ret)
			return ret;
		msleep(20);
		if (val == 0x100010)
			break;
	}
	if (val != 0x100010)
		return -ETIMEDOUT;

	ret = regmap_read_poll_timeout(sw, 0x84, val, val & BIT(15), 20000, 1000000);
	if (ret)
		return ret;
	ret = regmap_update_bits(sw, 0x24, 3, 3);
	if (ret)
		return ret;
	ret = regmap_update_bits(sw, 0x24, 0x058103fc, 0x058103fc);
	if (ret)
		return ret;
	ret = regmap_update_bits(sw, 0x28, BIT(4), BIT(4));
	if (ret)
		return ret;
	ret = regmap_write(sw, 0x20, 1);
	if (ret)
		return ret;
	ret = regmap_write(pll, 0x314, 0xffff);
	if (ret)
		return ret;
	ret = regmap_write(pll, 0x318, 0xffff);
	if (ret)
		return ret;
	return regmap_write(pll, 0xf00, 0x62930000);
}
#endif
