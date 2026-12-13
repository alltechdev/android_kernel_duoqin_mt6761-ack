/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (c) 2019 MediaTek Inc. */
#ifndef __MT6371_BOOST_SEQ_H
#define __MT6371_BOOST_SEQ_H

/* Caller holds the PMU transaction mutex and a shared hidden-register lease. */
#define MT6371_BOOST_CTRL 0x111
#define MT6371_BOOST_WDT 0x11d
#define MT6371_BOOST_LG 0x133
#define MT6371_BOOST_HIDDEN6 0x135

static inline void mt6371_boost_error(int *first, int ret)
{
	if (!*first && ret)
		*first = ret;
}

static inline int mt6371_boost_off_readback(struct regmap *map, bool *off_safe)
{
	unsigned int opa, wdt;
	int ret, second;

	ret = regmap_read(map, MT6371_BOOST_CTRL, &opa);
	second = regmap_read(map, MT6371_BOOST_WDT, &wdt);
	*off_safe = !ret && !second && !(opa & BIT(0)) && !(wdt & BIT(7));
	return ret ? ret : (second ? second : (*off_safe ? 0 : -EIO));
}

static inline int mt6371_boost_recover(struct regmap *map, bool *off_safe)
{
	int first = 0;

	/* Attempt every rollback write; a failed write must not skip shutdown. */
	mt6371_boost_error(&first, regmap_update_bits(map, MT6371_BOOST_CTRL, BIT(0), 0));
	mt6371_boost_error(&first, regmap_update_bits(map, MT6371_BOOST_WDT, BIT(7), 0));
	mt6371_boost_error(&first, regmap_write(map, MT6371_BOOST_LG, 0x73));
	mt6371_boost_error(&first, regmap_write(map, MT6371_BOOST_HIDDEN6, 0x0f));
	mt6371_boost_error(&first, mt6371_boost_off_readback(map, off_safe));
	return first;
}

static inline int mt6371_boost_sequence(struct regmap *map, bool enable,
				       bool *off_safe)
{
	unsigned int value;
	int first = 0, ret;

	*off_safe = false;
	ret = regmap_write(map, MT6371_BOOST_LG, enable ? 0x7c : 0x73);
	mt6371_boost_error(&first, ret);
	if (first && enable)
		goto recover;
	ret = regmap_read(map, MT6371_BOOST_LG, &value);
	mt6371_boost_error(&first, ret);
	if (first && enable)
		goto recover;
	if (enable) {
		ret = regmap_update_bits(map, MT6371_BOOST_WDT, BIT(7), BIT(7));
		if (ret) {
			first = ret;
			goto recover;
		}
	}
	ret = regmap_update_bits(map, MT6371_BOOST_CTRL, BIT(0), enable ? BIT(0) : 0);
	mt6371_boost_error(&first, ret);
	msleep(20);
	if (first && enable)
		goto recover;
	if (enable) {
		ret = regmap_read(map, MT6371_BOOST_CTRL, &value);
		if (ret || !(value & BIT(0))) {
			first = ret ? ret : -EIO;
			goto recover;
		}
	}
	ret = regmap_write(map, MT6371_BOOST_HIDDEN6, enable ? 0 : 0x0f);
	mt6371_boost_error(&first, ret);
	if (first && enable)
		goto recover;
	if (!enable) {
		ret = regmap_update_bits(map, MT6371_BOOST_WDT, BIT(7), 0);
		mt6371_boost_error(&first, ret);
		mt6371_boost_error(&first, mt6371_boost_off_readback(map, off_safe));
	}
	return first;
recover:
	/* Preserve the original error even if rollback has its own failure. */
	mt6371_boost_recover(map, off_safe);
	return first;
}
#endif
