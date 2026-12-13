/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (c) 2019 MediaTek Inc. */
#ifndef __MT6371_CHARGE_RANGES_H
#define __MT6371_CHARGE_RANGES_H

struct mt6371_charge_range {
	unsigned int minimum;
	unsigned int maximum;
	unsigned int step;
	unsigned int selectors;
	unsigned int programmed_minimum;
};

/* Preserve stock's highest selector for its saturated maximum plateau. */
static inline unsigned int
mt6371_charge_encode(const struct mt6371_charge_range *range, unsigned int value)
{
	if (value < range->programmed_minimum)
		value = range->programmed_minimum;
	if (value < range->minimum)
		return 0;
	if (value >= range->maximum)
		return range->selectors - 1;
	return (value - range->minimum) / range->step;
}

static inline unsigned int
mt6371_charge_decode(const struct mt6371_charge_range *range, unsigned int selector)
{
	unsigned int value = range->minimum + selector * range->step;

	return value > range->maximum ? range->maximum : value;
}
#endif
