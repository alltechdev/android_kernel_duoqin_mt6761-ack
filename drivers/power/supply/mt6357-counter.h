/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * F21 Pro MT6357 coulomb counter, based on the 4.19 gauge by
 * Wy Chuang, Copyright (c) 2019 MediaTek Inc.
 */
#ifndef F21_MT6357_COUNTER_H
#define F21_MT6357_COUNTER_H

/* Both words must be read from the same latched snapshot. */
static inline int mt6357_counter_uah(unsigned short low, unsigned short high)
{
	unsigned int code = ((high & 0x7fff) << 5) | (low >> 11);
	int sign = (high & 0x8000) ? -1 : 1;
	int tenths_mah;

	/* Both endpoints are zero in the stock gauge. */
	if (!code || code == 0xfffff)
		return 0;
	if (sign < 0)
		code = 0xfffff - code;

	/* Round before applying the F21's 95% trim, as in coulomb_get(). */
	tenths_mah = (code * 11176LL / 10000 + 5) / 10;
	return sign * (tenths_mah * 950 / 1000) * 100;
}

#endif
