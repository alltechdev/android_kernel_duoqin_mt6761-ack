/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * F21 Pro MT6357 current conversion, based on the 4.19 gauge by
 * Wy Chuang, Copyright (c) 2019 MediaTek Inc.
 */
#ifndef F21_MT6357_CURRENT_H
#define F21_MT6357_CURRENT_H

/* The F21 overlay selects a 10 milliohm shunt and 95 percent trim. */
static inline int mt6357_current_ua(unsigned short raw)
{
	int code = raw > 32767 ? raw - 65535 : raw;
	int tenths_ma = (code * 314331LL) / 100000;

	/* Preserve both truncations of the stock battery/current_now ABI. */
	return (tenths_ma * 950 / 1000) * 100;
}

#endif
