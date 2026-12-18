/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Derived from MediaTek MT6761 mtk_tc.c (Copyright (C) 2019 MediaTek Inc.)
 * in kernel/drivers/misc/mediatek/thermal/mt6761/src at 032680ae0e1.
 */
#ifndef MT6761_CALIBRATION_H
#define MT6761_CALIBRATION_H

struct mt6761_calibration {
	int gain;
	int offset;
	int room[3];
	int slope;
	int base;
};

/* Firmware cell at 0x190, decoded as three little-endian words. The third
 * word is unused by the three MCU sensors. Keep vendor integer rounding.
 */
static inline void mt6761_calibrate(struct mt6761_calibration *cal,
				    unsigned int first, unsigned int second)
{
	int ge = (second >> 22) & 1023;
	int oe = (second >> 12) & 1023;
	int vts[] = { (first >> 17) & 511, (first >> 8) & 511, second & 511 };
	int deg = (first >> 1) & 63;
	int slope = (first >> 26) & 63;
	int valid = first & 1;
	int i;

	if (!valid || ge < 265 || ge > 758)
		ge = 512;
	if (!valid || oe < 265 || oe > 758)
		oe = 512;
	if (!valid || !deg)
		deg = 40;
	if (!valid || !(second & (1U << 9)))
		slope = 0;
	if (first & (1U << 7))
		slope = -slope;
	cal->gain = 10000 + (ge - 512) * 10000 / 4096;
	cal->offset = oe - 512;
	cal->slope = 1653 + 10 * slope;
	cal->base = deg * 5;
	for (i = 0; i < 3; i++) {
		int code = valid && vts[i] <= 484 ? vts[i] : 260;

		code += 3350 - cal->offset;
		cal->room[i] = (code * 10000 / 4096) * 10000 / cal->gain;
	}
}

/* The caller checks for a valid nonzero 12-bit sample and sensor index. */
static inline int mt6761_point_delta(const struct mt6761_calibration *cal,
				     unsigned int sensor, int raw)
{
	int code = ((raw - cal->offset) * 10000) >> 12;

	return code * 10000 / cal->gain - cal->room[sensor];
}

static inline int mt6761_delta_mc(const struct mt6761_calibration *cal, int delta)
{
	delta = delta * 15 / 18;
	return (cal->base - delta * 1000 / cal->slope) * 100;
}

static inline int mt6761_millicelsius(const struct mt6761_calibration *cal,
				     unsigned int sensor, int raw)
{
	return mt6761_delta_mc(cal, mt6761_point_delta(cal, sensor, raw));
}

/* Caller validates the trip and the resulting 12-bit code before programming. */
static inline int mt6761_trip_code(const struct mt6761_calibration *cal,
				   unsigned int sensor, int mc)
{
	int delta = (mc - cal->base * 100) * cal->slope / 10 * 18 / 15;
	int scaled = cal->room[sensor] * 10 - delta / 1000;

	return scaled * 4096 / 10000 * cal->gain / 100000 + cal->offset;
}
#endif
