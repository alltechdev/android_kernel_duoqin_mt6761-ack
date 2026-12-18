/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Qin F21 Pro usable charge at the stock 500 mA boot load.
 * Based on 4.19 mtk_battery_algo.c by Wy Chuang, Copyright (c) 2019
 * MediaTek Inc., and the two voltage crossings in the F21 GM3 boot log.
 * Profile units are 0.1 mAh, 0.1 mV and 0.1 mOhm.
 */
#ifndef F21_MT6357_USABLE_H
#define F21_MT6357_USABLE_H

#include "mt6357-f21-profiles.h"

#define MT6357_CUTOFF	33500
#define MT6357_POINTS	77

struct mt6357_curve {
	int lower;
	int offset;
	int span;
};

static int mt6357_interpolate(int a, int b, int offset, int span)
{
	return a + (long long)(b - a) * offset / span;
}

/* Interpolate only the requested row to keep the full profile off the stack. */
static struct mt6357_point mt6357_row(const struct mt6357_curve *curve, int index)
{
	const struct mt6357_point *a = &mt6357_profiles[curve->lower][index];
	const struct mt6357_point *b = &mt6357_profiles[curve->lower + 1][index];

	return (struct mt6357_point) {
		.q = mt6357_interpolate(a->q, b->q, curve->offset, curve->span),
		.v = mt6357_interpolate(a->v, b->v, curve->offset, curve->span),
		.r = mt6357_interpolate(a->r, b->r, curve->offset, curve->span),
	};
}

static int mt6357_crossing(const struct mt6357_curve *curve, int target)
{
	struct mt6357_point prev, row;
	int left = 0, right = MT6357_POINTS;

	/*
	 * F21 open-circuit voltages are non-increasing at every integer
	 * temperature, including after interpolation. Find the first row
	 * strictly below target. Do not apply this to loaded voltages.
	 */
	while (left < right) {
		int mid = left + (right - left) / 2;

		if (mt6357_row(curve, mid).v < target)
			right = mid;
		else
			left = mid + 1;
	}
	if (!left || left == MT6357_POINTS)
		return -ENODATA;

	prev = mt6357_row(curve, left - 1);
	row = mt6357_row(curve, left);
	return mt6357_interpolate(row.q, prev.q, target - row.v,
				  prev.v - row.v);
}

static int mt6357_loaded_voltage(int v, int r)
{
	/* Include the board's 10 mOhm meter. Keep GM3's signed rounding. */
	return v + (-5000 * (r + 100) / 1000 + 5) / 10;
}

static struct mt6357_curve mt6357_curve_at(int temp_c)
{
	const int *t = mt6357_temperatures;
	struct mt6357_curve curve;
	int i;

	if (temp_c < t[0])
		temp_c = t[0];
	if (temp_c > t[4])
		temp_c = t[4];
	for (i = 0; i < 3 && temp_c > t[i + 1]; i++)
		;
	curve.lower = i;
	curve.offset = temp_c - t[i];
	curve.span = t[i + 1] - t[i];
	return curve;
}

static int mt6357_usable_uah(int temp_c, int mohm)
{
	struct mt6357_curve curve = mt6357_curve_at(temp_c);
	struct mt6357_point a, b;
	int initial, final, lo, hi, i, point;

	if (mohm <= 0 || mohm > (INT_MAX - MT6357_CUTOFF) / 5)
		return -ENODATA;

	/* First pass uses LK's measured resistance and the board boot current. */
	initial = mt6357_crossing(&curve, MT6357_CUTOFF + mohm * 5);
	if (initial <= 0)
		return -ENODATA;

	/* Walk back from full discharge. Depth of discharge is in 0.01%. */
	for (i = MT6357_POINTS - 1; i > 0; i--) {
		a = mt6357_row(&curve, i - 1);
		lo = a.q * 10000 / initial;
		if (lo < 10000 && mt6357_loaded_voltage(a.v, a.r) > MT6357_CUTOFF)
			break;
	}
	if (!i)
		return -ENODATA;
	b = mt6357_row(&curve, i);
	hi = b.q * 10000 / initial;
	if (hi <= lo)
		return -ENODATA;

	/* Second pass uses profile resistance at 0.1% intervals. */
	for (point = hi; point >= lo; point -= 10) {
		int v = mt6357_interpolate(a.v, b.v, point - lo, hi - lo);
		int r = mt6357_interpolate(a.r, b.r, point - lo, hi - lo);

		/* As in 4.19, keep the last grid point if the step skips lo. */
		if (mt6357_loaded_voltage(v, r) <= MT6357_CUTOFF && point - lo >= 10)
			continue;
		final = mt6357_crossing(&curve, v);
		return final > 0 ? final * 100 : -ENODATA;
	}
	return -ENODATA;
}
#endif
