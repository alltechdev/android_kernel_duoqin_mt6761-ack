/* SPDX-License-Identifier: GPL-2.0-only */
/* F21 charge tracking in microamp-hours. See mt6357-usable.h for calibration. */
#ifndef F21_MT6357_CAPACITY_H
#define F21_MT6357_CAPACITY_H

#include "mt6357-counter.h"
#include "mt6357-usable.h"

struct mt6357_charge {
	int previous_uah;
	int remaining_uah;
	int full_uah;
};

/*
 * If LK omits imix_r or the first GM3 crossing is outside the low
 * end of the voltage table, retain the saved percentage and
 * use the first 500 mA cutoff from the measured F21 V/R profile.
 */
static int mt6357_charge_limit(int temp_c, int mohm)
{
	struct mt6357_curve curve = mt6357_curve_at(temp_c);
	struct mt6357_point a, b;
	int va, vb, i, q, min_v;

	min_v = mt6357_row(&curve, MT6357_POINTS - 1).v;
	if (mohm > (min_v - MT6357_CUTOFF) / 5)
		return mt6357_usable_uah(temp_c, mohm);

	a = mt6357_row(&curve, 0);
	va = mt6357_loaded_voltage(a.v, a.r);
	if (va <= MT6357_CUTOFF)
		return -ENODATA;
	for (i = 1; i < MT6357_POINTS; i++) {
		b = mt6357_row(&curve, i);
		vb = mt6357_loaded_voltage(b.v, b.r);
		if (vb <= MT6357_CUTOFF) {
			q = mt6357_interpolate(a.q, b.q, va - MT6357_CUTOFF, va - vb);
			return q > 0 ? q * 100 : -ENODATA;
		}
		a = b;
		va = vb;
	}
	return -ENODATA;
}

/*
 * The RTC contains the last displayed percentage. Use it only once, and
 * integrate signed CAR differences thereafter. A charge-done indication
 * from the MT6371 supplies an independent full-charge reference.
 */
static int mt6357_capacity(struct mt6357_charge *charge, int seed, int counter,
			   int temp, int mohm, bool full)
{
	int usable = mt6357_charge_limit(temp / 10, mohm);
	int remaining, delta;

	if (usable <= 0)
		return -ENODATA;
	if (full) {
		remaining = usable;
	} else if (!charge->full_uah) {
		if (seed < 0 || seed > 100)
			return -ENODATA;
		remaining = seed * usable / 100;
	} else {
		/* Preserve fractional charge when temperature changes Quse. */
		remaining = ((long long)charge->remaining_uah * usable +
			     charge->full_uah / 2) / charge->full_uah;
		delta = counter - charge->previous_uah;
		/* The signed accumulator wraps between its two extreme codes. */
		if (delta > usable)
			delta -= 2 * mt6357_counter_uah(0xf000, 0x7fff);
		else if (delta < -usable)
			delta += 2 * mt6357_counter_uah(0xf000, 0x7fff);
		if (delta > usable || delta < -usable)
			return -ENODATA;
		remaining += delta;
		if (remaining < 0)
			remaining = 0;
		if (remaining > usable)
			remaining = usable;
	}
	charge->previous_uah = counter;
	charge->remaining_uah = remaining;
	charge->full_uah = usable;
	return (remaining * 100 + usable / 2) / usable;
}
#endif
