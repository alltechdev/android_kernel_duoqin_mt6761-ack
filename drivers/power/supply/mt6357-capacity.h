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
 * The RTC contains the last displayed percentage. Use it only once, and
 * integrate signed CAR differences thereafter. A charge-done indication
 * from the MT6371 supplies an independent full-charge reference.
 */
static int mt6357_capacity(struct mt6357_charge *charge, int seed, int counter,
			   int temp, int mohm, bool full)
{
	int usable = mt6357_usable_uah(temp / 10, mohm);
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
