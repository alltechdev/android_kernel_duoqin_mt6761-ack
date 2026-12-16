/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6371_TEMP_H
#define __MT6371_TEMP_H

enum mt6371_zone {
	MT6371_NORMAL,
	MT6371_COLD,
	MT6371_HOT,
};

/*
 * F21 charger node thresholds in tenths of a degree C. Keep the gauge
 * precision at the freezing point rather than rounding a negative reading
 * up to zero. A failed conversion must never clear a thermal latch.
 */
static inline enum mt6371_zone
mt6371_temperature_zone(enum mt6371_zone prior, int temp)
{
	if (temp < 0 || (prior == MT6371_COLD && temp < 60))
		return MT6371_COLD;
	if (temp >= 550 || (prior == MT6371_HOT && temp >= 470))
		return MT6371_HOT;
	return MT6371_NORMAL;
}

#endif
