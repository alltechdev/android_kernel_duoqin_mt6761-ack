/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6371_TEMP_SEQ_H
#define __MT6371_TEMP_SEQ_H

#include "mt6371-temp.h"

struct mt6371_charge_gate {
	enum mt6371_zone zone;
	unsigned int saved_ichg;
	bool resume;
	bool pending_stop;
	bool unknown_state;
};

static inline int mt6371_charge_update(struct regmap *map, unsigned int reg,
				      unsigned int mask, unsigned int value)
{
	unsigned int result;
	int ret;

	ret = regmap_update_bits(map, reg, mask, value);
	if (ret)
		return ret;
	ret = regmap_read(map, reg, &result);
	if (ret)
		return ret;
	return (result & mask) == value ? 0 : -EIO;
}

/*
 * MT6371 CHGCTRL7[7:2] encodes (100 + 100 * selector) mA, up to 5 A.
 * Lower ICHG to 500 mA before disabling to avoid a system voltage spike.
 * Stock allows 2 ms per 50 mA. Even a failed ramp must attempt shutdown.
 * Keep the original selector across failed stop or restore attempts.
 */
static inline int mt6371_stop_charging(struct mt6371_charge_gate *gate,
				       struct regmap *map)
{
	unsigned int enabled, value, selector;
	int first, ret;

	first = regmap_read(map, 0x112, &enabled);
	if (first)
		first = regmap_read(map, 0x112, &enabled);
	if (!first && !(enabled & 1)) {
		gate->pending_stop = false;
		return 0;
	}

	ret = regmap_read(map, 0x117, &value);
	if (ret)
		ret = regmap_read(map, 0x117, &value);
	if (!ret) {
		selector = (value & 0xfc) >> 2;
		if (!first && !gate->resume && !gate->unknown_state) {
			gate->saved_ichg = selector;
			gate->resume = true;
		}
	} else {
		/* Unknown setpoint. Allow the maximum settling time. */
		selector = 49;
	}
	if (!gate->resume)
		gate->unknown_state = true;
	if (!first)
		first = ret;
	if (selector > 4) {
		ret = mt6371_charge_update(map, 0x117, 0xfc, 4 << 2);
		if (!first)
			first = ret;
		msleep(((selector > 49 ? 49 : selector) - 4) * 4);
	}

	ret = mt6371_charge_update(map, 0x112, 1, 0);
	gate->pending_stop = !!ret;
	return ret ? ret : first;
}

/* The caller serializes charge controls and MT6371 ADC conversions. */
static inline int mt6371_apply_temperature(struct mt6371_charge_gate *gate,
					  struct regmap *map, bool valid, int temp)
{
	unsigned int enabled;
	int ret;

	if (valid)
		gate->zone = mt6371_temperature_zone(gate->zone, temp);

	if (!valid || gate->zone != MT6371_NORMAL ||
	    gate->pending_stop)
		return mt6371_stop_charging(gate, map);

	/* Lost the pre-stop state. An automatic restart would be unsafe. */
	if (gate->unknown_state)
		return -ENODATA;
	if (!gate->resume)
		return 0;

	ret = regmap_read(map, 0x112, &enabled);
	if (ret || (enabled & 1)) {
		/* Reconcile an uncertain restart before another attempt. */
		mt6371_stop_charging(gate, map);
		return ret ? ret : -EIO;
	}

	ret = mt6371_charge_update(map, 0x117, 0xfc, gate->saved_ichg << 2);
	if (ret)
		return ret;
	ret = mt6371_charge_update(map, 0x112, 1, 1);
	if (ret) {
		mt6371_stop_charging(gate, map);
		return ret;
	}
	gate->resume = false;
	return 0;
}

#endif
