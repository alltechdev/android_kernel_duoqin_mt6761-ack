/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6371 display-bias initialization, adapted from mt6370_pmu_dsv.c and
 * mt6370_pmu_ldo.c. Copyright (c) 2019 MediaTek Inc.
 *
 * Fitted initialization requests are verified against actual stock AArch64
 * instructions. This helper is not board selection or hardware qualification.
 */
#ifndef MT6371_DISPLAY_INIT_H
#define MT6371_DISPLAY_INIT_H

struct mt6371_dsv_initial_config {
	unsigned int external_enable;
	unsigned int periodic_fix;
	unsigned int single_pin;
	unsigned int frequency_pm;
	unsigned int periodic_mode;
	unsigned int startup;
	unsigned int negative_20ms;
	unsigned int negative_discharge;
	unsigned int positive_20ms;
	unsigned int positive_discharge;
	unsigned int boost_delay;
	unsigned int boost_microvolt;
	unsigned int positive_slew;
	unsigned int negative_slew;
};

static int mt6371_dsv_initialize(struct regmap *map,
			       const struct mt6371_dsv_initial_config *config)
{
	unsigned int control1, control2, boost;
	int ret;

	if (!map || !config || config->external_enable > 1 ||
	    config->periodic_fix > 1 || config->single_pin > 1 ||
	    config->frequency_pm > 1 || config->periodic_mode > 1 ||
	    config->startup > 1 || config->negative_20ms > 1 ||
	    config->negative_discharge > 1 || config->positive_20ms > 1 ||
	    config->positive_discharge > 1 || config->boost_delay > 3 ||
	    config->boost_microvolt < 4000000 ||
	    config->boost_microvolt > 6200000 ||
	    config->positive_slew > 3 || config->negative_slew > 3)
		return -EINVAL;

	control1 = config->external_enable | config->periodic_fix << 4 |
		config->single_pin << 5 | config->frequency_pm << 6 |
		config->periodic_mode << 7;
	control2 = config->startup | config->negative_20ms << 1 |
		config->negative_discharge << 2 | config->positive_20ms << 4 |
		config->positive_discharge << 5;
	boost = config->boost_delay << 6 |
		(config->boost_microvolt - 4000000) / 50000;
	ret = regmap_update_bits(map, 0x1b0, 0xf1, control1);
	if (ret)
		return ret;
	/* Preserve both live enable bits (positive bit6 / negative bit3). */
	ret = regmap_update_bits(map, 0x1b1, 0x37, control2);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, 0x1b2, 0xff, boost);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, 0x1b3, 0xc0,
				 config->positive_slew << 6);
	if (ret)
		return ret;
	return regmap_update_bits(map, 0x1b4, 0xc0,
				  config->negative_slew << 6);
}

static int mt6371_ldo_initialize_range_limit(struct regmap *map,
					   unsigned int range_limit)
{
	if (!map || range_limit > 3)
		return -EINVAL;
	/*
	 * The fitted stock ldo_vrc_lt parser REPLACES its earlier mask/value;
	 * ldo_oms=1 does not cause a bit6 write. Preserve actual binary behavior.
	 */
	return regmap_update_bits(map, 0x180, 0x18, range_limit << 3);
}

#endif
