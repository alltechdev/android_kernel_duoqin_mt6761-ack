/* SPDX-License-Identifier: GPL-2.0-only */
/* Adapted from MediaTek mt6370_pmu_bled.c, Copyright (c) 2019 MediaTek Inc. */
#ifndef MT6371_BLED_SEQ_H
#define MT6371_BLED_SEQ_H

struct mt6371_bled_initial_config {
	unsigned int external_enable;
	unsigned int channel_mask;
	unsigned int linear_map;
	unsigned int ovp_level;
	unsigned int ocp_level;
	unsigned int pwm_enable;
	unsigned int pwm_sample;
	unsigned int pwm_deglitch;
	unsigned int pwm_hysteresis_enable;
	unsigned int pwm_hysteresis;
	unsigned int pwm_average_cycle;
	unsigned int ramp_time;
	unsigned int flash_ramp;
	unsigned int maximum_code;
	unsigned int current_scale;
	unsigned int pwm_filter_coefficient;
	unsigned int pwm_filter_enable;
	unsigned int current_mode;
};

static inline int mt6371_bled_validate_initial(
		const struct mt6371_bled_initial_config *config, unsigned int revision)
{
	if (!config || revision > 15 ||
	    config->external_enable > 1 || config->channel_mask > 15 ||
	    config->linear_map > 1 || config->ovp_level > 3 ||
	    config->ocp_level > 3 || config->pwm_enable > 1 ||
	    config->pwm_sample > 3 || config->pwm_deglitch > 3 ||
	    config->pwm_hysteresis_enable > 1 || config->pwm_hysteresis > 3 ||
	    config->pwm_average_cycle > 7 || config->ramp_time > 15 ||
	    config->flash_ramp > 7 || config->maximum_code > 2047 ||
	    config->current_scale > 3 || config->pwm_filter_coefficient > 3 ||
	    config->pwm_filter_enable > 1 || config->current_mode > 1)
		return -EINVAL;

	return 0;
}

static inline int mt6371_bled_build_initial(
		const struct mt6371_bled_initial_config *config,
		unsigned int revision, unsigned char data[12], unsigned int *mode)
{
	const unsigned char initial[] = {
		0x42, 0x89, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x8c, 0x80, 0xff, 0x00,
	};
	unsigned int code;
	int ret;

	if (!data || !mode)
		return -EINVAL;
	ret = mt6371_bled_validate_initial(config, revision);
	if (ret)
		return ret;
	memcpy(data, initial, sizeof(initial));

	if (config->external_enable)
		data[0] = (data[0] & ~0xc0) | 0x80;
	data[0] |= config->channel_mask << 2;
	if (!config->linear_map)
		data[0] &= ~0x02;
	data[1] |= config->ovp_level << 5 | config->ocp_level << 1;
	if (revision <= 1)
		data[1] |= 0x88;
	data[2] |= config->pwm_enable << 7 | config->pwm_sample << 3 |
		config->pwm_deglitch << 5 | config->pwm_hysteresis_enable << 2 |
		config->pwm_hysteresis;
	data[3] |= config->ramp_time << 4;
	code = (((config->maximum_code << 8) / 255) * 255) >> 8;
	data[4] |= code & 7;
	data[5] |= code >> 3;
	data[7] |= config->flash_ramp << 3;
	/* Preserve the actual stock OR into its 0xff initial value. */
	data[10] |= config->pwm_average_cycle;
	*mode = config->current_scale << 4 |
		config->pwm_filter_coefficient << 2 |
		config->pwm_filter_enable << 1 | config->current_mode;
	return 0;
}

static inline int mt6371_bled_initialize_state(struct regmap *map,
		const struct mt6371_bled_initial_config *config,
		unsigned int revision, unsigned int quiesced)
{
	unsigned char data[12];
	unsigned int mode;
	int ret;

	if (!map)
		return -EINVAL;
	ret = mt6371_bled_build_initial(config, revision, data, &mode);
	if (ret)
		return ret;
	if (quiesced)
		data[0] &= ~0x40;
	ret = regmap_raw_write(map, 0x1a0, data, sizeof(data));
	if (ret)
		return ret;
	/* Preserve first failure; do not attempt a later write after failed I/O. */
	return regmap_write(map, 0x1ad, mode);
}

static inline int mt6371_bled_initialize(struct regmap *map,
		const struct mt6371_bled_initial_config *config,
		unsigned int revision)
{
	return mt6371_bled_initialize_state(map, config, revision, 0);
}

/* Keep logical conversion separate from the native raw-current interface. */
static inline int mt6371_bled_legacy_code(unsigned int maximum_code,
		unsigned int brightness, unsigned int *code)
{
	if (!code || maximum_code > 2047 || brightness > 255)
		return -EINVAL;
	*code = (((maximum_code << 8) / 255) * brightness) >> 8;
	return 0;
}

static inline int mt6371_bled_set_code(struct regmap *map,
		unsigned int code, unsigned int enabled)
{
	int ret;

	if (!map || code > 2047 || enabled > 1)
		return -EINVAL;
	ret = regmap_update_bits(map, 0x1a4, 0x07, code & 0x07);
	if (ret)
		return ret;
	ret = regmap_write(map, 0x1a5, code >> 3);
	if (ret)
		return ret;
	return regmap_update_bits(map, 0x1a0, 0x40, enabled ? 0x40 : 0);
}

/* Preserve the fitted 8-bit legacy brightness input and both integer floors. */
static inline int mt6371_bled_set_legacy_brightness(struct regmap *map,
					   unsigned int maximum_code,
					   unsigned int brightness)
{
	unsigned int code;
	int ret;

	ret = mt6371_bled_legacy_code(maximum_code, brightness, &code);
	if (ret)
		return ret;
	return mt6371_bled_set_code(map, code, !!brightness);
}

#endif
