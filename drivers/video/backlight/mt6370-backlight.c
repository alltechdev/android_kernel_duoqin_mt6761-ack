// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2022 Richtek Technology Corp.
 *
 * Author: ChiaEn Wu <chiaen_wu@richtek.com>
 */

#include <linux/backlight.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/leds.h>
#include <linux/mutex.h>
#include <linux/mfd/mt6371.h>

#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <soc/mediatek/mt6761-smi.h>

#include "mt6371-bled-seq.h"

#define MT6370_REG_DEV_INFO		0x100
#define MT6370_REG_BL_EN		0x1A0
#define MT6370_REG_BL_BSTCTRL		0x1A1
#define MT6370_REG_BL_PWM		0x1A2
#define MT6370_REG_BL_DIM2		0x1A4

#define MT6370_VENID_MASK		GENMASK(7, 4)
#define MT6370_BL_EXT_EN_MASK		BIT(7)
#define MT6370_BL_EN_MASK		BIT(6)
#define MT6370_BL_CODE_MASK		BIT(0)
#define MT6370_BL_CH_MASK		GENMASK(5, 2)
#define MT6370_BL_CH_SHIFT		2
#define MT6370_BL_DIM2_COMMON_MASK	GENMASK(2, 0)
#define MT6370_BL_DIM2_COMMON_SHIFT	3
#define MT6370_BL_DIM2_6372_MASK	GENMASK(5, 0)
#define MT6370_BL_DIM2_6372_SHIFT	6
#define MT6370_BL_PWM_EN_MASK		BIT(7)
#define MT6370_BL_PWM_HYS_EN_MASK	BIT(2)
#define MT6370_BL_PWM_HYS_SEL_MASK	GENMASK(1, 0)
#define MT6370_BL_OVP_EN_MASK		BIT(7)
#define MT6370_BL_OVP_SEL_MASK		GENMASK(6, 5)
#define MT6370_BL_OVP_SEL_SHIFT		5
#define MT6370_BL_OC_EN_MASK		BIT(3)
#define MT6370_BL_OC_SEL_MASK		GENMASK(2, 1)
#define MT6370_BL_OC_SEL_SHIFT		1

#define MT6370_BL_PWM_HYS_TH_MIN_STEP	1
#define MT6370_BL_PWM_HYS_TH_MAX_STEP	64
#define MT6370_BL_OVP_MIN_UV		17000000
#define MT6370_BL_OVP_MAX_UV		29000000
#define MT6370_BL_OVP_STEP_UV		4000000
#define MT6370_BL_OCP_MIN_UA		900000
#define MT6370_BL_OCP_MAX_UA		1800000
#define MT6370_BL_OCP_STEP_UA		300000
#define MT6370_BL_MAX_COMMON_BRIGHTNESS	2048
#define MT6370_BL_MAX_6372_BRIGHTNESS	16384
#define MT6370_BL_MAX_CH		15

enum {
	MT6370_VID_COMMON = 1,
	MT6370_VID_6372,
	MT6370_VID_F21,
};

struct mt6370_priv {
	bool f21;
	bool use_pwm;
	struct mutex lock;
	unsigned int revision;
	unsigned int maximum_code;
	struct mt6371_bled_initial_config initial;
	bool profile_ready;
	bool restore_pending;
	bool suspended;
	bool stopped;
	bool stopped_off;
	struct led_classdev legacy_led;
	u8 dim2_mask;
	u8 dim2_shift;
	int def_max_brightness;
	struct backlight_device *bl;
	struct device *dev;
	struct gpio_desc *enable_gpio;
	struct regmap *regmap;
};

static irqreturn_t mt6371_f21_ocp_irq(int irq, void *data)
{
	struct mt6370_priv *priv = data;

	/* The original handler reports the event without clearing protection
	 * or re-enabling output. Regmap IRQ owns the parent status acknowledge.
	 */
	dev_notice(priv->dev, "%s\n", "mt6370_pmu_bled_ocp_irq_handler");
	return IRQ_HANDLED;
}

static int mt6371_f21_register_irq(struct platform_device *pdev,
				  struct mt6370_priv *priv)
{
	int irq;

	irq = platform_get_irq_byname(pdev, "bled_ocp");
	if (irq < 0)
		return irq;
	return devm_request_threaded_irq(&pdev->dev, irq, NULL,
			mt6371_f21_ocp_irq, IRQF_ONESHOT, "bled_ocp", priv);
}

/* Called with both the child and PMU transaction locks held. */
static int mt6371_f21_gate_off(struct mt6370_priv *priv)
{
	int ret = regmap_update_bits(priv->regmap, MT6370_REG_BL_EN,
				     MT6370_BL_EN_MASK, 0);

	gpiod_set_value_cansleep(priv->enable_gpio, 0);
	return ret;
}

static int mt6371_f21_restore(struct mt6370_priv *priv)
{
	int ret, cleanup;

	priv->restore_pending = true;
	ret = mt6371_f21_gate_off(priv);
	if (ret)
		return ret;
	/* A class resume/update later applies desired current. Never light the
	 * output with the cold initializer's maximum code during restoration.
	 */
	ret = mt6371_bled_initialize_state(priv->regmap, &priv->initial,
					 priv->revision, true);
	if (ret) {
		cleanup = mt6371_f21_gate_off(priv);
		if (cleanup)
			dev_err(priv->dev, "BLED restore cleanup failed: %d\n", cleanup);
		return ret;
	}
	priv->restore_pending = false;
	return 0;
}

static int mt6371_f21_check_context(struct mt6370_priv *priv)
{
	/* Only compare static profile fields. EN and DIM are live state. In
	 * particular an OCP-cleared EN must not be treated as a PMU reset.
	 * Flash mode bits in A7 and all current/timeout fields A8..AA are
	 * also live and are excluded. Stock cold init ORs averaging into AA,
	 * but its strobe-current setter subsequently writes that entire byte.
	 */
	static const struct { unsigned int reg, mask; } fields[] = {
		{ 0x1a0, 0xbe }, { 0x1a1, 0xee }, { 0x1a2, 0xff },
		{ 0x1a3, 0xf0 }, { 0x1a7, 0x38 },
		{ 0x1ad, 0x3f },
	};
	unsigned char data[12];
	unsigned int mode, value, expected;
	int ret;
	size_t i;

	if (!priv->profile_ready)
		return 0;
	if (priv->restore_pending)
		return mt6371_f21_restore(priv);
	ret = mt6371_bled_build_initial(&priv->initial, priv->revision, data, &mode);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(fields); i++) {
		ret = regmap_read(priv->regmap, fields[i].reg, &value);
		if (ret)
			return ret;
		expected = fields[i].reg == 0x1ad ? mode : data[fields[i].reg - 0x1a0];
		if ((value ^ expected) & fields[i].mask)
			return mt6371_f21_restore(priv);
	}
	return 0;
}

static int mt6371_f21_update(struct mt6370_priv *priv, unsigned int brightness)
{
	int ret;

	mutex_lock(&priv->lock);
	if (priv->stopped || priv->suspended) {
		ret = priv->stopped ? -ESHUTDOWN : -EHOSTDOWN;
		goto out;
	}
	ret = mt6371_pmu_lock(priv->dev);
	if (ret)
		goto out;
	ret = mt6371_f21_check_context(priv);
	if (!ret)
		ret = mt6371_bled_set_code(priv->regmap,
			brightness ? brightness - 1 : 0, !!brightness);
	if (!ret)
		gpiod_set_value_cansleep(priv->enable_gpio, !!brightness);
	mt6371_pmu_unlock(priv->dev);
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int mt6371_f21_get(struct mt6370_priv *priv)
{
	unsigned int enable, low, high;
	int ret;

	mutex_lock(&priv->lock);
	if (priv->stopped || priv->suspended) {
		ret = priv->stopped ? -ESHUTDOWN : -EHOSTDOWN;
		goto out;
	}
	ret = mt6371_pmu_lock(priv->dev);
	if (ret)
		goto out;
	ret = regmap_read(priv->regmap, MT6370_REG_BL_EN, &enable);
	if (ret)
		goto unlock;
	if (priv->enable_gpio) {
		ret = gpiod_get_value_cansleep(priv->enable_gpio);
		if (ret < 0)
			goto unlock;
		enable = ret ? MT6370_BL_EN_MASK : 0;
	}
	if (!(enable & MT6370_BL_EN_MASK)) {
		ret = 0;
		goto unlock;
	}
	ret = regmap_read(priv->regmap, MT6370_REG_BL_DIM2, &low);
	if (ret)
		goto unlock;
	ret = regmap_read(priv->regmap, MT6370_REG_BL_DIM2 + 1, &high);
	if (!ret)
		ret = ((high << 3) | (low & 7)) + 1;
unlock:
	mt6371_pmu_unlock(priv->dev);
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int mt6371_f21_legacy_set(struct led_classdev *led,
				 enum led_brightness brightness)
{
	struct mt6370_priv *priv = container_of(led, struct mt6370_priv, legacy_led);
	unsigned int code;
	int ret;

	ret = mt6371_bled_legacy_code(priv->maximum_code, brightness, &code);
	if (ret)
		return ret;
	/* Share desired current, blanking, suspend and serialization with the
	 * native class. This API preserves a request while blanked, without
	 * lighting the panel. The separate SoC PWM is never modified here.
	 */
	return backlight_device_set_brightness(priv->bl, brightness ? code + 1 : 0);
}

static void mt6371_f21_quiesce(void *data)
{
	struct mt6370_priv *priv = data;
	int ret = 0;

	mutex_lock(&priv->lock);
	priv->stopped = true;
	if (priv->stopped_off)
		goto out;
	ret = mt6371_pmu_lock(priv->dev);
	if (!ret) {
		ret = mt6371_f21_gate_off(priv);
		mt6371_pmu_unlock(priv->dev);
	}
	gpiod_set_value_cansleep(priv->enable_gpio, 0);
	if (!ret)
		priv->stopped_off = true;
out:
	mutex_unlock(&priv->lock);
	if (ret)
		dev_err(priv->dev, "Failed to disable BLED during cleanup: %d\n", ret);
}

static int mt6371_f21_suspend(struct device *dev)
{
	struct mt6370_priv *priv = dev_get_drvdata(dev);
	int ret;

	if (!priv->f21)
		return 0;
	mutex_lock(&priv->lock);
	if (priv->stopped) {
		ret = -ESHUTDOWN;
		goto out;
	}
	ret = mt6371_pmu_lock(dev);
	if (!ret) {
		ret = mt6371_f21_gate_off(priv);
		mt6371_pmu_unlock(dev);
	}
	if (!ret)
		priv->suspended = true;
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int mt6371_f21_resume(struct device *dev)
{
	struct mt6370_priv *priv = dev_get_drvdata(dev);
	int ret;

	if (!priv->f21)
		return 0;
	mutex_lock(&priv->lock);
	if (priv->stopped) {
		ret = -ESHUTDOWN;
		goto out;
	}
	/* A failed resume remains retryable by a later ordinary class update.
	 * While the device is actually suspended, class I/O stays blocked.
	 */
	priv->suspended = false;
	priv->restore_pending = true;
	ret = mt6371_pmu_lock(dev);
	if (!ret) {
		ret = mt6371_f21_restore(priv);
		mt6371_pmu_unlock(dev);
	}
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int mt6370_bl_update_status(struct backlight_device *bl_dev)
{
	struct mt6370_priv *priv = bl_get_data(bl_dev);
	int brightness = backlight_get_brightness(bl_dev);
	unsigned int enable_val;
	u8 brightness_val[2];
	int ret;

	if (priv->f21)
		return mt6371_f21_update(priv, brightness);

	if (brightness) {
		brightness_val[0] = (brightness - 1) & priv->dim2_mask;
		brightness_val[1] = (brightness - 1) >> priv->dim2_shift;

		ret = regmap_raw_write(priv->regmap, MT6370_REG_BL_DIM2,
				       brightness_val, sizeof(brightness_val));
		if (ret)
			return ret;
	}

	gpiod_set_value(priv->enable_gpio, !!brightness);

	enable_val = brightness ? MT6370_BL_EN_MASK : 0;
	return regmap_update_bits(priv->regmap, MT6370_REG_BL_EN,
				  MT6370_BL_EN_MASK, enable_val);
}

static int mt6370_bl_get_brightness(struct backlight_device *bl_dev)
{
	struct mt6370_priv *priv = bl_get_data(bl_dev);
	unsigned int enable;
	u8 brightness_val[2];
	int brightness, ret;

	if (priv->f21)
		return mt6371_f21_get(priv);

	ret = regmap_read(priv->regmap, MT6370_REG_BL_EN, &enable);
	if (ret)
		return ret;

	if (!(enable & MT6370_BL_EN_MASK))
		return 0;

	ret = regmap_raw_read(priv->regmap, MT6370_REG_BL_DIM2,
			      brightness_val, sizeof(brightness_val));
	if (ret)
		return ret;

	brightness = brightness_val[1] << priv->dim2_shift;
	brightness += brightness_val[0] & priv->dim2_mask;

	return brightness + 1;
}

static const struct backlight_ops mt6370_bl_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = mt6370_bl_update_status,
	.get_brightness = mt6370_bl_get_brightness,
};

static int mt6370_init_backlight_properties(struct mt6370_priv *priv,
					    struct backlight_properties *props)
{
	struct device *dev = priv->dev;
	u8 prop_val;
	u32 brightness, ovp_uV, ocp_uA;
	unsigned int mask, val;
	int ret;

	/* Vendor optional properties */
	val = 0;
	if (device_property_read_bool(dev, "mediatek,bled-pwm-enable"))
		val |= MT6370_BL_PWM_EN_MASK;

	if (device_property_read_bool(dev, "mediatek,bled-pwm-hys-enable"))
		val |= MT6370_BL_PWM_HYS_EN_MASK;

	ret = device_property_read_u8(dev,
				      "mediatek,bled-pwm-hys-input-th-steps",
				      &prop_val);
	if (!ret) {
		prop_val = clamp_val(prop_val,
				     MT6370_BL_PWM_HYS_TH_MIN_STEP,
				     MT6370_BL_PWM_HYS_TH_MAX_STEP);
		prop_val = prop_val <= 1 ? 0 :
			   prop_val <= 4 ? 1 :
			   prop_val <= 16 ? 2 : 3;
		val |= prop_val;
	}

	ret = regmap_update_bits(priv->regmap, MT6370_REG_BL_PWM,
				 MT6370_BL_PWM_EN_MASK | MT6370_BL_PWM_HYS_EN_MASK |
				 MT6370_BL_PWM_HYS_SEL_MASK, val);
	if (ret)
		return ret;

	val = 0;
	if (device_property_read_bool(dev, "mediatek,bled-ovp-shutdown"))
		val |= MT6370_BL_OVP_EN_MASK;

	ret = device_property_read_u32(dev, "mediatek,bled-ovp-microvolt",
				       &ovp_uV);
	if (!ret) {
		ovp_uV = clamp_val(ovp_uV, MT6370_BL_OVP_MIN_UV,
				   MT6370_BL_OVP_MAX_UV);
		ovp_uV = DIV_ROUND_UP(ovp_uV - MT6370_BL_OVP_MIN_UV,
				      MT6370_BL_OVP_STEP_UV);
		val |= ovp_uV << MT6370_BL_OVP_SEL_SHIFT;
	}

	if (device_property_read_bool(dev, "mediatek,bled-ocp-shutdown"))
		val |= MT6370_BL_OC_EN_MASK;

	ret = device_property_read_u32(dev, "mediatek,bled-ocp-microamp",
				       &ocp_uA);
	if (!ret) {
		ocp_uA = clamp_val(ocp_uA, MT6370_BL_OCP_MIN_UA,
				   MT6370_BL_OCP_MAX_UA);
		ocp_uA = DIV_ROUND_UP(ocp_uA - MT6370_BL_OCP_MIN_UA,
				      MT6370_BL_OCP_STEP_UA);
		val |= ocp_uA << MT6370_BL_OC_SEL_SHIFT;
	}

	ret = regmap_update_bits(priv->regmap, MT6370_REG_BL_BSTCTRL,
				 MT6370_BL_OVP_EN_MASK | MT6370_BL_OVP_SEL_MASK |
				 MT6370_BL_OC_EN_MASK | MT6370_BL_OC_SEL_MASK, val);
	if (ret)
		return ret;

	/* Common properties */
	ret = device_property_read_u32(dev, "max-brightness", &brightness);
	if (ret)
		brightness = priv->def_max_brightness;

	props->max_brightness = min_t(u32, brightness, priv->def_max_brightness);

	ret = device_property_read_u32(dev, "default-brightness", &brightness);
	if (ret)
		brightness = props->max_brightness;

	props->brightness = min_t(u32, brightness, props->max_brightness);

	val = 0;
	if (device_property_read_bool(dev, "mediatek,bled-exponential-mode-enable")) {
		val |= MT6370_BL_CODE_MASK;
		props->scale = BACKLIGHT_SCALE_NON_LINEAR;
	} else
		props->scale = BACKLIGHT_SCALE_LINEAR;

	ret = device_property_read_u8(dev, "mediatek,bled-channel-use",
				      &prop_val);
	if (ret) {
		dev_err(dev, "mediatek,bled-channel-use DT property missing\n");
		return ret;
	}

	if (!prop_val || prop_val > MT6370_BL_MAX_CH) {
		dev_err(dev,
			"No channel specified or over than upper bound (%d)\n",
			prop_val);
		return -EINVAL;
	}

	mask = MT6370_BL_EXT_EN_MASK | MT6370_BL_CH_MASK | MT6370_BL_CODE_MASK;
	val |= prop_val << MT6370_BL_CH_SHIFT;

	if (priv->enable_gpio)
		val |= MT6370_BL_EXT_EN_MASK;

	return regmap_update_bits(priv->regmap, MT6370_REG_BL_EN, mask, val);
}

static int mt6371_f21_initialize(struct mt6370_priv *priv,
				    struct backlight_properties *props)
{
	struct mt6371_bled_initial_config c = { 0 };
	struct {
		const char *name;
		unsigned int *value;
	} properties[] = {
#define F21_BLED_PROPERTY(name, field) { "mediatek," name, &c.field }
		F21_BLED_PROPERTY("external-enable", external_enable),
		F21_BLED_PROPERTY("channel-mask", channel_mask),
		F21_BLED_PROPERTY("linear-map", linear_map),
		F21_BLED_PROPERTY("ovp-level", ovp_level),
		F21_BLED_PROPERTY("ocp-level", ocp_level),
		F21_BLED_PROPERTY("pwm-enable", pwm_enable),
		F21_BLED_PROPERTY("pwm-sample", pwm_sample),
		F21_BLED_PROPERTY("pwm-deglitch", pwm_deglitch),
		F21_BLED_PROPERTY("pwm-hysteresis-enable", pwm_hysteresis_enable),
		F21_BLED_PROPERTY("pwm-hysteresis", pwm_hysteresis),
		F21_BLED_PROPERTY("pwm-average-cycle", pwm_average_cycle),
		F21_BLED_PROPERTY("ramp-time", ramp_time),
		F21_BLED_PROPERTY("flash-ramp", flash_ramp),
		F21_BLED_PROPERTY("maximum-code", maximum_code),
		F21_BLED_PROPERTY("current-scale", current_scale),
		F21_BLED_PROPERTY("pwm-filter-coefficient", pwm_filter_coefficient),
		F21_BLED_PROPERTY("pwm-filter-enable", pwm_filter_enable),
		F21_BLED_PROPERTY("current-mode", current_mode),
#undef F21_BLED_PROPERTY
	};
	unsigned int code;
	int ret, cleanup;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(properties); i++) {
		ret = device_property_read_u32(priv->dev, properties[i].name,
					      properties[i].value);
		if (ret)
			return dev_err_probe(priv->dev, ret, "Missing BLED profile %s\n",
					     properties[i].name);
	}
	ret = mt6371_bled_validate_initial(&c, priv->revision);
	if (ret)
		return ret;
	if (!!c.external_enable != !!priv->enable_gpio)
		return -EINVAL;
	ret = mt6371_bled_legacy_code(c.maximum_code, 255, &code);
	if (ret)
		return ret;
	ret = mt6371_pmu_lock(priv->dev);
	if (ret)
		return ret;
	/* Leave the bootloader backlight untouched while its scanout is live. */
	if (mt6761_lk_active())
		ret = 0;
	else
		ret = mt6371_bled_initialize_state(priv->regmap, &c, priv->revision, true);
	if (ret) {
		cleanup = regmap_update_bits(priv->regmap, MT6370_REG_BL_EN,
					    MT6370_BL_EN_MASK, 0);
		if (cleanup)
			dev_err(priv->dev, "BLED initialization cleanup failed: %d\n", cleanup);
	}
	mt6371_pmu_unlock(priv->dev);
	if (ret)
		return ret;
	priv->initial = c;
	priv->profile_ready = true;
	priv->maximum_code = c.maximum_code;
	priv->use_pwm = c.pwm_enable;
	props->max_brightness = 2048;
	props->brightness = code + 1;
	props->power = BACKLIGHT_POWER_OFF;
	props->scale = c.linear_map ? BACKLIGHT_SCALE_LINEAR : BACKLIGHT_SCALE_NON_LINEAR;
	return 0;
}

static int mt6370_check_vendor_info(struct mt6370_priv *priv)
{
	/*
	 * Because MT6372 uses 14 bits to control the brightness,
	 * MT6370 and MT6371 use 11 bits. This function is used
	 * to check the vendor's ID and set the relative hardware
	 * mask, shift and default maximum brightness value that
	 * should be used.
	 */
	unsigned int dev_info, hw_vid, of_vid;
	int ret;

	ret = regmap_read(priv->regmap, MT6370_REG_DEV_INFO, &dev_info);
	if (ret)
		return ret;

	of_vid = (uintptr_t)device_get_match_data(priv->dev);
	if (priv->f21) {
		if (FIELD_GET(MT6370_VENID_MASK, dev_info) != 0xf)
			return -ENODEV;
		priv->revision = dev_info & 15;
		priv->dim2_mask = MT6370_BL_DIM2_COMMON_MASK;
		priv->dim2_shift = MT6370_BL_DIM2_COMMON_SHIFT;
		priv->def_max_brightness = MT6370_BL_MAX_COMMON_BRIGHTNESS;
		return 0;
	}
	hw_vid = FIELD_GET(MT6370_VENID_MASK, dev_info);
	hw_vid = (hw_vid == 0x9 || hw_vid == 0xb) ? MT6370_VID_6372 : MT6370_VID_COMMON;
	if (hw_vid != of_vid)
		return dev_err_probe(priv->dev, -EINVAL,
				     "Buggy DT, wrong compatible string\n");

	if (hw_vid == MT6370_VID_6372) {
		priv->dim2_mask = MT6370_BL_DIM2_6372_MASK;
		priv->dim2_shift = MT6370_BL_DIM2_6372_SHIFT;
		priv->def_max_brightness = MT6370_BL_MAX_6372_BRIGHTNESS;
	} else {
		priv->dim2_mask = MT6370_BL_DIM2_COMMON_MASK;
		priv->dim2_shift = MT6370_BL_DIM2_COMMON_SHIFT;
		priv->def_max_brightness = MT6370_BL_MAX_COMMON_BRIGHTNESS;
	}

	return 0;
}

static int mt6370_bl_probe(struct platform_device *pdev)
{
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
	};
	struct device *dev = &pdev->dev;
	struct mt6370_priv *priv;
	int ret;

	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	mutex_init(&priv->lock);
	priv->f21 = (uintptr_t)device_get_match_data(dev) == MT6370_VID_F21;

	priv->regmap = dev_get_regmap(dev->parent, NULL);
	if (!priv->regmap)
		return dev_err_probe(dev, -ENODEV, "Failed to get regmap\n");

	if (priv->f21) {
		ret = mt6371_pmu_lock(dev);
		if (ret)
			return ret;
	}
	ret = mt6370_check_vendor_info(priv);
	if (priv->f21)
		mt6371_pmu_unlock(dev);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to check vendor info\n");

	priv->enable_gpio = devm_gpiod_get_optional(dev, "enable",
						    priv->f21 ? GPIOD_OUT_LOW : GPIOD_OUT_HIGH);
	if (IS_ERR(priv->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->enable_gpio),
				     "Failed to get 'enable' gpio\n");

	if (priv->f21) {
		ret = mt6371_f21_register_irq(pdev, priv);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to register BLED OCP IRQ\n");
	}

	ret = priv->f21 ? mt6371_f21_initialize(priv, &props) :
		mt6370_init_backlight_properties(priv, &props);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to init backlight properties\n");

	if (priv->f21) {
		ret = devm_add_action_or_reset(dev, mt6371_f21_quiesce, priv);
		if (ret)
			return ret;
	}

	priv->bl = devm_backlight_device_register(dev, priv->f21 ? "mt6371_backlight" : pdev->name, dev, priv,
						  &mt6370_bl_ops, &props);
	if (IS_ERR(priv->bl))
		return dev_err_probe(dev, PTR_ERR(priv->bl),
				     "Failed to register backlight\n");

	ret = priv->f21 && mt6761_lk_active() ? 0 : backlight_update_status(priv->bl);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to set initial backlight\n");
	if (priv->f21) {
		priv->legacy_led.name = "mt6370_pmu_bled";
		priv->legacy_led.max_brightness = 255;
		priv->legacy_led.brightness = 255;
		if (priv->use_pwm)
			priv->legacy_led.default_trigger = "backlight";
		priv->legacy_led.brightness_set_blocking = mt6371_f21_legacy_set;
		/* Stock has no getter: preserve the LED class request cache. */
		ret = devm_led_classdev_register(dev, &priv->legacy_led);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to register legacy BLED\n");
	}
	platform_set_drvdata(pdev, priv);

	return 0;
}

static void mt6370_bl_remove(struct platform_device *pdev)
{
	struct mt6370_priv *priv = platform_get_drvdata(pdev);
	struct backlight_device *bl_dev = priv->bl;

	if (priv->f21) {
		mt6371_f21_quiesce(priv);
		return;
	}
	bl_dev->props.brightness = 0;
	backlight_update_status(priv->bl);
}

static void mt6370_bl_shutdown(struct platform_device *pdev)
{
	struct mt6370_priv *priv = platform_get_drvdata(pdev);

	if (priv->f21)
		mt6371_f21_quiesce(priv);
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6371_f21_pm_ops,
				mt6371_f21_suspend, mt6371_f21_resume);

static const struct of_device_id mt6370_bl_of_match[] = {
	{ .compatible = "mediatek,mt6370-backlight", .data = (void *)MT6370_VID_COMMON },
	{ .compatible = "mediatek,mt6371-f21-backlight", .data = (void *)MT6370_VID_F21 },
	{ .compatible = "mediatek,mt6372-backlight", .data = (void *)MT6370_VID_6372 },
	{}
};
MODULE_DEVICE_TABLE(of, mt6370_bl_of_match);

static struct platform_driver mt6370_bl_driver = {
	.driver = {
		.name = "mt6370-backlight",
		.of_match_table = mt6370_bl_of_match,
		.pm = pm_sleep_ptr(&mt6371_f21_pm_ops),
	},
	.probe = mt6370_bl_probe,
	.remove = mt6370_bl_remove,
	.shutdown = mt6370_bl_shutdown,
};
module_platform_driver(mt6370_bl_driver);

MODULE_AUTHOR("ChiaEn Wu <chiaen_wu@richtek.com>");
MODULE_DESCRIPTION("MediaTek MT6370 Backlight Driver");
MODULE_LICENSE("GPL v2");
