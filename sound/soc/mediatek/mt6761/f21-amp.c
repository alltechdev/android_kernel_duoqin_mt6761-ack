// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qin F21 Pro Awinic I2C amplifier, no reset GPIO.
 * Sequence adapted from kernel-f21 077741887033de89347507738c22b8a73689d437
 * sound/soc/codecs/aw87xxx/{aw87xxx,aw87xxx_device}.c and
 * sound/soc/mediatek/codec/mt6357/mtk-soc-codec-6357.c.
 * Copyright (c) 2021 AWINIC Technology CO., LTD
 * Author: Barry <zhaozhongbo@awinic.com>
 * Copyright (c) 2019 MediaTek Inc.
 */
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/property.h>
#include <sound/soc.h>

#include "f21-amp.h"

struct f21_amp {
	struct i2c_client *client;
	struct mutex lock;
	const struct f21_family *family;
	const struct firmware *fw;
	struct f21_acf acf;
	enum f21_mode mode;
	bool initialized;
	bool fault;
	bool receiver;
	bool enabled;
	bool powered;
};

static int f21_read(struct i2c_client *client, u8 reg)
{
	int i, ret;

	for (i = 0; i < 5; i++) {
		ret = i2c_smbus_read_byte_data(client, reg);
		if (ret >= 0)
			break;
		if (i < 4)
			usleep_range(2000, 2200);
	}
	return ret;
}

static int f21_write(struct i2c_client *client, u8 reg, u8 value)
{
	int i, ret;

	for (i = 0; i < 5; i++) {
		ret = i2c_smbus_write_byte_data(client, reg, value);
		if (ret >= 0)
			break;
		if (i < 4)
			usleep_range(2000, 2200);
	}
	return ret;
}

static int load_acf(struct f21_amp *amp)
{
	const struct firmware *fw;
	int ret;

	if (amp->fw)
		return 0;
	ret = request_firmware(&fw, amp->family->firmware, &amp->client->dev);
	if (ret)
		return ret;
	ret = f21_parse_acf(&amp->acf, amp->family, fw->data, fw->size);
	if (ret) {
		release_firmware(fw);
		return ret;
	}
	amp->fw = fw;
	return 0;
}

static int write_profile(struct f21_amp *amp, enum f21_mode mode)
{
	const struct f21_profile *profile = &amp->acf.profiles[mode];
	const struct f21_family *family = amp->family;
	unsigned int i;
	int ret;

	for (i = 0; i < profile->count; i++) {
		const u8 *pair = profile->data + i * 2;

		ret = f21_write(amp->client, pair[0], pair[1]);
		if (ret)
			return ret;
	}
	ret = f21_read(amp->client, 1);
	if (ret < 0)
		return ret;
	if (!!(ret & BIT(0)) != (mode != F21_OFF))
		return -EIO;
	if (mode != F21_OFF) {
		if (family->speaker_reg != 1)
			ret = f21_read(amp->client, family->speaker_reg);
		if (ret < 0)
			return ret;
		if (!!(ret & family->speaker_mask) != (mode == F21_MUSIC))
			return -EIO;
	}
	return 0;
}

static int turn_off(struct f21_amp *amp)
{
	int ret = write_profile(amp, F21_OFF);

	usleep_range(500, 600);
	amp->fault = ret != 0;
	if (!ret)
		amp->mode = F21_OFF;
	return ret;
}

/* No write, including software reset, until the exact profile file is verified
 * and the machine has powered the route with the external amp switch selected.
 */
static int apply_mode(struct f21_amp *amp, enum f21_mode mode)
{
	int ret;

	if (mode == amp->mode && !amp->fault)
		return 0;
	ret = load_acf(amp);
	if (ret)
		return ret;

	if (!amp->initialized && mode != F21_OFF) {
		ret = f21_write(amp->client, 0, 0xaa);
		if (ret)
			goto fail;
		amp->initialized = true;
	}
	ret = turn_off(amp);
	if (ret || mode == F21_OFF)
		return ret;
	ret = write_profile(amp, mode);
	if (ret)
		goto fail;

	if (mode == F21_RECEIVER)
		usleep_range(5000, 10000);
	else
		usleep_range(500, 600);
	usleep_range(5000, 10000);
	amp->mode = mode;
	return 0;

fail:
	if (turn_off(amp))
		dev_err(&amp->client->dev, "Cannot confirm amplifier shutdown\n");
	return ret;
}

static int sync_path(struct f21_amp *amp)
{
	if (!amp->powered || !amp->enabled)
		return apply_mode(amp, F21_OFF);
	return apply_mode(amp, amp->receiver ? F21_RECEIVER : F21_MUSIC);
}

static int amp_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *k, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct f21_amp *amp = snd_soc_component_get_drvdata(component);
	int ret;

	mutex_lock(&amp->lock);
	/*
	 * DAPM keeps the widget powered after a failed POST_PMU. A later
	 * mixer write must still be able to retry the requested profile.
	 */
	amp->powered = SND_SOC_DAPM_EVENT_ON(event);
	ret = sync_path(amp);
	mutex_unlock(&amp->lock);
	return ret;
}

static const char * const switch_texts[] = { "Off", "On" };
static SOC_ENUM_SINGLE_EXT_DECL(enable_enum, switch_texts);
static SOC_ENUM_SINGLE_EXT_DECL(receiver_enum, switch_texts);

static int switch_get(struct snd_kcontrol *k, struct snd_ctl_elem_value *value)
{
	struct f21_amp *amp = snd_soc_component_get_drvdata(snd_soc_kcontrol_component(k));
	bool receiver = k->private_value == (unsigned long)&receiver_enum;

	mutex_lock(&amp->lock);
	value->value.enumerated.item[0] = receiver ? amp->receiver : amp->enabled;
	mutex_unlock(&amp->lock);
	return 0;
}

static int switch_put(struct snd_kcontrol *k, struct snd_ctl_elem_value *value)
{
	struct f21_amp *amp = snd_soc_component_get_drvdata(snd_soc_kcontrol_component(k));
	unsigned int requested = value->value.enumerated.item[0];
	bool receiver = k->private_value == (unsigned long)&receiver_enum;
	bool *state = receiver ? &amp->receiver : &amp->enabled;
	bool old;
	int ret = 0;

	if (requested > 1)
		return -EINVAL;
	mutex_lock(&amp->lock);
	old = *state;
	*state = requested;
	/*
	 * Sample the receiver selector on every external amp enable. The
	 * selector can change while the enable control stays on. apply_mode()
	 * already skips an unchanged, healthy profile.
	 */
	if (!receiver)
		ret = sync_path(amp);
	/*
	 * Keep a failed stop pending so the next power event retries Off
	 * instead of restarting the old route without an enable request.
	 */
	if (ret && requested)
		*state = old;
	mutex_unlock(&amp->lock);
	return ret ?: (requested != old);
}

static const struct snd_kcontrol_new f21_amp_controls[] = {
	SOC_ENUM_EXT("Ext_Speaker_Amp_Switch", enable_enum, switch_get, switch_put),
	SOC_ENUM_EXT("Receiver_Speaker_Switch", receiver_enum, switch_get, switch_put),
};

static const struct snd_soc_dapm_widget f21_amp_widgets[] = {
	SND_SOC_DAPM_INPUT("F21 Amp IN"),
	SND_SOC_DAPM_OUT_DRV_E("F21 Amp Driver", SND_SOC_NOPM, 0, 0, NULL, 0,
			       amp_event, SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("F21 Amp OUT"),
};

static const struct snd_soc_dapm_route f21_amp_routes[] = {
	{ "F21 Amp Driver", NULL, "F21 Amp IN" },
	{ "F21 Amp OUT", NULL, "F21 Amp Driver" },
};

static const struct snd_soc_component_driver f21_amp_component = {
	.controls = f21_amp_controls,
	.num_controls = ARRAY_SIZE(f21_amp_controls),
	.dapm_widgets = f21_amp_widgets,
	.num_dapm_widgets = ARRAY_SIZE(f21_amp_widgets),
	.dapm_routes = f21_amp_routes,
	.num_dapm_routes = ARRAY_SIZE(f21_amp_routes),
};

static void f21_amp_shutdown(struct i2c_client *client)
{
	struct f21_amp *amp = i2c_get_clientdata(client);

	mutex_lock(&amp->lock);
	amp->powered = false;
	if (sync_path(amp))
		dev_err(&client->dev, "Cannot confirm amplifier shutdown\n");
	mutex_unlock(&amp->lock);
}

static void f21_amp_release(void *data)
{
	struct f21_amp *amp = data;

	f21_amp_shutdown(amp->client);
	release_firmware(amp->fw);
}

static int f21_amp_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct f21_amp *amp;
	int id, ret;

	/* A GPIO-controlled 0x59 belongs to the BSP's other (5x9) family. */
	if (client->addr != 0x58 || device_property_present(dev, "reset-gpios") ||
	    device_property_present(dev, "reset-gpio"))
		return -EINVAL;
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA))
		return -EOPNOTSUPP;

	id = f21_read(client, 0);
	if (id < 0)
		return dev_err_probe(dev, id, "Cannot read amplifier ID\n");
	amp = devm_kzalloc(dev, sizeof(*amp), GFP_KERNEL);
	if (!amp)
		return -ENOMEM;
	amp->family = f21_family_by_id(id);
	if (!amp->family)
		return dev_err_probe(dev, -ENODEV, "Unknown amplifier ID %#x\n", id);

	amp->client = client;
	mutex_init(&amp->lock);
	i2c_set_clientdata(client, amp);
	ret = devm_add_action_or_reset(dev, f21_amp_release, amp);
	if (ret)
		return ret;
	dev_info(dev, "Amplifier family %#x, profile file %s\n", id, amp->family->firmware);
	return devm_snd_soc_register_component(dev, &f21_amp_component, NULL, 0);
}

static const struct of_device_id f21_amp_match[] = {
	{ .compatible = "qin,f21-pro-aw87xxx" },
	{}
};
MODULE_DEVICE_TABLE(of, f21_amp_match);

static struct i2c_driver f21_amp_driver = {
	.driver = {
		.name = "f21-aw87xxx",
		.of_match_table = f21_amp_match,
	},
	.probe = f21_amp_probe,
	.shutdown = f21_amp_shutdown,
};
module_i2c_driver(f21_amp_driver);

MODULE_FIRMWARE(F21_FW_59);
MODULE_FIRMWARE(F21_FW_C1);
MODULE_DESCRIPTION("Qin F21 Pro AW87xxx speaker amplifier");
MODULE_LICENSE("GPL");
