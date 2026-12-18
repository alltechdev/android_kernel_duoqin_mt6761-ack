// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qin F21 Pro MT6761 / MT6357 machine driver.
 *
 * Stream IDs and names from kernel-f21 032680ae0e12609682d8338738559392d79cbb1b
 * sound/soc/mediatek/common_int/{mtk-soc-machine.c,mtk-auddrv-def.h}.
 * Microphone wiring from codec/mt6357/mtk-soc-codec-6357.c.
 * Copyright (c) 2019 MediaTek Inc.
 * Author: Michael Hsiao <michael.hsiao@mediatek.com>
 *
 * DPCM topology follows ACK sound/soc/mediatek/mt6797/mt6797-mt6351.c.
 * Copyright (c) 2018 MediaTek Inc.
 * Author: KaiChieh Chuang <kaichieh.chuang@mediatek.com>
 */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/soc.h>
#include "mt6761-f21-capture.h"

enum f21_link {
	F21_DL1,
	F21_VUL,
	F21_I2S0DL1,
	F21_DL2,
	F21_MD1,
	F21_ADDA,
	F21_BTCVSD,
	F21_LINKS,
};

/*
 * The 4.19 speech mixer stores the audio HAL's recovery state across
 * service restarts. Actual mute and routing commands go to the modem.
 * Names and field widths follow kernel-f21 032680ae0e12609682d8338738559392d79cbb1b
 * sound/soc/mediatek/common_int/mtk-soc-pcm-voice-md1.c (MediaTek, 2019).
 */
struct f21_speech_field {
	unsigned int slot;
	s32 min;
	s32 max;
};

static int f21_speech_info(struct snd_kcontrol *ctl, struct snd_ctl_elem_info *info)
{
	const struct f21_speech_field *field = (const void *)ctl->private_value;

	info->type = field->max == 1 ? SNDRV_CTL_ELEM_TYPE_BOOLEAN : SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = 1;
	info->value.integer.min = field->min;
	info->value.integer.max = field->max;
	return 0;
}

static int f21_speech_get(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *value);
static int f21_speech_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *value);

#define F21_SPEECH(index, label, lo, hi)						\
	[index] = { .iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = "Speech_" label,	\
		    .info = f21_speech_info, .get = f21_speech_get, .put = f21_speech_put, \
		    .private_value = (unsigned long)&(const struct f21_speech_field) {	\
			.slot = index, .min = lo, .max = hi,				\
		    } }

static const struct snd_kcontrol_new f21_speech_controls[] = {
	F21_SPEECH(0, "A2M_Msg_ID", 0, U16_MAX),
	/* Compat ALSA sign-extends integer writes. Preserve all 32 status bits. */
	F21_SPEECH(1, "MD_Status", S32_MIN, S32_MAX),
	F21_SPEECH(2, "MD_Ext_Status", S32_MIN, S32_MAX),
	F21_SPEECH(3, "Mic_Mute", 0, 1),
	F21_SPEECH(4, "DL_Mute", 0, 1),
	F21_SPEECH(5, "UL_Mute", 0, 1),
	F21_SPEECH(6, "Phone1_MD_Idx", 0, 2),
	F21_SPEECH(7, "Phone2_MD_Idx", 0, 2),
	F21_SPEECH(8, "Phone_ID", 0, 1),
	F21_SPEECH(9, "MD_EPOF", 0, 1),
	F21_SPEECH(10, "BT_SCO_WB", 0, 1),
	F21_SPEECH(11, "MD_Active", 0, 1),
};
#undef F21_SPEECH

struct f21_card {
	s32 speech[ARRAY_SIZE(f21_speech_controls)];
	struct f21_mic mic;
	struct snd_soc_card card;
	struct snd_soc_dai_link links[F21_LINKS];
	struct snd_soc_dai_link_component cpus[F21_LINKS];
	struct snd_soc_dai_link_component platform;
	struct snd_soc_dai_link_component codec;
	struct snd_soc_dai_link_component btcvsd;
	struct snd_soc_aux_dev amp;
};

/* The ALSA controls rwsem serializes writes and protects readers. */
static s32 *f21_speech_value(struct snd_kcontrol *ctl)
{
	struct snd_soc_card *card = snd_kcontrol_chip(ctl);
	struct f21_card *priv = container_of(card, struct f21_card, card);
	const struct f21_speech_field *field = (const void *)ctl->private_value;

	return &priv->speech[field->slot];
}

static int f21_speech_get(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *value)
{
	value->value.integer.value[0] = *f21_speech_value(ctl);
	return 0;
}

static int f21_speech_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *value)
{
	const struct f21_speech_field *field = (const void *)ctl->private_value;
	long requested = value->value.integer.value[0];
	s32 *saved = f21_speech_value(ctl);

	if (requested < field->min || requested > field->max)
		return -EINVAL;
	if (*saved == requested)
		return 0;
	*saved = requested;
	return 1;
}

/*
 * The F21 4.19 MT6357 Speaker_Amp_Switch selects the line DAC. The HAL
 * separately drives Ext_Speaker_Amp_Switch after selecting this route and
 * releases the external amplifier first. DAPM owns the DAC and its clocks.
 * Mixer ABI from kernel-f21 077741887033de89347507738c22b8a73689d437,
 * kernel/sound/soc/mediatek/codec/mt6357/mtk-soc-codec-6357.c (MediaTek, 2019).
 */
enum f21_line_source {
	F21_LINE_OPEN = 0,
	F21_LINE_DAC = 2,
};

static const char * const f21_speaker_labels[] = { "Off", "On" };
static SOC_ENUM_SINGLE_EXT_DECL(f21_speaker_switch, f21_speaker_labels);

static int f21_line_native_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *v)
{
	struct snd_soc_card *card = snd_soc_dapm_kcontrol_to_component(ctl)->card;
	struct snd_kcontrol *alias = snd_soc_card_get_kcontrol(card, "Speaker_Amp_Switch");
	int ret = f21_mic_peer(alias);

	if (ret)
		return ret;
	ret = snd_soc_dapm_put_enum_double(ctl, v);
	if (ret > 0)
		snd_ctl_notify(card->snd_card, SNDRV_CTL_EVENT_MASK_VALUE, &alias->id);
	return ret;
}

static struct snd_kcontrol *f21_line_mux(struct snd_kcontrol *ctl)
{
	struct snd_soc_component *codec = snd_soc_kcontrol_component(ctl);
	struct snd_kcontrol *mux = snd_soc_card_get_kcontrol(codec->card, "Line Out Source");

	if (!mux || mux->put != f21_line_native_put ||
	    snd_soc_dapm_kcontrol_to_component(mux) != codec)
		return NULL;
	return mux;
}

static int f21_speaker_get(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *v)
{
	struct snd_kcontrol *mux = f21_line_mux(ctl);
	int ret;

	if (!mux)
		return -ENODEV;
	ret = mux->get(mux, v);
	if (!ret)
		v->value.enumerated.item[0] = v->value.enumerated.item[0] == F21_LINE_DAC;
	return ret;
}

static int f21_speaker_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *v)
{
	struct snd_soc_card *card = snd_soc_kcontrol_component(ctl)->card;
	struct snd_kcontrol *mux = f21_line_mux(ctl);
	unsigned int requested = v->value.enumerated.item[0];
	unsigned int target = requested ? F21_LINE_DAC : F21_LINE_OPEN;
	unsigned int old;
	int ret;

	if (requested >= ARRAY_SIZE(f21_speaker_labels))
		return -EINVAL;
	ret = f21_mic_peer(mux);
	if (ret)
		return ret;
	ret = mux->get(mux, v);
	if (ret)
		goto out;
	old = v->value.enumerated.item[0];
	/* Never replace an independently selected DACR or test source. */
	if (old != F21_LINE_OPEN && old != F21_LINE_DAC) {
		ret = -EBUSY;
		goto out;
	}
	/* Also retry a stale cached selection after an earlier I/O error. */
	ret = f21_mic_set_mux(card, mux, v, target);
	if (ret < 0) {
		/* The cache can change before the register write fails. */
		if (old == F21_LINE_OPEN && target == F21_LINE_DAC &&
		    f21_mic_set_mux(card, mux, v, F21_LINE_OPEN))
			ret = -EIO;
	} else {
		ret = old != target;
	}
out:
	v->value.enumerated.item[0] = requested;
	return ret;
}

/* Common_SPK_LO. The last ABI item is -40 dB, register code 31. */
static const char * const f21_line_levels[] = {
	"8Db", "7Db", "6Db", "5Db", "4Db", "3Db", "2Db", "1Db", "0Db", "-1Db",
	"-2Db", "-3Db", "-4Db", "-5Db", "-6Db", "-7Db", "-8Db", "-9Db", "-10Db", "-40Db",
};

static const unsigned int f21_line_codes[] = {
	0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 31,
};

static SOC_VALUE_ENUM_SINGLE_DECL(f21_line_left, MT6357_ZCD_CON1, MT6357_AUD_LOL_GAIN_SFT,
				  0x1f, f21_line_levels, f21_line_codes);
static SOC_VALUE_ENUM_SINGLE_DECL(f21_line_right, MT6357_ZCD_CON1, MT6357_AUD_LOR_GAIN_SFT,
				  0x1f, f21_line_levels, f21_line_codes);

/* Both interfaces share the MT6357 ramp register. Reuse the gain readers
 * which already hold DAPM's mutex across the full codec transition.
 */
static int f21_line_gain_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *v)
{
	struct snd_soc_component *codec = snd_soc_kcontrol_component(ctl);
	struct snd_soc_card *card = codec->card;
	struct snd_kcontrol *vol = snd_soc_card_get_kcontrol(card, "Lineout Volume");
	int ret = f21_mic_peer(vol);

	if (ret)
		return ret;
	if (vol->get != f21_mic_volume_get || snd_soc_kcontrol_component(vol) != codec)
		return -ENODEV;
	snd_soc_dapm_mutex_lock(card);
	ret = snd_soc_put_enum_double(ctl, v);
	snd_soc_dapm_mutex_unlock(card);
	if (ret > 0)
		snd_ctl_notify(card->snd_card, SNDRV_CTL_EVENT_MASK_VALUE, &vol->id);
	return ret;
}

static int f21_line_volume_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *v)
{
	static const char * const names[] = { "Lineout_PGAL_GAIN", "Lineout_PGAR_GAIN" };
	struct snd_soc_component *codec = snd_soc_kcontrol_component(ctl);
	struct snd_soc_card *card = codec->card;
	struct snd_kcontrol *alias[2];
	int i, ret;

	for (i = 0; i < 2; i++) {
		alias[i] = snd_soc_card_get_kcontrol(card, names[i]);
		ret = f21_mic_peer(alias[i]);
		if (ret)
			return ret;
		if (alias[i]->put != f21_line_gain_put || snd_soc_kcontrol_component(alias[i]) != codec)
			return -ENODEV;
	}
	snd_soc_dapm_mutex_lock(card);
	ret = snd_soc_put_volsw(ctl, v);
	snd_soc_dapm_mutex_unlock(card);
	if (ret > 0)
		for (i = 0; i < 2; i++)
			snd_ctl_notify(card->snd_card, SNDRV_CTL_EVENT_MASK_VALUE, &alias[i]->id);
	return ret;
}

/*
 * The stock HAL requests the MT6357 audio oscillator separately from its
 * analog routes. Give it one dedicated DAPM consumer. Releasing this vote
 * must never disable CLK_BUF under capture or analog playback.
 */
#define F21_CLK_REQUEST	"F21 Audio Clock Request"

static int f21_clock_get(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *v)
{
	struct snd_soc_card *card = snd_soc_kcontrol_component(ctl)->card;
	struct snd_soc_dapm_context *dapm = snd_soc_card_to_dapm(card);

	snd_soc_dapm_mutex_lock(card);
	v->value.enumerated.item[0] = snd_soc_dapm_get_pin_status(dapm, F21_CLK_REQUEST);
	snd_soc_dapm_mutex_unlock(card);
	return 0;
}

static int f21_clock_vote(struct snd_soc_dapm_context *dapm, bool on)
{
	if (on)
		return snd_soc_dapm_force_enable_pin_unlocked(dapm, F21_CLK_REQUEST);
	return snd_soc_dapm_disable_pin_unlocked(dapm, F21_CLK_REQUEST);
}

static int f21_clock_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *v)
{
	struct snd_soc_card *card = snd_soc_kcontrol_component(ctl)->card;
	struct snd_soc_dapm_context *dapm = snd_soc_card_to_dapm(card);
	unsigned int on = v->value.enumerated.item[0];
	int ret = 0;

	if (on > 1)
		return -EINVAL;
	snd_soc_dapm_mutex_lock(card);
	if (snd_soc_dapm_get_pin_status(dapm, F21_CLK_REQUEST) == !!on)
		goto out;
	ret = f21_clock_vote(dapm, on);
	if (ret)
		goto out;
	ret = snd_soc_dapm_sync_unlocked(dapm);
	if (ret < 0) {
		if (f21_clock_vote(dapm, !on) || snd_soc_dapm_sync_unlocked(dapm) < 0)
			dev_err(card->dev, "Failed to restore audio clock request\n");
	} else {
		ret = 1;
	}
out:
	snd_soc_dapm_mutex_unlock(card);
	return ret;
}

static const struct snd_kcontrol_new f21_speaker_controls[] = {
	SOC_ENUM_EXT("Speaker_Amp_Switch", f21_speaker_switch, f21_speaker_get, f21_speaker_put),
	SOC_ENUM_EXT("Lineout_PGAL_GAIN", f21_line_left, f21_mic_gain_get, f21_line_gain_put),
	SOC_ENUM_EXT("Lineout_PGAR_GAIN", f21_line_right, f21_mic_gain_get, f21_line_gain_put),
	SOC_ENUM_EXT("AUD_CLK_BUF_Switch", f21_speaker_switch, f21_clock_get, f21_clock_put),
};

/* Late probe runs after the speech controls and before snd_card_register(). */
static int f21_speaker_probe(struct snd_soc_card *card)
{
	struct f21_mic *mic = snd_soc_card_get_drvdata(card);
	struct snd_kcontrol *vol = snd_soc_card_get_kcontrol(card, "Lineout Volume");
	const struct soc_mixer_control *mc;

	if (snd_soc_dapm_disable_pin(snd_soc_card_to_dapm(card), F21_CLK_REQUEST))
		return -ENODEV;
	if (!mic || !mic->codec)
		return -ENODEV;
	if (!vol || vol->count != 1 || vol->info != snd_soc_info_volsw ||
	    vol->get != snd_soc_get_volsw || vol->put != snd_soc_put_volsw ||
	    snd_soc_kcontrol_component(vol) != mic->codec)
		return -ENODEV;
	mc = (const struct soc_mixer_control *)vol->private_value;
	if (!mc || mc->reg != MT6357_ZCD_CON1 || mc->rreg != mc->reg ||
	    mc->shift != MT6357_AUD_LOL_GAIN_SFT || mc->rshift != MT6357_AUD_LOR_GAIN_SFT ||
	    mc->min || mc->max != 18 || !mc->invert)
		return -EINVAL;
	vol->get = f21_mic_volume_get;
	vol->put = f21_line_volume_put;
	return snd_soc_add_component_controls(mic->codec, f21_speaker_controls,
					      ARRAY_SIZE(f21_speaker_controls));
}

/* The mux only exists after DAPM creates its widgets. */
static void f21_fixup_controls(struct snd_soc_card *card)
{
	struct f21_mic *mic = snd_soc_card_get_drvdata(card);
	struct snd_kcontrol *mux = snd_soc_card_get_kcontrol(card, "Line Out Source");
	const struct soc_enum *e;

	f21_mic_fixup(card);
	if (!mux || mux->count != 1 || mux->get != snd_soc_dapm_get_enum_double ||
	    mux->put != snd_soc_dapm_put_enum_double ||
	    snd_soc_dapm_kcontrol_to_component(mux) != mic->codec)
		goto invalid;
	e = (const struct soc_enum *)mux->private_value;
	if (!e || !e->texts || e->items != 4 || e->values || e->reg != MT6357_AUDDEC_ANA_CON4 ||
	    e->shift_l != MT6357_AUD_LOL_MUX_INPUT_VAUDP15_SFT || e->shift_r != e->shift_l ||
	    e->mask != 3 || strcmp(e->texts[F21_LINE_OPEN], "Open") ||
	    strcmp(e->texts[F21_LINE_DAC], "Playback"))
		goto invalid;
	mux->put = f21_line_native_put;
	return;
invalid:
	dev_err(card->dev, "Unrecognized MT6357 line output mux\n");
}

static const struct snd_soc_dapm_widget f21_widgets[] = {
	SND_SOC_DAPM_SUPPLY(F21_CLK_REQUEST, SND_SOC_NOPM, 0, 0, NULL, 0),
	SND_SOC_DAPM_MIC("Main Mic", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
	SND_SOC_DAPM_HP("Headset", NULL),
	SND_SOC_DAPM_SPK("Speaker", NULL),
};

static const struct snd_soc_dapm_route f21_routes[] = {
	{ F21_CLK_REQUEST, NULL, "CLK_BUF" },
	{ "AIN0", NULL, "Main Mic" },
	{ "AIN1", NULL, "Headset Mic" },
	{ "Headset", NULL, "Headphones" },
	/* Speaker_Amp_Change selects LOL playback before enabling the PA. */
	{ "F21 Amp IN", NULL, "Line out" },
	{ "Speaker", NULL, "F21 Amp OUT" },
};

static void f21_put_node(void *data)
{
	of_node_put(data);
}

static int f21_get_node(struct device *dev, const char *property,
			struct snd_soc_dai_link_component *component)
{
	struct device_node *np = of_parse_phandle(dev->of_node, property, 0);

	if (!np)
		return dev_err_probe(dev, -EINVAL, "Missing %s\n", property);
	if (!of_device_is_available(np)) {
		of_node_put(np);
		return dev_err_probe(dev, -ENODEV, "Disabled %s\n", property);
	}
	component->of_node = np;
	return devm_add_action_or_reset(dev, f21_put_node, np);
}

static void f21_init_links(struct f21_card *priv)
{
	/* The stock F21 omits HDMI TDM and places deep buffer on PCM 8. */
	static const struct {
		const char *name;
		const char *stream;
		const char *cpu;
		int id;
	} topology[F21_LINKS] = {
		[F21_DL1] = { "MultiMedia1", "MultiMedia1_PLayback", "DL1", 0 },
		[F21_VUL] = { "MultiMedia2", "MultiMedia1_Capture", "VUL", 1 },
		/* The normal HAL opens this stock DL1 client by its exact stream name. */
		[F21_I2S0DL1] = { "I2S0DL1OUTPUT", "I2S0DL1_PLayback", "DL1", 7 },
		[F21_DL2] = { "DEEP_BUFFER_DL_OUTPUT", "Deep_Buffer_PLayback", "DL2", 8 },
		[F21_MD1] = { "Voice_MD1", "Voice_MD1_PLayback", "MD1", 2 },
		[F21_ADDA] = { "Primary Codec", "MT6357", "ADDA", 0 },
		/* Stock common_int machine links append BTCVSD after 28 front ends. */
		[F21_BTCVSD] = { "BTCVSD", "BTCVSD", "mt6761-btcvsd", 28 },
	};
	int i;

	priv->codec.dai_name = "mt6357-snd-codec-aif1";
	for (i = 0; i < F21_LINKS; i++) {
		struct snd_soc_dai_link *link = &priv->links[i];

		link->name = topology[i].name;
		link->stream_name = topology[i].stream;
		link->id = topology[i].id;
		priv->cpus[i].of_node = priv->platform.of_node;
		priv->cpus[i].dai_name = topology[i].cpu;
		link->cpus = &priv->cpus[i];
		link->num_cpus = 1;
		link->platforms = &priv->platform;
		link->num_platforms = 1;
		link->num_codecs = 1;
		link->ignore_pmdown_time = 1;
		if (i == F21_BTCVSD) {
			/* Encoded SCO packets bypass the analog ADDA path. */
			priv->cpus[i].of_node = priv->btcvsd.of_node;
			link->platforms = &priv->btcvsd;
			link->codecs = &snd_soc_dummy_dlc;
			continue;
		}
		if (i == F21_ADDA) {
			link->codecs = &priv->codec;
			link->no_pcm = 1;
			link->init = f21_mic_init;
			continue;
		}

		/* DPCM front ends terminate at the physical ADDA back end. */
		link->codecs = &snd_soc_dummy_dlc;
		link->dynamic = 1;
		if (i == F21_MD1) {
			/* PCM2 has no AP memory interface or DMA pointer. */
			link->platforms = NULL;
			link->num_platforms = 0;
		}
		link->playback_only = i != F21_VUL && i != F21_MD1;
		link->capture_only = i == F21_VUL;
		link->trigger[SNDRV_PCM_STREAM_PLAYBACK] = SND_SOC_DPCM_TRIGGER_PRE;
		link->trigger[SNDRV_PCM_STREAM_CAPTURE] = SND_SOC_DPCM_TRIGGER_PRE;
		link->dpcm_merged_rate = 1;
		link->dpcm_merged_chan = 1;
		link->dpcm_merged_format = 1;
	}
}

static int f21_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_card *card;
	struct f21_card *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	ret = f21_get_node(dev, "mediatek,platform", &priv->platform);
	if (ret)
		return ret;
	ret = f21_get_node(dev, "mediatek,audio-codec", &priv->codec);
	if (ret)
		return ret;
	ret = f21_get_node(dev, "aux-devs", &priv->amp.dlc);
	if (ret)
		return ret;

	/* Allow the machine driver to run on the earlier board description. */
	if (of_property_present(dev->of_node, "mediatek,btcvsd")) {
		ret = f21_get_node(dev, "mediatek,btcvsd", &priv->btcvsd);
		if (ret)
			return ret;
	}

	f21_init_links(priv);
	card = &priv->card;
	snd_soc_card_set_drvdata(card, &priv->mic);
	card->late_probe = f21_speaker_probe;
	card->fixup_controls = f21_fixup_controls;
	card->dev = dev;
	card->name = "mt-snd-card";
	card->owner = THIS_MODULE;
	card->controls = f21_speech_controls;
	card->num_controls = ARRAY_SIZE(f21_speech_controls);
	card->aux_dev = &priv->amp;
	card->num_aux_devs = 1;
	card->dai_link = priv->links;
	card->num_links = priv->btcvsd.of_node ? F21_LINKS : F21_BTCVSD;
	card->dapm_widgets = f21_widgets;
	card->num_dapm_widgets = ARRAY_SIZE(f21_widgets);
	card->dapm_routes = f21_routes;
	card->num_dapm_routes = ARRAY_SIZE(f21_routes);

	ret = devm_snd_soc_register_card(dev, card);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot register F21 audio card\n");
	return 0;
}

static const struct of_device_id f21_of_match[] = {
	{ .compatible = "qin,f21-pro-mt6357-sound" },
	{}
};
MODULE_DEVICE_TABLE(of, f21_of_match);

static struct platform_driver f21_driver = {
	.driver = {
		.name = "mt6761-f21-mt6357",
		.of_match_table = f21_of_match,
		.pm = &snd_soc_pm_ops,
	},
	.probe = f21_probe,
};
module_platform_driver(f21_driver);

MODULE_DESCRIPTION("Qin F21 Pro MT6761 MT6357 sound card");
MODULE_LICENSE("GPL");
