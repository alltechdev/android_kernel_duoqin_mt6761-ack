/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Qin F21 Pro MT6357 analog capture controls.
 *
 * Names, indices and defaults follow the F21 4.19 mixer ABI, verified against
 * the stock image by audio_contract.py. See MediaTek's 2019 MT6357 BSP in
 * kernel/sound/soc/mediatek/codec/mt6357/mtk-soc-codec-6357.c.
 */
#ifndef MT6761_F21_CAPTURE_H
#define MT6761_F21_CAPTURE_H

#include <sound/soc.h>
#include "../../codecs/mt6357.h"

enum f21_mic_setting {
	F21_SOURCE, F21_ADC_L, F21_ADC_R, F21_PRE_L, F21_PRE_R, F21_MODE_L, F21_MODE_R,
	F21_MIC_SETTINGS,
};

struct f21_mic {
	struct snd_soc_component *codec;
	struct soc_mixer_control native_gain;
	unsigned int request[F21_MIC_SETTINGS];
};

static const char * const f21_sources[] = { "ADC1", "ADC2", "ADC3", "ADC4" };
static const char * const f21_adc[] = { "Off", "On" };
static const char * const f21_preamp[] = { "OPEN", "IN_ADC1", "IN_ADC2", "IN_ADC3" };
static const char * const f21_modes[] = {
	"ACCMODE", "DCCMODE", "DMIC", "DCCECMDIFFMODE", "DCCECMSINGLEMODE",
};
static const char * const f21_mic_gains[] = { "0Db", "6Db", "12Db", "18Db", "24Db", "30Db" };

#define F21_MIC_ENUM(labels) SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(labels), labels)
static const struct soc_enum f21_mic_settings[] = {
	[F21_SOURCE] = F21_MIC_ENUM(f21_sources),
	[F21_ADC_L] = F21_MIC_ENUM(f21_adc),
	[F21_ADC_R] = F21_MIC_ENUM(f21_adc),
	[F21_PRE_L] = F21_MIC_ENUM(f21_preamp),
	[F21_PRE_R] = F21_MIC_ENUM(f21_preamp),
	[F21_MODE_L] = F21_MIC_ENUM(f21_modes),
	[F21_MODE_R] = F21_MIC_ENUM(f21_modes),
};
#undef F21_MIC_ENUM

enum f21_mic_mux { F21_PGA_L, F21_PGA_R, F21_TYPE, F21_MUX_COUNT };

/*
 * The single-mic path selects both preamps but powers only ADC1. Selecting
 * the inactive PGA would bring up a second input. Never select the headset
 * bias with a built-in source. The MT6357 has one shared analog mode mux.
 */
static int f21_mic_route(const struct f21_mic *state, unsigned int *target)
{
	static const unsigned int native_mode[] = { 1, 3, 2, 4, 5 };
	const unsigned int *req = state->request;
	unsigned int side, input, mode;

	if (req[F21_SOURCE] > 1)
		return -EOPNOTSUPP;
	target[F21_TYPE] = 0;
	for (side = 0; side < 2; side++) {
		input = req[F21_ADC_L + side] ? req[F21_PRE_L + side] : 0;
		target[side] = input;
		if (!input)
			continue;
		if ((input == 2) != (req[F21_SOURCE] == 1))
			return -EINVAL;
		mode = native_mode[req[F21_MODE_L + side]];
		/* DMIC bypasses the analog PGAs. It requires a separate route. */
		if (mode == 2 || (target[F21_TYPE] && target[F21_TYPE] != mode))
			return -EOPNOTSUPP;
		target[F21_TYPE] = mode;
	}
	return 0;
}

static int f21_mic_get(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *v)
{
	struct snd_soc_component *codec = snd_soc_kcontrol_component(ctl);
	struct f21_mic *state = snd_soc_card_get_drvdata(codec->card);
	const struct soc_enum *setting = (const struct soc_enum *)ctl->private_value;

	v->value.enumerated.item[0] = state->request[setting - f21_mic_settings];
	return 0;
}

/* ALSA checks the initiating element, but an alias also changes a peer.
 * Callback arguments don't identify the owner's file, so don't override a
 * locked peer. All runtime checks run under the ALSA controls write lock.
 */
static int f21_mic_peer(struct snd_kcontrol *ctl)
{
	if (!ctl || ctl->count != 1)
		return -ENODEV;
	if ((ctl->vd[0].access & (SNDRV_CTL_ELEM_ACCESS_READWRITE |
				  SNDRV_CTL_ELEM_ACCESS_INACTIVE)) != SNDRV_CTL_ELEM_ACCESS_READWRITE)
		return -EPERM;
	return ctl->vd[0].owner ? -EBUSY : 0;
}

static const char * const f21_mux_names[] = { "PGA L Mux", "PGA R Mux", "Mic Type Mux" };

/* Don't let a direct native mixer write invalidate the HAL's route between
 * two of its writes. Native controls remain available outside HAL capture.
 */
static int f21_mic_native_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *v)
{
	struct snd_soc_component *codec = snd_soc_dapm_kcontrol_to_component(ctl);
	struct f21_mic *state = snd_soc_card_get_drvdata(codec->card);

	if (state->request[F21_ADC_L] || state->request[F21_ADC_R])
		return -EBUSY;
	return snd_soc_dapm_put_enum_double(ctl, v);
}

/* DAPM creates its own controls after the machine link init callback. */
static void f21_mic_fixup(struct snd_soc_card *card)
{
	struct f21_mic *state = snd_soc_card_get_drvdata(card);
	struct snd_kcontrol *mux[F21_MUX_COUNT];
	int i;

	for (i = 0; i < F21_MUX_COUNT; i++) {
		mux[i] = snd_soc_card_get_kcontrol(card, f21_mux_names[i]);
		if (!mux[i] || mux[i]->count != 1 ||
		    mux[i]->get != snd_soc_dapm_get_enum_double ||
		    mux[i]->put != snd_soc_dapm_put_enum_double ||
		    snd_soc_dapm_kcontrol_to_component(mux[i]) != state->codec) {
			dev_err(card->dev, "Unrecognized capture control %s\n", f21_mux_names[i]);
			return;
		}
	}
	for (i = 0; i < F21_MUX_COUNT; i++)
		mux[i]->put = f21_mic_native_put;
}

static int f21_mic_set_mux(struct snd_soc_card *card, struct snd_kcontrol *mux,
			   struct snd_ctl_elem_value *v, unsigned int choice)
{
	int ret;

	v->value.enumerated.item[0] = choice;
	ret = snd_soc_dapm_put_enum_double(mux, v);
	if (ret < 0)
		return ret;
	if (ret > 0)
		snd_ctl_notify(card->snd_card, SNDRV_CTL_EVENT_MASK_VALUE, &mux->id);
	/* DAPM returns its cache change flag even on a failed register update. */
	ret = mux->get(mux, v);
	if (ret < 0)
		return ret;
	return v->value.enumerated.item[0] == choice ? 0 : -EIO;
}

/*
 * ALSA serializes mixer writes under controls_rwsem. Resolve and check all
 * three DAPM controls before touching any. Disconnect the PGAs first on stop,
 * so the last ADC powers down under the original DC-coupled mode.
 */
static int f21_mic_apply(struct snd_soc_component *codec, struct snd_ctl_elem_value *v,
			 const unsigned int *old, const unsigned int *target)
{
	static const char * const pga[] = { "None", "AIN0", "AIN1", "AIN2" };
	static const char * const type[] = {
		"Idle", "ACC", "DMIC", "DCC", "DCC_ECM_DIFF", "DCC_ECM_SINGLE",
	};
	struct snd_kcontrol *mux[F21_MUX_COUNT];
	int i, ret;

	if (old[F21_TYPE] && target[F21_TYPE] && old[F21_TYPE] != target[F21_TYPE])
		return -EBUSY;
	for (i = 0; i < F21_MUX_COUNT; i++) {
		const char * const *labels = i == F21_TYPE ? type : pga;
		const struct soc_enum *e;

		mux[i] = snd_soc_card_get_kcontrol(codec->card, f21_mux_names[i]);
		if (!mux[i] || mux[i]->count != 1 ||
		    mux[i]->get != snd_soc_dapm_get_enum_double ||
		    mux[i]->put != f21_mic_native_put ||
		    snd_soc_dapm_kcontrol_to_component(mux[i]) != codec)
			return -ENODEV;
		if (old[i] != target[i]) {
			ret = f21_mic_peer(mux[i]);
			if (ret)
				return ret;
		}
		e = (const struct soc_enum *)mux[i]->private_value;
		if (!e || !e->texts || e->shift_l != e->shift_r ||
		    e->items <= target[i] || e->items <= old[i] ||
		    strcmp(e->texts[target[i]], labels[target[i]]) ||
		    strcmp(e->texts[old[i]], labels[old[i]]))
			return -EINVAL;
		ret = mux[i]->get(mux[i], v);
		if (ret < 0)
			return ret;
		if (v->value.enumerated.item[0] != old[i])
			return -EBUSY;
	}
	for (i = 0; i < F21_MUX_COUNT; i++) {
		if (old[i] == target[i])
			continue;
		ret = f21_mic_set_mux(codec->card, mux[i], v, target[i]);
		if (ret < 0) {
			/* Include the attempted write. Its cache can already have
			 * changed when readback fails. Attempt every restoration.
			 */
			for (; i >= 0; i--)
				if (old[i] != target[i] &&
				    f21_mic_set_mux(codec->card, mux[i], v, old[i]) < 0)
					ret = -EIO;
			return ret;
		}
	}
	return 0;
}

static int f21_mic_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *v)
{
	struct snd_soc_component *codec = snd_soc_kcontrol_component(ctl);
	struct f21_mic *state = snd_soc_card_get_drvdata(codec->card);
	const struct soc_enum *setting = (const struct soc_enum *)ctl->private_value;
	unsigned int id = setting - f21_mic_settings;
	unsigned int choice = v->value.enumerated.item[0];
	unsigned int old[F21_MUX_COUNT], target[F21_MUX_COUNT];
	struct f21_mic next = *state;
	int ret;

	if (choice >= setting->items)
		return -EINVAL;
	if ((id == F21_MODE_L || id == F21_MODE_R) && choice == 2)
		return -EOPNOTSUPP;
	next.request[id] = choice;
	ret = f21_mic_route(&next, target);
	if (ret)
		return ret;
	ret = f21_mic_route(state, old);
	if (ret)
		return ret;
	ret = f21_mic_apply(codec, v, old, target);
	v->value.enumerated.item[0] = choice;
	if (ret)
		return ret;
	if (choice == state->request[id])
		return 0;
	state->request[id] = choice;
	return 1;
}

static SOC_ENUM_SINGLE_DECL(f21_gain_l, MT6357_AUDENC_ANA_CON0, MT6357_AUDPREAMPLGAIN_SFT,
			    f21_mic_gains);
static SOC_ENUM_SINGLE_DECL(f21_gain_r, MT6357_AUDENC_ANA_CON1, MT6357_AUDPREAMPRGAIN_SFT,
			    f21_mic_gains);

#include "mt6761-f21-gain.h"

#define F21_MIC_CTL(name, id) SOC_ENUM_EXT(name, f21_mic_settings[id], f21_mic_get, f21_mic_put)
static const struct snd_kcontrol_new f21_mic_controls[] = {
	F21_MIC_CTL("Audio_MicSource1_Setting", F21_SOURCE),
	F21_MIC_CTL("Audio_ADC_1_Switch", F21_ADC_L),
	F21_MIC_CTL("Audio_ADC_2_Switch", F21_ADC_R),
	F21_MIC_CTL("Audio_Preamp1_Switch", F21_PRE_L),
	F21_MIC_CTL("Audio_Preamp2_Switch", F21_PRE_R),
	F21_MIC_CTL("Audio_MIC1_Mode_Select", F21_MODE_L),
	F21_MIC_CTL("Audio_MIC2_Mode_Select", F21_MODE_R),
	SOC_ENUM_EXT("Audio_PGA1_Setting", f21_gain_l, f21_mic_gain_get, f21_mic_gain_put),
	SOC_ENUM_EXT("Audio_PGA2_Setting", f21_gain_r, f21_mic_gain_get, f21_mic_gain_put),
};
#undef F21_MIC_CTL

static int f21_mic_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_component *codec = snd_soc_rtd_to_codec(rtd, 0)->component;
	struct f21_mic *mic = snd_soc_card_get_drvdata(codec->card);
	int ret;

	if (!mic)
		return -EINVAL;
	mic->codec = codec;
	memset(mic->request, 0, sizeof(mic->request));
	ret = f21_mic_native_gain(codec, &mic->native_gain);
	if (ret)
		return ret;
	return snd_soc_add_component_controls(codec, f21_mic_controls,
					      ARRAY_SIZE(f21_mic_controls));
}
#endif
