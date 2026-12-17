/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_F21_GAIN_H
#define MT6761_F21_GAIN_H

/* adc_enable_event temporarily zeroes and restores both gain codes under
 * DAPM's mutex. Serialize both ALSA interfaces with that whole interval.
 */
static int f21_mic_gain_get(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *v)
{
	struct snd_soc_card *card = snd_soc_kcontrol_component(ctl)->card;
	int ret;

	snd_soc_dapm_mutex_lock(card);
	ret = snd_soc_get_enum_double(ctl, v);
	snd_soc_dapm_mutex_unlock(card);
	return ret;
}

static int f21_mic_gain_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *v)
{
	struct snd_soc_component *codec = snd_soc_kcontrol_component(ctl);
	struct snd_kcontrol *peer = snd_soc_card_get_kcontrol(codec->card, "Mic Volume");
	int ret = f21_mic_peer(peer);

	if (ret)
		return ret;
	if (snd_soc_kcontrol_component(peer) != codec)
		return -ENODEV;
	snd_soc_dapm_mutex_lock(codec->card);
	ret = snd_soc_put_enum_double(ctl, v);
	snd_soc_dapm_mutex_unlock(codec->card);
	if (ret > 0)
		snd_ctl_notify(codec->card->snd_card, SNDRV_CTL_EVENT_MASK_VALUE, &peer->id);
	return ret;
}

static int f21_mic_volume_get(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *v)
{
	struct snd_soc_card *card = snd_soc_kcontrol_component(ctl)->card;
	int ret;

	snd_soc_dapm_mutex_lock(card);
	ret = snd_soc_get_volsw(ctl, v);
	snd_soc_dapm_mutex_unlock(card);
	return ret;
}

static int f21_mic_volume_put(struct snd_kcontrol *ctl, struct snd_ctl_elem_value *v)
{
	static const char * const names[] = { "Audio_PGA1_Setting", "Audio_PGA2_Setting" };
	struct snd_soc_component *codec = snd_soc_kcontrol_component(ctl);
	struct snd_kcontrol *peer[2];
	int i, ret;

	for (i = 0; i < 2; i++) {
		peer[i] = snd_soc_card_get_kcontrol(codec->card, names[i]);
		ret = f21_mic_peer(peer[i]);
		if (ret)
			return ret;
		if (peer[i]->put != f21_mic_gain_put ||
		    snd_soc_kcontrol_component(peer[i]) != codec)
			return -ENODEV;
	}
	snd_soc_dapm_mutex_lock(codec->card);
	ret = snd_soc_put_volsw(ctl, v);
	snd_soc_dapm_mutex_unlock(codec->card);
	if (ret > 0)
		for (i = 0; i < 2; i++)
			snd_ctl_notify(codec->card->snd_card, SNDRV_CTL_EVENT_MASK_VALUE,
				       &peer[i]->id);
	return ret;
}

/*
 * The stock F21 codec exposes code 5 on both PGAs as 30Db. Keep the
 * existing 0 dB + 6 dB/step TLV and bits 10:8. Match the
 * enum aliases without changing another card's shared MT6357 controls.
 *
 * Run only during ADDA link init, after codec controls and before
 * snd_card_register(). The replacement descriptor lives with this card.
 */
static int f21_mic_native_gain(struct snd_soc_component *codec,
			       struct soc_mixer_control *gain)
{
	struct snd_kcontrol *ctl = snd_soc_card_get_kcontrol(codec->card, "Mic Volume");
	const struct soc_mixer_control *mc;
	const int max = ARRAY_SIZE(f21_mic_gains) - 1;

	if (!ctl || ctl->count != 1 || snd_soc_kcontrol_component(ctl) != codec ||
	    ctl->info != snd_soc_info_volsw || ctl->get != snd_soc_get_volsw ||
	    ctl->put != snd_soc_put_volsw)
		return -ENODEV;
	mc = (const struct soc_mixer_control *)ctl->private_value;
	if (!mc || mc->reg != MT6357_AUDENC_ANA_CON0 || mc->rreg != MT6357_AUDENC_ANA_CON1 ||
	    mc->shift != MT6357_AUDPREAMPLGAIN_SFT || mc->rshift != MT6357_AUDPREAMPRGAIN_SFT ||
	    mc->min || mc->invert || mc->sign_bit || mc->sdca_q78 || mc->autodisable ||
	    mc->platform_max || mc->num_channels || max != 5)
		return -EINVAL;
	if (mc->max != 4 && mc->max != max)
		return -EINVAL;
	*gain = *mc;
	gain->max = max;
	ctl->private_value = (unsigned long)gain;
	ctl->get = f21_mic_volume_get;
	ctl->put = f21_mic_volume_put;
	return 0;
}

#endif
