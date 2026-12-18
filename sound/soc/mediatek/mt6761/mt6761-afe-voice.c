// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 hostless speech between MD1 and the MT6357 ADDA path.
 * Route and register definitions from kernel-f21
 * 032680ae0e12609682d8338738559392d79cbb1b, sound/soc/mediatek/
 * common_int/{mtk-soc-pcm-voice-md1.c,mtk-soc-afe-control.c} and
 * mt6765/{mt6765-sound.c,mtk-soc-afe-connection.c,mtk-auddrv-afe.h}.
 * Copyright (c) 2019 MediaTek Inc.
 * Author: Michael Hsiao <michael.hsiao@mediatek.com>
 * Original voice driver by Chipeng Chang.
 */
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>

#include "mt6761-afe-irq.h"

#define PCM2_ENABLE	BIT(0)
#define PCM2_CONFIG	(GENMASK(13, 12) | GENMASK(7, 1))
#define PCM2_FIFO	BIT(6)
#define PCM2_FORMAT_B	GENMASK(2, 1)
#define MD1_DUPLEX	(BIT(SNDRV_PCM_STREAM_CAPTURE) | BIT(SNDRV_PCM_STREAM_PLAYBACK))

static const struct {
	unsigned int reg;
	unsigned int mask;
} md1_routes[] = {
	/* ADC I3/I4 to modem O17/O18. */
	{ 0x0460, BIT(3) }, { 0x0464, BIT(4) },
	/* Modem I14 to both DAC pairs O3/O4 and O28/O29. */
	{ 0x002c, BIT(14) }, { 0x0030, BIT(14) },
	{ 0x04bc, BIT(14) }, { 0x04c0, BIT(14) },
};

#define MD1_INTERFACE	BIT(ARRAY_SIZE(md1_routes))

static int md1_idle(struct regmap *map, unsigned int *saved)
{
	unsigned int i, val;
	int ret;

	ret = regmap_read(map, MT6761_PCM2_INTF_CON, &val);
	if (ret || (val & PCM2_ENABLE))
		return ret ?: -EBUSY;
	*saved = val & PCM2_CONFIG;
	for (i = 0; i < ARRAY_SIZE(md1_routes); i++) {
		ret = regmap_read(map, md1_routes[i].reg, &val);
		if (ret || (val & md1_routes[i].mask))
			return ret ?: -EBUSY;
	}
	return 0;
}

static int md1_update(struct regmap *map, unsigned int reg,
		      unsigned int mask, unsigned int value)
{
	unsigned int val;
	int ret;

	ret = regmap_update_bits(map, reg, mask, value);
	if (ret)
		return ret;
	ret = regmap_read(map, reg, &val);
	if (ret)
		return ret;
	return (val & mask) == value ? 0 : -EIO;
}

/* Retain failed releases for a retry on HW_FREE or close. */
static int md1_disable(struct mt6761_afe_pcm *pcm)
{
	struct regmap *map = pcm->afe->regmap;
	struct mt6761_voice *voice = &pcm->voice;
	int i, ret, err = 0;

	if (voice->owned & MD1_INTERFACE) {
		err = md1_update(map, MT6761_PCM2_INTF_CON, PCM2_ENABLE, 0);
		if (!err) {
			/* A failed config restore keeps ownership, but PCM2 is off. */
			__pm_relax(voice->ws);
			err = md1_update(map, MT6761_PCM2_INTF_CON, PCM2_CONFIG, voice->saved);
		}
		if (!err)
			voice->owned &= ~MD1_INTERFACE;
	}
	for (i = ARRAY_SIZE(md1_routes) - 1; i >= 0; i--) {
		if (!(voice->owned & BIT(i)))
			continue;
		ret = md1_update(map, md1_routes[i].reg, md1_routes[i].mask, 0);
		if (!ret)
			voice->owned &= ~BIT(i);
		else if (!err)
			err = ret;
	}
	return err;
}

/*
 * ASoC holds runtime PM across DAI startup and shutdown. Retry only the
 * retained masks, before giving another stream access to the idle AFE.
 */
int mt6761_voice_recover(struct mt6761_afe_pcm *pcm)
{
	lockdep_assert_held(&pcm->open_lock);
	if (pcm->voice.open || pcm->open_count)
		return -EBUSY;

	guard(spinlock_irqsave)(&pcm->lock);
	if (pcm->voice.configured || pcm->voice.started)
		return -EBUSY;
	return md1_disable(pcm);
}

static int md1_enable(struct mt6761_afe_pcm *pcm)
{
	struct regmap *map = pcm->afe->regmap;
	struct mt6761_voice *voice = &pcm->voice;
	unsigned int i;
	int ret;

	if (voice->owned)
		return -EBUSY;
	ret = md1_idle(map, &voice->saved);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(md1_routes); i++) {
		unsigned int mask = md1_routes[i].mask;

		voice->owned |= BIT(i);
		ret = md1_update(map, md1_routes[i].reg, mask, mask);
		if (ret)
			goto rollback;
	}
	voice->owned |= MD1_INTERFACE;
	ret = md1_update(map, MT6761_PCM2_INTF_CON, PCM2_CONFIG, voice->mode);
	if (!ret) {
		/* A write may reach hardware even if the readback fails. */
		__pm_stay_awake(voice->ws);
		ret = md1_update(map, MT6761_PCM2_INTF_CON, PCM2_ENABLE, PCM2_ENABLE);
	}
	if (!ret)
		return 0;

rollback:
	if (md1_disable(pcm))
		dev_err(pcm->afe->dev, "Failed to unwind MD1 speech route\n");
	return ret;
}

/* The F21 HAL opens two periods of 1024 stereo S16 frames in each direction. */
static const struct snd_pcm_hardware md1_hardware = {
	.info = SNDRV_PCM_INFO_INTERLEAVED,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.period_bytes_min = 4096,
	.period_bytes_max = 4096,
	.periods_min = 2,
	.periods_max = 2,
	.buffer_bytes_max = 8192,
};

static int md1_copy(struct snd_pcm_substream *s, int channel, unsigned long pos,
		    struct iov_iter *iter, unsigned long bytes)
{
	/* Samples cross the hardware interconnect directly. */
	return -EOPNOTSUPP;
}

static int md1_pcm_new(struct snd_soc_pcm_runtime *rtd, struct snd_soc_dai *dai)
{
	struct snd_pcm_substream *s = rtd->pcm->streams[SNDRV_PCM_STREAM_PLAYBACK].substream;

	rtd->ops.copy = md1_copy;
	/* ALSA may fill silence on SW_PARAMS. Never map this area to the AFE. */
	return snd_pcm_set_managed_buffer(s, SNDRV_DMA_TYPE_VMALLOC, NULL, 0,
					  md1_hardware.buffer_bytes_max);
}

static int md1_startup(struct snd_pcm_substream *s, struct snd_soc_dai *dai)
{
	struct mt6761_afe_pcm *pcm = mt6761_pcm(snd_soc_dai_get_drvdata(dai));
	struct mt6761_voice *voice = &pcm->voice;
	unsigned int bit = BIT(s->stream);
	int ret;

	guard(mutex)(&pcm->open_lock);
	if (pcm->open_count || (voice->open & bit))
		return -EBUSY;
	if (!voice->open) {
		if (voice->owned) {
			ret = mt6761_voice_recover(pcm);
			if (ret)
				return ret;
		}
		ret = md1_idle(pcm->afe->regmap, &voice->saved);
		if (ret)
			return ret;
	}
	ret = snd_soc_set_runtime_hwparams(s, &md1_hardware);
	if (!ret)
		voice->open |= bit;
	return ret;
}

static int md1_hw_params(struct snd_pcm_substream *s, struct snd_pcm_hw_params *params,
			 struct snd_soc_dai *dai)
{
	struct mt6761_afe_pcm *pcm = mt6761_pcm(snd_soc_dai_get_drvdata(dai));
	struct mt6761_voice *voice = &pcm->voice;
	static const unsigned int rates[] = { 8000, 16000, 32000, 48000 };
	unsigned int bit = BIT(s->stream);
	unsigned int i, mode;

	for (i = 0; i < ARRAY_SIZE(rates); i++)
		if (params_rate(params) == rates[i])
			break;
	if (i == ARRAY_SIZE(rates))
		return -EINVAL;
	mode = PCM2_FIFO | (i << 3) | PCM2_FORMAT_B;

	guard(spinlock_irqsave)(&pcm->lock);
	if (voice->owned || (voice->started & bit))
		return -EBUSY;
	if ((voice->configured & ~bit) && voice->mode != mode)
		return -EINVAL;
	voice->mode = mode;
	voice->configured |= bit;
	return 0;
}

static int md1_prepare(struct snd_pcm_substream *s, struct snd_soc_dai *dai)
{
	/* A hostless playback START does not require prefilled AP samples. */
	if (s->stream == SNDRV_PCM_STREAM_PLAYBACK)
		s->runtime->stop_threshold = s->runtime->boundary;
	return 0;
}

static int md1_trigger(struct snd_pcm_substream *s, int cmd, struct snd_soc_dai *dai)
{
	struct mt6761_afe_pcm *pcm = mt6761_pcm(snd_soc_dai_get_drvdata(dai));
	struct mt6761_voice *voice = &pcm->voice;
	unsigned int bit = BIT(s->stream);
	int ret;

	guard(spinlock_irqsave)(&pcm->lock);
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		if (voice->configured != MD1_DUPLEX || (voice->started & bit))
			return -EINVAL;
		/* Arm the first direction and connect only a complete pair. */
		if (voice->started) {
			ret = md1_enable(pcm);
			if (ret)
				return ret;
		}
		voice->started |= bit;
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		voice->started &= ~bit;
		return md1_disable(pcm);
	default:
		return -EINVAL;
	}
}

static int md1_hw_free(struct snd_pcm_substream *s, struct snd_soc_dai *dai)
{
	struct mt6761_afe_pcm *pcm = mt6761_pcm(snd_soc_dai_get_drvdata(dai));

	guard(spinlock_irqsave)(&pcm->lock);
	pcm->voice.configured &= ~BIT(s->stream);
	pcm->voice.started &= ~BIT(s->stream);
	return md1_disable(pcm);
}

static void md1_shutdown(struct snd_pcm_substream *s, struct snd_soc_dai *dai)
{
	struct mt6761_afe_pcm *pcm = mt6761_pcm(snd_soc_dai_get_drvdata(dai));
	int ret;

	guard(mutex)(&pcm->open_lock);
	ret = md1_hw_free(s, dai);
	pcm->voice.open &= ~BIT(s->stream);
	if (!ret)
		return;

	dev_err(pcm->afe->dev, "Failed to release MD1 speech route: %d\n", ret);
	if (pcm->voice.open)
		return;

	/* Last close. Sleep outside the IRQ lock, before dropping runtime PM. */
	for (int i = 0; i < 2; i++) {
		usleep_range(1000, 1250);
		ret = mt6761_voice_recover(pcm);
		if (!ret)
			return;
	}
	dev_err(pcm->afe->dev, "MD1 speech cleanup pending: %d\n", ret);
}

const struct snd_soc_dai_ops mt6761_voice_ops = {
	.pcm_new = md1_pcm_new,
	.startup = md1_startup,
	.hw_params = md1_hw_params,
	.prepare = md1_prepare,
	.trigger = md1_trigger,
	.hw_free = md1_hw_free,
	.shutdown = md1_shutdown,
};
