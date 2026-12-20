// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 AFE PCM front ends.
 * Register and buffer layout from kernel-f21 032680ae0e12609682d8338738559392d79cbb1b
 * sound/soc/mediatek/mt6765/{mt6765-sound.c,mtk-soc-pcm-platform.h}.
 * Copyright (c) 2019 MediaTek Inc.
 * Author: Michael Hsiao <michael.hsiao@mediatek.com>
 */
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>
#include "mt6761-afe-irq.h"
#include "mt6761-afe-pcm.h"
#include "../common/mtk-afe-fe-dai.h"
#include "../common/mtk-afe-platform-driver.h"

#define PCM_RATES ((SNDRV_PCM_RATE_8000_192000 & ~SNDRV_PCM_RATE_64000) | \
		   SNDRV_PCM_RATE_12000 | SNDRV_PCM_RATE_24000)
#define VOICE_RATES (SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_32000)
#define PCM_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE | SNDRV_PCM_FMTBIT_S32_LE)

static const struct snd_pcm_hardware mt6761_hardware = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_MMAP_VALID,
	.formats = PCM_FORMATS,
	.period_bytes_min = 64,
	.period_bytes_max = 64 * 1024,
	.periods_min = 2,
	.periods_max = 256,
	.buffer_bytes_max = 64 * 1024,
};

static const unsigned int buffer_kb[MT6761_MEMIF_NUM] = {
	[MT6761_MEMIF_DL1] = 36,
	[MT6761_MEMIF_DL2] = 48,
	[MT6761_MEMIF_VUL] = 48,
	[MT6761_MEMIF_DAI] = 16,
	[MT6761_MEMIF_AWB] = 64,
	[MT6761_MEMIF_MOD_DAI] = 16,
	[MT6761_MEMIF_VUL2] = 64,
	[MT6761_MEMIF_AWB2] = 64,
};

static int mt6761_startup(struct snd_pcm_substream *s, struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6761_afe_pcm *pcm = mt6761_pcm(afe);
	int ret;

	guard(mutex)(&pcm->open_lock);
	if (pcm->voice.open)
		return -EBUSY;
	if (pcm->voice.owned) {
		ret = mt6761_voice_recover(pcm);
		if (ret)
			return ret;
	}

	/* PCM 0 and PCM 7 share DL1. The common helper sets the IRQ owner. */
	if (dai->id == MT6761_MEMIF_DL1 && afe->memif[dai->id].substream)
		return -EBUSY;

	ret = mtk_afe_fe_startup(s, dai);
	if (ret < 0)
		goto clear;
	ret = snd_pcm_hw_constraint_minmax(s->runtime, SNDRV_PCM_HW_PARAM_BUFFER_BYTES,
					   0, buffer_kb[dai->id] * 1024);
	if (ret < 0)
		goto shutdown;

	if (!pcm->open_count) {
		ret = regmap_update_bits(afe->regmap, MT6761_AFE_MEMIF_MSB, BIT(28), 0);
		if (!ret)
			ret = mt6761_irq_reset(pcm);
		if (ret)
			goto shutdown;
		enable_irq(pcm->irq);
	}
	pcm->open_count++;
	return 0;

shutdown:
	mtk_afe_fe_shutdown(s, dai);
clear:
	afe->memif[dai->id].substream = NULL;
	return ret;
}

static void mt6761_shutdown(struct snd_pcm_substream *s, struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6761_afe_pcm *pcm = mt6761_pcm(afe);

	if (mt6761_irq_set_stream(pcm, dai->id, false))
		dev_err(afe->dev, "Failed to stop %s\n", dai->name);
	guard(mutex)(&pcm->open_lock);
	if (!--pcm->open_count)
		disable_irq(pcm->irq);
	else
		synchronize_irq(pcm->irq);
	mt6761_irq_release(pcm, dai->id, s);
	mtk_afe_fe_shutdown(s, dai);
	/* The common helper leaves const_irq substreams attached. */
	afe->memif[dai->id].substream = NULL;
}

static int mt6761_hw_free(struct snd_pcm_substream *s, struct snd_soc_dai *dai)
{
	struct mt6761_afe_pcm *pcm = mt6761_pcm(snd_soc_dai_get_drvdata(dai));
	int ret;

	ret = mt6761_irq_set_stream(pcm, dai->id, false);
	synchronize_irq(pcm->irq);
	return mtk_afe_fe_hw_free(s, dai) ?: ret;
}

static int mt6761_trigger(struct snd_pcm_substream *s, int cmd, struct snd_soc_dai *dai)
{
	struct mt6761_afe_pcm *pcm = mt6761_pcm(snd_soc_dai_get_drvdata(dai));

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		return mt6761_irq_set_stream(pcm, dai->id, true);
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		return mt6761_irq_set_stream(pcm, dai->id, false);
	default:
		return -EINVAL;
	}
}

/*
 * The F21 audio HAL opens S32_LE and writes AUDIO_FORMAT_PCM_8_24_BIT: the
 * sample is in bits 23:0. Like SetMemIfFormatReg() in the BSP, fetch the low
 * 24 bits. The common helper selects bits 31:8, which is 48 dB too quiet.
 */
static int mt6761_hw_params(struct snd_pcm_substream *s, struct snd_pcm_hw_params *params,
			    struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	const struct mtk_base_memif_data *data = afe->memif[dai->id].data;
	int ret;

	ret = mtk_afe_fe_hw_params(s, params, dai);
	if (ret || params_format(params) != SNDRV_PCM_FORMAT_S32_LE)
		return ret;
	return regmap_update_bits(afe->regmap, data->hd_align_reg,
				  BIT(data->hd_align_mshift), 0);
}

static const struct snd_soc_dai_ops mt6761_ops = {
	.startup = mt6761_startup,
	.shutdown = mt6761_shutdown,
	.hw_params = mt6761_hw_params,
	.hw_free = mt6761_hw_free,
	.prepare = mtk_afe_fe_prepare,
	.trigger = mt6761_trigger,
};

#define PCM_DAI(_id, _stream, _rates)					\
	[MT6761_MEMIF_##_id] = {					\
		.name = #_id, .id = MT6761_MEMIF_##_id,			\
		._stream = {						\
			.stream_name = #_id,				\
			.channels_min = 1, .channels_max = 2,		\
			.rates = (_rates), .formats = PCM_FORMATS,	\
		},							\
		.ops = &mt6761_ops,					\
	}

static struct snd_soc_dai_driver mt6761_dais[] = {
	PCM_DAI(DL1, playback, PCM_RATES),
	PCM_DAI(DL2, playback, PCM_RATES),
	PCM_DAI(VUL, capture, PCM_RATES),
	PCM_DAI(DAI, capture, VOICE_RATES),
	PCM_DAI(AWB, capture, PCM_RATES),
	PCM_DAI(MOD_DAI, capture, VOICE_RATES),
	PCM_DAI(VUL2, capture, PCM_RATES),
	PCM_DAI(AWB2, capture, PCM_RATES),
	{
		.name = "MD1",
		.id = MT6761_MEMIF_NUM + 1,
		.playback = {
			.stream_name = "MD1 Playback",
			.channels_min = 2, .channels_max = 2,
			.rates = VOICE_RATES | SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.capture = {
			.stream_name = "MD1 Capture",
			.channels_min = 2, .channels_max = 2,
			.rates = VOICE_RATES | SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.symmetric_rate = 1,
		.ops = &mt6761_voice_ops,
	},
};

static const struct snd_soc_component_driver mt6761_component = {
	.controls = mt6761_dl_controls,
	.num_controls = ARRAY_SIZE(mt6761_dl_controls),
	.name = "mt6761-afe-pcm-dai",
#ifdef CONFIG_DEBUG_FS
	.debugfs_prefix = "dai",
#endif
	/* Keep the F21 HAL PCM numbers sparse, with backend IDs above them. */
	.use_dai_pcm_id = true,
	.be_pcm_base = 32,
};

static void mt6761_voice_wakeup_release(void *data)
{
	wakeup_source_unregister(data);
}

int mt6761_afe_pcm_register(struct platform_device *pdev, struct mtk_base_afe *afe)
{
	struct device *dev = &pdev->dev;
	struct mt6761_afe_pcm *pcm;
	int ret;

	if (!afe || afe != dev_get_drvdata(dev) || afe->dev != dev ||
	    !afe->regmap || !afe->sub_dais.next)
		return -EINVAL;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	pcm = devm_kzalloc(dev, sizeof(*pcm), GFP_KERNEL);
	if (!pcm)
		return -ENOMEM;
	pcm->irq = platform_get_irq(pdev, 0);
	if (pcm->irq < 0)
		return pcm->irq;
	pcm->afe = afe;
	/* Release the private source after ALSA components and the IRQ. */
	if (IS_ENABLED(CONFIG_PM_SLEEP)) {
		pcm->voice.ws = wakeup_source_register(dev, "f21-md1-voice");
		if (!pcm->voice.ws)
			return -ENOMEM;
		ret = devm_add_action_or_reset(dev, mt6761_voice_wakeup_release,
					       pcm->voice.ws);
		if (ret)
			return ret;
	}
	mutex_init(&pcm->open_lock);
	mt6761_afe_memif_init(afe, pcm->memif, pcm->irqs);
	mt6761_irq_bind(pcm);
	afe->mtk_afe_hardware = &mt6761_hardware;
	pcm->dai.dai_drivers = mt6761_dais;
	pcm->dai.num_dai_drivers = ARRAY_SIZE(mt6761_dais);
	list_add(&pcm->dai.list, &afe->sub_dais);

	ret = mtk_afe_combine_sub_dai(afe);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, pcm->irq, mt6761_afe_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), pcm);
	if (ret)
		return ret;
	ret = devm_snd_soc_register_component(dev, &mtk_afe_pcm_platform, NULL, 0);
	if (ret)
		return ret;
	return devm_snd_soc_register_component(dev, &mt6761_component,
					       afe->dai_drivers, afe->num_dai_drivers);
}
