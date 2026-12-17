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
	F21_DL2,
	F21_ADDA,
	F21_BTCVSD,
	F21_LINKS,
};

struct f21_card {
	struct f21_mic mic;
	struct snd_soc_card card;
	struct snd_soc_dai_link links[F21_LINKS];
	struct snd_soc_dai_link_component cpus[F21_LINKS];
	struct snd_soc_dai_link_component platform;
	struct snd_soc_dai_link_component codec;
	struct snd_soc_dai_link_component btcvsd;
	struct snd_soc_aux_dev amp;
};

static const struct snd_soc_dapm_widget f21_widgets[] = {
	SND_SOC_DAPM_MIC("Main Mic", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
	SND_SOC_DAPM_HP("Headset", NULL),
	SND_SOC_DAPM_SPK("Speaker", NULL),
};

static const struct snd_soc_dapm_route f21_routes[] = {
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
		[F21_DL2] = { "DEEP_BUFFER_DL_OUTPUT", "Deep_Buffer_PLayback", "DL2", 8 },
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
		link->playback_only = i != F21_VUL;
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
	card->fixup_controls = f21_mic_fixup;
	card->dev = dev;
	card->name = "mt-snd-card";
	card->owner = THIS_MODULE;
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
