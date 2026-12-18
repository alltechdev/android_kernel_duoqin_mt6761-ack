// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 protocol 1 audio link to the MT6357.
 * Adapted from kernel-f21 032680ae0e12609682d8338738559392d79cbb1b
 * sound/soc/mediatek/mt6765/{mt6765-sound.c,mtk-soc-afe-connection.c}
 * and common_int/{mtk-soc-afe-control.c,mtk-auddrv-gpio.c}.
 * Copyright (c) 2019 MediaTek Inc.
 * Author: Michael Hsiao <michael.hsiao@mediatek.com>
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>

#include "mt6761-afe-memif.h"
#include "mt6761-afe-mtkaif.h"

#define AFE_I2S_CON1			0x0034
#define AFE_CONN_24BIT			0x006c
#define AFE_ADDA_DL_SRC2_CON0		0x0108
#define AFE_ADDA_DL_SRC2_CON1		0x010c
#define AFE_ADDA_UL_SRC_CON0		0x0114
#define AFE_ADDA_TOP_CON0		0x0120
#define AFE_ADDA_UL_DL_CON0		0x0124
#define AFE_ADDA_PREDIS_CON0		0x0260
#define AFE_ADDA_PREDIS_CON1		0x0264
#define AFE_ADDA_DL_SDM_DCCOMP_CON	0x0c50
#define AFE_ADDA_MTKAIF_CFG0		0x0e00
#define AFE_ADDA_MTKAIF_RX_CFG0		0x0e20
#define AFE_AUD_PAD_TOP_CFG		0x0e40

#define DL_OUTPUTS	(GENMASK(4, 3) | GENMASK(29, 28))
#define UL_OUTPUTS	GENMASK(10, 9)

static int playback_params(struct regmap *map, unsigned int rate)
{
	/* DL SRC and I2S use different sample-rate encodings. */
	static const unsigned int rates[] = {
		8000, 11025, 12000, 16000, 22050, 24000,
		32000, 44100, 48000, 96000, 192000,
	};
	static const unsigned int i2s_fs[] = { 0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 14 };
	unsigned int i, src;
	int ret;

	for (i = 0; i < ARRAY_SIZE(rates); i++)
		if (rates[i] == rate)
			break;
	if (i == ARRAY_SIZE(rates))
		return -EINVAL;

	src = (i << 28) | GENMASK(25, 24) | GENMASK(12, 11) | BIT(1);
	if (rate == 8000 || rate == 16000)
		src |= BIT(5);

	ret = regmap_write(map, AFE_ADDA_PREDIS_CON0, 0);
	if (!ret)
		ret = regmap_write(map, AFE_ADDA_PREDIS_CON1, 0);
	if (!ret)
		ret = regmap_update_bits(map, AFE_ADDA_DL_SRC2_CON0, GENMASK(31, 1), src);
	/* The BSP attenuates both speech and music by 0.3 dB. */
	if (!ret)
		ret = regmap_write(map, AFE_ADDA_DL_SRC2_CON1, 0xf74f0000);
	if (!ret)
		ret = regmap_update_bits(map, AFE_ADDA_DL_SDM_DCCOMP_CON, 0x3f, 0x1d);
	/* I2S1 uses O28/O29, 32-bit slots, normal polarity and no low-jitter PLL. */
	if (!ret)
		ret = regmap_update_bits(map, AFE_I2S_CON1, GENMASK(31, 1),
					 (i2s_fs[i] << 8) | BIT(3) | BIT(1));
	return ret;
}

static int capture_params(struct regmap *map, unsigned int rate)
{
	/* Software IIR selection 0, 35 Hz high-pass coefficients at 48 kHz. */
	static const struct reg_sequence filter[] = {
		{ 0x0290, 0x00000000 },
		{ 0x0294, 0x00003fb8 },
		{ 0x0298, 0x3fb80000 },
		{ 0x029c, 0x3fb80000 },
		{ 0x02a0, 0x0000c048 },
	};
	static const unsigned int rates[] = { 8000, 16000, 32000, 48000 };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(rates); i++)
		if (rates[i] == rate)
			break;
	if (i == ARRAY_SIZE(rates))
		return -EINVAL;

	ret = regmap_update_bits(map, AFE_ADDA_TOP_CON0, BIT(0), 0);
	if (!ret)
		ret = regmap_multi_reg_write(map, filter, ARRAY_SIZE(filter));
	if (!ret)
		ret = regmap_update_bits(map, AFE_ADDA_UL_SRC_CON0, GENMASK(31, 1),
					 (i << 17) | BIT(10));
	if (!ret)
		ret = regmap_update_bits(map, AFE_ADDA_MTKAIF_RX_CFG0, BIT(0), 0);
	return ret;
}

static int mtkaif_params(struct snd_pcm_substream *s, struct snd_pcm_hw_params *params,
			 struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct regmap *map = afe->regmap;
	bool ul = s->stream == SNDRV_PCM_STREAM_CAPTURE;
	unsigned int mask = ul ? UL_OUTPUTS : DL_OUTPUTS;
	unsigned int rate = params_rate(params);
	int ret;

	ret = ul ? capture_params(map, rate) : playback_params(map, rate);
	if (ret)
		return ret;
	return regmap_update_bits(map, AFE_CONN_24BIT, mask, params_width(params) > 16 ? mask : 0);
}

/*
 * AIF1TX on the PMIC selects its MISO pins at PRE_PMU. A DAPM PGA runs
 * later than an AIF widget, so only start the SoC receive FIFO here.
 * The F21 BSP leaves the shared MOSI clock pin under SCP control.
 */
static struct regmap *widget_map(struct snd_soc_dapm_widget *w)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(comp);

	return afe->regmap;
}

static int mtkaif_power(struct regmap *map, bool ul, bool on)
{
	unsigned int reg = ul ? AFE_ADDA_UL_SRC_CON0 : AFE_ADDA_DL_SRC2_CON0;
	int ret, err;

	if (!on) {
		ret = regmap_update_bits(map, reg, BIT(0), 0);
		if (!ul) {
			err = regmap_update_bits(map, AFE_I2S_CON1, BIT(0), 0);
			if (!ret)
				ret = err;
		}
		/* One sample at the minimum rate before stopping the clock. */
		usleep_range(125, 150);
		return ret;
	}

	if (ul) {
		ret = regmap_write(map, AFE_AUD_PAD_TOP_CFG, 0x31);
		if (ret)
			return ret;
	}
	ret = regmap_update_bits(map, reg, BIT(0), BIT(0));
	if (ret || ul)
		return ret;
	ret = regmap_update_bits(map, AFE_I2S_CON1, BIT(0), BIT(0));
	if (ret)
		regmap_update_bits(map, reg, BIT(0), 0);
	return ret;
}

static int dl_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *k, int event)
{
	return mtkaif_power(widget_map(w), false, SND_SOC_DAPM_EVENT_ON(event));
}

static int ul_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *k, int event)
{
	return mtkaif_power(widget_map(w), true, SND_SOC_DAPM_EVENT_ON(event));
}

static int protocol_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *k, int event)
{
	/* Reset loopback and select protocol 1 only when both paths are idle. */
	return regmap_write(widget_map(w), AFE_ADDA_MTKAIF_CFG0, 0);
}

/* Both DAC outputs are wired in the BSP. Keep each stereo pair together. */
struct mt6761_path {
	unsigned int reg;
	unsigned int bit;
};

static int path_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *k, int event)
{
	struct regmap *map = widget_map(w);
	const struct mt6761_path *path = w->priv;
	bool on = SND_SOC_DAPM_EVENT_ON(event);
	int i, ret, first_err = 0;

	for (i = 0; path[i].reg; i++) {
		unsigned int mask = BIT(path[i].bit);

		ret = regmap_update_bits(map, path[i].reg, mask, on ? mask : 0);
		if (!ret)
			continue;
		if (!first_err)
			first_err = ret;
		if (on) {
			while (i--)
				regmap_update_bits(map, path[i].reg, BIT(path[i].bit), 0);
			break;
		}
	}
	return first_err;
}

static struct mt6761_path dl1[] = {
	{ 0x02c, 5 }, { 0x030, 6 }, { 0x4bc, 5 }, { 0x4c0, 6 }, {}
};

static struct mt6761_path dl2[] = {
	{ 0x02c, 7 }, { 0x030, 8 }, { 0x4bc, 7 }, { 0x4c0, 8 }, {}
};

static struct mt6761_path vul[] = {
	{ 0x440, 3 }, { 0x444, 4 }, {}
};

enum {
	ADDA,
	DL,
	UL,
	DL1_PATH,
	DL2_PATH,
	VUL_PATH,
};

#define BUS_WIDGET(_name, _event) \
	SND_SOC_DAPM_PGA_E(_name, SND_SOC_NOPM, 0, 0, NULL, 0, _event, \
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD)

static const struct snd_soc_dapm_widget mtkaif_widgets[] = {
	[ADDA] = SND_SOC_DAPM_SUPPLY("MTKAIF Enable", AFE_ADDA_UL_DL_CON0, 0, 0,
				     protocol_event, SND_SOC_DAPM_PRE_PMU),
	[DL] = BUS_WIDGET("MTKAIF TX", dl_event),
	[UL] = BUS_WIDGET("MTKAIF RX", ul_event),
	[DL1_PATH] = BUS_WIDGET("DL1 to DAC", path_event),
	[DL2_PATH] = BUS_WIDGET("DL2 to DAC", path_event),
	[VUL_PATH] = BUS_WIDGET("ADC to VUL", path_event),
	SND_SOC_DAPM_CLOCK_SUPPLY("aud_adc_clk"),
	SND_SOC_DAPM_PINCTRL("MTKAIF MOSI", "aud_dat_mosi_on", "aud_dat_mosi_off"),
	SND_SOC_DAPM_PINCTRL("MTKAIF MISO", "aud_dat_miso_on", "aud_dat_miso_off"),
};

static const struct snd_soc_dapm_route mtkaif_routes[] = {
	{ "MTKAIF TX", NULL, "MTKAIF MOSI" },
	{ "MTKAIF RX", NULL, "MTKAIF MISO" },
	{ "MTKAIF RX", NULL, "aud_adc_clk" },
	{ "DL1 to DAC", NULL, "DL1" },
	{ "DL2 to DAC", NULL, "DL2" },
	{ "MTKAIF TX", NULL, "DL1 to DAC" },
	{ "MTKAIF TX", NULL, "DL2 to DAC" },
	{ "MTKAIF TX", NULL, "MD1 Playback" },
	{ "MD1 Capture", NULL, "MTKAIF RX" },
	{ "ADDA Playback", NULL, "MTKAIF TX" },
	{ "MTKAIF TX", NULL, "MTKAIF Enable" },
	{ "MTKAIF RX", NULL, "ADDA Capture" },
	{ "MTKAIF RX", NULL, "MTKAIF Enable" },
	{ "ADC to VUL", NULL, "MTKAIF RX" },
	{ "VUL", NULL, "ADC to VUL" },
};

static const struct snd_soc_dai_ops mtkaif_ops = {
	.hw_params = mtkaif_params,
};

#define MTKAIF_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE | SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver mtkaif_dai = {
	.name = "ADDA",
	.id = MT6761_MEMIF_NUM,
	.playback = {
		.stream_name = "ADDA Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_48000 | SNDRV_PCM_RATE_12000 |
			 SNDRV_PCM_RATE_24000 | SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_192000,
		.formats = MTKAIF_FORMATS,
	},
	.capture = {
		.stream_name = "ADDA Capture",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
			 SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_48000,
		.formats = MTKAIF_FORMATS,
	},
	.ops = &mtkaif_ops,
};

int mt6761_mtkaif_register(struct mtk_base_afe *afe)
{
	static const char * const names[2][2] = {
		[SNDRV_PCM_STREAM_PLAYBACK] = { "aud_dat_mosi_off", "aud_dat_mosi_on" },
		[SNDRV_PCM_STREAM_CAPTURE] = { "aud_dat_miso_off", "aud_dat_miso_on" },
	};
	struct snd_soc_dapm_widget *widgets;
	struct pinctrl *pins;
	struct pinctrl_state *state;
	struct clk *adc;
	struct mtk_base_afe_dai *dai;
	struct device *dev = afe->dev;
	int i, j;

	dai = devm_kzalloc(dev, sizeof(*dai), GFP_KERNEL);
	widgets = devm_kmemdup(dev, mtkaif_widgets, sizeof(mtkaif_widgets), GFP_KERNEL);
	if (!dai || !widgets)
		return -ENOMEM;
	/* The common AFE helper does not propagate widget creation errors. */
	adc = devm_clk_get(dev, "aud_adc_clk");
	if (IS_ERR(adc))
		return PTR_ERR(adc);
	pins = devm_pinctrl_get(dev);
	if (IS_ERR(pins))
		return PTR_ERR(pins);
	for (i = 0; i < 2; i++) {
		for (j = 0; j < 2; j++) {
			state = pinctrl_lookup_state(pins, names[i][j]);
			if (IS_ERR(state))
				return PTR_ERR(state);
		}
	}

	widgets[DL1_PATH].priv = dl1;
	widgets[DL2_PATH].priv = dl2;
	widgets[VUL_PATH].priv = vul;
	dai->dai_drivers = &mtkaif_dai;
	dai->num_dai_drivers = 1;
	dai->dapm_widgets = widgets;
	dai->num_dapm_widgets = ARRAY_SIZE(mtkaif_widgets);
	dai->dapm_routes = mtkaif_routes;
	dai->num_dapm_routes = ARRAY_SIZE(mtkaif_routes);
	list_add_tail(&dai->list, &afe->sub_dais);
	return 0;
}
