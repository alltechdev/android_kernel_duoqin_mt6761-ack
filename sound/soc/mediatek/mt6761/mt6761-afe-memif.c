// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 PCM memory interfaces and AP period timers.
 *
 * Register tables adapted from MediaTek's MT6765 BSP, selected by MT6761.
 * Copyright (c) 2019 MediaTek Inc.
 * Author: Michael Hsiao <michael.hsiao@mediatek.com>
 * kernel-f21 032680ae0e12609682d8338738559392d79cbb1b
 * sound/soc/mediatek/mt6765/{mt6765-sound.c,mtk-auddrv-afe.h}
 * sound/soc/mediatek/common_int/{mtk-soc-afe-control.c,mtk-soc-digital-type.h}
 */
#include "mt6761-afe-memif.h"

#define AFE_DAC_CON0		0x0010
#define AFE_DAC_CON1		0x0014
#define AFE_DAC_CON2		0x02e0
#define AFE_IRQ_MCU_CON1	0x02e4
#define AFE_IRQ_MCU_CON0	0x03a0
#define AFE_MEMIF_HD_MODE	0x03f8
#define AFE_MEMIF_HDALIGN	0x03fc

/*
 * Every END is inclusive and at BASE + 8. Playback CUR is at +4, capture
 * CUR at +12. Keep the upper address words clear on this 32-bit DMA path.
 * DAI and MOD_DAI duplicate the mono sample when stereo is requested.
 */
#define MEMIF(_name, _base, _high, _cur, _en, _fs, _shift, _ch, _mono, _dup, _align) \
	[MT6761_MEMIF_##_name] = {					\
		.id = MT6761_MEMIF_##_name, .name = #_name,		\
		.reg_ofs_base = (_base), .reg_ofs_end = (_base) + 8,	\
		.reg_ofs_cur = (_base) + (_cur),			\
		.reg_ofs_base_msb = (_high), .reg_ofs_end_msb = (_high) + 8, \
		.reg_ofs_cur_msb = (_high) + (_cur),			\
		.enable_reg = AFE_DAC_CON0, .enable_shift = (_en),	\
		.fs_reg = AFE_DAC_CON##_fs, .fs_shift = (_shift),	\
		.fs_maskbit = (_dup) ? 0x3 : 0xf,			\
		.mono_reg = AFE_DAC_CON##_ch, .mono_shift = (_mono),	\
		.mono_invert = (_dup), .agent_disable_reg = -1,		\
		.hd_reg = AFE_MEMIF_HD_MODE, .hd_shift = 2 * (_align),	\
		.hd_align_reg = AFE_MEMIF_HDALIGN,			\
		.hd_align_mshift = (_align),				\
	}

static const struct mtk_base_memif_data mt6761_memifs[MT6761_MEMIF_NUM] = {
	/*    name     base   high  cur  en  fs:bit ch:bit duplicate align */
	MEMIF(DL1,     0x040, 0xb00,  4,  1, 1,  0, 1, 21, false,  0),
	MEMIF(DL2,     0x050, 0xb10,  4,  2, 1,  4, 1, 22, false,  2),
	MEMIF(VUL,     0x080, 0xb30, 12,  3, 1, 16, 1, 27, false,  5),
	MEMIF(DAI,     0x090, 0xb40, 12,  4, 0, 24, 1, 29, true,   8),
	MEMIF(AWB,     0x070, 0xb20, 12,  6, 1, 12, 1, 24, false,  4),
	MEMIF(MOD_DAI, 0x330, 0xb60, 12,  7, 1, 30, 0, 26, true,   9),
	MEMIF(VUL2,    0x2f0, 0xb50, 12, 27, 2,  4, 2,  0, false,  7),
	MEMIF(AWB2,    0xbd0, 0xbe0, 12, 29, 2, 16, 2, 20, false, 14),
};

/*
 * CON0 starts each timer. Route the AP timers separately via MCU_EN on
 * resume. IRQ7 belongs to CM4 and 8..12 lack programmable period counts.
 */
#define AP_IRQ(_id, _count)						\
	[_id] = {							\
		.id = (_id), .irq_cnt_reg = (_count),			\
		.irq_cnt_maskbit = MT6761_AFE_IRQ_COUNT_MAX,		\
		.irq_fs_reg = AFE_IRQ_MCU_CON1, .irq_fs_shift = 4 * (_id), \
		.irq_fs_maskbit = 0xf, .irq_en_reg = AFE_IRQ_MCU_CON0,	\
		.irq_en_shift = (_id), .irq_clr_reg = MT6761_AFE_IRQ_MCU_CLR, \
		.irq_clr_shift = (_id), .irq_status_shift = (_id),	\
	}

static const struct mtk_base_irq_data mt6761_irqs[MT6761_AFE_IRQ_NUM] = {
	AP_IRQ(0, 0x300),
	AP_IRQ(1, 0x3ac),
	AP_IRQ(2, 0x3b0),
	AP_IRQ(3, 0x3e4),
	AP_IRQ(4, 0x3e8),
	AP_IRQ(5, 0x3bc),
	AP_IRQ(6, 0x304),
};

static int mt6761_irq_fs(struct snd_pcm_substream *substream, unsigned int rate)
{
	static const unsigned int rates[] = {
		8000, 11025, 12000, 0, 16000, 22050, 24000, 130000,
		32000, 44100, 48000, 88200, 96000, 176400, 192000, 260000,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(rates); i++)
		if (rate && rate == rates[i])
			return i;

	return -EINVAL;
}

static int mt6761_memif_fs(struct snd_pcm_substream *substream, unsigned int rate)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	int id = snd_soc_rtd_to_cpu(rtd, 0)->id;

	if (id < 0 || id >= MT6761_MEMIF_NUM)
		return -EINVAL;
	if (id != MT6761_MEMIF_DAI && id != MT6761_MEMIF_MOD_DAI)
		return mt6761_irq_fs(substream, rate);

	switch (rate) {
	case 8000:
		return 0;
	case 16000:
		return 1;
	case 32000:
		return 2;
	default:
		return -EINVAL;
	}
}

void mt6761_afe_memif_init(struct mtk_base_afe *afe,
			   struct mtk_base_afe_memif memif[MT6761_MEMIF_NUM],
			   struct mtk_base_afe_irq irqs[MT6761_AFE_IRQ_NUM])
{
	int i;

	for (i = 0; i < MT6761_MEMIF_NUM; i++) {
		memif[i].data = &mt6761_memifs[i];
		memif[i].irq_usage = -1;
	}
	for (i = 0; i < MT6761_AFE_IRQ_NUM; i++)
		irqs[i].irq_data = &mt6761_irqs[i];

	mutex_init(&afe->irq_alloc_lock);
	afe->memif = memif;
	afe->memif_size = MT6761_MEMIF_NUM;
	afe->irqs = irqs;
	afe->irqs_size = MT6761_AFE_IRQ_NUM;
	afe->memif_fs = mt6761_memif_fs;
	afe->irq_fs = mt6761_irq_fs;
	/* S32_LE carries 24 valid bits. mt6761_hw_params() sets their place. */
	afe->memif_32bit_supported = 0;
}
