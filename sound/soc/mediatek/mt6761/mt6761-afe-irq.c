// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 AFE shared period counters.
 * Based on irq_request_number(), SetIrqEnable() and the IRQ manager in
 * sound/soc/mediatek/{mt6765/mt6765-sound.c,common_int/mtk-soc-afe-control.c}
 * kernel-f21 032680ae0e12609682d8338738559392d79cbb1b.
 * Copyright (c) 2019 MediaTek Inc.
 * Author: Michael Hsiao <michael.hsiao@mediatek.com>
 */
#include <linux/math64.h>
#include <linux/regmap.h>
#include "mt6761-afe-irq.h"
#include "../common/mtk-afe-fe-dai.h"

#define AFE_IRQ_MCU_EN1		0x030c
#define AFE_IRQ_MCU_CON0	0x03a0
#define PCM_IRQS		(BIT(MT6761_IRQ_DL) | BIT(MT6761_IRQ_UL))

void mt6761_irq_bind(struct mt6761_afe_pcm *pcm)
{
	int i;

	spin_lock_init(&pcm->lock);
	for (i = 0; i < MT6761_MEMIF_NUM; i++) {
		bool dl = i == MT6761_MEMIF_DL1 || i == MT6761_MEMIF_DL2;

		pcm->memif[i].const_irq = 1;
		pcm->memif[i].irq_usage = dl ? MT6761_IRQ_DL : MT6761_IRQ_UL;
	}
}

/*
 * W1C requires an enabled destination. Follow the BSP double clear and
 * missed-interrupt clear before dropping the MCU route.
 */
static int stop_counters(struct regmap *map, unsigned int mask)
{
	int ret;

	ret = regmap_update_bits(map, AFE_IRQ_MCU_CON0, mask, 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, MT6761_AFE_IRQ_MCU_EN, mask, mask);
	if (ret)
		return ret;
	ret = regmap_write(map, MT6761_AFE_IRQ_MCU_CLR, mask);
	if (!ret)
		ret = regmap_write(map, MT6761_AFE_IRQ_MCU_CLR, mask);
	if (!ret)
		ret = regmap_write(map, MT6761_AFE_IRQ_MCU_CLR, mask << 16);
	return regmap_update_bits(map, MT6761_AFE_IRQ_MCU_EN, mask, 0) ?: ret;
}

/* Called at first open with clocks running and the Linux IRQ disabled. */
int mt6761_irq_reset(struct mt6761_afe_pcm *pcm)
{
	struct regmap *map = pcm->afe->regmap;
	int ret;

	ret = regmap_update_bits(map, AFE_IRQ_MCU_EN1, PCM_IRQS << 16, 0);
	if (ret)
		return ret;
	ret = stop_counters(map, PCM_IRQS);
	if (!ret) {
		pcm->rate[MT6761_IRQ_DL] = 0;
		pcm->rate[MT6761_IRQ_UL] = 0;
	}
	return ret;
}

/*
 * Keep the first user's timebase until the last user leaves. Convert the
 * shortest period into ticks without rounding past its deadline.
 */
static int set_period(struct mt6761_afe_pcm *pcm, int irq, unsigned long active)
{
	struct mtk_base_afe *afe = pcm->afe;
	const struct mtk_base_irq_data *desc = pcm->irqs[irq].irq_data;
	unsigned int rate = pcm->rate[irq], count = MT6761_AFE_IRQ_COUNT_MAX;
	unsigned int mask = BIT(irq);
	struct snd_pcm_substream *first = NULL;
	struct regmap *map = afe->regmap;
	int i, ret, fs;

	for_each_set_bit(i, &active, MT6761_MEMIF_NUM) {
		struct mtk_base_afe_memif *m = &pcm->memif[i];
		struct snd_pcm_runtime *rt;
		u64 ticks;

		if (m->irq_usage != irq)
			continue;
		first = m->substream;
		rt = first->runtime;
		if (!rate)
			rate = rt->rate;
		ticks = div_u64((u64)rt->period_size * rate, rt->rate);
		if (ticks < 2)
			return -EINVAL;
		if (ticks < count)
			count = ticks;
	}

	if (!first) {
		ret = stop_counters(map, mask);
		pcm->rate[irq] = 0;
		return ret;
	}

	if (!pcm->rate[irq]) {
		fs = afe->irq_fs(first, rate);
		if (fs < 0)
			return fs;
		ret = regmap_update_bits(map, desc->irq_fs_reg,
					 desc->irq_fs_maskbit << desc->irq_fs_shift,
					 fs << desc->irq_fs_shift);
		if (ret)
			return ret;
	}
	ret = regmap_update_bits(map, desc->irq_cnt_reg, desc->irq_cnt_maskbit, count);
	if (ret)
		return ret;
	pcm->count[irq] = count;
	if (pcm->rate[irq])
		return 0;

	ret = regmap_update_bits(map, MT6761_AFE_IRQ_MCU_EN, mask, mask);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, desc->irq_en_reg, mask, mask);
	if (ret) {
		stop_counters(map, mask);
		return ret;
	}
	pcm->rate[irq] = rate;
	return 0;
}

int mt6761_irq_set_stream(struct mt6761_afe_pcm *pcm, int id, bool start)
{
	unsigned long flags, active;
	int irq = pcm->memif[id].irq_usage;
	int ret = 0, err;

	spin_lock_irqsave(&pcm->lock, flags);
	if (test_bit(id, &pcm->running) == start)
		goto out;
	active = pcm->running ^ BIT(id);
	if (start) {
		pcm->last_period[id] = 0;
		ret = mtk_memif_set_enable(pcm->afe, id);
		if (ret)
			goto out;
		ret = set_period(pcm, irq, active);
		if (ret) {
			mtk_memif_set_disable(pcm->afe, id);
			goto out;
		}
	} else {
		/* Retire the IRQ user even on MMIO failure. ALSA may close
		 * the substream as soon as hw_free returns.
		 */
		ret = mtk_memif_set_disable(pcm->afe, id);
		err = set_period(pcm, irq, active);
		if (!ret)
			ret = err;
	}
	pcm->running = active;
out:
	spin_unlock_irqrestore(&pcm->lock, flags);
	return ret;
}

/*
 * Shared counters can tick more often than a peer's period. Read CUR for
 * those peers so ALSA timers and asynchronous notifications follow actual
 * DMA progress. The fastest stream receives every tick as in the BSP.
 */
static bool period_due(struct mt6761_afe_pcm *pcm, int id)
{
	struct mtk_base_afe_memif *m = &pcm->memif[id];
	struct snd_pcm_runtime *rt = m->substream->runtime;
	int irq = m->irq_usage;
	unsigned int addr, offset, period;
	bool due;

	if (div_u64((u64)rt->period_size * pcm->rate[irq], rt->rate) <= pcm->count[irq])
		return true;
	if (regmap_read(pcm->afe->regmap, m->data->reg_ofs_cur, &addr))
		return false;
	offset = addr - lower_32_bits(m->dma_addr);
	if (offset >= m->dma_bytes)
		return false;
	period = offset / snd_pcm_lib_period_bytes(m->substream);
	due = period != pcm->last_period[id];
	pcm->last_period[id] = period;
	return due;
}

irqreturn_t mt6761_afe_irq(int irq, void *data)
{
	struct mt6761_afe_pcm *pcm = data;
	struct snd_pcm_substream *streams[MT6761_MEMIF_NUM];
	struct regmap *map = pcm->afe->regmap;
	unsigned int status, enabled;
	int i, n = 0, ret;

	spin_lock(&pcm->lock);
	ret = regmap_read(map, MT6761_AFE_IRQ_MCU_STATUS, &status);
	if (ret)
		goto err;
	ret = regmap_read(map, MT6761_AFE_IRQ_MCU_EN, &enabled);
	if (ret)
		goto err;
	status &= enabled & PCM_IRQS;
	if (!status) {
		spin_unlock(&pcm->lock);
		return IRQ_NONE;
	}
	ret = regmap_write(map, MT6761_AFE_IRQ_MCU_CLR, status);
	if (ret)
		goto err;
	for_each_set_bit(i, &pcm->running, MT6761_MEMIF_NUM) {
		struct mtk_base_afe_memif *m = &pcm->memif[i];

		if ((status & BIT(m->irq_usage)) && period_due(pcm, i))
			streams[n++] = m->substream;
	}
	spin_unlock(&pcm->lock);

	/* ALSA reads each DMA pointer and may call trigger(STOP) on XRUN.
	 * hw_free and shutdown drain the IRQ before releasing the runtime.
	 */
	for (i = 0; i < n; i++)
		snd_pcm_period_elapsed(streams[i]);
	return IRQ_HANDLED;
err:
	spin_unlock(&pcm->lock);
	dev_err_ratelimited(pcm->afe->dev, "AFE period IRQ error %d\n", ret);
	return IRQ_NONE;
}
