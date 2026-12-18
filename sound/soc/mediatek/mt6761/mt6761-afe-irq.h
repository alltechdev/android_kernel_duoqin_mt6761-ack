/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_AFE_IRQ_H
#define MT6761_AFE_IRQ_H

#include <linux/interrupt.h>
#include "mt6761-afe-memif.h"
#include "mt6761-afe-voice.h"

#define MT6761_IRQ_DL	1
#define MT6761_IRQ_UL	2

struct mt6761_afe_pcm {
	struct mtk_base_afe *afe;
	struct mtk_base_afe_memif memif[MT6761_MEMIF_NUM];
	struct mtk_base_afe_irq irqs[MT6761_AFE_IRQ_NUM];
	struct mtk_base_afe_dai dai;
	struct mutex open_lock;
	unsigned int open_count;
	struct mt6761_voice voice;
	int irq;
	spinlock_t lock; /* Serialize stream triggers and the IRQ handler snapshot. */
	unsigned long running;
	unsigned int rate[MT6761_IRQ_UL + 1];
	unsigned int count[MT6761_IRQ_UL + 1];
	unsigned int last_period[MT6761_MEMIF_NUM];
	unsigned int deep_frames;
};

static inline struct mt6761_afe_pcm *mt6761_pcm(struct mtk_base_afe *afe)
{
	return container_of(afe->memif, struct mt6761_afe_pcm, memif[0]);
}

extern const struct snd_kcontrol_new mt6761_dl_controls[1];

void mt6761_irq_release(struct mt6761_afe_pcm *pcm, int id, struct snd_pcm_substream *s);
void mt6761_irq_bind(struct mt6761_afe_pcm *pcm);
int mt6761_irq_reset(struct mt6761_afe_pcm *pcm);
int mt6761_irq_set_stream(struct mt6761_afe_pcm *pcm, int id, bool start);
irqreturn_t mt6761_afe_irq(int irq, void *data);

#endif
