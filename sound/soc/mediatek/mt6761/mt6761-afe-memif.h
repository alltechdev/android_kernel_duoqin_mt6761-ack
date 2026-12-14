/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_AFE_MEMIF_H
#define MT6761_AFE_MEMIF_H

#include <sound/soc.h>
#include "../common/mtk-base-afe.h"

enum mt6761_memif_id {
	MT6761_MEMIF_DL1,
	MT6761_MEMIF_DL2,
	MT6761_MEMIF_VUL,
	MT6761_MEMIF_DAI,
	MT6761_MEMIF_AWB,
	MT6761_MEMIF_MOD_DAI,
	MT6761_MEMIF_VUL2,
	MT6761_MEMIF_AWB2,
	MT6761_MEMIF_NUM,
};

#define MT6761_AFE_MEMIF_MSB		0x00cc
#define MT6761_AFE_IRQ_MCU_STATUS	0x03a4
#define MT6761_AFE_IRQ_MCU_CLR		0x03a8
#define MT6761_AFE_IRQ_MCU_EN		0x03b4
#define MT6761_AFE_IRQ_NUM		7
#define MT6761_AFE_IRQ_MASK		GENMASK(6, 0)
#define MT6761_AFE_IRQ_COUNT_MAX	0x3ffff

/* Called once at probe with zeroed, per-device storage. */
void mt6761_afe_memif_init(struct mtk_base_afe *afe,
			   struct mtk_base_afe_memif memif[MT6761_MEMIF_NUM],
			   struct mtk_base_afe_irq irqs[MT6761_AFE_IRQ_NUM]);

#endif
