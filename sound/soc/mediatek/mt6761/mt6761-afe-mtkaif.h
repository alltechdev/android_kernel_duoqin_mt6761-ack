/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_AFE_MTKAIF_H
#define MT6761_AFE_MTKAIF_H

struct mtk_base_afe;

/* Add to afe->sub_dais before mt6761_afe_pcm_register() combines the DAIs. */
int mt6761_mtkaif_register(struct mtk_base_afe *afe);

#endif
