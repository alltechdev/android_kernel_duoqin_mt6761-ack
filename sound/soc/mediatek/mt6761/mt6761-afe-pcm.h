/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_AFE_PCM_H
#define MT6761_AFE_PCM_H

#include "mt6761-afe-memif.h"

struct platform_device;

/* Register after the back-end sub-DAIs, with drvdata pointing at afe. */
int mt6761_afe_pcm_register(struct platform_device *pdev, struct mtk_base_afe *afe);

#endif
