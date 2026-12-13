/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_PICTURE_H
#define MT6761_PICTURE_H

#include "mt6761_aal.h"
#include "mt6761_color.h"

/* Preserve the native errno across the generic void DDP start/stop API. */
int mtk_ccorr_mt6761_run(struct device *dev, bool start);
int mtk_gamma_mt6761_run(struct device *dev, bool start);

#endif
