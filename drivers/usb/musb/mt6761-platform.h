/* SPDX-License-Identifier: GPL-2.0-only */
/* F21 Pro MUSB platform resources. Copyright 2026 alltechdev */
#ifndef MT6761_MUSB_PLATFORM_H
#define MT6761_MUSB_PLATFORM_H

#include "mt6761-controller.h"

int mt6761_platform_prepare(struct device *dev, struct musb_hdrc_platform_data *plat);
int mt6761_register_clocks_on(struct mt6761_controller *owner);
void mt6761_register_clocks_off(struct mt6761_controller *owner);

#endif
