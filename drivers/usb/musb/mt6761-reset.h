/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 MUSB reset contract. Copyright (C) 2026 alltechdev */
#ifndef MT6761_MUSB_RESET_H
#define MT6761_MUSB_RESET_H

#include "musb_core.h"
#define MT6761_DMA_CTRL(n) (0x204 + (n) * 0x10)
#define MT6761_MUSB_SWRST  0x74

/* Reproduce usb20/mt6765/usb20.c musb_platform_reset with clocks on.
 * This requests a controller reset. It does not prove that DMA stopped.
 */
static inline void mt6761_musb_reset_request(struct musb *musb)
{
	void __iomem *base = musb->mregs;
	unsigned int n;

	lockdep_assert_held(&musb->lock);
	for (n = 0; n < 8; n++)
		musb_writew(base, MT6761_DMA_CTRL(n), 0);
	/* Match the two separate 32-bit RMWs for QMU burst and 36-bit DMA. */
	musb_writel(base, MT6761_DMA_CTRL(0),
		    musb_readl(base, MT6761_DMA_CTRL(0)) | 0x600);
	musb_writel(base, MT6761_DMA_CTRL(0),
		    musb_readl(base, MT6761_DMA_CTRL(0)) | 0x4000);
	musb_writew(base, MT6761_MUSB_SWRST,
		    musb_readw(base, MT6761_MUSB_SWRST) | 3);
}

bool mt6761_musb_idle_locked(struct musb *musb);
int mt6761_musb_quiesce_locked(struct musb *musb);
int mt6761_musb_quiesce_sync(struct musb *musb);
#endif
