/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * F21 Pro MT6761 MUSB interrupt collection.
 * Based on MediaTek usb20/mt6765/usb20.c and mtk_musb_reg.h.
 * Copyright (C) 2017, 2018 MediaTek Inc.
 * Copyright 2026 alltechdev
 */
#ifndef MT6761_MUSB_IRQ_H
#define MT6761_MUSB_IRQ_H

#include "musb_core.h"

#define MT6761_L1_STATUS	0xa0
#define MT6761_L1_MASK		0xa4
#define MT6761_L1_CORE		(BIT(0) | BIT(1) | BIT(2) | BIT(5))
#define MT6761_L1_DMA		BIT(3)
#define MT6761_L1_ENABLED	(MT6761_L1_CORE | MT6761_L1_DMA)
#define MT6761_QISAR		0xc00
#define MT6761_QIMR		0xc04

struct mt6761_irq_status {
	u32 level;
	u32 queue;
	u16 tx;
	u16 rx;
	u8 usb;
};

static inline struct mt6761_irq_status mt6761_irq_collect(struct musb *musb)
{
	void __iomem *regs = musb->mregs;
	struct mt6761_irq_status s = {};

	lockdep_assert_held(&musb->lock);
	s.level = musb_readl(regs, MT6761_L1_STATUS);
	s.level &= musb_readl(regs, MT6761_L1_MASK);
	if (!(s.level & MT6761_L1_CORE))
		return s;

	s.usb = musb_readb(regs, MUSB_INTRUSB);
	s.usb &= musb_readb(regs, MUSB_INTRUSBE);
	s.tx = musb_readw(regs, MUSB_INTRTX);
	s.tx &= musb_readw(regs, MUSB_INTRTXE);
	s.rx = musb_readw(regs, MUSB_INTRRX);
	s.rx &= musb_readw(regs, MUSB_INTRRXE);
	s.queue = musb_readl(regs, MT6761_QISAR);
	/* Complete the whole snapshot before clearing latched events. */
	mb();
	musb_writew(regs, MUSB_INTRRX, s.rx);
	musb_writew(regs, MUSB_INTRTX, s.tx);
	musb_writeb(regs, MUSB_INTRUSB, s.usb);
	if (s.queue) {
		/* QISAR acknowledges the raw status. QIMR suppresses dispatch. */
		musb_writel(regs, MT6761_QISAR, s.queue);
		s.queue &= ~musb_readl(regs, MT6761_QIMR);
	}
	return s;
}

int mt6761_musb_irq_start_locked(struct musb *musb);
int mt6761_musb_irq_stop_locked(struct musb *musb);
irqreturn_t mt6761_musb_irq(int irq, void *data);
#endif
