/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 host ISO routing. Based on MediaTek usb20/mtk_qmu.c and
 * musb_qmu.c. Copyright 2026 alltechdev
 */
#ifndef MT6761_HOST_ROUTE_H
#define MT6761_HOST_ROUTE_H

#include "mt6761-io.h"

/* Select the physical endpoint first. Caller holds musb->lock, owns the
 * FIFO and has excluded HSDMA and any other QMU route on this direction.
 */
static inline void mt6761_iso_flush(struct musb *m, struct musb_hw_ep *hw, bool rx)
{
	void __iomem *regs = hw->regs;
	u16 csr;

	m->io.ep_select(m->mregs, hw->epnum);
	if (rx) {
		csr = musb_readw(regs, MUSB_RXCSR);
		csr |= MUSB_RXCSR_FLUSHFIFO | MUSB_RXCSR_RXPKTRDY;
		csr &= ~MUSB_RXCSR_H_REQPKT;
		musb_writew(regs, MUSB_RXCSR, csr);
		musb_writew(regs, MUSB_RXCSR, csr | MUSB_RXCSR_CLRDATATOG);
	} else {
		csr = musb_readw(regs, MUSB_TXCSR) | MUSB_TXCSR_FLUSHFIFO;
		musb_writew(regs, MUSB_TXCSR, csr | MUSB_TXCSR_TXPKTRDY);
		musb_writew(regs, MUSB_TXCSR, csr);
		musb_writew(regs, MUSB_TXCSR, csr | MUSB_TXCSR_CLRDATATOG);
		musb_writew(m->mregs, MUSB_INTRTX, BIT(hw->epnum));
	}
}

static inline void mt6761_iso_route(struct musb *m, struct musb_qh *qh, bool rx)
{
	struct musb_hw_ep *hw = qh->hw_ep;
	void __iomem *regs = hw->regs;
	u16 offset = rx ? MUSB_INTRRXE : MUSB_INTRTXE;
	u16 maxp = qh->maxpacket;

	mt6761_iso_flush(m, hw, rx);
	/* The supplied controller sets MAXP multiplier bits only on RX. */
	if (rx)
		maxp |= (qh->hb_mult - 1) << 11;
	musb_writew(regs, rx ? MUSB_RXMAXP : MUSB_TXMAXP, maxp);
	musb_writew(regs, rx ? MUSB_RXCSR : MUSB_TXCSR,
		    rx ? MUSB_RXCSR_DMAENAB : MUSB_TXCSR_DMAENAB);
	musb_writeb(regs, rx ? MUSB_RXTYPE : MUSB_TXTYPE, qh->type_reg | qh->epnum);
	musb_writeb(regs, rx ? MUSB_RXINTERVAL : MUSB_TXINTERVAL, qh->intv_reg);
	mt6761_target(m, hw->epnum, !rx, qh);
	musb_writew(m->mregs, offset, musb_readw(m->mregs, offset) & ~BIT(hw->epnum));
}

#endif
