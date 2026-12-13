// SPDX-License-Identifier: GPL-2.0-only
/* MT6761 shared controller, QMU and DMA interrupts. Copyright 2026 alltechdev */
#include "mt6761-irq.h"
#include "mt6761-qmu.h"
#include "mt6761-hsdma.h"
#include "mt6761-host-iso.h"

/* Call only while the controller is powered, under musb->lock. Keep the
 * register bank and DMA owners alive until stop succeeds. The USB core
 * can drop the spinlock for a giveback halfway through an interrupt.
 */
int mt6761_musb_irq_stop_locked(struct musb *musb)
{
	lockdep_assert_held(&musb->lock);
	musb->f21_irq_live = false;
	musb_writel(musb->mregs, MT6761_L1_MASK, 0);
	if (musb_readl(musb->mregs, MT6761_L1_MASK))
		return -EIO;
	return musb->f21_irq_busy ? -EBUSY : 0;
}

int mt6761_musb_irq_start_locked(struct musb *musb)
{
	lockdep_assert_held(&musb->lock);
	if (!musb->f21_qmu || !musb->dma_controller)
		return -ENODEV;
	if (musb->f21_irq_live || musb->f21_irq_busy || musb->f21_needs_reinit)
		return -EBUSY;
	musb_writel(musb->mregs, MT6761_L1_MASK, MT6761_L1_ENABLED);
	if (musb_readl(musb->mregs, MT6761_L1_MASK) != MT6761_L1_ENABLED) {
		mt6761_musb_irq_stop_locked(musb);
		return -EIO;
	}
	musb->f21_irq_live = true;
	return 0;
}

/* Keep the stock bus -> EP0 -> QMU -> RX -> TX order. ACK's generic
 * musb_interrupt handles bus, EP0, TX and RX in a single call. Split
 * those groups to preserve the native ordering without copying its FSM.
 */
static irqreturn_t core_group(struct musb *musb, u8 usb, u16 tx, u16 rx)
{
	if (!usb && !tx && !rx)
		return IRQ_NONE;
	musb->int_usb = usb;
	musb->int_tx = tx;
	musb->int_rx = rx;
	return musb_interrupt(musb);
}

irqreturn_t mt6761_musb_irq(int irq, void *data)
{
	struct musb *musb = data;
	struct mt6761_qmu_irq_snapshot snapshot;
	struct mt6761_irq_status s;
	unsigned long flags;
	irqreturn_t handled = IRQ_NONE;
	bool host;

	spin_lock_irqsave(&musb->lock, flags);
	if (!musb->f21_irq_live || musb->f21_irq_busy)
		goto out;
	musb->f21_irq_busy = true;
	s = mt6761_irq_collect(musb);
	host = is_host_active(musb);
	if (host) {
		unsigned int ep;

		/* Exclude stale ordinary CSR bits before any giveback can
		 * replace a QMU owner with a different endpoint route. */
		for (ep = 1; ep < musb->nr_endpoints; ep++) {
			struct musb_hw_ep *hw = &musb->endpoints[ep];

			if (hw->in_qh && hw->in_qh->f21_qmu)
				s.rx &= ~BIT(ep);
			if (hw->out_qh && hw->out_qh->f21_qmu)
				s.tx &= ~BIT(ep);
		}
	}
	if (s.queue)
		mt6761_qmu_capture(musb->f21_qmu, s.queue, &snapshot);

	/* No gadget session exists before the pullup. Still acknowledge
	 * pending endpoint bits and service an independent DMA interrupt.
	 */
	if (!host && (!musb->softconnect || musb->f21_quiescing || musb->f21_needs_reinit)) {
		if (s.usb || s.tx || s.rx || s.queue)
			handled = IRQ_HANDLED;
		goto dma;
	}
	/* TCPM owns the role. The generic ID/SRP handler can force host
	 * mode or return early and lose a simultaneous gadget reset.
	 * Acknowledge stale host-only indications without handing them to
	 * the peripheral state machine. Preserve every other latched bit.
	 */
	if (s.usb) {
		s.usb &= ~MUSB_INTR_SESSREQ;
		if (!host)
			s.usb &= ~(MUSB_INTR_CONNECT | MUSB_INTR_VBUSERROR);
		handled = IRQ_HANDLED;
	}
	handled |= core_group(musb, s.usb, s.tx & BIT(0), 0);
	if (!musb->f21_irq_live || host != is_host_active(musb))
		goto done;
	if (s.queue) {
		int ret = mt6761_qmu_dispatch(musb->f21_qmu, &snapshot);

		handled = IRQ_HANDLED;
		/* STOP failure has already notified the QMU recovery owner. */
		if (ret)
			dev_err_ratelimited(musb->controller, "QMU interrupt drain failed: %d\n", ret);
	}
	if (host)
		musb_h_qmu_flush(musb);
	if (musb->f21_irq_live && host == is_host_active(musb))
		handled |= core_group(musb, 0, 0, s.rx & musb->epmask & ~BIT(0));
	if (musb->f21_irq_live && host == is_host_active(musb))
		handled |= core_group(musb, 0, s.tx & musb->epmask & ~BIT(0), 0);
dma:
	if ((s.level & MT6761_L1_DMA) && musb->f21_irq_live && host == is_host_active(musb))
		handled |= mt6761_hsdma_irq(musb->dma_controller);
done:
	musb->f21_irq_busy = false;
out:
	spin_unlock_irqrestore(&musb->lock, flags);
	return handled;
}
