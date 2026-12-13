// SPDX-License-Identifier: GPL-2.0-only
/* MT6761 MUSB gadget teardown. Copyright (C) 2026 alltechdev */
#include <linux/iopoll.h>
#include <linux/pm_runtime.h>
#include "mt6761-reset.h"
#include "mt6761-fifo.h"
#include "mt6761-qmu.h"
#include "mt6761-qmu-regs.h"
#include "mt6761-qmu-gadget.h"

#define F21_L1_MASK	0xa4
#define F21_QMU_BASE	0x800

/* An unclocked register bank can return zeros, including for every CSR. */
static bool controller_live(struct musb *musb)
{
	return musb->hwvers && musb->hwvers != 0xffff &&
	       musb_readw(musb->mregs, MUSB_HWVERS) == musb->hwvers;
}

static bool channels_idle(struct musb *musb)
{
	unsigned int n;

	for (n = 0; n < 8; n++)
		if (musb_readw(musb->mregs, MT6761_DMA_CTRL(n)) & BIT(0))
			return false;
	return true;
}

static bool queues_idle(struct musb *musb)
{
	void __iomem *base = musb->mregs + F21_QMU_BASE;
	unsigned int n;

	for (n = 1; n <= MT6761_QMU_ENDPOINTS; n++)
		if ((musb_readl(base, MGC_O_QMU_RQCSR(n)) |
		     musb_readl(base, MGC_O_QMU_TQCSR(n))) & DQMU_QUE_ACTIVE)
			return false;
	return true;
}

bool mt6761_musb_idle_locked(struct musb *musb)
{
	lockdep_assert_held(&musb->lock);
	return !(musb_readw(musb->mregs, MT6761_MUSB_SWRST) & BIT(1)) &&
	       channels_idle(musb) && queues_idle(musb) && controller_live(musb);
}

/*
 * The stock reset only requests SWRST. Keep ownership until the reset bit
 * clears, every engine reports inactive and the live version still matches.
 * Hardware qualification must establish reset completion and bus ordering.
 * A timeout never authorizes unmapping, IRQ re-enable or a new session.
 */
static int recover_stopped(struct musb *musb)
{
	bool idle;
	int ret;

	if (!controller_live(musb) || !channels_idle(musb))
		return -EIO;
	musb->f21_reset_pending = true;
	musb->f21_needs_reinit = true;
	musb_writel(musb->mregs, F21_L1_MASK, 0);
	if (musb_readl(musb->mregs, F21_L1_MASK))
		return -EIO;
	mt6761_musb_reset_request(musb);
	ret = read_poll_timeout_atomic(mt6761_musb_idle_locked, idle, idle, 1, 1000,
				       false, musb);
	if (ret)
		return ret;
	dma_rmb();
	if (!mt6761_musb_idle_locked(musb))
		return -EIO;
	musb->f21_reset_pending = false;
	return musb_g_qmu_quiesce(musb, -ESHUTDOWN);
}

int mt6761_musb_quiesce_locked(struct musb *musb)
{
	int ret;

	lockdep_assert_held(&musb->lock);
	if (!musb->f21_qmu)
		return 0;
	if (musb->f21_quiescing || is_host_active(musb))
		return -EBUSY;
	musb->f21_quiescing = true;
	musb->f21_qmu_gadget_blocked = true;
	if (!controller_live(musb) || !channels_idle(musb)) {
		ret = -EIO;
		goto out;
	}
	if (musb->f21_reset_pending) {
		ret = recover_stopped(musb);
	} else {
		ret = musb_g_qmu_quiesce(musb, -ESHUTDOWN);
		if (ret == -ETIMEDOUT)
			ret = recover_stopped(musb);
	}
	if (!ret && (!queues_idle(musb) || !controller_live(musb)))
		ret = -EIO;
out:
	musb->f21_quiescing = false;
	return ret;
}

/* Process-context UDC gate. Keep exactly one PM reference on failure.
 * Never wait for role work or for a callback taking the UDC connection lock.
 */
int mt6761_musb_quiesce_sync(struct musb *musb)
{
	struct device *dev = musb->controller;
	unsigned long flags;
	unsigned int puts = 1;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	spin_lock_irqsave(&musb->lock, flags);
	/* The FIFO changes role only after all gadget owners leave. A
	 * gadget unbind during host operation must leave host DMA alone.
	 */
	if (musb->f21_fifo && musb->f21_fifo->host) {
		musb->softconnect = 0;
		ret = 0;
	} else if (musb->f21_irq_busy || musb->f21_quiescing) {
		/* No drain started. The active owner already holds power. */
		ret = -EBUSY;
		goto unlock;
	} else {
		ret = mt6761_musb_quiesce_locked(musb);
		if (!ret && musb->f21_fifo) {
			if (musb->f21_irq_live)
				musb_writeb(musb->mregs, MUSB_POWER,
					    musb_readb(musb->mregs, MUSB_POWER) &
					    ~MUSB_POWER_SOFTCONN);
			musb->softconnect = 0;
		}
	}
	if (ret && !musb->f21_pm_held) {
		musb->f21_pm_held = true;
		puts = 0;
	} else if (!ret && musb->f21_pm_held) {
		musb->f21_pm_held = false;
		puts = 2;
	}
unlock:
	spin_unlock_irqrestore(&musb->lock, flags);
	while (puts--)
		pm_runtime_put(dev);
	return ret;
}
