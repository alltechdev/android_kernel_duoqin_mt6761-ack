// SPDX-License-Identifier: GPL-2.0-only
/* MT6761 MUSB powered data sessions. Copyright 2026 alltechdev */
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include "mt6761-session.h"
#include "mt6761-irq.h"
#include "mt6761-fifo.h"
#include "mt6761-qmu.h"
#include "mt6761-host-iso.h"
#include "mt6761-hsdma.h"
#include "mt6761-reset.h"

/* Called with both sides registered. EP0 has one shared request list. */
static bool owners_idle(struct musb *m)
{
	unsigned int ep;

	lockdep_assert_held(&m->lock);
	if (m->f21_fifo->used || !list_empty(&m->control) ||
	    !list_empty(&m->in_bulk) || !list_empty(&m->out_bulk))
		return false;
	for (ep = 0; ep < m->nr_endpoints; ep++) {
		struct musb_hw_ep *hw = &m->endpoints[ep];

		if (hw->in_qh || hw->out_qh || !list_empty(&hw->ep_in.req_list) ||
		    (ep && !list_empty(&hw->ep_out.req_list)))
			return false;
	}
	return true;
}

static int session_start(void *data, enum usb_role role)
{
	struct mt6761_session *s = data;
	struct musb *m = s->musb;
	bool host = role == USB_ROLE_HOST;
	unsigned long flags;
	int ret;

	if (s->pm_held || (!host && role != USB_ROLE_DEVICE))
		return -EINVAL;
	ret = pm_runtime_resume_and_get(m->controller);
	if (ret < 0)
		return ret;
	/* System suspend masks MUSB interrupts even with runtime PM held. */
	__pm_stay_awake(s->wake);
	s->pm_held = true;
	spin_lock_irqsave(&m->lock, flags);
	if (m->f21_irq_live || m->f21_irq_busy || m->f21_quiescing ||
	    m->f21_reset_pending || m->f21_needs_reinit || m->f21_pm_held ||
	    !owners_idle(m)) {
		ret = -EBUSY;
		goto out;
	}
	if (!mt6761_musb_idle_locked(m)) {
		ret = -EIO;
		goto out;
	}
	ret = mt6761_qmu_set_role(m->f21_qmu, host ? MT6761_QMU_HOST : MT6761_QMU_GADGET);
	if (ret)
		goto out;
	ret = mt6761_fifo_set_role(m, host);
	if (ret)
		goto out;
	m->f21_qmu_gadget_blocked = true; /* Released by bus reset. */
	if (host) {
		MUSB_HST_MODE(m);
		musb_set_state(m, OTG_STATE_A_WAIT_BCON);
	} else {
		MUSB_DEV_MODE(m);
		musb_set_state(m, OTG_STATE_B_IDLE);
	}
	s->started = true;
	s->disconnected = false;
	mt6761_hsdma_enable(m->dma_controller);
	musb_start(m);
	ret = mt6761_musb_irq_start_locked(m);
	if (!ret && !host && m->gadget_driver && m->softconnect)
		musb_writeb(m->mregs, MUSB_POWER,
			    musb_readb(m->mregs, MUSB_POWER) | MUSB_POWER_SOFTCONN);
out:
	spin_unlock_irqrestore(&m->lock, flags);
	/* The port owner calls stop on every error after start was attempted. */
	return ret;
}

static int session_stop(void *data, enum usb_role role)
{
	struct mt6761_session *s = data;
	struct musb *m = s->musb;
	bool host = role == USB_ROLE_HOST;
	unsigned long flags;
	int ret;

	if (!s->pm_held)
		return 0;
	spin_lock_irqsave(&m->lock, flags);
	ret = mt6761_musb_irq_stop_locked(m);
	if (ret)
		goto out;
	if (m->f21_quiescing || m->f21_pm_held) {
		ret = -EBUSY;
		goto out;
	}
	if (!s->started)
		goto check;
	m->is_active = 0;
	m->f21_qmu_gadget_blocked = true;
	if (!host)
		musb_writeb(m->mregs, MUSB_POWER,
			    musb_readb(m->mregs, MUSB_POWER) & ~MUSB_POWER_SOFTCONN);
	mt6761_hsdma_quiesce(m->dma_controller);
	ret = host ? musb_h_qmu_quiesce(m, -ESHUTDOWN) :
		     mt6761_musb_quiesce_locked(m);
	if (ret)
		goto out;
	if (!s->disconnected) {
		if (host)
			musb_root_disconnect(m);
		else if (m->g.speed != USB_SPEED_UNKNOWN) {
			musb_g_disconnect(m);
			if (m->g.speed != USB_SPEED_UNKNOWN) {
				ret = -EBUSY;
				goto out;
			}
		}
		s->disconnected = true;
	}
check:
	/* Root hub teardown can complete asynchronously after the callback.
	 * Retain the PM reference, PHY and role until the last owner leaves.
	 */
	if (!owners_idle(m) || m->f21_quiescing || m->f21_pm_held ||
	    m->f21_reset_pending || !mt6761_musb_idle_locked(m)) {
		ret = -EBUSY;
		goto out;
	}
	if (s->started) {
		musb_stop(m);
		MUSB_DEV_MODE(m);
		musb_set_state(m, OTG_STATE_B_IDLE);
		s->started = false;
		s->faulted = false;
	}
out:
	spin_unlock_irqrestore(&m->lock, flags);
	if (!ret) {
		/* No host timer from this attachment may reach the next role.
		 * Wait outside the spinlock while clocks and PM are retained.
		 */
		if (host) {
			cancel_delayed_work_sync(&m->finish_resume_work);
			cancel_delayed_work_sync(&m->deassert_reset_work);
		}
		pm_runtime_mark_last_busy(m->controller);
		pm_runtime_put_autosuspend(m->controller);
		s->pm_held = false;
		__pm_relax(s->wake);
	}
	return ret;
}

/* The QMU engine calls this under the controller spinlock. Recovery may
 * sleep and take the port mutex. Never try to drain the queue recursively.
 */
void mt6761_session_dma_fault(void *context, u8 ep, bool receive, int error)
{
	struct musb *m = context;
	struct mt6761_session *s;

	lockdep_assert_held(&m->lock);
	s = m->f21_session;
	if (!s || !s->started || !m->f21_irq_live || s->faulted)
		return;
	dev_err_ratelimited(m->controller, "DMA %s%u recovery requested: %d\n",
			    receive ? "RX" : "TX", ep, error);
	s->faulted = true;
	m->f21_qmu_gadget_blocked = true;
	mod_delayed_work(system_wq, &s->port.work, 0);
}

void mt6761_session_qmu_fault(void *context, u8 ep, bool receive, int error)
{
	mt6761_session_dma_fault(context, ep, receive, error);
}

static bool session_needs_drain(void *data)
{
	struct mt6761_session *s = data;
	struct musb *m = s->musb;
	unsigned long flags;
	bool faulted;

	spin_lock_irqsave(&m->lock, flags);
	faulted = s->faulted;
	spin_unlock_irqrestore(&m->lock, flags);
	return faulted;
}

static const struct mt6761_port_ops session_ops = {
	.needs_drain = session_needs_drain,
	.start = session_start,
	.stop = session_stop,
};

int mt6761_session_publish(struct mt6761_session *s, struct musb *m,
			   struct device *dev, struct phy *phy, struct power_supply *charger)
{
	int ret;

	if (!s || s->musb || !m || m->f21_session || !m->f21_fifo ||
	    IS_ERR_OR_NULL(m->f21_qmu) ||
	    IS_ERR_OR_NULL(m->dma_controller) || m->isr != mt6761_musb_irq ||
	    m->nr_endpoints != MT6761_FIFO_EPS + 1 || !m->is_initialized)
		return -EINVAL;
	if (!dev)
		return -EINVAL;
	s->wake = wakeup_source_register(dev, "mt6761-usb-data");
	if (!s->wake)
		return -ENOMEM;
	ret = mt6761_port_init(&s->port, dev, phy, charger, &session_ops, s);
	if (ret) {
		wakeup_source_unregister(s->wake);
		s->wake = NULL;
		return ret;
	}
	s->musb = m;
	spin_lock_irq(&m->lock);
	m->f21_session = s;
	spin_unlock_irq(&m->lock);
	ret = mt6761_port_register(&s->port);
	if (ret) {
		/* No switch callbacks are reachable on a registration failure. */
		mt6761_session_close(s);
	}
	return ret;
}

int mt6761_session_close(struct mt6761_session *s)
{
	struct musb *m;
	int ret;

	if (!s || !s->musb)
		return -EINVAL;
	m = s->musb;
	/* Exclude IRQ-side work publication before cancel_delayed_work_sync.
	 * A failed close retains s->musb for an explicit owner retry.
	 */
	spin_lock_irq(&m->lock);
	m->f21_session = NULL;
	spin_unlock_irq(&m->lock);
	ret = mt6761_port_close(&s->port);
	if (!ret) {
		wakeup_source_unregister(s->wake);
		s->wake = NULL;
		s->musb = NULL;
	}
	return ret;
}
