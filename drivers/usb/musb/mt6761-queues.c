// SPDX-License-Identifier: GPL-2.0-only
/* MT6761 ring ownership for the indexed MUSB core. Copyright 2026 alltechdev */
#include "musb_core.h"
#include "mt6761-queues.h"
#include "mt6761-host-plan.h"
#include "mt6761-qmu.h"
#include "mt6761-session.h"

/* Called after endpoint discovery and before requesting the shared IRQ. */
int mt6761_queues_attach(struct musb *m)
{
	struct mt6761_qmu_config cfg = {
		.dma_device = m->controller,
		.mregs = m->mregs,
		.controller_lock = &m->lock,
		.ep_select = m->io.ep_select,
		.ordinary_descriptors = MT6761_DATA_DESCRIPTORS,
		.iso_descriptors = MT6761_ISO_DESCRIPTORS,
		.iso_last_endpoint = MT6761_ISO_LAST_EP,
		.stop_timeout_us = 1000,
		.isolate_gadget_payloads = true,
		.fatal_error = mt6761_session_qmu_fault,
		.recovery_context = m,
	};
	struct mt6761_qmu *q;
	unsigned int ep;

	if (m->f21_qmu || m->f21_session || m->f21_irq_live || m->f21_irq_busy)
		return -EBUSY;
	if (!m->f21_fifo || !m->dma_controller || IS_ERR(m->dma_controller) ||
	    m->nr_endpoints != MT6761_QMU_ENDPOINTS + 1 || !m->controller ||
	    m->controller->dma_mask == &m->controller->coherent_dma_mask)
		return -EINVAL;

	/* Separate streamer and descriptor masks are required. Never truncate
	 * the stream to 32 bits through an aliased coherent mask.
	 */
	for (ep = 1; ep <= MT6761_QMU_ENDPOINTS; ep++) {
		struct musb_hw_ep *hw = &m->endpoints[ep];

		if (hw->epnum != ep || hw->is_shared_fifo ||
		    !hw->max_packet_sz_tx || !hw->max_packet_sz_rx)
			return -EINVAL;
		cfg.endpoint_regs[ep] = hw->regs;
	}
	q = mt6761_qmu_create(&cfg);
	if (IS_ERR(q))
		return PTR_ERR(q);
	m->f21_qmu_gadget_blocked = true;
	m->f21_qmu = q;
	return 0;
}

/* Owner has closed the session and detached IRQ, gadget and host users. */
int mt6761_queues_release(struct musb *m)
{
	int ret;

	if (!m->f21_qmu)
		return 0;
	if (m->f21_session || m->f21_irq_live || m->f21_irq_busy ||
	    m->f21_quiescing || m->f21_reset_pending || m->f21_pm_held)
		return -EBUSY;
	ret = mt6761_qmu_destroy(m->f21_qmu);
	if (!ret)
		m->f21_qmu = NULL;
	return ret;
}
