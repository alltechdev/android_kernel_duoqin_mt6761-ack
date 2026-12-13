// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2026 alltechdev
 * Native checked ring/control engine from the MediaTek GPL QMU register ABI.
 * Register definitions retain their original MediaTek notice in the header.
 * Host/gadget source-core integration and physical qualification remain open.
 */
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/lockdep.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "musb_core.h"
#include "mt6761-qmu.h"
#include "mt6761-qmu-regs.h"

#define QMU_BASE 0x800
#define QMU_IRQ_BASE 0xc00
#define QMU_GLOBAL 0xb00
#define QMU_PURE_ZLP 0xc34
#define QMU_SHARED_CONTROL 0x204
#define QMU_SHARED_BITS 0x4600

struct mt6761_qmu_slot {
	struct mt6761_qmu_gpd gpd;
	u8 padding[MT6761_QMU_STRIDE - sizeof(struct mt6761_qmu_gpd)];
};

struct mt6761_qmu_owner {
	struct mt6761_qmu_request *request;
	u32 fragment;
};

struct mt6761_qmu_queue {
	struct mt6761_qmu_slot *slots;
	struct mt6761_qmu_owner *owners;
	dma_addr_t dma;
	struct list_head requests;
	u32 count;
	u32 producer;
	u32 consumer;
	u32 free;
	u64 generation;
	int fault;
	bool enabled;
	bool stopping;
	bool draining;
};

struct mt6761_qmu {
	struct mt6761_qmu_config config;
	struct workqueue_struct *free_wq;
	struct mt6761_qmu_queue queues[2][MT6761_QMU_ENDPOINTS + 1];
	enum mt6761_qmu_role role;
	u64 epoch;
	void *dummy;
	dma_addr_t dummy_dma;
	bool quiescing;
	bool quiesce_running;
};

static struct mt6761_qmu_queue *queue_of(struct mt6761_qmu *qmu, u8 ep,
					bool receive)
{
	if (!qmu || !ep || ep > MT6761_QMU_ENDPOINTS)
		return NULL;
	lockdep_assert_held(qmu->config.controller_lock);
	return &qmu->queues[receive][ep];
}

static void __iomem *csr_address(struct mt6761_qmu *qmu, u8 ep, bool receive)
{
	return qmu->config.mregs + QMU_BASE +
		(receive ? MGC_O_QMU_RQCSR(ep) : MGC_O_QMU_TQCSR(ep));
}

static void qmu_update(struct mt6761_qmu *qmu, u32 offset, u32 clear, u32 set)
{
	void __iomem *address = qmu->config.mregs + offset;

	writel((readl(address) & ~clear) | set, address);
}

static void free_queues(struct mt6761_qmu *qmu)
{
	unsigned int direction, ep;

	for (direction = 0; direction < 2; direction++)
		for (ep = 1; ep <= MT6761_QMU_ENDPOINTS; ep++) {
			struct mt6761_qmu_queue *queue = &qmu->queues[direction][ep];

			if (queue->slots)
				dma_free_coherent(qmu->config.dma_device,
					queue->count * MT6761_QMU_STRIDE,
					queue->slots, queue->dma);
			kfree(queue->owners);
		}
	if (qmu->dummy)
		dma_free_coherent(qmu->config.dma_device, MT6761_QMU_STRIDE,
				  qmu->dummy, qmu->dummy_dma);
}

struct mt6761_qmu *mt6761_qmu_create(const struct mt6761_qmu_config *config)
{
	struct mt6761_qmu *qmu;
	struct device *dev;
	u64 previous_streaming, previous_coherent;
	unsigned int direction, ep;
	int ret;

	if (!config || !config->dma_device || !config->mregs ||
	    !config->controller_lock || !config->ep_select || !config->fatal_error ||
	    config->ordinary_descriptors < 2 || config->iso_descriptors < 2 ||
	    config->iso_last_endpoint > MT6761_QMU_ENDPOINTS ||
	    !config->stop_timeout_us || config->stop_timeout_us > 1000)
		return ERR_PTR(-EINVAL);
	for (ep = 1; ep <= MT6761_QMU_ENDPOINTS; ep++)
		if (!config->endpoint_regs[ep])
			return ERR_PTR(-EINVAL);
	dev = config->dma_device;
	if (!dev->dma_mask)
		return ERR_PTR(-EINVAL);
	qmu = kzalloc(sizeof(*qmu), GFP_KERNEL);
	if (!qmu)
		return ERR_PTR(-ENOMEM);
	qmu->config = *config;
	qmu->epoch = 1;
	previous_streaming = *dev->dma_mask;
	previous_coherent = dev->coherent_dma_mask;
	ret = dma_set_mask(dev, DMA_BIT_MASK(36));
	if (ret)
		goto failure;
	ret = dma_set_coherent_mask(dev, DMA_BIT_MASK(32));
	if (ret)
		goto failure;
	qmu->dummy = dma_alloc_coherent(dev, MT6761_QMU_STRIDE, &qmu->dummy_dma,
					GFP_KERNEL);
	if (!qmu->dummy) {
		ret = -ENOMEM;
		goto failure;
	}
	if (!qmu->dummy_dma || qmu->dummy_dma > 0xffffffffULL ||
	    qmu->dummy_dma & (MT6761_QMU_STRIDE - 1)) {
		ret = -ERANGE;
		goto failure;
	}
	memset(qmu->dummy, 0, MT6761_QMU_STRIDE);
	for (direction = 0; direction < 2; direction++)
		for (ep = 1; ep <= MT6761_QMU_ENDPOINTS; ep++) {
			struct mt6761_qmu_queue *queue = &qmu->queues[direction][ep];
			size_t bytes;

			queue->count = ep <= config->iso_last_endpoint ?
				config->iso_descriptors : config->ordinary_descriptors;
			queue->free = queue->count - 1;
			INIT_LIST_HEAD(&queue->requests);
			bytes = queue->count * MT6761_QMU_STRIDE;
			queue->slots = dma_alloc_coherent(dev, bytes, &queue->dma,
							GFP_KERNEL);
			if (!queue->slots) {
				ret = -ENOMEM;
				goto failure;
			}
			memset(queue->slots, 0, bytes);
			if (!queue->dma || queue->dma & (MT6761_QMU_STRIDE - 1) ||
			    queue->dma > 0xffffffffULL - (bytes - 1)) {
				ret = -ERANGE;
				goto failure;
			}
			queue->owners = kcalloc(queue->count, sizeof(*queue->owners),
					       GFP_KERNEL);
			if (!queue->owners) {
				ret = -ENOMEM;
				goto failure;
			}
		}
	qmu->free_wq = alloc_workqueue("mt6761-qmu-free", WQ_UNBOUND | WQ_MEM_RECLAIM, 0);
	if (!qmu->free_wq) {
		ret = -ENOMEM;
		goto failure;
	}
	return qmu;
failure:
	free_queues(qmu);
	/* Fresh/idle probe only: no DMA client observes partially changed masks. */
	*dev->dma_mask = previous_streaming;
	dev->coherent_dma_mask = previous_coherent;
	kfree(qmu);
	return ERR_PTR(ret);
}

bool mt6761_qmu_gadget_isolated(const struct mt6761_qmu *qmu)
{
	return qmu && qmu->config.isolate_gadget_payloads;
}

void mt6761_qmu_defer_free(struct mt6761_qmu *qmu, struct work_struct *work)
{
	queue_work(qmu->free_wq, work);
}

int mt6761_qmu_destroy(struct mt6761_qmu *qmu)
{
	unsigned int direction, ep;

	if (!qmu)
		return 0;
	if (qmu->quiescing || qmu->quiesce_running)
		return -EBUSY;
	/* Caller has detached IRQ/work and excluded all operations before destroy. */
	for (direction = 0; direction < 2; direction++)
		for (ep = 1; ep <= MT6761_QMU_ENDPOINTS; ep++) {
			struct mt6761_qmu_queue *queue = &qmu->queues[direction][ep];

			if (queue->enabled || queue->stopping || queue->fault ||
			    !list_empty(&queue->requests) ||
			    queue->free != queue->count - 1)
				return -EBUSY;
		}
	/* No more givebacks can queue frees. Drain all detached payloads while
	 * the DMA device and its controller-specific masks are still valid.
	 */
	destroy_workqueue(qmu->free_wq);
	free_queues(qmu);
	kfree(qmu);
	return 0;
}

int mt6761_qmu_set_role(struct mt6761_qmu *qmu, enum mt6761_qmu_role role)
{
	unsigned int direction, ep;

	if (!qmu || (role != MT6761_QMU_GADGET && role != MT6761_QMU_HOST))
		return -EINVAL;
	lockdep_assert_held(qmu->config.controller_lock);
	if (qmu->quiescing)
		return -EBUSY;
	for (direction = 0; direction < 2; direction++)
		for (ep = 1; ep <= MT6761_QMU_ENDPOINTS; ep++)
			if (qmu->queues[direction][ep].enabled ||
			    qmu->queues[direction][ep].stopping ||
			    qmu->queues[direction][ep].fault ||
			    qmu->queues[direction][ep].free != qmu->queues[direction][ep].count - 1 ||
			    !list_empty(&qmu->queues[direction][ep].requests))
				return -EBUSY;
	if (qmu->epoch == U64_MAX)
		return -EOVERFLOW;
	qmu->role = role;
	qmu->epoch++;
	return 0;
}

static void endpoint_dma(struct mt6761_qmu *qmu, u8 ep, bool receive, bool enable)
{
	void __iomem *regs = qmu->config.endpoint_regs[ep];
	u32 offset = receive ? MUSB_RXCSR : MUSB_TXCSR;
	u16 dma = receive ? MUSB_RXCSR_DMAENAB : MUSB_TXCSR_DMAENAB;
	u16 mode = receive ? MUSB_RXCSR_DMAMODE : MUSB_TXCSR_DMAMODE;
	u16 preserve, value;

	qmu->config.ep_select(qmu->config.mregs, ep);
	if (qmu->role == MT6761_QMU_HOST)
		preserve = receive ? MUSB_RXCSR_H_WZC_BITS : MUSB_TXCSR_H_WZC_BITS;
	else
		preserve = receive ? MUSB_RXCSR_P_WZC_BITS : MUSB_TXCSR_P_WZC_BITS;
	value = readw(regs + offset) | preserve;
	writew(enable ? value | dma : value & ~dma, regs + offset);
	if (!enable) {
		value = readw(regs + offset) | preserve;
		writew(value & ~mode, regs + offset);
	}
}

int mt6761_qmu_enable(struct mt6761_qmu *qmu, u8 ep, bool receive)
{
	struct mt6761_qmu_queue *queue = queue_of(qmu, ep, receive);
	u32 errors, enable_bit, done, address_offset;

	if (!queue)
		return -EINVAL;
	if (qmu->quiescing)
		return -ESHUTDOWN;
	if (queue->stopping)
		return -EBUSY;
	if (queue->enabled)
		return queue->fault ?: 0;
	if (queue->fault || !list_empty(&queue->requests))
		return queue->fault ?: -EBUSY;
	/* HSDMA0 stays reserved: native non-QMU allocator is restricted to1..7. */
	qmu_update(qmu, QMU_SHARED_CONTROL, 0, QMU_SHARED_BITS);
	writel(0, qmu->config.mregs + QMU_IRQ_BASE + MGC_O_QIRQ_IOCDISR);
	endpoint_dma(qmu, ep, receive, true);
	if (receive) {
		writew(readw(qmu->config.mregs + MUSB_INTRRXE) & ~BIT(ep),
		       qmu->config.mregs + MUSB_INTRRXE);
		address_offset = MGC_O_QMU_RQSAR(ep);
		enable_bit = USB_QMU_Rx_EN(ep);
		done = DQMU_M_RX_DONE(ep);
		errors = DQMU_M_RX_LEN_ERR(ep) | DQMU_M_RX_GPDCS_ERR(ep);
		qmu_update(qmu, QMU_BASE + MGC_O_QMU_QCR0, 0, DQMU_RQCS_EN(ep));
		writel(errors, qmu->config.mregs + QMU_IRQ_BASE + MGC_O_QIRQ_RQEIR);
		writel(errors, qmu->config.mregs + QMU_IRQ_BASE + MGC_O_QIRQ_RQEIMCR);
		writel(DQMU_M_RX_EP_ERR(ep), qmu->config.mregs + QMU_IRQ_BASE +
		       MGC_O_QIRQ_REPEIMCR);
		writel(done | DQMU_M_RXQ_ERR | DQMU_M_RXEP_ERR,
		       qmu->config.mregs + QMU_IRQ_BASE + MGC_O_QIRQ_QIMCR);
	} else {
		writew(readw(qmu->config.mregs + MUSB_INTRTXE) & ~BIT(ep),
		       qmu->config.mregs + MUSB_INTRTXE);
		address_offset = MGC_O_QMU_TQSAR(ep);
		enable_bit = USB_QMU_Tx_EN(ep);
		done = DQMU_M_TX_DONE(ep);
		errors = DQMU_M_TX_LEN_ERR(ep) | DQMU_M_TX_GPDCS_ERR(ep) |
			DQMU_M_TX_BDCS_ERR(ep);
		qmu_update(qmu, QMU_BASE + MGC_O_QMU_QCR0, 0, DQMU_TQCS_EN(ep));
		qmu_update(qmu, QMU_BASE + MGC_O_QMU_QCR2, 0, DQMU_TQ_GDP_ZLP(ep));
		writeb(readb(qmu->config.mregs + QMU_PURE_ZLP) | BIT(ep - 1),
		       qmu->config.mregs + QMU_PURE_ZLP);
		writel(errors, qmu->config.mregs + QMU_IRQ_BASE + MGC_O_QIRQ_TQEIR);
		writel(errors, qmu->config.mregs + QMU_IRQ_BASE + MGC_O_QIRQ_TQEIMCR);
		writel(DQMU_M_TX_EP_ERR(ep), qmu->config.mregs + QMU_IRQ_BASE +
		       MGC_O_QIRQ_TEPEIMCR);
		writel(done | DQMU_M_TXQ_ERR | DQMU_M_TXEP_ERR,
		       qmu->config.mregs + QMU_IRQ_BASE + MGC_O_QIRQ_QIMCR);
	}
	/* Empty interrupts remain masked, matching stock; window IOC returns credit. */
	writel(receive ? DQMU_M_RQ_EMPTY : DQMU_M_TQ_EMPTY,
	       qmu->config.mregs + QMU_IRQ_BASE + MGC_O_QIRQ_QIMSR);
	writel(done, qmu->config.mregs + QMU_IRQ_BASE + MGC_O_QIRQ_QISAR);
	writel((u32)(queue->dma + queue->consumer * MT6761_QMU_STRIDE),
	       qmu->config.mregs + QMU_BASE + address_offset);
	qmu_update(qmu, QMU_GLOBAL, 0, enable_bit);
	queue->enabled = true;
	queue->generation++;
	queue->stopping = false;
	dma_wmb();
	writel(DQMU_QUE_START, csr_address(qmu, ep, receive));
	readl(csr_address(qmu, ep, receive));
	return 0;
}

static int stop_and_drain(struct mt6761_qmu *qmu, u8 ep, bool receive,
			  struct mt6761_qmu_request *cancelled, int status);

static int pump_queue(struct mt6761_qmu *qmu, u8 ep, bool receive)
{
	struct mt6761_qmu_queue *queue = &qmu->queues[receive][ep];
	struct mt6761_qmu_request *request;
	unsigned int published = 0, omitted = 0;
	int ret;

	if (qmu->quiescing || !queue->enabled || queue->stopping || queue->fault)
		return queue->fault;
restart:
	list_for_each_entry(request, &queue->requests, node) {
		while (request->submitted < request->fragment_count && queue->free) {
			struct mt6761_qmu_gpd descriptor;
			const struct mt6761_qmu_fragment *fragment;
			struct mt6761_qmu_owner *owner;
			u32 slot = queue->producer;
			u32 next = (slot + 1) % queue->count;
			bool segmented_rx = receive && !request->is_isochronous &&
				request->fragment_count > 1;
			bool ioc;

			/* Do not DMA beyond a normal RX request's first short packet. */
			if (segmented_rx && request->submitted != request->retired)
				goto doorbell;
			owner = &queue->owners[slot];
			if (WARN_ON_ONCE(owner->request)) {
				queue->fault = -EIO;
				return queue->fault;
			}
			if (request->fragment_time) {
				ret = request->fragment_time(request, request->submitted);
				if (ret == MT6761_QMU_FRAGMENT_DEFER)
					goto doorbell;
				if (ret == MT6761_QMU_FRAGMENT_EXPIRED) {
					u64 generation;
					u32 index;

					/* Do not complete holes ahead of older DMA or owners. */
					if (request->submitted != request->retired ||
					    queue->requests.next != &request->node || omitted == 128U)
						goto doorbell;
					index = request->submitted++;
					request->retired++;
					omitted++;
					request->fragment_done(request, index, 0, -EXDEV);
					if (request->retired != request->fragment_count)
						continue;
					generation = queue->generation;
					list_del_init(&request->node);
					request->queued = false;
					request->complete(request, request->status);
					/* Completion can free this request or replace a queue. */
					if (queue->generation != generation || qmu->quiescing ||
					    queue->stopping || !queue->enabled)
						return 0;
					goto restart;
				}
				if (ret != MT6761_QMU_FRAGMENT_READY) {
					queue->fault = ret < 0 ? ret : -EINVAL;
					return queue->fault;
				}
			}
			fragment = &request->fragments[request->submitted];
			ioc = segmented_rx || queue->free == 1 ||
				request->submitted + 1 == request->fragment_count;
			ret = mt6761_qmu_gpd_build(&descriptor, receive,
				fragment->length ? fragment->dma : qmu->dummy_dma,
				fragment->length,
				queue->dma + next * MT6761_QMU_STRIDE,
				fragment->zlp, ioc);
			if (WARN_ON_ONCE(ret)) {
				queue->fault = ret;
				return ret;
			}
			memset(&queue->slots[next], 0, MT6761_QMU_STRIDE);
			queue->slots[slot].gpd = descriptor;
			owner->request = request;
			owner->fragment = request->submitted;
			dma_wmb();
			WRITE_ONCE(queue->slots[slot].gpd.flags,
				   descriptor.flags | MT6761_QMU_HWO);
			queue->producer = next;
			queue->free--;
			request->submitted++;
			published++;
			if (segmented_rx)
				goto doorbell;
		}
		if (!queue->free)
			break;
	}
doorbell:
	if (published) {
		dma_wmb();
		writel(DQMU_QUE_RESUME, csr_address(qmu, ep, receive));
		/* Match stock's bounded second resume when the first reads inactive. */
		if (!readl(csr_address(qmu, ep, receive))) {
			writel(DQMU_QUE_RESUME, csr_address(qmu, ep, receive));
			readl(csr_address(qmu, ep, receive));
		}
	}
	return 0;
}

int mt6761_qmu_submit(struct mt6761_qmu *qmu, u8 ep, bool receive,
			struct mt6761_qmu_request *request)
{
	struct mt6761_qmu_queue *queue = queue_of(qmu, ep, receive);
	struct mt6761_qmu_gpd descriptor;
	u32 index;
	int ret;

	if (!queue || !request || !request->fragments || !request->complete ||
	    !request->fragment_count || request->fragment_count > 65535)
		return -EINVAL;
	if (qmu->quiescing || !queue->enabled || queue->stopping)
		return -ESHUTDOWN;
	if (queue->fault)
		return queue->fault;
	if (request->queued)
		return -EBUSY;
	if (request->fragment_time && (!request->is_isochronous ||
	    !request->fragment_done || qmu->role != MT6761_QMU_HOST))
		return -EINVAL;
	/* Validate all immutable input before accepting or publishing ownership. */
	for (index = 0; index < request->fragment_count; index++) {
		const struct mt6761_qmu_fragment *fragment = &request->fragments[index];

		if (!receive && !request->is_isochronous &&
		    index + 1 != request->fragment_count &&
		    (fragment->zlp || !fragment->length))
			return -EINVAL;
		ret = mt6761_qmu_gpd_build(&descriptor, receive,
			fragment->length ? fragment->dma : qmu->dummy_dma,
			fragment->length, queue->dma, fragment->zlp, true);
		if (ret)
			return ret;
	}
	request->actual = 0;
	request->submitted = request->retired = 0;
	request->status = 0;
	request->epoch = qmu->epoch;
	request->queued = true;
	INIT_LIST_HEAD(&request->node);
	list_add_tail(&request->node, &queue->requests);
	/* Const-input invariant makes constructor failure impossible after validation. */
	ret = pump_queue(qmu, ep, receive);
	if (ret)
		stop_and_drain(qmu, ep, receive, NULL, ret);
	/* A deadline completion may already have freed request inside pump. */
	/* Once accepted, callbacks/explicit stop own completion and mapping lifetime. */
	return 0;
}

static int retire_queue(struct mt6761_qmu *qmu, u8 ep, bool receive)
{
	struct mt6761_qmu_queue *queue = &qmu->queues[receive][ep];
	u64 pointer, difference, generation = queue->generation;
	bool draining = queue->draining;
	u32 current_slot, visited = 0;

	pointer = readl(qmu->config.mregs + QMU_BASE +
		(receive ? MGC_O_QMU_RQCPR(ep) : MGC_O_QMU_TQCPR(ep)));
	if (!pointer && queue->free == queue->count - 1)
		return 0;
	if (pointer < queue->dma)
		return -EIO;
	difference = pointer - queue->dma;
	if (difference >= queue->count * MT6761_QMU_STRIDE ||
	    difference & (MT6761_QMU_STRIDE - 1))
		return -EIO;
	current_slot = difference / MT6761_QMU_STRIDE;
	while (queue->consumer != current_slot) {
		struct mt6761_qmu_gpd *gpd = &queue->slots[queue->consumer].gpd;
		struct mt6761_qmu_owner *owner = &queue->owners[queue->consumer];
		struct mt6761_qmu_request *request;
		u32 index, actual;
		bool short_packet, finished;

		if (++visited >= queue->count || READ_ONCE(gpd->flags) & MT6761_QMU_HWO)
			return -EIO;
		dma_rmb();
		request = owner->request;
		index = owner->fragment;
		if (!request || !request->queued || request->epoch != qmu->epoch ||
		    index != request->retired || index >= request->fragment_count)
			return -EIO;
		if (mt6761_qmu_gpd_next(gpd, receive) != queue->dma +
			((queue->consumer + 1) % queue->count) * MT6761_QMU_STRIDE ||
		    mt6761_qmu_gpd_buffer(gpd, receive) !=
			(request->fragments[index].length ? request->fragments[index].dma :
			 qmu->dummy_dma) || queue->free >= queue->count - 1)
			return -EIO;
		actual = receive ? mt6761_qmu_gpd_received(gpd) :
			request->fragments[index].length;
		if (actual > request->fragments[index].length)
			return -EOVERFLOW;
		short_packet = receive && !request->is_isochronous &&
			actual < request->fragments[index].length;
		owner->request = NULL;
		queue->consumer = (queue->consumer + 1) % queue->count;
		queue->free++;
		request->actual += actual;
		request->retired++;
		if (short_packet && request->short_not_ok)
			request->status = -EREMOTEIO;
		if (request->fragment_done)
			request->fragment_done(request, index, actual,
				request->status);
		finished = short_packet || request->retired == request->fragment_count;
		if (finished) {
			/* Segmented normal RX has no later owned fragment at a short. */
			if (request->submitted != request->retired)
				return -EIO;
			list_del_init(&request->node);
			request->queued = false;
			request->complete(request, request->status);
			/* A normal IRQ must yield to a nested STOP. During STOP
			 * itself, the engine is inactive and the CPR snapshot can
			 * span several owners. Account for all completed packets
			 * before aborting the unpublished or unfinished suffix.
			 */
			if (queue->generation != generation || !queue->enabled ||
			    (queue->stopping && !draining))
				return 0;
		}
	}
	return 0;
}

static void mask_queue(struct mt6761_qmu *qmu, u8 ep, bool receive)
{
	void __iomem *irq = qmu->config.mregs + QMU_IRQ_BASE;

	writel(receive ? DQMU_M_RX_DONE(ep) : DQMU_M_TX_DONE(ep),
	       irq + MGC_O_QIRQ_QIMSR);
	if (receive) {
		writel(DQMU_M_RX_LEN_ERR(ep) | DQMU_M_RX_GPDCS_ERR(ep) |
		       DQMU_M_RX_ZLP_ERR(ep), irq + MGC_O_QIRQ_RQEIMSR);
		writel(DQMU_M_RX_EP_ERR(ep), irq + MGC_O_QIRQ_REPEIMSR);
	} else {
		writel(DQMU_M_TX_LEN_ERR(ep) | DQMU_M_TX_GPDCS_ERR(ep) |
		       DQMU_M_TX_BDCS_ERR(ep), irq + MGC_O_QIRQ_TQEIMSR);
		writel(DQMU_M_TX_EP_ERR(ep), irq + MGC_O_QIRQ_TEPEIMSR);
	}
}

static int stop_and_drain(struct mt6761_qmu *qmu, u8 ep, bool receive,
			  struct mt6761_qmu_request *cancelled, int status)
{
	struct mt6761_qmu_queue *queue = &qmu->queues[receive][ep];
	struct mt6761_qmu_request *request;
	LIST_HEAD(completions);
	u32 value;
	int ret;

	if (queue->draining)
		return -EBUSY;
	queue->draining = true;
	queue->stopping = true;
	mask_queue(qmu, ep, receive);
	if (queue->enabled) {
		if (readl(csr_address(qmu, ep, receive)) & DQMU_QUE_ACTIVE)
			writel(DQMU_QUE_STOP, csr_address(qmu, ep, receive));
		ret = readl_poll_timeout_atomic(csr_address(qmu, ep, receive), value,
			!(value & DQMU_QUE_ACTIVE), 1, qmu->config.stop_timeout_us);
		if (ret) {
			/* No callback/unmap/free until hardware is proved inactive. */
			queue->fault = ret;
			queue->draining = false;
			qmu->config.fatal_error(qmu->config.recovery_context, ep, receive, ret);
			return ret;
		}
		ret = retire_queue(qmu, ep, receive);
		if (ret)
			queue->fault = ret;
		qmu_update(qmu, QMU_GLOBAL,
			receive ? USB_QMU_Rx_EN(ep) : USB_QMU_Tx_EN(ep), 0);
		readl(qmu->config.mregs + QMU_GLOBAL);
		endpoint_dma(qmu, ep, receive, false);
		writel(0, qmu->config.mregs + QMU_BASE +
			(receive ? MGC_O_QMU_RQSAR(ep) : MGC_O_QMU_TQSAR(ep)));
		qmu_update(qmu, QMU_BASE + MGC_O_QMU_QCR0,
			receive ? DQMU_RQCS_EN(ep) : DQMU_TQCS_EN(ep), 0);
		if (!receive) {
			qmu_update(qmu, QMU_BASE + MGC_O_QMU_QCR2, DQMU_TQ_GDP_ZLP(ep), 0);
			writeb(readb(qmu->config.mregs + QMU_PURE_ZLP) & ~BIT(ep - 1),
			       qmu->config.mregs + QMU_PURE_ZLP);
		}
	}
	queue->enabled = false;
	queue->generation++;
	memset(queue->slots, 0, queue->count * MT6761_QMU_STRIDE);
	memset(queue->owners, 0, queue->count * sizeof(*queue->owners));
	queue->producer = queue->consumer = 0;
	queue->free = queue->count - 1;
	list_splice_init(&queue->requests, &completions);
	queue->fault = 0;
	while (!list_empty(&completions)) {
		request = list_first_entry(&completions, struct mt6761_qmu_request, node);
		list_del_init(&request->node);
		request->queued = false;
		/* Never replay another owner's possibly partially transmitted bytes. */
		request->status = cancelled && request != cancelled ? -EIO : status;
		request->complete(request, request->status);
	}
	queue->stopping = false;
	queue->draining = false;
	return 0;
}

int mt6761_qmu_pump(struct mt6761_qmu *qmu, u8 ep, bool receive)
{
	struct mt6761_qmu_queue *queue = queue_of(qmu, ep, receive);
	u64 generation;
	int ret, stopped;

	if (!queue)
		return -EINVAL;
	if (qmu->quiescing || !queue->enabled || queue->stopping)
		return -ESHUTDOWN;
	if (queue->fault)
		return queue->fault;
	generation = queue->generation;
	ret = retire_queue(qmu, ep, receive);
	if (!ret && queue->generation == generation)
		ret = pump_queue(qmu, ep, receive);
	if (!ret)
		return 0;
	queue->fault = ret;
	stopped = stop_and_drain(qmu, ep, receive, NULL, ret);
	return stopped ?: ret;
}

int mt6761_qmu_cancel(struct mt6761_qmu *qmu, u8 ep, bool receive,
			struct mt6761_qmu_request *request, int status)
{
	struct mt6761_qmu_queue *queue = queue_of(qmu, ep, receive);
	struct mt6761_qmu_request *iter;

	if (!queue || !request || status >= 0)
		return -EINVAL;
	list_for_each_entry(iter, &queue->requests, node)
		if (iter == request) {
			if (request->submitted == request->retired) {
				u64 generation = queue->generation;
				int ret;

				/* No descriptor can DMA this software-pending owner. */
				list_del_init(&request->node);
				request->queued = false;
				request->status = status;
				request->complete(request, status);
				if (queue->generation == generation) {
					ret = pump_queue(qmu, ep, receive);
					if (ret)
						stop_and_drain(qmu, ep, receive, NULL, ret);
				}
				return 0;
			}
			return stop_and_drain(qmu, ep, receive, request, status);
		}
	return -ENOENT;
}

int mt6761_qmu_disable(struct mt6761_qmu *qmu, u8 ep, bool receive, int status)
{
	struct mt6761_qmu_queue *queue = queue_of(qmu, ep, receive);

	if (!queue || status >= 0)
		return -EINVAL;
	if (!queue->enabled && !queue->stopping && !queue->fault &&
	    list_empty(&queue->requests))
		return 0;
	return stop_and_drain(qmu, ep, receive, NULL, status);
}

int mt6761_qmu_quiesce(struct mt6761_qmu *qmu, int status)
{
	unsigned int direction, ep;
	int ret, first = 0;

	if (!qmu || status >= 0)
		return -EINVAL;
	lockdep_assert_held(qmu->config.controller_lock);
	if (qmu->quiesce_running)
		return -EBUSY;
	qmu->quiesce_running = qmu->quiescing = true;
	for (direction = 0; direction < 2; direction++)
		for (ep = 1; ep <= MT6761_QMU_ENDPOINTS; ep++) {
			ret = mt6761_qmu_disable(qmu, ep, direction, status);
			if (ret && !first)
				first = ret;
		}
	qmu->quiesce_running = false;
	if (!first)
		qmu->quiescing = false;
	return first;
}

static u32 error_snapshot(struct mt6761_qmu *qmu, u32 offset, u32 mask_offset)
{
	void __iomem *base = qmu->config.mregs + QMU_IRQ_BASE;
	u32 status = readl(base + offset) & ~readl(base + mask_offset);

	if (status)
		writel(status, base + offset);
	return status;
}

void mt6761_qmu_capture(struct mt6761_qmu *qmu, u32 active_status,
			struct mt6761_qmu_irq_snapshot *s)
{
	unsigned int direction, ep;

	lockdep_assert_held(qmu->config.controller_lock);
	*s = (struct mt6761_qmu_irq_snapshot) {
		.epoch = qmu->epoch,
		.status = active_status,
	};
	for (direction = 0; direction < 2; direction++)
		for (ep = 1; ep <= MT6761_QMU_ENDPOINTS; ep++)
			s->generations[direction][ep] = qmu->queues[direction][ep].generation;
	if (active_status & DQMU_M_RXQ_ERR)
		s->rx_queue = error_snapshot(qmu, MGC_O_QIRQ_RQEIR, MGC_O_QIRQ_RQEIMR);
	if (active_status & DQMU_M_TXQ_ERR)
		s->tx_queue = error_snapshot(qmu, MGC_O_QIRQ_TQEIR, MGC_O_QIRQ_TQEIMR);
	if (active_status & DQMU_M_RXEP_ERR)
		s->rx_endpoint = error_snapshot(qmu, MGC_O_QIRQ_REPEIR, MGC_O_QIRQ_REPEIMR);
	if (active_status & DQMU_M_TXEP_ERR)
		s->tx_endpoint = error_snapshot(qmu, MGC_O_QIRQ_TEPEIR, MGC_O_QIRQ_TEPEIMR);
}

int mt6761_qmu_dispatch(struct mt6761_qmu *qmu,
			const struct mt6761_qmu_irq_snapshot *s)
{
	unsigned int direction, ep;
	int first = 0;

	lockdep_assert_held(qmu->config.controller_lock);
	for (direction = 0; direction < 2; direction++)
		for (ep = 1; ep <= MT6761_QMU_ENDPOINTS; ep++) {
			struct mt6761_qmu_queue *queue = &qmu->queues[direction][ep];
			bool done = s->status & (direction ? DQMU_M_RX_DONE(ep) :
				DQMU_M_TX_DONE(ep));
			int error = 0, ret;

			if (qmu->epoch != s->epoch)
				return first;
			if (!queue->enabled || queue->stopping ||
			    queue->generation != s->generations[direction][ep])
				continue;
			if (direction) {
				if (s->rx_queue & DQMU_M_RX_GPDCS_ERR(ep))
					error = -EILSEQ;
				if (s->rx_queue & DQMU_M_RX_LEN_ERR(ep))
					error = -EOVERFLOW;
				if (s->rx_endpoint & DQMU_M_RX_EP_ERR(ep))
					error = error ?: -EPROTO;
			} else {
				if (s->tx_queue & (DQMU_M_TX_GPDCS_ERR(ep) | DQMU_M_TX_BDCS_ERR(ep)))
					error = -EILSEQ;
				if (s->tx_queue & DQMU_M_TX_LEN_ERR(ep))
					error = -EOVERFLOW;
				if (s->tx_endpoint & DQMU_M_TX_EP_ERR(ep))
					error = error ?: -EPROTO;
			}
			if (error) {
				queue->fault = error;
				ret = stop_and_drain(qmu, ep, direction, NULL, error);
				if (ret && !first)
					first = ret;
				continue;
			}
			if (!done)
				continue;
			ret = retire_queue(qmu, ep, direction);
			if (!ret && queue->generation == s->generations[direction][ep])
				ret = pump_queue(qmu, ep, direction);
			if (ret) {
				queue->fault = ret;
				ret = stop_and_drain(qmu, ep, direction, NULL, ret);
				if (ret && !first)
					first = ret;
			}
		}
	return first;
}

int mt6761_qmu_irq(struct mt6761_qmu *qmu, u32 active_status)
{
	struct mt6761_qmu_irq_snapshot snapshot;

	if (!qmu)
		return -EINVAL;
	mt6761_qmu_capture(qmu, active_status, &snapshot);
	return mt6761_qmu_dispatch(qmu, &snapshot);
}

int mt6761_qmu_get_state(struct mt6761_qmu *qmu, u8 ep, bool receive,
			 struct mt6761_qmu_state *state)
{
	struct mt6761_qmu_queue *queue = queue_of(qmu, ep, receive);
	struct mt6761_qmu_request *request;

	if (!queue || !state)
		return -EINVAL;
	memset(state, 0, sizeof(*state));
	state->owned_descriptors = queue->count - 1 - queue->free;
	state->fault = queue->fault;
	state->enabled = queue->enabled;
	state->stopping = queue->stopping || qmu->quiescing;
	list_for_each_entry(request, &queue->requests, node)
		state->pending_requests++;
	return 0;
}
