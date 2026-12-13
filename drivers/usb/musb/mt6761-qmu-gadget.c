// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026 alltechdev */
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/refcount.h>
#include <linux/workqueue.h>
#include "musb_core.h"
#include "mt6761-qmu.h"
#include "mt6761-qmu-gadget.h"
#include "mt6761-qmu-gadget-plan.h"

struct musb_qmu_gadget_piece {
	void *bounce;
	dma_addr_t bounce_dma;
	u32 offset, length, actual;
};
struct musb_qmu_gadget_request {
	struct mt6761_qmu_request backend;
	struct mt6761_qmu *qmu;
	struct work_struct free_work;
	struct mt6761_qmu_fragment *fragments;
	struct musb_qmu_gadget_piece *pieces;
	struct musb_request *request;
	u32 count, materialized;
	bool premapped, mapped, isolated;
	struct device *dev;
	refcount_t refs;
	gfp_t flags;
};

bool musb_g_qmu_uses_ep(struct musb_ep *ep)
{
	return ep->musb->f21_qmu && ep->current_epnum &&
	       ep->current_epnum <= MT6761_QMU_ENDPOINTS;
}

static size_t copy_bounce(struct musb_request *req, void *buffer, u32 length,
			  u32 offset, bool to_request)
{
	if (req->request.num_sgs) {
		if (to_request)
			return sg_pcopy_from_buffer(req->request.sg, req->request.num_sgs,
				buffer, length, offset);
		return sg_pcopy_to_buffer(req->request.sg, req->request.num_sgs,
			buffer, length, offset);
	}
	if (to_request)
		memcpy(req->request.buf + offset, buffer, length);
	else
		memcpy(buffer, req->request.buf + offset, length);
	return length;
}

/* Independent hardware shadow: no original request or SG pointer is needed. */
static void shadow_free(struct work_struct *work)
{
	struct musb_qmu_gadget_request *q =
		container_of(work, struct musb_qmu_gadget_request, free_work);
	u32 i;

	for (i = 0; i < q->materialized; i++) {
		struct musb_qmu_gadget_piece *piece = &q->pieces[i];

		if (piece->bounce)
			dma_free_coherent(q->dev, piece->length, piece->bounce, piece->bounce_dma);
	}
	kfree(q->pieces);
	kfree(q->fragments);
	kfree(q);
}

/* Giveback, cancellation and failed preparation may all run with IRQs
 * disabled. Only the final owner can schedule the sleepable coherent free.
 */
static void shadow_put(struct musb_qmu_gadget_request *q)
{
	if (refcount_dec_and_test(&q->refs))
		mt6761_qmu_defer_free(q->qmu, &q->free_work);
}

static void copy_retired(struct musb_qmu_gadget_request *q, struct musb_request *request)
{
	u32 i;

	/* Only metadata recorded after checked retirement authorizes RX copying. */
	if (request->tx)
		return;
	for (i = 0; i < q->materialized; i++) {
		struct musb_qmu_gadget_piece *piece = &q->pieces[i];

		if (piece->bounce && piece->actual &&
		    copy_bounce(request, piece->bounce, piece->actual, piece->offset, true)
			!= piece->actual)
			request->request.status = -EFAULT;
	}
}

/* Unlocked native giveback: the backend has removed this hardware owner. */
void musb_g_qmu_release(struct musb_request *request)
{
	struct musb_qmu_gadget_request *q = request->f21_qmu;
	struct device *dev = request->musb->controller;

	if (!q)
		return;
	if (WARN_ON(q->backend.queued))
		return;
	if (q->premapped)
		dma_sync_single_for_cpu(dev, request->request.dma,
			request->request.length, request->tx ? DMA_TO_DEVICE : DMA_FROM_DEVICE);
	else if (q->mapped) {
		if (request->request.sg_was_mapped && request->request.num_sgs)
			dma_sync_sg_for_cpu(dev, request->request.sg, request->request.num_sgs,
				request->tx ? DMA_TO_DEVICE : DMA_FROM_DEVICE);
		usb_gadget_unmap_request_by_dev(dev, &request->request, request->tx);
	}
	/* Unmap/invalidate original storage before copying private retired data. */
	copy_retired(q, request);
	request->f21_qmu = NULL;
	q->request = NULL;
	shadow_put(q); /* Original-owner reference; backend has its own reference. */
}

int musb_g_qmu_quarantine(struct musb_ep *ep, int status)
{
	struct musb_request *request;

	lockdep_assert_held(&ep->musb->lock);
	if (status >= 0 || !ep->f21_qmu_disabling)
		return -EINVAL;
	/* Mixed/direct owners cannot be detached without actual DMA isolation. */
	list_for_each_entry(request, &ep->req_list, list)
		if (!request->f21_qmu || !request->f21_qmu->isolated ||
		    !request->f21_qmu->backend.queued)
			return -EOPNOTSUPP;
	while (!list_empty(&ep->req_list)) {
		struct musb_qmu_gadget_request *q;

		request = list_first_entry(&ep->req_list, struct musb_request, list);
		q = request->f21_qmu;
		request->request.actual = q->backend.actual;
		copy_retired(q, request);
		/* Before giveback drops the controller lock: no late IRQ can find
		 * the original request, buffer, SG table or function callback. */
		request->f21_qmu = NULL;
		q->request = NULL;
		shadow_put(q); /* Queued backend reference retains all private DMA. */
		musb_g_giveback(ep, &request->request, status);
	}
	return 0;
}

static int count_piece(void *context, const struct mt6761_qmu_gadget_piece *piece)
{
	struct musb_qmu_gadget_request *q = context;

	q->count++;
	return 0;
}

static int materialize_piece(void *context, const struct mt6761_qmu_gadget_piece *p)
{
	struct musb_qmu_gadget_request *q = context;
	struct musb_request *request = q->request;
	struct musb_qmu_gadget_piece *piece = &q->pieces[q->materialized];
	struct mt6761_qmu_fragment *fragment = &q->fragments[q->materialized];

	piece->offset = p->offset;
	piece->length = p->length;
	fragment->dma = p->dma;
	fragment->length = p->length;
	fragment->packet_index = q->materialized;
	fragment->zlp = p->zlp;
	q->materialized++;
	if (p->length && (p->bounce || q->isolated)) {
		piece->bounce = dma_alloc_coherent(request->musb->controller, p->length,
				&piece->bounce_dma, q->flags);
		if (!piece->bounce)
			return -ENOMEM;
		memset(piece->bounce, 0, p->length);
		if (piece->bounce_dma > 0xfffffffffULL ||
		    p->length - 1 > 0xfffffffffULL - piece->bounce_dma)
			return -ERANGE;
		fragment->dma = piece->bounce_dma;
		if (request->tx && copy_bounce(request, piece->bounce,
			p->length, p->offset, false) != p->length)
			return -EFAULT;
	}
	return 0;
}

static void gadget_fragment_done(struct mt6761_qmu_request *backend,
				u32 index, u32 actual, int status)
{
	struct musb_qmu_gadget_request *q = backend->context;

	q->pieces[index].actual = actual;
}

static void gadget_complete(struct mt6761_qmu_request *backend, int status)
{
	struct musb_qmu_gadget_request *q = backend->context;
	struct musb_request *request = q->request;

	if (request) {
		request->request.actual = backend->actual;
		musb_g_giveback(request->ep, &request->request, status);
	}
	/* Quarantined owners have no original callback/storage left to touch. */
	shadow_put(q); /* Backend reference, including after an inline completion. */
}

int musb_g_qmu_prepare(struct musb_request *request, gfp_t flags)
{
	struct usb_request *req = &request->request;
	struct device *dev = request->musb->controller;
	struct musb_qmu_gadget_request *q;
	struct mt6761_qmu_dma_range *ranges = NULL;
	struct scatterlist *sg;
	u32 count = 0, i;
	int ret;

	if (request->f21_qmu || (!req->buf && req->length && !req->num_sgs) ||
	    (req->num_sgs && !req->sg))
		return -EINVAL;
	q = kzalloc(sizeof(*q), flags);
	if (!q)
		return -ENOMEM;
	request->f21_qmu = q;
	q->request = request;
	q->flags = flags;
	q->dev = dev;
	q->qmu = request->musb->f21_qmu;
	q->isolated = mt6761_qmu_gadget_isolated(q->qmu);
	INIT_WORK(&q->free_work, shadow_free);
	refcount_set(&q->refs, 1);
	if (req->length && q->isolated) {
		u64 available = 0;

		if (req->num_sgs) {
			for_each_sg(req->sg, sg, req->num_sgs, i)
				available += sg->length;
			if (available < req->length) {
				ret = -EMSGSIZE;
				goto fail;
			}
			if (req->sg_was_mapped)
				dma_sync_sg_for_cpu(dev, req->sg, req->num_sgs,
					request->tx ? DMA_TO_DEVICE : DMA_FROM_DEVICE);
		} else if (req->dma != DMA_ADDR_INVALID) {
			dma_sync_single_for_cpu(dev, req->dma, req->length,
				request->tx ? DMA_TO_DEVICE : DMA_FROM_DEVICE);
		}
		count = 1;
		ranges = kcalloc(1, sizeof(*ranges), flags);
		if (!ranges) {
			ret = -ENOMEM;
			goto fail;
		}
		/* Logical contiguous range only; every payload gets private storage. */
		ranges[0].length = req->length;
	} else if (req->length) {
		if (!req->num_sgs && req->dma != DMA_ADDR_INVALID && !req->dma_mapped) {
			dma_sync_single_for_device(dev, req->dma, req->length,
				request->tx ? DMA_TO_DEVICE : DMA_FROM_DEVICE);
			q->premapped = true;
		} else {
			ret = usb_gadget_map_request_by_dev(dev, req, request->tx);
			if (ret)
				goto fail;
			q->mapped = true;
		}
		count = req->num_sgs ? req->num_mapped_sgs : 1;
		ranges = kcalloc(count, sizeof(*ranges), flags);
		if (!ranges) {
			ret = -ENOMEM;
			goto fail;
		}
		if (req->num_sgs) {
			for_each_sg(req->sg, sg, count, i) {
				ranges[i].dma = sg_dma_address(sg);
				ranges[i].length = sg_dma_len(sg);
			}
		} else {
			ranges[0].dma = req->dma;
			ranges[0].length = req->length;
		}
	}
	ret = mt6761_qmu_gadget_plan(ranges, count, req->length,
		request->ep->packet_sz, request->tx, req->zero, count_piece, q);
	if (ret)
		goto fail;
	q->fragments = kcalloc(q->count, sizeof(*q->fragments), flags);
	q->pieces = kcalloc(q->count, sizeof(*q->pieces), flags);
	if (!q->fragments || !q->pieces) {
		ret = -ENOMEM;
		goto fail;
	}
	/* CPU reads for TX bridge copies need explicit streaming-map ownership. */
	if (!q->isolated && request->tx && req->num_sgs && req->length)
		dma_sync_sg_for_cpu(dev, req->sg, req->num_sgs, DMA_TO_DEVICE);
	ret = mt6761_qmu_gadget_plan(ranges, count, req->length,
		request->ep->packet_sz, request->tx, req->zero, materialize_piece, q);
	if (!q->isolated && request->tx && req->num_sgs && req->length)
		dma_sync_sg_for_device(dev, req->sg, req->num_sgs, DMA_TO_DEVICE);
	if (ret)
		goto fail;
	kfree(ranges);
	q->backend.fragments = q->fragments;
	q->backend.fragment_count = q->count;
	q->backend.context = q;
	q->backend.fragment_done = gadget_fragment_done;
	q->backend.complete = gadget_complete;
	q->backend.is_isochronous = request->ep->type == USB_ENDPOINT_XFER_ISOC;
	q->backend.short_not_ok = req->short_not_ok;
	return 0;
fail:
	kfree(ranges);
	musb_g_qmu_release(request);
	return ret;
}

int musb_g_qmu_submit(struct musb_request *request)
{
	struct musb *musb = request->musb;
	struct mt6761_qmu_state state;
	int ret;

	lockdep_assert_held(&musb->lock);
	if (!request->f21_qmu || request->ep->f21_qmu_disabling ||
	    musb->f21_qmu_gadget_blocked || musb->f21_needs_reinit)
		return -ESHUTDOWN;
	ret = mt6761_qmu_get_state(musb->f21_qmu, request->epnum, !request->tx, &state);
	if (ret)
		return ret;
	if (!state.enabled) {
		ret = mt6761_qmu_enable(musb->f21_qmu, request->epnum, !request->tx);
		if (ret)
			return ret;
	}
	/* Keep cached endpoint IRQ masks consistent with QMU's MMIO masks. */
	if (request->tx)
		musb->intrtxe &= ~BIT(request->epnum);
	else
		musb->intrrxe &= ~BIT(request->epnum);
	{
		struct musb_qmu_gadget_request *q = request->f21_qmu;

		refcount_inc(&q->refs);
		ret = mt6761_qmu_submit(musb->f21_qmu, request->epnum, !request->tx,
					 &q->backend);
		if (ret)
			shadow_put(q); /* No ownership accepted on a negative result. */
		return ret; /* Success may already have freed request and q. */
	}
}

int musb_g_qmu_cancel(struct musb_request *request, int status)
{
	if (!request->f21_qmu)
		return -EINVAL;
	return mt6761_qmu_cancel(request->musb->f21_qmu, request->epnum,
				!request->tx, &request->f21_qmu->backend, status);
}
