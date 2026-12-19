// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016-2019 MediaTek Inc.
 * Adapted from the F21 Pro 4.19 BSP at 032680ae0e12609682d8338738559392d79cbb1b,
 * drivers/misc/mediatek/eccci/hif/ccci_hif_{cldma,ccif}.c, modem_sys1.c and
 * port/port_net.c. Original CLDMA author Xiao Wang <xiao.wang@mediatek.com>.
 */
#ifdef __KERNEL__
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/slab.h>
#endif
#include "mt6761-md1-hif.h"

/*
 * A call, a message or data has to end system sleep. Stay awake as long as the
 * F21 Pro BSP does, so that the radio service can read the event and take its
 * own wakelock.
 */
#define MD1_PORT_AWAKE_MS	500
#define MD1_DATA_AWAKE_MS	1000

struct md1_slot {
	u8 *buf;
	dma_addr_t dma;
	u32 bytes;
};

struct md1_ring {
	struct mt6761_cldma_queue q;
	dma_addr_t base;
	struct mt6761_cldma_desc *bd;
	dma_addr_t bd_base;
};

struct mt6761_md1_dma {
	struct md1_ring rx;
	struct md1_ring tx[MT6761_CLDMA_TX_QUEUES];
	struct md1_slot down[MT6761_CLDMA_RX_DEPTH];
	struct md1_slot up[MT6761_CLDMA_TX_QUEUES][MT6761_CLDMA_TX_DEPTH];
};

static void md1_unmap(struct device *dev, struct md1_slot *slot, bool rx)
{
	if (!slot->buf)
		return;
	dma_unmap_single(dev, slot->dma, slot->bytes, rx ? DMA_FROM_DEVICE : DMA_TO_DEVICE);
	kfree(slot->buf);
	slot->buf = NULL;
}

static int md1_map(struct device *dev, struct md1_slot *slot, const u8 *src, u32 bytes)
{
	u8 *buf;
	dma_addr_t dma;

	if (slot->buf)
		return -EBUSY;
	buf = src ? kmemdup(src, bytes, GFP_KERNEL) : kmalloc(bytes, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	dma = dma_map_single(dev, buf, bytes, src ? DMA_TO_DEVICE : DMA_FROM_DEVICE);
	if (dma_mapping_error(dev, dma)) {
		kfree(buf);
		return -EIO;
	}
	slot->dma = dma;
	slot->bytes = bytes;
	slot->buf = buf;
	return 0;
}

static void md1_free_ring(struct device *dev, struct md1_ring *r, u32 depth)
{
	size_t bytes = depth * sizeof(*r->q.ring);

	if (r->bd)
		dma_free_coherent(dev, bytes, r->bd, r->bd_base);
	if (r->q.ring)
		dma_free_coherent(dev, bytes, r->q.ring, r->base);
}

/* Never use automatic devres teardown for memory a stuck DMA engine owns. */
static void md1_free_dma(struct mt6761_md1_hif *h)
{
	struct mt6761_md1_dma *d = h->dma;
	struct device *dev = h->res->dev;
	u32 i, j;

	if (!d)
		return;
	for (i = 0; i < MT6761_CLDMA_TX_QUEUES; i++) {
		for (j = 0; j < MT6761_CLDMA_TX_DEPTH; j++)
			md1_unmap(dev, &d->up[i][j], false);
		md1_free_ring(dev, &d->tx[i], MT6761_CLDMA_TX_DEPTH);
	}
	for (i = 0; i < MT6761_CLDMA_RX_DEPTH; i++)
		md1_unmap(dev, &d->down[i], true);
	md1_free_ring(dev, &d->rx, MT6761_CLDMA_RX_DEPTH);
	kvfree(d);
	h->dma = NULL;
}

static int md1_alloc_ring(struct device *dev, struct md1_ring *r, bool rx, u32 id)
{
	u32 depth = rx ? MT6761_CLDMA_RX_DEPTH : MT6761_CLDMA_TX_DEPTH;
	size_t bytes = depth * sizeof(*r->q.ring);

	r->q.ring = dma_alloc_coherent(dev, bytes, &r->base, GFP_KERNEL);
	if (!r->q.ring)
		return -ENOMEM;
	if (!rx) {
		/* The linear packet sender needs one terminating BD per GPD. */
		r->bd = dma_alloc_coherent(dev, bytes, &r->bd_base, GFP_KERNEL);
		if (!r->bd)
			return -ENOMEM;
		if ((r->bd_base & 15) || !mt6761_cldma_range(r->bd_base, bytes))
			return -ERANGE;
	}
	return mt6761_cldma_init(&r->q, rx, id, r->q.ring, r->base, depth);
}

static int md1_start_dma(struct mt6761_md1_hif *h)
{
	struct device *dev = h->res->dev;
	struct mt6761_md1_dma *d;
	u64 tx[MT6761_CLDMA_TX_QUEUES];
	u32 i;
	int ret;

	d = kvzalloc(sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	h->dma = d;
	for (i = 0; i < ARRAY_SIZE(tx); i++) {
		ret = md1_alloc_ring(dev, &d->tx[i], false, i);
		if (ret)
			return ret;
		tx[i] = d->tx[i].base;
	}
	ret = md1_alloc_ring(dev, &d->rx, true, 0);
	if (ret)
		return ret;
	for (i = 0; i < MT6761_CLDMA_RX_DEPTH; i++) {
		struct md1_slot *s = &d->down[i];

		ret = md1_map(dev, s, NULL, MT6761_CLDMA_RX_BYTES);
		if (ret)
			return ret;
		ret = mt6761_cldma_rx(&d->rx.q, s->dma, s->bytes);
		if (ret)
			return ret;
	}
	return mt6761_cldma_start(&h->res->cldma, tx, d->rx.base);
}

static int md1_receive(struct mt6761_md1_hif *h)
{
	struct mt6761_cldma_queue *q = &h->dma->rx.q;
	struct device *dev = h->res->dev;
	u32 i;
	int ret;

	for (i = 0; i < q->depth; i++) {
		struct md1_slot *s = &h->dma->down[q->done];
		int netif;

		if (q->put != q->done)
			return -EIO;
		ret = mt6761_cldma_complete(q);
		if (ret == -EAGAIN)
			break;
		if (ret < 0)
			return ret;
		dma_sync_single_for_cpu(dev, s->dma, s->bytes, DMA_FROM_DEVICE);
		netif = mt6761_cldma_netif(s->buf, ret);
		if (netif < 0)
			return netif;
		h->ops->packet(h->data, netif, s->buf + MT6761_CLDMA_LHIF,
			       ret - MT6761_CLDMA_LHIF);
		dma_sync_single_for_device(dev, s->dma, s->bytes, DMA_FROM_DEVICE);
		ret = mt6761_cldma_rx(q, s->dma, s->bytes);
		if (ret)
			return ret;
	}
	if (i)
		pm_wakeup_event(dev, MD1_DATA_AWAKE_MS);
	ret = mt6761_cldma_kick(&h->res->cldma, true, 0);
	return ret ?: mt6761_cldma_rearm(&h->res->cldma, true, 0);
}

static int md1_reclaim(struct mt6761_md1_hif *h, u32 id)
{
	struct mt6761_cldma_queue *q = &h->dma->tx[id].q;
	int ret;

	while (q->pending) {
		struct md1_slot *s = &h->dma->up[id][q->done];

		ret = mt6761_cldma_complete(q);
		if (ret == -EAGAIN)
			break;
		if (ret < 0 || (u32)ret != s->bytes)
			return -EBADMSG;
		md1_unmap(h->res->dev, s, false);
	}
	if (q->pending) {
		ret = mt6761_cldma_kick(&h->res->cldma, false, id);
		if (ret)
			return ret;
	}
	return mt6761_cldma_rearm(&h->res->cldma, false, id);
}

static int md1_dma_irq(struct mt6761_md1_hif *h)
{
	struct mt6761_cldma_events *ev = &h->events;
	u32 i;
	int ret;

	ret = mt6761_cldma_irq(&h->res->cldma, ev);
	if (ret <= 0)
		return ret;
	for (i = 0; i < MT6761_CLDMA_TX_QUEUES; i++) {
		if (!((ev->tx_done | ev->tx_empty) & BIT(i)))
			continue;
		ret = md1_reclaim(h, i);
		if (ret)
			return ret;
	}
	if (ev->rx_done || ev->rx_empty)
		return md1_receive(h);
	return 0;
}

static void md1_hif_fault(struct mt6761_md1_hif *h, int line, int error)
{
	int i;

	h->error = error;
	h->running = false;
	for (i = 0; i < MD1_IRQ_COUNT; i++)
		if (h->enabled & BIT(i))
			disable_irq_nosync(h->res->irq[i]);
	h->enabled = 0;
	h->ops->fault(h->data, line, error);
}

static irqreturn_t md1_hif_irq(int irq, void *data)
{
	struct mt6761_md1_hif *h = data;
	int i, ret;
	u32 pending;

	for (i = 0; i < MD1_IRQ_COUNT; i++)
		if (irq == h->res->irq[i])
			break;
	if (i == MD1_IRQ_COUNT)
		return IRQ_NONE;
	mutex_lock(&h->lock);
	if (!h->running || !(h->enabled & BIT(i)))
		goto out;
	if (i == MD1_IRQ_CLDMA) {
		ret = md1_dma_irq(h);
	} else if (i == MD1_IRQ_WDT) {
		ret = -ETIMEDOUT;
	} else {
		ret = mt6761_ccif_irq_ack(h->res->ccif.ap, i - MD1_IRQ_CCIF0, &pending);
		if (!ret && pending) {
			pm_wakeup_event(h->res->dev, MD1_PORT_AWAKE_MS);
			h->ops->ccif(h->data, pending);
		}
	}
	if (ret < 0)
		md1_hif_fault(h, i, ret);
out:
	mutex_unlock(&h->lock);
	return IRQ_HANDLED;
}

static int md1_start_hif(void *data)
{
	struct mt6761_md1_hif *h = data;
	int ret, i;

	if (!h || !h->res)
		return -ENODEV;
	mutex_lock(&h->lock);
	if (h->dma || h->running || h->res->cldma.state != CLDMA_STOPPED) {
		ret = -EBUSY;
		goto out;
	}
	ret = md1_start_dma(h);
	if (ret)
		goto out;
	h->error = 0;
	h->running = true;
	for (i = 0; i < MD1_IRQ_COUNT; i++) {
		enable_irq(h->res->irq[i]);
		h->enabled |= BIT(i);
	}
out:
	mutex_unlock(&h->lock);
	return ret;
}

/* The exception handshake still needs CCIF and the modem watchdog.
 * Close TX under the same lock as the IRQ thread. Keep all mappings
 * pinned until full shutdown, including across a failed stop.
 */
int mt6761_md1_hif_quiesce_dma(struct mt6761_md1_hif *h)
{
	int ret;

	mutex_lock(&h->lock);
	if (!h->running || !(h->enabled & BIT(MD1_IRQ_CLDMA))) {
		mutex_unlock(&h->lock);
		return -ESHUTDOWN;
	}
	h->enabled &= ~BIT(MD1_IRQ_CLDMA);
	disable_irq_nosync(h->res->irq[MD1_IRQ_CLDMA]);
	mutex_unlock(&h->lock);
	synchronize_irq(h->res->irq[MD1_IRQ_CLDMA]);
	mutex_lock(&h->lock);
	ret = h->running ? mt6761_cldma_stop(&h->res->cldma) : -ESHUTDOWN;
	mutex_unlock(&h->lock);
	return ret;
}

static int md1_stop_hif(void *data)
{
	struct mt6761_md1_hif *h = data;
	int i, ret;

	if (!h || !h->res)
		return -ENODEV;
	mutex_lock(&h->lock);
	h->running = false;
	for (i = 0; i < MD1_IRQ_COUNT; i++)
		if (h->enabled & BIT(i))
			disable_irq_nosync(h->res->irq[i]);
	h->enabled = 0;
	mutex_unlock(&h->lock);
	/* IRQ threads can be waiting for the same mutex. Join outside it. */
	for (i = 0; i < MD1_IRQ_COUNT; i++)
		synchronize_irq(h->res->irq[i]);
	h->ops->flush(h->data);
	mutex_lock(&h->lock);
	ret = mt6761_cldma_stop(&h->res->cldma);
	if (!ret) {
		md1_free_dma(h);
#ifdef __KERNEL__
	} else {
		dev_err(h->res->dev, "CLDMA stop %d, TX %#x RX %#x; DMA pinned\n",
			ret, readl(h->res->cldma.pd + CLDMA_PD_TX_STATUS),
			readl(h->res->cldma.ao + CLDMA_AO_RX_STATUS));
#endif
	}
	mutex_unlock(&h->lock);
	return ret;
}

static int md1_budget(void *data, bool on)
{
	struct mt6761_md1_hif *h = data;

	return h->ops->power_budget(h->data, on);
}

const struct mt6761_md1_power_ops mt6761_md1_hif_power_ops = {
	.start_hif = md1_start_hif,
	.stop_hif = md1_stop_hif,
	.power_budget = md1_budget,
};

bool mt6761_md1_hif_ready(struct mt6761_md1_hif *h)
{
	bool ready;

	mutex_lock(&h->lock);
	ready = h->running && h->enabled == BIT(MD1_IRQ_COUNT) - 1 &&
		h->res->cldma.state == CLDMA_RUNNING && !h->error;
	mutex_unlock(&h->lock);
	return ready;
}

static void md1_disarm_wake(void *data)
{
	struct mt6761_md1_resources *res = data;
	int i;

	for (i = 0; i < MD1_IRQ_COUNT; i++)
		disable_irq_wake(res->irq[i]);
}

/* The lines are disabled while the modem is off, so it cannot wake anything then. */
static int md1_arm_wake(struct mt6761_md1_resources *res)
{
	int i, ret;

	ret = devm_device_init_wakeup(res->dev);
	if (ret)
		return ret;
	for (i = 0; i < MD1_IRQ_COUNT; i++) {
		ret = enable_irq_wake(res->irq[i]);
		if (ret) {
			while (i--)
				disable_irq_wake(res->irq[i]);
			return ret;
		}
	}
	return devm_add_action_or_reset(res->dev, md1_disarm_wake, res);
}

int mt6761_md1_hif_bind(struct mt6761_md1_hif *h, struct mt6761_md1_resources *res,
			const struct mt6761_md1_hif_ops *ops, void *data)
{
	static const irq_handler_t handlers[MD1_IRQ_COUNT] = {
		[MD1_IRQ_CLDMA] = md1_hif_irq,
		[MD1_IRQ_CCIF0] = md1_hif_irq,
		[MD1_IRQ_CCIF1] = md1_hif_irq,
		[MD1_IRQ_WDT] = md1_hif_irq,
	};
	int ret;

	if (!h || h->res || !res || !res->dev || !ops || !ops->packet || !ops->ccif ||
	    !ops->fault || !ops->flush || !ops->power_budget)
		return -EINVAL;
	mutex_init(&h->lock);
	ret = mt6761_md1_request_irqs(res, handlers, h);
	if (!ret)
		ret = md1_arm_wake(res);
	if (ret)
		return ret;
	h->res = res;
	h->ops = ops;
	h->data = data;
	return 0;
}

int mt6761_md1_hif_tx(struct mt6761_md1_hif *h, u32 q, u32 netif, bool uid_mark,
		      const u8 *payload, u32 bytes)
{
	struct mt6761_cldma_seg seg;
	struct md1_ring *r;
	struct md1_slot *s;
	dma_addr_t bd;
	u32 index;
	int ret;

	if (q >= MT6761_CLDMA_TX_QUEUES || netif > 31 || !payload || !bytes ||
	    bytes > MT6761_CLDMA_TX_BYTES)
		return -EINVAL;
	mutex_lock(&h->lock);
	if (!h->running || !(h->enabled & BIT(MD1_IRQ_CLDMA))) {
		ret = -ESHUTDOWN;
		goto out;
	}
	r = &h->dma->tx[q];
	index = r->q.put;
	s = &h->dma->up[q][index];
	ret = md1_map(h->res->dev, s, payload, bytes);
	if (ret)
		goto out;
	seg.dma = s->dma;
	seg.bytes = bytes;
	bd = r->bd_base + index * sizeof(*r->bd);
	ret = mt6761_cldma_tx(&r->q, &r->bd[index], bd, &seg, 1, netif, uid_mark);
	if (ret) {
		md1_unmap(h->res->dev, s, false);
		goto out;
	}
	ret = mt6761_cldma_kick(&h->res->cldma, false, q);
	if (ret)
		md1_hif_fault(h, MD1_IRQ_CLDMA, ret);
out:
	mutex_unlock(&h->lock);
	return ret;
}
