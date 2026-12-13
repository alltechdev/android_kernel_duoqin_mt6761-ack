// SPDX-License-Identifier: GPL-2.0-only
/* MT6761 role-specific MUSB FIFO management. Copyright (C) 2026 alltechdev */
#include "musb_core.h"
#include "mt6761-fifo.h"
#include "mt6761-host-plan.h"

enum mt6761_buffer_policy {
	F21_SINGLE,
	F21_DOUBLE,
	F21_DOUBLE_UNLESS_SAVING,
};

int mt6761_fifo_init(struct musb *musb)
{
	if (musb->f21_fifo)
		return -EBUSY;
	musb->f21_fifo = devm_kzalloc(musb->controller, sizeof(*musb->f21_fifo),
				      GFP_KERNEL);
	return musb->f21_fifo ? 0 : -ENOMEM;
}

/* Discovery or reinitialization after all owners drain. EP0 is fixed.
 * The sum of gadget endpoint capabilities exceeds physical FIFO RAM.
 */
int mt6761_fifo_configure(struct musb *musb)
{
	int ep;

	if (!musb->f21_fifo || !musb->dyn_fifo ||
	    musb->config->num_eps <= MT6761_FIFO_EPS)
		return -EINVAL;
	if (musb->f21_fifo->used)
		return -EBUSY;
	musb->bulk_ep = &musb->endpoints[1];
	musb->nr_endpoints = MT6761_FIFO_EPS + 1;
	musb->epmask = GENMASK(MT6761_FIFO_EPS, 0);
	for (ep = 1; ep <= MT6761_FIFO_EPS; ep++) {
		struct musb_hw_ep *hw = &musb->endpoints[ep];

		hw->is_shared_fifo = false;
		hw->max_packet_sz_tx = 512;
		hw->max_packet_sz_rx = 512;
		hw->tx_double_buffered = false;
		hw->rx_double_buffered = false;
	}
	return 0;
}

/* Copy a policy byte at descriptor selection. No function pointer retained. */
void mt6761_fifo_function(struct musb *musb, u8 address, const char *name)
{
	struct mt6761_fifo *fifo = musb->f21_fifo;
	u8 ep = address & USB_ENDPOINT_NUMBER_MASK;
	bool tx = address & USB_DIR_IN;
	u8 policy = F21_SINGLE;

	if (!fifo || !ep || ep > MT6761_FIFO_EPS)
		return;
	if (name && (!strcmp(name, "adb") || (!tx && !strcmp(name, "acm"))))
		policy = F21_DOUBLE_UNLESS_SAVING;
	else if (name && (!strcmp(name, "mtp") || !strcmp(name, "rndis") ||
			  !strcmp(name, "Mass Storage Function") ||
			  !strcmp(name, "rawbulk-modem") || !strcmp(name, "acm")))
		policy = F21_DOUBLE;
	WRITE_ONCE(fifo->function[ep - 1][tx], policy);
}

int mt6761_fifo_set_role(struct musb *musb, bool host)
{
	struct mt6761_fifo *fifo = musb->f21_fifo;

	lockdep_assert_held(&musb->lock);
	if (!fifo)
		return -ENODEV;
	if (fifo->host == host)
		return 0;
	if (fifo->used)
		return -EBUSY;
	fifo->host = host;
	return 0;
}

static int claim(struct musb *musb, u8 epnum, bool tx, bool host,
		 unsigned int bytes, bool pair)
{
	struct mt6761_fifo *fifo = musb->f21_fifo;
	struct mt6761_fifo_region *region;
	struct musb_hw_ep *hw;
	void __iomem *base = musb->mregs;
	u8 index;
	int ret;

	lockdep_assert_held(&musb->lock);
	if (!fifo || fifo->host != host)
		return -ESHUTDOWN;
	if (!epnum || epnum > MT6761_FIFO_EPS)
		return -EINVAL;
	region = &fifo->region[epnum - 1][tx];
	if (region->mask)
		return -EBUSY;
	ret = mt6761_fifo_plan(fifo->used, host, bytes, pair, region);
	if (ret)
		return ret;

	fifo->used |= region->mask;
	hw = &musb->endpoints[epnum];
	index = musb_readb(base, MUSB_INDEX);
	musb_writeb(base, MUSB_INDEX, epnum);
	if (tx) {
		musb_writeb(base, MUSB_TXFIFOSZ, region->size_code);
		musb_writew(base, MUSB_TXFIFOADD, region->addr8);
		hw->tx_double_buffered = !!(region->size_code & MUSB_FIFOSZ_DPB);
	} else {
		musb_writeb(base, MUSB_RXFIFOSZ, region->size_code);
		musb_writew(base, MUSB_RXFIFOADD, region->addr8);
		hw->rx_double_buffered = !!(region->size_code & MUSB_FIFOSZ_DPB);
	}
	musb_writeb(base, MUSB_INDEX, index);
	return 0;
}

static void mt6761_fifo_release_region(struct musb *musb, u8 epnum, bool tx, bool host)
{
	struct mt6761_fifo *fifo = musb->f21_fifo;
	struct mt6761_fifo_region *region;

	lockdep_assert_held(&musb->lock);
	if (!fifo || fifo->host != host || !epnum || epnum > MT6761_FIFO_EPS)
		return;
	region = &fifo->region[epnum - 1][tx];
	fifo->used &= ~region->mask;
	*region = (struct mt6761_fifo_region){};
	if (tx)
		musb->endpoints[epnum].tx_double_buffered = false;
	else
		musb->endpoints[epnum].rx_double_buffered = false;
}

int mt6761_fifo_gadget_enable(struct musb *musb, u8 epnum, bool tx, u8 type)
{
	struct mt6761_fifo *fifo = musb->f21_fifo;
	bool pair = false;
	u8 policy;

	lockdep_assert_held(&musb->lock);
	if (!fifo || !epnum || epnum > MT6761_FIFO_EPS ||
	    type == USB_ENDPOINT_XFER_CONTROL || type > USB_ENDPOINT_XFER_INT)
		return -EINVAL;
	policy = READ_ONCE(fifo->function[epnum - 1][tx]);
	if ((epnum <= 4 || epnum == 8) &&
	    (type == USB_ENDPOINT_XFER_BULK || type == USB_ENDPOINT_XFER_ISOC))
		pair = policy == F21_DOUBLE ||
		       (policy == F21_DOUBLE_UNLESS_SAVING && !fifo->saving);
	return claim(musb, epnum, tx, false, 512, pair);
}

void mt6761_fifo_gadget_disable(struct musb *musb, u8 epnum, bool tx)
{
	mt6761_fifo_release_region(musb, epnum, tx, false);
}

int mt6761_fifo_host_enable(struct musb *musb, u8 epnum, bool tx,
			    unsigned int maxpacket, u8 mult, u8 type)
{
	unsigned int bytes;

	lockdep_assert_held(&musb->lock);
	if (!maxpacket || maxpacket > 1024 || mult > 3 ||
	    type == USB_ENDPOINT_XFER_CONTROL || type > USB_ENDPOINT_XFER_INT)
		return -EINVAL;
	bytes = maxpacket * (mult ? mult : 1);
	return claim(musb, epnum, tx, true, bytes, bytes <= 512 &&
		     type == USB_ENDPOINT_XFER_BULK && musb->f21_fifo &&
		     musb->f21_fifo->host_bulk_reserve);
}

void mt6761_fifo_host_disable(struct musb *musb, u8 epnum, bool tx)
{
	mt6761_fifo_release_region(musb, epnum, tx, true);
}

/* Called under the controller lock before publishing the queue head.
 * EP0 keeps its fixed FIFO. Each data endpoint has independent RX/TX
 * queue heads and a dynamically sized region within shared SRAM.
 */
int mt6761_host_reserve(struct musb *m, struct musb_qh *qh, bool receive)
{
	unsigned int busy = 0;
	int ep, ret;

	lockdep_assert_held(&m->lock);
	if (!m->f21_fifo || !m->f21_fifo->host || !m->f21_irq_live ||
	    !is_host_active(m) || !m->is_active)
		return -ESHUTDOWN;
	if (m->nr_endpoints != MT6761_FIFO_EPS + 1 ||
	    qh->type == USB_ENDPOINT_XFER_CONTROL || !qh->hb_mult)
		return -EINVAL;
	for (ep = 1; ep <= MT6761_FIFO_EPS; ep++) {
		struct musb_hw_ep *hw = &m->endpoints[ep];

		if (receive ? hw->in_qh : hw->out_qh)
			busy |= 1U << (ep - 1);
	}
	ep = mt6761_host_choose(busy, qh->type == USB_ENDPOINT_XFER_ISOC);
	if (!ep)
		return -ENOSPC;
	ret = mt6761_fifo_host_enable(m, ep, !receive, qh->maxpacket,
				       qh->hb_mult, qh->type);
	return ret ? ret : ep;
}
