// SPDX-License-Identifier: GPL-2.0-only
/*
 * F21 MT6761 MUSB high-speed DMA, shared level-one interrupt.
 * Derived from drivers/misc/mediatek/usb20/musbhsdma.{c,h} and
 * drivers/usb/musb/musbhsdma.c in the Android Common Kernel.
 * Copyright 2005 Mentor Graphics Corporation
 * Copyright (C) 2005-2007 by Texas Instruments
 * Copyright (C) 2017-2018 MediaTek Inc.
 * Copyright (C) 2026 alltechdev
 */
#include "mt6761-hsdma.h"
#include "mt6761-hsdma-format.h"

#define HSDMA_MASK	GENMASK(7, 1)
#define HSDMA_MASK_SET	24
#define HSDMA_MASK_CLR	16

struct mt6761_hsdma_channel {
	struct dma_channel dma;
	struct mt6761_hsdma *engine;
	struct musb_hw_ep *ep;
	dma_addr_t start;
	u64 generation;
	u32 length;
	u16 packet;
	u8 index;
	bool tx;
	bool active;
};

struct mt6761_hsdma {
	struct dma_controller dma;
	void __iomem *base;
	mt6761_hsdma_error_fn error;
	struct mt6761_hsdma_channel channels[MT6761_HSDMA_CHANNELS];
	u8 used;
	bool enabled;
};

static struct mt6761_hsdma *to_engine(struct dma_controller *dma)
{
	return container_of(dma, struct mt6761_hsdma, dma);
}

static u32 reg_offset(struct mt6761_hsdma_channel *ch, u32 reg)
{
	return MUSB_HSDMA_BASE + (ch->index << 4) + reg;
}

static struct dma_channel *channel_alloc(struct dma_controller *dma,
					 struct musb_hw_ep *ep, u8 tx)
{
	struct mt6761_hsdma *engine = to_engine(dma);
	struct mt6761_hsdma_channel *ch;
	u8 index;

	lockdep_assert_held(&dma->musb->lock);
	index = mt6761_hsdma_available(engine->used);
	if (!index || !engine->enabled || !ep->epnum || ep->epnum >= dma->musb->nr_endpoints)
		return NULL;

	/* The caller supplies the physical endpoint after gadget mapping. */
	engine->used |= BIT(index);
	ch = &engine->channels[index];
	ch->engine = engine;
	ch->ep = ep;
	ch->index = index;
	ch->tx = !!tx;
	ch->dma = (struct dma_channel) {
		.private_data = ch,
		.max_len = MT6761_HSDMA_LIMIT,
		.status = MUSB_DMA_STATUS_FREE,
		.desired_mode = ch->tx,
	};
	return &ch->dma;
}

static int channel_program(struct dma_channel *dma, u16 packet, u8 mode,
			   dma_addr_t addr, u32 length)
{
	struct mt6761_hsdma_channel *ch = dma->private_data;
	struct mt6761_hsdma *engine = ch->engine;
	struct mt6761_hsdma_program program;
	void __iomem *base = engine->base;

	lockdep_assert_held(&engine->dma.musb->lock);
	/* Native MUSB interprets any nonzero result as success. */
	if (!engine->enabled || ch->active || dma->status != MUSB_DMA_STATUS_FREE ||
	    !mt6761_hsdma_encode(&program, ch->ep->epnum, ch->tx, packet,
				  mode, addr, length))
		return 0;

	ch->start = addr;
	ch->length = length;
	ch->packet = packet;
	ch->generation++;
	ch->active = true;
	dma->actual_len = 0;
	dma->desired_mode = mode;
	dma->status = MUSB_DMA_STATUS_BUSY;
	/* Discard this channel's stale interrupt before enabling the engine. */
	musb_writeb(base, MUSB_HSDMA_INTR, BIT(ch->index));
	musb_writel(base, reg_offset(ch, MUSB_HSDMA_ADDRESS), program.address);
	musb_writel(base, reg_offset(ch, MUSB_HSDMA_COUNT), program.count);
	musb_writew(base, reg_offset(ch, MUSB_HSDMA_CONTROL), program.control);
	return 1;
}

static bool read_progress(struct mt6761_hsdma_channel *ch)
{
	void __iomem *base = ch->engine->base;
	u32 low, count, actual;

	low = musb_readl(base, reg_offset(ch, MUSB_HSDMA_ADDRESS));
	count = musb_readl(base, reg_offset(ch, MUSB_HSDMA_COUNT));
	if (!mt6761_hsdma_actual(ch->start, ch->length, low, count, &actual))
		return false;
	ch->dma.actual_len = actual;
	return true;
}

static void clear_endpoint(struct mt6761_hsdma_channel *ch, bool send)
{
	struct musb *musb = ch->engine->dma.musb;
	void __iomem *regs = ch->ep->regs;
	u16 csr;

	musb_ep_select(musb->mregs, ch->ep->epnum);
	if (ch->tx) {
		csr = musb_readw(regs, MUSB_TXCSR);
		/* DMAENAB must go low before clearing DMAMODE. */
		csr &= ~(MUSB_TXCSR_AUTOSET | MUSB_TXCSR_DMAENAB);
		musb_writew(regs, MUSB_TXCSR, csr);
		csr &= ~MUSB_TXCSR_DMAMODE;
		if (send)
			csr |= MUSB_TXCSR_TXPKTRDY;
		musb_writew(regs, MUSB_TXCSR, csr);
	} else {
		csr = musb_readw(regs, MUSB_RXCSR);
		csr &= ~(MUSB_RXCSR_AUTOCLEAR | MUSB_RXCSR_DMAENAB |
			 MUSB_RXCSR_DMAMODE);
		musb_writew(regs, MUSB_RXCSR, csr);
	}
}

static int channel_abort(struct dma_channel *dma)
{
	struct mt6761_hsdma_channel *ch = dma->private_data;
	void __iomem *base = ch->engine->base;

	lockdep_assert_held(&ch->engine->dma.musb->lock);
	if (!ch->ep)
		return -EINVAL;

	/* Host error handling can already have changed status to CORE_ABORT. */
	if (ch->active) {
		clear_endpoint(ch, false);
		musb_writew(base, reg_offset(ch, MUSB_HSDMA_CONTROL), 0);
		read_progress(ch);
		musb_writel(base, reg_offset(ch, MUSB_HSDMA_ADDRESS), 0);
		musb_writel(base, reg_offset(ch, MUSB_HSDMA_COUNT), 0);
		musb_writeb(base, MUSB_HSDMA_INTR, BIT(ch->index));
		ch->active = false;
	}
	dma->status = MUSB_DMA_STATUS_FREE;
	return 0;
}

static void channel_release(struct dma_channel *dma)
{
	struct mt6761_hsdma_channel *ch = dma->private_data;
	struct mt6761_hsdma *engine = ch->engine;

	lockdep_assert_held(&engine->dma.musb->lock);
	if (WARN_ON_ONCE(!ch->ep))
		return;
	channel_abort(dma);
	musb_writew(engine->base, reg_offset(ch, MUSB_HSDMA_CONTROL), 0);
	engine->used &= ~BIT(ch->index);
	ch->ep = NULL;
	dma->actual_len = 0;
	dma->status = MUSB_DMA_STATUS_UNKNOWN;
}

static void channel_done(struct mt6761_hsdma_channel *ch)
{
	struct mt6761_hsdma *engine = ch->engine;
	struct musb *musb = engine->dma.musb;
	u16 csr = musb_readw(engine->base, reg_offset(ch, MUSB_HSDMA_CONTROL));

	if ((csr & MT6761_HSDMA_BUS_ERROR) || !read_progress(ch)) {
		channel_abort(&ch->dma);
		ch->dma.status = MUSB_DMA_STATUS_BUS_ABORT;
		engine->error(musb, &ch->dma, ch->ep->epnum, ch->tx, -EIO);
		return;
	}
	ch->active = false;
	ch->dma.status = MUSB_DMA_STATUS_FREE;
	if (is_host_active(musb) && ch->tx &&
	    (!ch->dma.desired_mode || ch->dma.actual_len % ch->packet)) {
		/* The ensuing endpoint IRQ completes the final short packet. */
		clear_endpoint(ch, true);
		return;
	}
	musb_dma_completion(musb, ch->ep->epnum, ch->tx);
}

irqreturn_t mt6761_hsdma_irq(struct dma_controller *dma)
{
	struct mt6761_hsdma *engine = to_engine(dma);
	u64 pending[MT6761_HSDMA_CHANNELS];
	struct mt6761_hsdma_channel *ch;
	u8 status, i, ready = 0;

	lockdep_assert_held(&dma->musb->lock);
	if (!engine->enabled)
		return IRQ_NONE;
	status = musb_readb(engine->base, MUSB_HSDMA_INTR) & HSDMA_MASK;
	mb();
	musb_writeb(engine->base, MUSB_HSDMA_INTR, status);
	for (i = MT6761_HSDMA_FIRST; i < MT6761_HSDMA_CHANNELS; ++i) {
		ch = &engine->channels[i];
		if (!ch->active)
			continue;
		if (status ? !(status & BIT(i)) :
		    (musb_readl(engine->base, reg_offset(ch, MUSB_HSDMA_COUNT)) &
		     MT6761_HSDMA_COUNT_MASK))
			continue;
		ready |= BIT(i);
		pending[i] = ch->generation;
	}
	/* A giveback can drop the lock and cancel or reuse a later channel. */
	for (i = MT6761_HSDMA_FIRST; i < MT6761_HSDMA_CHANNELS; ++i) {
		ch = &engine->channels[i];
		if ((ready & BIT(i)) && ch->active && pending[i] == ch->generation)
			channel_done(ch);
	}
	return IRQ_RETVAL(ready || status);
}

void mt6761_hsdma_enable(struct dma_controller *dma)
{
	struct mt6761_hsdma *engine = to_engine(dma);

	lockdep_assert_held(&dma->musb->lock);
	if (engine->enabled)
		return;
	musb_writel(engine->base, MUSB_HSDMA_INTR,
		    HSDMA_MASK | (HSDMA_MASK << HSDMA_MASK_SET));
	engine->enabled = true;
}

void mt6761_hsdma_quiesce(struct dma_controller *dma)
{
	struct mt6761_hsdma *engine = to_engine(dma);
	u8 i;

	lockdep_assert_held(&dma->musb->lock);
	if (!engine->enabled)
		return;
	engine->enabled = false;
	musb_writel(engine->base, MUSB_HSDMA_INTR,
		    HSDMA_MASK | (HSDMA_MASK << HSDMA_MASK_CLR));
	for (i = MT6761_HSDMA_FIRST; i < MT6761_HSDMA_CHANNELS; ++i)
		if (engine->used & BIT(i))
			channel_abort(&engine->channels[i].dma);
}

struct dma_controller *mt6761_hsdma_create(struct musb *musb, void __iomem *base,
					   mt6761_hsdma_error_fn error)
{
	struct mt6761_hsdma *engine;

	if (!error)
		return ERR_PTR(-EINVAL);
	engine = kzalloc(sizeof(*engine), GFP_KERNEL);
	if (!engine)
		return ERR_PTR(-ENOMEM);
	engine->base = base;
	engine->error = error;
	engine->dma = (struct dma_controller) {
		.musb = musb,
		.channel_alloc = channel_alloc,
		.channel_release = channel_release,
		.channel_program = channel_program,
		.channel_abort = channel_abort,
	};
	return &engine->dma;
}

/* Must follow quiesce, owner teardown and synchronize_irq(). */
void mt6761_hsdma_destroy(struct dma_controller *dma)
{
	struct mt6761_hsdma *engine = to_engine(dma);

	if (WARN_ON_ONCE(engine->enabled || engine->used))
		return;
	kfree(engine);
}
