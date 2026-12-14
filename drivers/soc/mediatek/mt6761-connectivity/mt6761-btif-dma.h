/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2019 MediaTek Inc.
 * F21 4.19 reference 032680ae0e12609682d8338738559392d79cbb1b.
 * Adapted from drivers/misc/mediatek/btif/common/{btif_dma_plat.c,
 * plat_inc/btif_dma_priv.h,mtk_btif.c}.
 */
#ifndef MT6761_BTIF_DMA_H
#define MT6761_BTIF_DMA_H

#ifdef __KERNEL__
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#endif

#define BTIF_VFF_FLAG		0x00
#define BTIF_VFF_IER		0x04
#define BTIF_VFF_EN		0x08
#define BTIF_VFF_RST		0x0c
#define BTIF_VFF_STOP		0x10
#define BTIF_VFF_FLUSH		0x14
#define BTIF_VFF_ADDR		0x1c
#define BTIF_VFF_LEN		0x24
#define BTIF_VFF_THRESHOLD	0x28
#define BTIF_VFF_WPT		0x2c
#define BTIF_VFF_RPT		0x30
#define BTIF_VFF_INTERNAL	0x38
#define BTIF_VFF_VALID		0x3c
#define BTIF_VFF_LEFT		0x40
#define BTIF_VFF_ADDR_H		0x54
#define BTIF_VFF_BYTES		8192U
#define BTIF_VFF_WRAP		BIT(16)
#define BTIF_VFF_INDEX		0xffffU
#define BTIF_VFF_TX_IRQ		BIT(0)
#define BTIF_VFF_RX_IRQ		(BIT(0) | BIT(1))
#define BTIF_VFF_FLUSH_LIMIT	512

/*
 * One zero-initialized channel per AP DMA window. The owner allocates one
 * coherent ring per channel with the device DMA mask, holds clocks and
 * serializes IRQ/data operations. Start/stop in process context with IRQs
 * synchronized and the BTIF peripheral disconnected from this channel.
 * A failed stop retains ownership: keep the mapping and clocks until idle.
 */
struct mt6761_btif_dma {
	void __iomem *base;
	u8 *ring;
	u32 cursor;	/* TX owns WPT, RX owns RPT */
	unsigned int flushes;
	bool tx;
	bool active;
};

static inline void mt6761_vff_write(struct mt6761_btif_dma *dma, u32 reg, u32 value)
{
	writel(value, dma->base + reg);
	/* Preserve the BSP synchronous control and cursor writes. */
	mb();
}

static inline void mt6761_vff_update(struct mt6761_btif_dma *dma, u32 reg,
				      u32 mask, bool set)
{
	u32 old = readl(dma->base + reg);

	mt6761_vff_write(dma, reg, set ? old | mask : old & ~mask);
}

static inline void mt6761_vff_irq_enable(struct mt6761_btif_dma *dma, bool enable)
{
	mt6761_vff_update(dma, BTIF_VFF_IER,
			   dma->tx ? BTIF_VFF_TX_IRQ : BTIF_VFF_RX_IRQ, enable);
}

static inline void mt6761_vff_ack(struct mt6761_btif_dma *dma)
{
	/* TX clears on zero, RX threshold and done clear on one. */
	if (dma->tx)
		mt6761_vff_update(dma, BTIF_VFF_FLAG, BTIF_VFF_TX_IRQ, false);
	else
		mt6761_vff_write(dma, BTIF_VFF_FLAG, BTIF_VFF_RX_IRQ);
}

static inline int mt6761_btif_dma_start(struct mt6761_btif_dma *dma,
					 void __iomem *base, u8 *ring,
					 dma_addr_t addr, size_t bytes, bool tx)
{
	u32 val;
	int ret;

	if (!dma || !base || !ring || bytes != BTIF_VFF_BYTES || (addr & 7) ||
	    addr > (dma_addr_t)~0 - (BTIF_VFF_BYTES - 1))
		return -EINVAL;
	if (dma->base)
		return -EBUSY;
	dma->base = base;
	dma->tx = tx;
	dma->active = false;
	mt6761_vff_update(dma, BTIF_VFF_RST, BIT(0), true);
	ret = readl_poll_timeout(base + BTIF_VFF_EN, val, !(val & BIT(0)), 100, 1000);
	if (ret) {
		mt6761_vff_update(dma, BTIF_VFF_RST, BIT(1), true);
		mt6761_vff_update(dma, BTIF_VFF_RST, BIT(1), false);
		ret = readl_poll_timeout(base + BTIF_VFF_EN, val, !(val & BIT(0)), 100, 1000);
		if (ret)
			return ret;
	}

	dma->ring = ring;
	dma->cursor = 0;
	dma->flushes = 0;
	mt6761_vff_write(dma, BTIF_VFF_ADDR, lower_32_bits(addr));
	mt6761_vff_write(dma, BTIF_VFF_ADDR_H, upper_32_bits(addr));
	mt6761_vff_write(dma, BTIF_VFF_LEN, BTIF_VFF_BYTES);
	/* Reset is the only time software may write the peer's cursor. */
	mt6761_vff_write(dma, BTIF_VFF_WPT, 0);
	mt6761_vff_write(dma, BTIF_VFF_RPT, 0);
	mt6761_vff_write(dma, BTIF_VFF_THRESHOLD, tx ? BTIF_VFF_BYTES - 7 : 1);
	mt6761_vff_ack(dma);
	mt6761_vff_irq_enable(dma, !tx);
	mt6761_vff_update(dma, BTIF_VFF_EN, BIT(0), true);
	dma->active = true;
	return 0;
}

static inline int mt6761_btif_dma_stop(struct mt6761_btif_dma *dma)
{
	u32 val;
	int ret;

	if (!dma || !dma->base)
		return -EINVAL;
	dma->active = false;
	mt6761_vff_irq_enable(dma, false);
	mt6761_vff_update(dma, BTIF_VFF_STOP, BIT(0), true);
	ret = readl_poll_timeout(dma->base + BTIF_VFF_STOP, val, !(val & BIT(0)), 10, 10000);
	if (ret)
		return ret;
	ret = readl_poll_timeout(dma->base + BTIF_VFF_EN, val, !(val & BIT(0)), 10, 10000);
	if (ret)
		return ret;
	mt6761_vff_ack(dma);
	dma->base = NULL;
	dma->ring = NULL;
	return 0;
}

static inline int mt6761_vff_used(u32 wpt, u32 rpt)
{
	u32 w = wpt & BTIF_VFF_INDEX;
	u32 r = rpt & BTIF_VFF_INDEX;

	if (((wpt | rpt) & ~(BTIF_VFF_WRAP | BTIF_VFF_INDEX)) ||
	    w >= BTIF_VFF_BYTES || r >= BTIF_VFF_BYTES)
		return -EIO;
	if ((wpt ^ rpt) & BTIF_VFF_WRAP)
		return w <= r ? (int)(BTIF_VFF_BYTES - r + w) : -EIO;
	return w >= r ? (int)(w - r) : -EIO;
}

/* One owner is stationary while the peer may progress. */
static inline int mt6761_vff_snapshot(struct mt6761_btif_dma *dma)
{
	u32 rpt = readl(dma->base + BTIF_VFF_RPT);
	u32 wpt = readl(dma->base + BTIF_VFF_WPT);

	if ((dma->tx ? wpt : rpt) != dma->cursor ||
	    readl(dma->base + BTIF_VFF_LEN) != BTIF_VFF_BYTES)
		return -EIO;
	return mt6761_vff_used(wpt, rpt);
}

/* Caller bounds count by space/data and validates the cursor first. */
static inline void mt6761_vff_advance(struct mt6761_btif_dma *dma, u32 count)
{
	u32 index = (dma->cursor & BTIF_VFF_INDEX) + count;
	u32 wrap = dma->cursor & BTIF_VFF_WRAP;

	if (index >= BTIF_VFF_BYTES) {
		index -= BTIF_VFF_BYTES;
		wrap ^= BTIF_VFF_WRAP;
	}
	dma->cursor = index | wrap;
	mt6761_vff_write(dma, dma->tx ? BTIF_VFF_WPT : BTIF_VFF_RPT, dma->cursor);
}

static inline void mt6761_vff_flush_tail(struct mt6761_btif_dma *dma)
{
	if (!(readl(dma->base + BTIF_VFF_STOP) & BIT(0)) &&
	    !(readl(dma->base + BTIF_VFF_FLUSH) & BIT(0)))
		mt6761_vff_update(dma, BTIF_VFF_FLUSH, BIT(0), true);
}

/* Return bytes published. Retain the unsent suffix on short or busy writes. */
static inline int mt6761_btif_dma_tx(struct mt6761_btif_dma *dma,
				     const u8 *src, u32 len)
{
	u32 left, offset, tail, count, valid;
	int used;

	if (!dma || !dma->active || !dma->tx || !src || !len)
		return -EINVAL;
	if ((readl(dma->base + BTIF_VFF_FLUSH) | readl(dma->base + BTIF_VFF_STOP)) & BIT(0))
		return -EAGAIN;
	used = mt6761_vff_snapshot(dma);
	if (used < 0)
		return used;
	left = readl(dma->base + BTIF_VFF_LEFT);
	if (left > BTIF_VFF_BYTES)
		return -EIO;
	count = min(len, min(left, BTIF_VFF_BYTES - (u32)used));
	if (!count)
		return 0;
	mt6761_vff_irq_enable(dma, false);
	offset = dma->cursor & BTIF_VFF_INDEX;
	tail = min(count, BTIF_VFF_BYTES - offset);
	memcpy(dma->ring + offset, src, tail);
	if (count > tail)
		memcpy(dma->ring, src + tail, count - tail);
	/* Make coherent data visible before re-enabling TX and publishing WPT. */
	dma_wmb();
	mt6761_vff_update(dma, BTIF_VFF_EN, BIT(0), true);
	mt6761_vff_advance(dma, count);
	valid = readl(dma->base + BTIF_VFF_VALID);
	if (valid && valid < 8)
		mt6761_vff_flush_tail(dma);
	mt6761_vff_irq_enable(dma, true);
	return count;
}

static inline int mt6761_btif_dma_tx_irq(struct mt6761_btif_dma *dma)
{
	u32 valid, left;
	int ret = 0;

	if (!dma || !dma->active || !dma->tx)
		return -EINVAL;
	valid = readl(dma->base + BTIF_VFF_VALID);
	left = readl(dma->base + BTIF_VFF_LEFT);
	if (valid > BTIF_VFF_BYTES || left > BTIF_VFF_BYTES)
		ret = -EIO;
	else if (valid && valid < 8) {
		mt6761_vff_flush_tail(dma);
		if (++dma->flushes < BTIF_VFF_FLUSH_LIMIT)
			return 0;
		ret = -ETIMEDOUT;
	} else if (left != BTIF_VFF_BYTES) {
		return -EAGAIN;
	}
	dma->flushes = 0;
	mt6761_vff_ack(dma);
	mt6761_vff_irq_enable(dma, false);
	return ret;
}

static inline bool mt6761_btif_dma_tx_idle(struct mt6761_btif_dma *dma)
{
	return dma && dma->active && dma->tx && !mt6761_vff_snapshot(dma) &&
	       !readl(dma->base + BTIF_VFF_VALID) &&
	       !readl(dma->base + BTIF_VFF_INTERNAL) &&
	       !(readl(dma->base + BTIF_VFF_FLAG) & BTIF_VFF_TX_IRQ) &&
	       !(readl(dma->base + BTIF_VFF_FLUSH) & BIT(0));
}

/*
 * Copy at most one producer snapshot. If the destination fills, drain
 * again before sleeping. Defer parsing until after dropping the IRQ lock.
 */
static inline int mt6761_btif_dma_rx(struct mt6761_btif_dma *dma, u8 *dst, u32 size)
{
	u32 offset, tail, count;
	int used;

	if (!dma || !dma->active || dma->tx || !dst || !size)
		return -EINVAL;
	mt6761_vff_irq_enable(dma, false);
	mt6761_vff_ack(dma);
	used = mt6761_vff_snapshot(dma);
	if (used < 0)
		return used; /* Keep interrupts masked until channel recovery. */
	count = min_t(u32, size, used);
	if (count) {
		offset = dma->cursor & BTIF_VFF_INDEX;
		tail = min(count, BTIF_VFF_BYTES - offset);
		/* Observe device data after its WPT, release only copied bytes. */
		dma_rmb();
		memcpy(dst, dma->ring + offset, tail);
		if (count > tail)
			memcpy(dst + tail, dma->ring, count - tail);
		/* Finish CPU reads before the device can reuse these slots. */
		mb();
		mt6761_vff_advance(dma, count);
	}
	mt6761_vff_irq_enable(dma, true);
	return count;
}

#endif
