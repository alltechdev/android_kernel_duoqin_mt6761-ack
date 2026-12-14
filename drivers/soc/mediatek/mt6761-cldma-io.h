/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016-2019 MediaTek Inc.
 * Adapted from Xiao Wang's hif/ccci_hif_cldma.c and mt6761/cldma_reg.h
 * in drivers/misc/mediatek/eccci at 032680ae0e12609682d8338738559392d79cbb1b.
 *
 * Caller holds power and serializes MMIO with queue operations and IRQ work.
 * Stop runs in sleepable context with IRQ and workers synchronized. Keep all
 * mappings and descriptors pinned until stop succeeds or hardware is reset.
 */
#ifndef MT6761_CLDMA_IO_H
#define MT6761_CLDMA_IO_H

#ifdef __KERNEL__
#include <linux/io.h>
#include <linux/iopoll.h>
#endif
#include "mt6761-cldma.h"

/* AO at 0x10014000. */
#define CLDMA_AO_TX_BK		0x004
#define CLDMA_AO_TX_HIGH	0x014
#define CLDMA_AO_CFG		0x400
#define CLDMA_AO_RX_BASE	0x404
#define CLDMA_AO_RX_HIGH	0x40c
#define CLDMA_AO_RX_STATUS	0x414
#define CLDMA_AO_MTU		0x418
#define CLDMA_AO_RX_MASK	0x800
#define CLDMA_AO_RX_CLEAR	0x804
#define CLDMA_AO_RX_SET		0x808

/* PDN at 0x1021b000. */
#define CLDMA_PD_TX_BASE	0x000
#define CLDMA_PD_TX_HIGH	0x010
#define CLDMA_PD_TX_STATUS	0x028
#define CLDMA_PD_TX_START	0x030
#define CLDMA_PD_TX_RESUME	0x034
#define CLDMA_PD_TX_STOP	0x038
#define CLDMA_PD_RX_START	0x404
#define CLDMA_PD_RX_RESUME	0x408
#define CLDMA_PD_RX_STOP	0x40c
#define CLDMA_PD_TX_ISR		0x800
#define CLDMA_PD_TX_MASK	0x804
#define CLDMA_PD_TX_CLEAR	0x808
#define CLDMA_PD_TX_SET		0x80c
#define CLDMA_PD_TX_L3_ISR	0x810
#define CLDMA_PD_TX_L3_CLEAR	0x820
#define CLDMA_PD_TX_L3_SET	0x828
#define CLDMA_PD_RX_ISR		0x830
#define CLDMA_PD_RX_L3_ISR	0x838
#define CLDMA_PD_RX_L3_CLEAR	0x848
#define CLDMA_PD_RX_L3_SET	0x850
#define CLDMA_PD_IP_BUSY	0x860

#define CLDMA_ALL_Q		0xfU
#define CLDMA_TX_EVENTS		0xfffU
#define CLDMA_RX_EVENTS		7U
#define CLDMA_RX_WORK		3U

struct mt6761_cldma_io {
	void __iomem *ao;
	void __iomem *pd;
	enum {
		CLDMA_STOPPED,
		CLDMA_RUNNING,
		CLDMA_FAULT,
	} state;
	bool tx_started;
};

struct mt6761_cldma_events {
	u8 tx_done;
	u8 tx_empty;
	u8 tx_error;
	bool rx_done;
	bool rx_empty;
	bool rx_error;
	u32 tx_l3[2];
	u32 rx_l3[2];
};

static inline void mt6761_cldma_cmd(struct mt6761_cldma_io *io, u32 reg, u32 queues)
{
	writel(queues, io->pd + reg);
	readl(io->pd + reg);
}

/* MD6293 keeps SET/CLEAR values. Drop opposite requests before writing. */
static inline void mt6761_cldma_rx_mask(struct mt6761_cldma_io *io, bool mask, u32 bits)
{
	void __iomem *set = io->ao + CLDMA_AO_RX_SET;
	void __iomem *clear = io->ao + CLDMA_AO_RX_CLEAR;
	void __iomem *other = mask ? clear : set;
	void __iomem *target = mask ? set : clear;

	writel(readl(other) & ~bits, other);
	writel(bits, target);
	readl(target);
}

static inline void mt6761_cldma_mask_all(struct mt6761_cldma_io *io)
{
	u32 i;

	writel(~0U, io->pd + CLDMA_PD_TX_SET);
	mt6761_cldma_rx_mask(io, true, ~0U);
	for (i = 0; i < 8; i += 4) {
		writel(~0U, io->pd + CLDMA_PD_TX_L3_SET + i);
		writel(~0U, io->pd + CLDMA_PD_RX_L3_SET + i);
	}
}

static inline void mt6761_cldma_addr(void __iomem *base, u32 low, u32 high, u32 id, u64 dma)
{
	u32 shift = id * 4;
	u32 bits;

	writel((u32)dma, base + low + shift);
	bits = readl(base + high) & ~(0xfU << shift);
	writel(bits | ((u32)(dma >> 32) << shift), base + high);
}

/* Freshly initialized TX rings and fully posted RX ring, all at slot zero. */
static inline int mt6761_cldma_start(struct mt6761_cldma_io *io,
				    const u64 tx[MT6761_CLDMA_TX_QUEUES], u64 rx)
{
	const u32 tx_size = MT6761_CLDMA_TX_DEPTH * sizeof(struct mt6761_cldma_desc);
	const u32 rx_size = MT6761_CLDMA_RX_DEPTH * sizeof(struct mt6761_cldma_desc);
	u32 i, j;

	if (io->state != CLDMA_STOPPED)
		return -EBUSY;
	if (!io->ao || !io->pd || !tx || (rx & 15) ||
	    !mt6761_cldma_range(rx, rx_size))
		return -EINVAL;
	for (i = 0; i < MT6761_CLDMA_TX_QUEUES; i++) {
		if ((tx[i] & 15) || !mt6761_cldma_range(tx[i], tx_size))
			return -EINVAL;
		if (tx[i] < rx + rx_size && rx < tx[i] + tx_size)
			return -EINVAL;
		for (j = 0; j < i; j++)
			if (tx[i] < tx[j] + tx_size && tx[j] < tx[i] + tx_size)
				return -EINVAL;
	}

	if ((readl(io->pd + CLDMA_PD_TX_STATUS) | readl(io->ao + CLDMA_AO_RX_STATUS)) &
	    CLDMA_ALL_Q) {
		io->state = CLDMA_FAULT;
		return -EBUSY;
	}
	writel(MT6761_CLDMA_RX_BYTES, io->ao + CLDMA_AO_MTU);
	writel(readl(io->ao + CLDMA_AO_CFG) | 1, io->ao + CLDMA_AO_CFG);
	if (!(readl(io->ao + CLDMA_AO_CFG) & 1)) {
		io->state = CLDMA_FAULT;
		return -EIO;
	}
	for (i = 0; i < MT6761_CLDMA_TX_QUEUES; i++) {
		mt6761_cldma_addr(io->pd, CLDMA_PD_TX_BASE, CLDMA_PD_TX_HIGH, i, tx[i]);
		mt6761_cldma_addr(io->ao, CLDMA_AO_TX_BK, CLDMA_AO_TX_HIGH, i, tx[i]);
	}
	mt6761_cldma_addr(io->ao, CLDMA_AO_RX_BASE, CLDMA_AO_RX_HIGH, 0, rx);
	io->tx_started = false;
	/* Make all GPDs and queue addresses visible before starting RX. */
	wmb();
	mt6761_cldma_cmd(io, CLDMA_PD_RX_START, CLDMA_ALL_Q);
	writel(CLDMA_TX_EVENTS, io->pd + CLDMA_PD_TX_CLEAR);
	mt6761_cldma_rx_mask(io, false, CLDMA_RX_EVENTS);
	for (i = 0; i < 8; i += 4) {
		writel(~0U, io->pd + CLDMA_PD_TX_L3_CLEAR + i);
		writel(~0U, io->pd + CLDMA_PD_RX_L3_CLEAR + i);
	}
	io->state = CLDMA_RUNNING;
	return 0;
}

/* Call after posting HWO, including after an RX refill or TX empty event. */
static inline int mt6761_cldma_kick(struct mt6761_cldma_io *io, bool rx, u32 id)
{
	if (io->state != CLDMA_RUNNING)
		return -ESHUTDOWN;
	if (id >= (rx ? MT6761_CLDMA_RX_QUEUES : MT6761_CLDMA_TX_QUEUES))
		return -EINVAL;
	/* Publish HWO before reading queue state or ringing the doorbell. */
	mb();
	if (rx) {
		if (!(readl(io->ao + CLDMA_AO_RX_STATUS) & 1))
			mt6761_cldma_cmd(io, CLDMA_PD_RX_RESUME, 1);
	} else if (!io->tx_started) {
		mt6761_cldma_cmd(io, CLDMA_PD_TX_START, CLDMA_ALL_Q);
		io->tx_started = true;
	} else if (!(readl(io->pd + CLDMA_PD_TX_STATUS) & (1U << id))) {
		mt6761_cldma_cmd(io, CLDMA_PD_TX_RESUME, 1U << id);
	}
	return 0;
}

/* Return 1 for work, 0 for no unmasked event, -EIO for a latched fault. */
static inline int mt6761_cldma_irq(struct mt6761_cldma_io *io, struct mt6761_cldma_events *ev)
{
	u32 tx, rx, sparse, i;

	*ev = (struct mt6761_cldma_events){};
	if (io->state != CLDMA_RUNNING)
		return 0;
	tx = readl(io->pd + CLDMA_PD_TX_ISR) & ~readl(io->pd + CLDMA_PD_TX_MASK);
	sparse = readl(io->pd + CLDMA_PD_RX_ISR);
	rx = 0;
	for (i = 0; i < 4; i++)
		rx |= ((sparse >> (8 * i)) & 1) << i;
	rx &= ~readl(io->ao + CLDMA_AO_RX_MASK);
	if (!tx && !rx)
		return 0;
	ev->tx_done = tx & CLDMA_ALL_Q;
	ev->tx_empty = (tx >> 4) & CLDMA_ALL_Q;
	ev->tx_error = (tx >> 8) & CLDMA_ALL_Q;
	ev->rx_done = rx & 1;
	ev->rx_empty = rx & 2;
	ev->rx_error = rx & 4;
	if (ev->tx_error || ev->rx_error || (tx & ~CLDMA_TX_EVENTS) || (rx & ~CLDMA_RX_EVENTS)) {
		io->state = CLDMA_FAULT;
		mt6761_cldma_mask_all(io);
		for (i = 0; i < 2; i++) {
			ev->tx_l3[i] = readl(io->pd + CLDMA_PD_TX_L3_ISR + 4 * i);
			ev->rx_l3[i] = readl(io->pd + CLDMA_PD_RX_L3_ISR + 4 * i);
		}
	}
	if (tx)
		writel(tx, io->pd + CLDMA_PD_TX_ISR);
	if (rx) {
		sparse = 0;
		for (i = 0; i < 4; i++)
			sparse |= ((rx >> i) & 1) << (8 * i);
		writel(sparse, io->pd + CLDMA_PD_RX_ISR);
		writel(readl(io->pd + CLDMA_PD_IP_BUSY), io->pd + CLDMA_PD_IP_BUSY);
	}
	if (io->state == CLDMA_FAULT)
		return -EIO;
	if (ev->tx_done)
		writel(ev->tx_done * 0x11U, io->pd + CLDMA_PD_TX_SET);
	if (rx & CLDMA_RX_WORK)
		mt6761_cldma_rx_mask(io, true, CLDMA_RX_WORK);
	return 1;
}

/* Re-enable paired DONE/EMPTY events after the worker drains its queue. */
static inline int mt6761_cldma_rearm(struct mt6761_cldma_io *io, bool rx, u32 id)
{
	if (io->state != CLDMA_RUNNING)
		return -ESHUTDOWN;
	if (id >= (rx ? MT6761_CLDMA_RX_QUEUES : MT6761_CLDMA_TX_QUEUES))
		return -EINVAL;
	if (rx)
		mt6761_cldma_rx_mask(io, false, CLDMA_RX_WORK);
	else
		writel(0x11U << id, io->pd + CLDMA_PD_TX_CLEAR);
	return 0;
}

/* A timeout latches FAULT and permits only another stop or external reset. */
static inline int mt6761_cldma_stop(struct mt6761_cldma_io *io)
{
	u32 status, i;
	int ret;

	if (io->state == CLDMA_STOPPED)
		return 0;
	io->state = CLDMA_FAULT;
	/* BSP shutdown order after the threaded handlers have been joined. */
	mt6761_cldma_cmd(io, CLDMA_PD_TX_STOP, CLDMA_ALL_Q);
	mt6761_cldma_cmd(io, CLDMA_PD_RX_STOP, CLDMA_ALL_Q);
	writel(~0U, io->pd + CLDMA_PD_TX_ISR);
	writel(~0U, io->pd + CLDMA_PD_RX_ISR);
	for (i = 0; i < 8; i += 4) {
		writel(~0U, io->pd + CLDMA_PD_TX_L3_ISR + i);
		writel(~0U, io->pd + CLDMA_PD_RX_L3_ISR + i);
	}
	readl(io->pd + CLDMA_PD_RX_L3_ISR);
	mt6761_cldma_mask_all(io);
	/* Retain every DMA mapping until both engines report idle. */
	ret = readl_poll_timeout(io->pd + CLDMA_PD_TX_STATUS, status,
				 !(status & CLDMA_ALL_Q), 10, 100000);
	if (ret)
		return ret;
	ret = readl_poll_timeout(io->ao + CLDMA_AO_RX_STATUS, status,
				 !(status & CLDMA_ALL_Q), 10, 100000);
	if (ret)
		return ret;
	io->tx_started = false;
	io->state = CLDMA_STOPPED;
	return 0;
}
#endif
