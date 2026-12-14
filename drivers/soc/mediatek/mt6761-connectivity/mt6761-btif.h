/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2019 MediaTek Inc.
 * Reference commit 032680ae0e12609682d8338738559392d79cbb1b.
 * Adapted from the F21 4.19 drivers/misc/mediatek/btif/common/
 * btif_plat.c, plat_inc/btif_priv.h and plat_inc/plat_common.h.
 */
#ifndef MT6761_BTIF_H
#define MT6761_BTIF_H

#ifdef __KERNEL__
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kfifo.h>
#endif

#define MT6761_BTIF_DATA	0x00
#define MT6761_BTIF_IER		0x04
#define MT6761_BTIF_IIR		0x08
#define MT6761_BTIF_FIFOCTRL	0x08
#define MT6761_BTIF_FAKELCR	0x0c
#define MT6761_BTIF_LSR		0x14
#define MT6761_BTIF_DMA_EN	0x4c
#define MT6761_BTIF_TRI_LVL	0x60
#define MT6761_BTIF_WAK		0x64
#define MT6761_BTIF_HANDSHAKE	0x6c

#define MT6761_BTIF_IER_RX	BIT(0)
#define MT6761_BTIF_IER_TX	BIT(1)
#define MT6761_BTIF_IIR_NONE	BIT(0)
#define MT6761_BTIF_IIR_TX	BIT(1)
#define MT6761_BTIF_IIR_RX	(BIT(2) | BIT(6)) /* RX or timeout */
#define MT6761_BTIF_CLEAR_RX	BIT(1)
#define MT6761_BTIF_CLEAR_TX	BIT(2)
#define MT6761_BTIF_LSR_DR	BIT(0)
#define MT6761_BTIF_LSR_THRE	BIT(5)
#define MT6761_BTIF_LSR_TEMT	BIT(6)
#define MT6761_BTIF_DMA_RX	BIT(0)
#define MT6761_BTIF_DMA_TX	BIT(1)
#define MT6761_BTIF_AUTORST	BIT(2)
#define MT6761_BTIF_TX_DEPTH	16
#define MT6761_BTIF_TX_TRIGGER	8
#define MT6761_BTIF_RX_TRIGGER	1

/*
 * PIO path only. The BSP subsequently selects AP DMA for both directions.
 * The platform driver must keep CONN and the BTIF clock on, serialize FIFO
 * and IER access under the same IRQ-safe lock and defer STP/WMT callbacks
 * until after unlocking. Never run this handler alongside active AP DMA.
 */
struct mt6761_btif {
	void __iomem *base;
	DECLARE_KFIFO(tx, u8, 4096);
};

struct mt6761_btif_batch {
	u8 rx[256];
	unsigned int received;
	unsigned int sent;
	bool rx_pending;
};

static inline void mt6761_btif_write(struct mt6761_btif *bt, u32 reg, u32 value)
{
	writel(value, bt->base + reg);
	/* Keep the BSP ordering between successive FIFO reset pulses. */
	mb();
}

static inline void mt6761_btif_update(struct mt6761_btif *bt, u32 reg,
				       u32 mask, bool set)
{
	u32 value = readl(bt->base + reg);

	mt6761_btif_write(bt, reg, set ? value | mask : value & ~mask);
}

/* Initialize only with producers stopped and the hardware IRQ masked. */
static inline void mt6761_btif_init_pio(struct mt6761_btif *bt, void __iomem *base)
{
	bt->base = base;
	INIT_KFIFO(bt->tx);
	mt6761_btif_write(bt, MT6761_BTIF_FAKELCR, 0);
	mt6761_btif_update(bt, MT6761_BTIF_HANDSHAKE, BIT(0), true);

	/* A read of FIFOCTRL returns IIR. Never echo pending interrupts. */
	mt6761_btif_write(bt, MT6761_BTIF_FIFOCTRL, MT6761_BTIF_CLEAR_RX);
	mt6761_btif_write(bt, MT6761_BTIF_FIFOCTRL, 0);
	mt6761_btif_write(bt, MT6761_BTIF_FIFOCTRL, MT6761_BTIF_CLEAR_TX);
	mt6761_btif_write(bt, MT6761_BTIF_FIFOCTRL, 0);
	mt6761_btif_write(bt, MT6761_BTIF_TRI_LVL,
			   (MT6761_BTIF_RX_TRIGGER << 4) | MT6761_BTIF_TX_TRIGGER);
	mt6761_btif_update(bt, MT6761_BTIF_DMA_EN, MT6761_BTIF_DMA_TX, false);
	mt6761_btif_update(bt, MT6761_BTIF_DMA_EN, MT6761_BTIF_DMA_RX, false);
	mt6761_btif_update(bt, MT6761_BTIF_DMA_EN, MT6761_BTIF_AUTORST, true);
	mt6761_btif_update(bt, MT6761_BTIF_IER, MT6761_BTIF_IER_TX, false);
	mt6761_btif_update(bt, MT6761_BTIF_IER, MT6761_BTIF_IER_RX, true);
}

/* Process context only. Serialize against shutdown without a spinlock. */
static inline void mt6761_btif_wake(struct mt6761_btif *bt)
{
	mt6761_btif_write(bt, MT6761_BTIF_WAK, 0);
	usleep_range(128, 160);
	mt6761_btif_write(bt, MT6761_BTIF_WAK, BIT(0));
}

/* The caller retains any suffix that did not fit in the software FIFO. */
static inline int mt6761_btif_enqueue(struct mt6761_btif *bt, const u8 *data,
				      unsigned int len)
{
	unsigned int queued;

	if (!data || !len)
		return -EINVAL;
	queued = kfifo_in(&bt->tx, data, len);
	if (queued) {
		/* Publish the software queue before unmasking TX. */
		mb();
		mt6761_btif_update(bt, MT6761_BTIF_IER, MT6761_BTIF_IER_TX, true);
	}
	return queued;
}

static inline unsigned int mt6761_btif_tx_irq(struct mt6761_btif *bt)
{
	u32 status = readl(bt->base + MT6761_BTIF_LSR);
	u8 bytes[MT6761_BTIF_TX_DEPTH];
	unsigned int room, count, i;

	if (status & MT6761_BTIF_LSR_TEMT)
		room = MT6761_BTIF_TX_DEPTH;
	else if (status & MT6761_BTIF_LSR_THRE)
		room = MT6761_BTIF_TX_DEPTH - MT6761_BTIF_TX_TRIGGER;
	else
		return 0;

	count = kfifo_out(&bt->tx, bytes, room);
	for (i = 0; i < count; i++) {
		writeb(bytes[i], bt->base + MT6761_BTIF_DATA);
		/* Match the BSP synchronous byte writes to THR. */
		mb();
	}
	if (kfifo_is_empty(&bt->tx))
		mt6761_btif_update(bt, MT6761_BTIF_IER, MT6761_BTIF_IER_TX, false);
	return count;
}

/*
 * SPI 56 is level triggered. Limit work to one RX batch per invocation
 * even if IIR stays asserted. Return the full batch before accepting more.
 */
static inline bool mt6761_btif_irq(struct mt6761_btif *bt, struct mt6761_btif_batch *batch)
{
	u32 iir = readl(bt->base + MT6761_BTIF_IIR);

	batch->received = 0;
	batch->sent = 0;
	batch->rx_pending = false;
	while (!(iir & MT6761_BTIF_IIR_NONE) && (iir & MT6761_BTIF_IIR_RX)) {
		if (batch->received == sizeof(batch->rx)) {
			batch->rx_pending = true;
			return true;
		}
		batch->rx[batch->received++] = readb(bt->base + MT6761_BTIF_DATA);
		iir = readl(bt->base + MT6761_BTIF_IIR);
	}
	if (!(iir & MT6761_BTIF_IIR_NONE) && (iir & MT6761_BTIF_IIR_TX)) {
		batch->sent = mt6761_btif_tx_irq(bt);
		return true;
	}
	return batch->received != 0;
}

static inline bool mt6761_btif_idle(struct mt6761_btif *bt)
{
	u32 status = readl(bt->base + MT6761_BTIF_LSR);

	return (status & MT6761_BTIF_LSR_TEMT) && !(status & MT6761_BTIF_LSR_DR) &&
	       !(readl(bt->base + MT6761_BTIF_IER) & MT6761_BTIF_IER_TX) &&
	       kfifo_is_empty(&bt->tx);
}

#endif
