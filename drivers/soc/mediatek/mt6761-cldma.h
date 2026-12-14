/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016 MediaTek Inc.
 * Derived from Xiao Wang's MD6293 CLDMA driver in F21 Pro Linux 4.19
 * at 032680ae0e12609682d8338738559392d79cbb1b, drivers/misc/mediatek/
 * eccci/hif/ccci_hif_cldma.{c,h}, eccci/inc/ccci_{bm,hif}.h,
 * eccci/port/port_net.c, ccmni/ccmni.{c,h} and include/mt-plat/mtk_ccci_common.h.
 *
 * The caller owns DMA mapping, the queue lock and channel start/stop.
 * Use contiguous coherent GPD storage and a separate coherent BD list per
 * in-flight TX slot. Save mapping metadata by slot before publishing HWO.
 */
#ifndef MT6761_CLDMA_H
#define MT6761_CLDMA_H

#include <linux/errno.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#ifdef __KERNEL__
#include <linux/compiler.h>
#include <asm/barrier.h>
#endif

#define MT6761_CLDMA_TX_QUEUES	4
#define MT6761_CLDMA_RX_QUEUES	1
#define MT6761_CLDMA_TX_DEPTH	256
#define MT6761_CLDMA_RX_DEPTH	512
#define MT6761_CLDMA_RX_BYTES	3584 /* CCCI_MTU + 128 */
#define MT6761_CLDMA_TX_BYTES	1504 /* CCMNI_MTU plus optional md_drt_tag */
#define MT6761_CLDMA_MAX_BDS	18 /* F21 4 KiB pages, linear head + 17 fragments */
#define MT6761_CLDMA_LHIF	4
#define MT6761_CLDMA_HWO	0x01
#define MT6761_CLDMA_BDP	0x02
#define MT6761_CLDMA_IOC	0x80
#define MT6761_CLDMA_EOL	0x01

/* TX GPD and BD pack address MSBs at byte 2, RX GPD at byte 14. */
struct mt6761_cldma_desc {
	u8 flags;
	u8 debug;
	u8 head[2];
	u8 next[4];
	u8 data[4];
	u8 len[2];
	u8 tail[2];
};

struct mt6761_cldma_seg {
	u64 dma;
	u32 bytes;
};

struct mt6761_cldma_queue {
	struct mt6761_cldma_desc *ring;
	u16 depth;
	u16 put;
	u16 done;
	u16 pending;
	bool rx;
};

static inline bool mt6761_cldma_range(u64 dma, u32 bytes)
{
	return bytes && dma <= (1ULL << 36) - bytes;
}

/* Initialize once while the hardware queue is stopped and drained. */
static inline int mt6761_cldma_init(struct mt6761_cldma_queue *q, bool rx, u32 id,
				   struct mt6761_cldma_desc *ring, u64 base, u32 slots)
{
	u32 depth = rx ? MT6761_CLDMA_RX_DEPTH : MT6761_CLDMA_TX_DEPTH;
	u32 i;

	if (!ring || id >= (rx ? MT6761_CLDMA_RX_QUEUES : MT6761_CLDMA_TX_QUEUES) ||
	    slots < depth || (base & 15) || !mt6761_cldma_range(base, depth * sizeof(*ring)))
		return -EINVAL;
	*q = (struct mt6761_cldma_queue){
		.ring = ring, .depth = depth, .rx = rx,
	};
	for (i = 0; i < depth; i++) {
		u64 next = base + ((i + 1) % depth) * sizeof(*ring);

		ring[i] = (struct mt6761_cldma_desc){};
		put_unaligned_le32((u32)next, ring[i].next);
		if (rx)
			ring[i].tail[0] = (next >> 32) << 4;
		else
			ring[i].head[0] = (next >> 32) << 4;
	}
	return 0;
}

static inline void mt6761_cldma_publish(struct mt6761_cldma_queue *q, u8 flags)
{
	struct mt6761_cldma_desc *d = &q->ring[q->put];

	q->put = (q->put + 1) % q->depth;
	q->pending++;
	/* Complete the GPD and its BD chain before transferring ownership. */
	dma_wmb();
	WRITE_ONCE(d->flags, flags | MT6761_CLDMA_IOC | MT6761_CLDMA_HWO);
}

/*
 * Map only the bytes following the 16-byte CCCI header. netif is data[0]
 * from that header. The vendor UID mark (skb mark bit 31) sets PSN bit 12.
 * The caller supplies n coherent BDs for the n mapped payload segments.
 */
static inline int mt6761_cldma_tx(struct mt6761_cldma_queue *q, struct mt6761_cldma_desc *bd,
				 u64 bd_dma, const struct mt6761_cldma_seg *seg, u32 n,
				 u32 netif, bool uid_mark)
{
	struct mt6761_cldma_desc *d;
	u32 i, total = 0;

	if (!q->depth || q->rx || !bd || !seg || !n || n > MT6761_CLDMA_MAX_BDS ||
	    netif > 31 || (bd_dma & 15) || !mt6761_cldma_range(bd_dma, n * sizeof(*bd)))
		return -EINVAL;
	d = &q->ring[q->put];
	if (q->pending == q->depth || (READ_ONCE(d->flags) & MT6761_CLDMA_HWO))
		return -EBUSY;
	for (i = 0; i < n; i++) {
		if (seg[i].bytes > MT6761_CLDMA_TX_BYTES - total)
			return -EMSGSIZE;
		if (!mt6761_cldma_range(seg[i].dma, seg[i].bytes))
			return -EINVAL;
		total += seg[i].bytes;
	}
	for (i = 0; i < n; i++) {
		bool end = i == n - 1;
		u64 next = end ? 0 : bd_dma + (i + 1) * sizeof(*bd);

		bd[i] = (struct mt6761_cldma_desc){
			.flags = end ? MT6761_CLDMA_EOL : 0, .debug = 1,
		};
		bd[i].head[0] = ((next >> 32) << 4) | (seg[i].dma >> 32);
		put_unaligned_le32((u32)next, bd[i].next);
		put_unaligned_le32((u32)seg[i].dma, bd[i].data);
		put_unaligned_le16(seg[i].bytes, bd[i].len);
	}
	d->debug = 1;
	d->head[0] = (d->head[0] & 0xf0) | (bd_dma >> 32);
	d->head[1] = netif;
	put_unaligned_le32((u32)bd_dma, d->data);
	put_unaligned_le16(total, d->len);
	put_unaligned_le16(uid_mark ? 0x1000 : 0, d->tail);
	mt6761_cldma_publish(q, MT6761_CLDMA_BDP);
	return 0;
}

static inline int mt6761_cldma_rx(struct mt6761_cldma_queue *q, u64 dma, u32 capacity)
{
	struct mt6761_cldma_desc *d;

	if (!q->depth || !q->rx || capacity < MT6761_CLDMA_RX_BYTES ||
	    !mt6761_cldma_range(dma, MT6761_CLDMA_RX_BYTES))
		return -EINVAL;
	d = &q->ring[q->put];
	if (q->pending == q->depth || (READ_ONCE(d->flags) & MT6761_CLDMA_HWO))
		return -EBUSY;
	put_unaligned_le16(MT6761_CLDMA_RX_BYTES, d->head);
	d->tail[0] = (d->tail[0] & 0xf0) | (dma >> 32);
	put_unaligned_le32((u32)dma, d->data);
	put_unaligned_le16(0, d->len);
	mt6761_cldma_publish(q, 0);
	return 0;
}

/*
 * Return the completed DMA byte count including LHIF for RX. -EBADMSG
 * consumes a malformed completion too. Unmap the saved q->done slot using
 * the original mapping lengths in either case. -EAGAIN consumes nothing.
 */
static inline int mt6761_cldma_complete(struct mt6761_cldma_queue *q)
{
	struct mt6761_cldma_desc *d;
	u32 len;

	if (!q->pending)
		return -EAGAIN;
	d = &q->ring[q->done];
	if (READ_ONCE(d->flags) & MT6761_CLDMA_HWO)
		return -EAGAIN;
	/* Observe device writes only after HWO has returned to the CPU. */
	dma_rmb();
	len = get_unaligned_le16(d->len);
	q->done = (q->done + 1) % q->depth;
	q->pending--;
	if (q->rx)
		return len <= MT6761_CLDMA_LHIF || len > MT6761_CLDMA_RX_BYTES ?
			-EBADMSG : (int)len;
	d->debug = 2;
	return !len || len > MT6761_CLDMA_TX_BYTES ? -EBADMSG : (int)len;
}

/* Use after DMA synchronization. The IP packet starts after the LHIF header. */
static inline int mt6761_cldma_netif(const u8 *buf, u32 bytes)
{
	if (!buf || bytes <= MT6761_CLDMA_LHIF || bytes > MT6761_CLDMA_RX_BYTES)
		return -EBADMSG;
	return buf[3] & 0x1f;
}
#endif
