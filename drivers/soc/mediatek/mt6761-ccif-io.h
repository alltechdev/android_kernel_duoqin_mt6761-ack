/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016-2019 MediaTek Inc.
 * Adapted from F21 Pro 4.19 at 032680ae0e12609682d8338738559392d79cbb1b,
 * drivers/misc/mediatek/eccci/{mt6761/ccif_hif_platform.h,
 * hif/ccci_hif_ccif.c,hif/ccci_ringbuf.c,modem_sys1.c}.
 */
#ifndef MT6761_CCIF_IO_H
#define MT6761_CCIF_IO_H

#ifdef __KERNEL__
#include <linux/io.h>
#include <linux/regmap.h>
#endif
#include "mt6761-ccif-ring.h"

#define MT6761_CCIF_CON			0x00
#define MT6761_CCIF_BUSY		0x04
#define MT6761_CCIF_TCHNUM		0x0c
#define MT6761_CCIF_RCHNUM		0x10
#define MT6761_CCIF_ACK			0x14
#define MT6761_CCIF_LAST_REG		(MT6761_CCIF_SRAM_REG + MT6761_CCIF_SRAM_BYTES - 4)
#define MT6761_CCIF_IRQ_DATA		0x0000ffffU
#define MT6761_CCIF_IRQ_EXCEPTION	0x00ff0000U
#define MT6761_CCIF_CCB_WAKE		7
#define MT6761_CCIF_EXCEPTION_ACK	16
#define MT6761_CCIF_CLEARQ_ACK		17
#define MT6761_CCIF_BUSY_US		100

/*
 * The owner holds clocks and domain on, serializes TX through notification,
 * and excludes reset and bank switches during each transfer. Use an uncached
 * 32-bit little-endian MMIO regmap with stride 4 and IRQ-safe locking.
 * Reinitialize only after transport reset if an MMIO publication fails.
 */
struct mt6761_ccif_io {
	struct regmap *ap;
	bool tx_fault;
};

/* Both lines share RCHNUM. Only IRQ0 owns SRAM bit 15. Never clear the other
 * handler's event, even when both interrupts arrive in the same sample.
 */
static inline int mt6761_ccif_irq_ack(struct regmap *ap, u32 line, u32 *pending)
{
	u32 bits;
	int ret;

	if (!ap || !pending || line > 1)
		return -EINVAL;
	ret = regmap_read(ap, MT6761_CCIF_RCHNUM, &bits);
	if (ret)
		return ret;
	bits &= line ? MT6761_CCIF_IRQ_EXCEPTION : MT6761_CCIF_IRQ_DATA;
	if (bits) {
		ret = regmap_write(ap, MT6761_CCIF_ACK, bits);
		if (ret)
			return ret;
		/* Order the ACK before dispatching the observed events. */
		mb();
	}
	*pending = bits;
	return 0;
}

/* Called by the channel 15 worker after ACK. SRAM permits 32-bit access. */
static inline int mt6761_ccif_read_hs1(struct regmap *ap, struct mt6761_ccif_hs1 *hs)
{
	u8 dl[MT6761_CCIF_HS1_BYTES];
	u32 off, val;
	int ret;

	if (!ap || !hs)
		return -EINVAL;
	for (off = 0; off < sizeof(dl); off += 4) {
		ret = regmap_read(ap, MT6761_CCIF_SRAM_REG + off, &val);
		if (ret)
			return ret;
		put_unaligned_le32(val, dl + off);
	}
	return mt6761_ccif_parse_hs1(dl, sizeof(dl), hs);
}

/* A zero timeout is a single nonblocking check, never an infinite poll. */
static inline int mt6761_ccif_wait_idle(struct mt6761_ccif_io *io, u32 ch, u32 timeout_us)
{
	u32 busy;
	int ret;

	if (!io || !io->ap || ch >= 24 || timeout_us > MT6761_CCIF_BUSY_US)
		return -EINVAL;
	if (io->tx_fault)
		return -EIO;
	if (timeout_us)
		return regmap_read_poll_timeout_atomic(io->ap, MT6761_CCIF_BUSY, busy,
						       !(busy & (1U << ch)), 1, timeout_us);
	ret = regmap_read(io->ap, MT6761_CCIF_BUSY, &busy);
	if (ret)
		return ret;
	return busy & (1U << ch) ? -EBUSY : 0;
}

/* Private final step after wait_idle under the same TX lock. BUSY takes
 * a mask, TCHNUM takes the channel number. Neither is read-modify-write.
 */
static inline int mt6761_ccif_kick_idle(struct mt6761_ccif_io *io, u32 ch)
{
	int ret;

	if (!io || !io->ap || ch >= 24)
		return -EINVAL;
	if (io->tx_fault)
		return -EIO;
	/* Publish SRAM or the producer cursor before claiming BUSY. */
	mb();
	ret = regmap_write(io->ap, MT6761_CCIF_BUSY, 1U << ch);
	if (!ret) {
		/* Claim the channel before ringing its doorbell. */
		mb();
		ret = regmap_write(io->ap, MT6761_CCIF_TCHNUM, ch);
	}
	/* Order notification before the caller releases its TX lock. */
	mb();
	if (ret)
		io->tx_fault = true;
	return ret;
}

/* Standalone notifications. The exception FSM must switch/reset queues
 * before CLEARQ_ACK. Ring and SRAM publishers have separate entry points.
 */
static inline int mt6761_ccif_signal(struct mt6761_ccif_io *io, u32 ch, u32 timeout_us)
{
	int ret;

	if (ch != MT6761_CCIF_CCB_WAKE && ch != MT6761_CCIF_EXCEPTION_ACK &&
	    ch != MT6761_CCIF_CLEARQ_ACK)
		return -EINVAL;
	ret = mt6761_ccif_wait_idle(io, ch, timeout_us);
	if (ret)
		return ret;
	return mt6761_ccif_kick_idle(io, ch);
}

/* Use the table and reply from the same successful mt6761_ccif_build_table.
 * Only the AP half of runtime SMEM and the UL packet are written.
 */
static inline int mt6761_ccif_publish_hs(struct mt6761_ccif_io *io, void __iomem *nc,
					u32 bytes, const u8 *table, u32 len,
					const struct mt6761_ccif_runtime *rt, u32 timeout_us)
{
	u8 ul[MT6761_CCIF_SRAM_BYTES - MT6761_CCIF_REPLY_OFFSET];
	u32 start = MT6761_CCIF_SRAM_REG + MT6761_CCIF_REPLY_OFFSET;
	u32 off, i;
	int size, ret;

	if (!nc || !table || !rt || bytes < rt->nc_size ||
	    len > MT6761_CCIF_RUNTIME_HALF || (len & 3))
		return -EINVAL;
	size = mt6761_ccif_build_reply(ul, sizeof(ul), rt);
	if (size < 0)
		return size;
	for (i = 0, off = 0; i < 64; i++) {
		u32 n, mask;

		if (len - off < 8 || table[off] != i || get_unaligned_le16(table + off + 2))
			return -EBADMSG;
		mask = table[off + 1] & 15;
		n = get_unaligned_le32(table + off + 4);
		if (mask > 2 || n > 16 || (n & 3) || n > len - off - 8 ||
		    (mask != 2 && n) || (mask == 2 && !n && i != 27) ||
		    (i == 27 && ((mask == 2) != rt->multi_mpu || n)))
			return -EBADMSG;
		off += 8 + n;
	}
	if (off != len)
		return -EBADMSG;
	ret = mt6761_ccif_wait_idle(io, MT6761_CCIF_SRAM_CHANNEL, timeout_us);
	if (ret)
		return ret;
	memcpy_toio(nc + MT6761_CCIF_RUNTIME_OFFSET, table, len);
	/* Publish the runtime table before writing the SRAM response. */
	mb();
	for (off = 0; off < (u32)size; off += 4) {
		ret = regmap_write(io->ap, start + off, get_unaligned_le32(ul + off));
		if (ret) {
			io->tx_fault = true;
			return ret;
		}
	}
	return mt6761_ccif_kick_idle(io, MT6761_CCIF_SRAM_CHANNEL);
}

/* Commit only the changed TX spans and producer cursor. Never copy a stale
 * bank over another queue, an incoming frame or the peer's consumer cursor.
 * bank and snapshot both start at the selected bank, not the NC base.
 */
static inline int mt6761_ccif_publish_ring(struct mt6761_ccif_io *io, void __iomem *bank,
					u8 *snapshot, u32 bytes, bool exception, u32 q,
					const u8 *frame, u32 len, u32 timeout_us,
					bool *deferred)
{
	struct mt6761_ccif_ring r;
	u32 next, start, end;
	int ret;

	if (!bank || !io || !io->ap || (deferred && (exception || q != 4)))
		return -EINVAL;
	if (io->tx_fault)
		return -EIO;
	ret = mt6761_ccif_parse_ring(snapshot, bytes, exception, q, &r);
	if (ret)
		return ret;
	ret = mt6761_ccif_tx_stage(snapshot, bytes, exception, q, frame, len, &next);
	if (ret < 0)
		return ret;
	ret = deferred ? 0 : mt6761_ccif_wait_idle(io, q, timeout_us);
	/*
	 * Only the scratch copy has changed. Let blocking port writers retry
	 * this fragment without forcing the mux to replay its frame prefix.
	 * A failed doorbell after publication must never take this path.
	 */
	if (ret == -ETIMEDOUT)
		return -EBUSY;
	if (ret)
		return ret;
	if (readl(bank + r.offset + 24) != r.tx.wr ||
	    readl(bank + r.offset + 20) != r.tx.rd ||
	    readl(bank + r.offset + 28) != r.tx.length)
		return -EAGAIN;
	start = r.tx.offset + r.tx.wr;
	end = r.tx.offset + (next > r.tx.wr ? next : r.tx.length);
	memcpy_toio(bank + start, snapshot + start, end - start);
	if (next && next < r.tx.wr)
		memcpy_toio(bank + r.tx.offset, snapshot + r.tx.offset, next);
	/* Finish both wrapped spans before updating the producer cursor. */
	mb();
	writel(next, bank + r.offset + 24);
	if (deferred) {
		/*
		 * Like 4.19 md_ccif_op_send_skb(), publish the FS reply
		 * before sampling BUSY. The MD may need this frame to
		 * drain the queue and clear the previous notification.
		 * Once committed, retry only the notification.
		 */
		mb();
		ret = mt6761_ccif_wait_idle(io, q, 0);
		*deferred = ret == -EBUSY;
		if (*deferred)
			return 0;
		if (ret) {
			io->tx_fault = true;
			return -EIO;
		}
	}
	return mt6761_ccif_kick_idle(io, q);
}

static inline int mt6761_ccif_publish_tx(struct mt6761_ccif_io *io, void __iomem *bank,
					u8 *snapshot, u32 bytes, bool exception, u32 q,
					const u8 *frame, u32 len, u32 timeout_us)
{
	return mt6761_ccif_publish_ring(io, bank, snapshot, bytes, exception, q,
					frame, len, timeout_us, NULL);
}

/* Call only after accepting the frame returned by mt6761_ccif_rx_peek.
 * The MD may advance its producer cursor while this frame is delivered.
 */
static inline int mt6761_ccif_consume_rx(void __iomem *bank, const u8 *snapshot, u32 bytes,
					bool exception, u32 q, u32 next)
{
	struct mt6761_ccif_ring r;
	u32 len, available, span;
	int ret;

	if (!bank)
		return -EINVAL;
	ret = mt6761_ccif_parse_ring(snapshot, bytes, exception, q, &r);
	if (ret)
		return ret;
	if (!r.rx.length)
		return -ENODEV;
	len = get_unaligned_le32(snapshot + r.rx.offset + r.rx.rd + 4);
	if (len < 16 || len > r.rx.length - 24)
		return -EBADMSG;
	span = (len + 23) & ~7U;
	available = (r.rx.wr + r.rx.length - r.rx.rd) % r.rx.length;
	if (span > available || next != (r.rx.rd + span) % r.rx.length)
		return -EINVAL;
	if (readl(bank + r.offset + 8) != r.rx.rd ||
	    readl(bank + r.offset + 16) != r.rx.length)
		return -EAGAIN;
	/* Complete frame reads before granting the peer space to reuse. */
	mb();
	writel(next, bank + r.offset + 8);
	/* Order the updated cursor before releasing the RX lock. */
	mb();
	return 0;
}

#endif /* MT6761_CCIF_IO_H */
