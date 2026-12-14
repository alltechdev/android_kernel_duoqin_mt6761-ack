/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016-2019 MediaTek Inc.
 * MT6761 MD generation 6293 transport ABI from the F21 Pro 4.19 tree
 * (032680ae0e12609682d8338738559392d79cbb1b), drivers/misc/mediatek/eccci:
 * hif/ccci_{ringbuf,hif_ccif}.{c,h}, mt6761/ccif_hif_platform.h,
 * ccci_modem.c, inc/ccci_modem.h, modem_sys1.c and fsm/ccci_fsm.c.
 *
 * All helpers operate on ordinary RAM snapshots. The driver owns MMIO,
 * synchronization, barriers, cursor publication and channel notification.
 */
#ifndef MT6761_CCIF_RING_H
#define MT6761_CCIF_RING_H

#include <linux/errno.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#define MT6761_CCIF_SRAM_REG		0x100U
#define MT6761_CCIF_SRAM_BYTES		512U
#define MT6761_CCIF_SRAM_CHANNEL	15U
#define MT6761_CCIF_HS1_BYTES		240U
#define MT6761_CCIF_REPLY_OFFSET	MT6761_CCIF_HS1_BYTES
#define MT6761_CCIF_BOOT_CHECK		0x5555ffffU
#define MT6761_CCIF_MD_PATTERN		0x49434343U
#define MT6761_CCIF_AP_PATTERN		0x43434349U
#define MT6761_CCIF_RUNTIME_OFFSET	(58U * 1024)
#define MT6761_CCIF_RUNTIME_HALF	2048U
#define MT6761_CCIF_NORMAL_OFFSET	(160U * 1024)
#define MT6761_CCIF_NORMAL_BYTES	(721U * 1024)
#define MT6761_CCIF_EXP_OFFSET		(881U * 1024)
#define MT6761_CCIF_EXP_BYTES		(121U * 1024)
#define MT6761_CCIF_QUEUES		16U
#define MT6761_CCIF_RING_HEAD		0xee0000eeU
#define MT6761_CCIF_RING_TAIL		0xff0000ffU
#define MT6761_CCIF_PACKET_HEAD		0xaabbaabbU
#define MT6761_CCIF_PACKET_TAIL		0xccddeeffU

struct mt6761_ccif_header {
	u32 data[2];
	u16 channel;
	u16 sequence;
	bool asserted;
	u32 reserved;
};

struct mt6761_ccif_hs1 {
	struct mt6761_ccif_header header;
	u8 features[64]; /* low nibble support mask, high nibble version */
};

/* These are MD-view bank 4 addresses, never AP physical addresses. */
struct mt6761_ccif_runtime {
	u32 nc_base;
	u32 nc_size;
	u32 cache_base;
	u32 cache_size;
	bool multi_mpu;
};

static inline int mt6761_ccif_decode_header(const u8 *buf, u32 len,
					    struct mt6761_ccif_header *h)
{
	u32 ch;

	if (!buf || !h || len < 16)
		return -EINVAL;
	h->data[0] = get_unaligned_le32(buf);
	h->data[1] = get_unaligned_le32(buf + 4);
	ch = get_unaligned_le32(buf + 8);
	h->channel = ch & 0xffff;
	h->sequence = (ch >> 16) & 0x7fff;
	h->asserted = ch >> 31;
	h->reserved = get_unaligned_le32(buf + 12);
	return 0;
}

/* DL query has a 16-byte CCCI header, 72-byte query and 152 reserved bytes. */
static inline int mt6761_ccif_parse_hs1(const u8 *sram, u32 len,
					struct mt6761_ccif_hs1 *hs)
{
	struct mt6761_ccif_header h;

	if (!hs || len < MT6761_CCIF_HS1_BYTES || mt6761_ccif_decode_header(sram, len, &h))
		return -EINVAL;
	/* data[1] is MD_INIT_START_BOOT, not an RX packet length. */
	if (h.channel || h.data[1] || h.reserved != MT6761_CCIF_BOOT_CHECK)
		return -EPROTO;
	if (get_unaligned_le32(sram + 16) != MT6761_CCIF_MD_PATTERN ||
	    get_unaligned_le32(sram + 84) != MT6761_CCIF_MD_PATTERN)
		return -EBADMSG;
	hs->header = h;
	memcpy(hs->features, sram + 20, sizeof(hs->features));
	return 0;
}

/* Serialize only the UL packet at SRAM + REPLY_OFFSET after feature negotiation. */
static inline int mt6761_ccif_build_reply(u8 *dst, u32 room,
					  const struct mt6761_ccif_runtime *rt)
{
	u32 size, runtime;

	if (!dst || !rt)
		return -EINVAL;
	size = rt->multi_mpu ? 172 : 236;
	if (room < size)
		return -ENOSPC;
	if (!rt->nc_base || rt->nc_size < MT6761_CCIF_EXP_OFFSET + MT6761_CCIF_EXP_BYTES ||
	    (u64)rt->nc_base + rt->nc_size > (1ULL << 32))
		return -ERANGE;
	if (rt->multi_mpu && (!rt->cache_size ||
	    rt->cache_base < (u64)rt->nc_base + rt->nc_size ||
	    (u64)rt->cache_base + rt->cache_size > (1ULL << 32)))
		return -ERANGE;

	runtime = rt->nc_base + MT6761_CCIF_RUNTIME_OFFSET;
	memset(dst, 0, size);
	put_unaligned_le32(size, dst + 4);
	put_unaligned_le32(1, dst + 8); /* CCCI_CONTROL_TX */
	put_unaligned_le32(MT6761_CCIF_BOOT_CHECK, dst + 12);
	put_unaligned_le32(MT6761_CCIF_AP_PATTERN, dst + 16);
	dst[21] = 0x10; /* feature_set[1].version = 1 */
	put_unaligned_le32(rt->multi_mpu ? 2 : 1, dst + 84);
	put_unaligned_le32(runtime, dst + 88);
	put_unaligned_le32(MT6761_CCIF_RUNTIME_HALF, dst + 92);
	put_unaligned_le32(runtime + MT6761_CCIF_RUNTIME_HALF, dst + 96);
	put_unaligned_le32(MT6761_CCIF_RUNTIME_HALF, dst + 100);
	put_unaligned_le32(rt->nc_base, dst + 104);
	put_unaligned_le32(rt->nc_size, dst + 108);
	if (rt->multi_mpu) {
		put_unaligned_le32(rt->cache_base, dst + 112);
		put_unaligned_le32(rt->cache_size, dst + 116);
	}
	put_unaligned_le32(MT6761_CCIF_AP_PATTERN, dst + (rt->multi_mpu ? 168 : 112));
	return size;
}

struct mt6761_ccif_fifo {
	u32 offset; /* Relative to the start of this bank. */
	u32 length;
	u32 rd;
	u32 wr;
};

struct mt6761_ccif_ring {
	u32 offset; /* RX read at +8, TX write at +24. */
	struct mt6761_ccif_fifo rx;
	struct mt6761_ccif_fifo tx;
};

/* MT6761 keeps a 40-byte descriptor even for each zero-capacity queue. */
static inline int mt6761_ccif_layout(bool exception, u32 q, u32 bytes,
				     struct mt6761_ccif_ring *ring)
{
	static const u8 normal_rx[] = { 80, 80, 40, 80, 20, 20, 64 };
	static const u8 normal_tx[] = { 128, 40, 8, 40, 20, 20, 64 };
	static const u8 exp[] = { 12, 32, 8, 0, 0, 0, 8 };
	const u8 *rx = exception ? exp : normal_rx;
	const u8 *tx = exception ? exp : normal_tx;
	struct mt6761_ccif_ring r = {};
	u32 i;

	if (!ring || q >= MT6761_CCIF_QUEUES)
		return -EINVAL;
	r.offset = q * 40;
	for (i = 0; i < q && i < sizeof(normal_rx); i++)
		r.offset += (rx[i] + tx[i]) * 1024;
	if (q < sizeof(normal_rx)) {
		r.rx.length = rx[q] * 1024;
		r.tx.length = tx[q] * 1024;
	}
	r.rx.offset = r.offset + 32;
	r.tx.offset = r.rx.offset + r.rx.length;
	if (r.tx.offset + r.tx.length + 8 > bytes)
		return -ENOSPC;
	*ring = r;
	return 0;
}

/* Prepare a new bank in a private buffer. Leave unused trailing memory alone. */
static inline int mt6761_ccif_init_bank(u8 *bank, u32 bytes, bool exception)
{
	struct mt6761_ccif_ring r;
	u32 i, end, used;
	int ret;

	if (!bank)
		return -EINVAL;
	ret = mt6761_ccif_layout(exception, MT6761_CCIF_QUEUES - 1, bytes, &r);
	if (ret)
		return ret;
	used = r.tx.offset + r.tx.length + 8;
	memset(bank, 0, used);
	for (i = 0; i < MT6761_CCIF_QUEUES; i++) {
		ret = mt6761_ccif_layout(exception, i, bytes, &r);
		if (ret)
			return ret;
		end = r.tx.offset + r.tx.length;
		put_unaligned_le32(MT6761_CCIF_RING_HEAD, bank + r.offset);
		put_unaligned_le32(MT6761_CCIF_RING_HEAD, bank + r.offset + 4);
		put_unaligned_le32(r.rx.length, bank + r.offset + 16);
		put_unaligned_le32(r.tx.length, bank + r.offset + 28);
		put_unaligned_le32(MT6761_CCIF_RING_TAIL, bank + end);
		put_unaligned_le32(MT6761_CCIF_RING_TAIL, bank + end + 4);
	}
	return used;
}

/* TX read is a peer progress counter used only for space accounting.
 * MD6293 advances it a word at a time. Keep all frame offsets 8-byte aligned.
 */
static inline bool mt6761_ccif_valid_fifo(const u8 *ctrl, struct mt6761_ccif_fifo *fifo,
					  bool tx)
{
	fifo->rd = get_unaligned_le32(ctrl);
	fifo->wr = get_unaligned_le32(ctrl + 4);
	if (get_unaligned_le32(ctrl + 8) != fifo->length ||
	    (fifo->rd & (tx ? 3 : 7)) || (fifo->wr & 7))
		return false;
	if (!fifo->length)
		return !fifo->rd && !fifo->wr;
	return fifo->rd < fifo->length && fifo->wr < fifo->length;
}

static inline int mt6761_ccif_parse_ring(const u8 *bank, u32 bytes, bool exception,
					 u32 q, struct mt6761_ccif_ring *ring)
{
	struct mt6761_ccif_ring r;
	const u8 *p, *end;
	int ret;

	if (!bank || !ring)
		return -EINVAL;
	ret = mt6761_ccif_layout(exception, q, bytes, &r);
	if (ret)
		return ret;
	p = bank + r.offset;
	end = bank + r.tx.offset + r.tx.length;
	if (get_unaligned_le32(p) != MT6761_CCIF_RING_HEAD ||
	    get_unaligned_le32(p + 4) != MT6761_CCIF_RING_HEAD ||
	    get_unaligned_le32(end) != MT6761_CCIF_RING_TAIL ||
	    get_unaligned_le32(end + 4) != MT6761_CCIF_RING_TAIL ||
	    !mt6761_ccif_valid_fifo(p + 8, &r.rx, false) ||
	    !mt6761_ccif_valid_fifo(p + 20, &r.tx, true))
		return -EBADMSG;
	*ring = r;
	return 0;
}

/* Copy one CCCI frame without consuming it. Publish next only after delivery. */
static inline int mt6761_ccif_rx_peek(const u8 *bank, u32 bytes, bool exception, u32 q,
				      u8 *frame, u32 capacity, u32 *next)
{
	struct mt6761_ccif_ring r;
	const struct mt6761_ccif_fifo *f = &r.rx;
	const u8 *buf;
	u32 available, len, span, tail, start, first;
	int ret;

	if (!frame || !next)
		return -EINVAL;
	ret = mt6761_ccif_parse_ring(bank, bytes, exception, q, &r);
	if (ret)
		return ret;
	if (!f->length)
		return -ENODEV;
	available = (f->wr + f->length - f->rd) % f->length;
	if (available < 32)
		return -EAGAIN;
	buf = bank + f->offset;
	/* Aligned cursors keep each 8-byte header and trailer contiguous. */
	if (get_unaligned_le32(buf + f->rd) != MT6761_CCIF_PACKET_HEAD)
		return -EBADMSG;
	len = get_unaligned_le32(buf + f->rd + 4);
	if (len < 16 || len > f->length - 24)
		return -EBADMSG;
	span = (len + 23) & ~7U;
	if (span > available)
		return -EAGAIN;
	tail = (f->rd + span - 8) % f->length;
	if (get_unaligned_le32(buf + tail) != MT6761_CCIF_PACKET_TAIL ||
	    get_unaligned_le32(buf + tail + 4) != MT6761_CCIF_PACKET_TAIL)
		return -EBADMSG;
	if (len > capacity)
		return -EMSGSIZE;
	start = (f->rd + 8) % f->length;
	first = len < f->length - start ? len : f->length - start;
	memcpy(frame, buf + start, first);
	memcpy(frame + first, buf, len - first);
	*next = (f->rd + span) % f->length;
	return len;
}

/* Stage a frame in a private snapshot. Only the TX payload spans change. */
static inline int mt6761_ccif_tx_stage(u8 *bank, u32 bytes, bool exception, u32 q,
				       const u8 *frame, u32 len, u32 *next)
{
	struct mt6761_ccif_ring r;
	const struct mt6761_ccif_fifo *f = &r.tx;
	u32 room, span, start, first, tail, i;
	u8 *buf;
	int ret;

	if (!frame || !next || len < 16)
		return -EINVAL;
	ret = mt6761_ccif_parse_ring(bank, bytes, exception, q, &r);
	if (ret)
		return ret;
	if (!f->length)
		return -ENODEV;
	if (len > f->length - 24)
		return -EMSGSIZE;
	room = (f->rd + f->length - f->wr - 1) % f->length;
	span = (len + 23) & ~7U;
	if (span > room)
		return -ENOSPC;
	buf = bank + f->offset;
	put_unaligned_le32(MT6761_CCIF_PACKET_HEAD, buf + f->wr);
	put_unaligned_le32(len, buf + f->wr + 4);
	start = (f->wr + 8) % f->length;
	first = len < f->length - start ? len : f->length - start;
	memcpy(buf + start, frame, first);
	memcpy(buf, frame + first, len - first);
	for (i = len; i < span - 16; i++)
		buf[(start + i) % f->length] = 0;
	tail = (f->wr + span - 8) % f->length;
	put_unaligned_le32(MT6761_CCIF_PACKET_TAIL, buf + tail);
	put_unaligned_le32(MT6761_CCIF_PACKET_TAIL, buf + tail + 4);
	*next = (f->wr + span) % f->length;
	return len;
}

#endif /* MT6761_CCIF_RING_H */
