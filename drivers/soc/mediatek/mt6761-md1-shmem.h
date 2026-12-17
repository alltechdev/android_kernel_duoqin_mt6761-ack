/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016-2019 MediaTek Inc.
 * Adapted from F21 Pro Linux 4.19 at 032680ae0e12609682d8338738559392d79cbb1b,
 * drivers/misc/mediatek/ccci_util/ccci_util_lib_fo.c and eccci/{ccci_modem.c,
 * hif/ccci_hif_ccif.c,hif/ccci_ringbuf.c,port/port_cfg.c,fsm/ccci_fsm.c}.
 */
#ifndef MT6761_MD1_SHMEM_H
#define MT6761_MD1_SHMEM_H

#ifdef __KERNEL__
#include <linux/device.h>
#include <linux/mm.h>
#include <linux/vmalloc.h>
#endif
#include "mt6761-ccif-runtime.h"
#include "mt6761-ccif-io.h"

/*
 * Serialize all calls on a single worker, including TX and exception entry.
 * The owner controls hardware reset, clocks, IRQ dispatch and boot deadlines.
 * Only the noncacheable LK reservation is mapped by this transport.
 */
struct mt6761_md1_shmem {
	struct mt6761_ccif_bank4 bank;
	void __iomem *nc;
	u32 audio_phys;
	u8 *scratch;
	enum {
		MD1_SM_UNMAPPED,
		MD1_SM_MAPPED,
		MD1_SM_WAIT_HS1,
		MD1_SM_WAIT_HS2,
		MD1_SM_READY,
		MD1_SM_EXCEPTION,
		MD1_SM_FAULT,
	} state;
	bool pending;
	bool hs2;
	bool fs_notify;
	u32 queue;
	u32 next;
	u32 rd;
};

static inline void mt6761_md1_shmem_free(void *buf)
{
	vfree(buf);
}

/* Probe after md1_check_region verified each LK range against reserved-memory. */
static inline int mt6761_md1_shmem_map(struct device *dev, struct mt6761_md1_shmem *sm,
				       const struct md1_layout *layout,
				       const struct mt6761_ccif_bank4 *bank)
{
	struct mt6761_ccif_bank4 checked;
	void __iomem *nc;
	u8 *scratch;
	u64 addr;
	int ret;

	if (!dev || !sm || !layout || !bank)
		return -EINVAL;
	if (sm->state != MD1_SM_UNMAPPED)
		return -EBUSY;
	checked = *bank;
	ret = mt6761_ccif_translate(layout, &checked);
	if (ret)
		return ret;
	if (checked.view.nc_base != bank->view.nc_base ||
	    checked.view.nc_size != bank->view.nc_size ||
	    checked.view.cache_base != bank->view.cache_base ||
	    checked.view.cache_size != bank->view.cache_size ||
	    checked.image_base != bank->image_base ||
	    (layout->nc.base | layout->nc.size) & (PAGE_SIZE - 1))
		return -ERANGE;
	/* A WC alias of the arm64 linear map is unsafe even for reserved RAM. */
	for (addr = layout->nc.base; addr < layout->nc.base + layout->nc.size; addr += PAGE_SIZE)
		if (pfn_is_map_memory(addr >> PAGE_SHIFT))
			return -EBUSY;
	nc = devm_ioremap_wc(dev, layout->nc.base, layout->nc.size);
	if (!nc)
		return -ENOMEM;
	scratch = vzalloc(MT6761_CCIF_NORMAL_BYTES);
	if (!scratch)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, mt6761_md1_shmem_free, scratch);
	if (ret)
		return ret;
	sm->bank = checked;
	sm->scratch = scratch;
	sm->nc = nc;
	/* Translation checked the entire AP range fits the 32-bit SMEM ABI.
	 * The modem's bank.view.nc_base is in a different address space.
	 */
	sm->audio_phys = layout->nc.base + MT6761_CCIF_AUDIO_OFFSET;
	sm->state = MD1_SM_MAPPED;
	return 0;
}

static inline int mt6761_md1_shmem_init_bank(struct mt6761_md1_shmem *sm, bool exception)
{
	u32 bytes = exception ? MT6761_CCIF_EXP_BYTES : MT6761_CCIF_NORMAL_BYTES;
	u32 offset = exception ? MT6761_CCIF_EXP_OFFSET : MT6761_CCIF_NORMAL_OFFSET;
	int used;

	used = mt6761_ccif_init_bank(sm->scratch, bytes, exception);
	if (used < 0)
		return used;
	memcpy_toio(sm->nc + offset, sm->scratch, used);
	return 0;
}

/* One cold start, before MD release. Preserve unrelated LK and peer regions. */
static inline int mt6761_md1_shmem_prepare(struct mt6761_md1_shmem *sm)
{
	int ret;

	if (sm->state != MD1_SM_MAPPED)
		return -EINVAL;
	ret = mt6761_md1_shmem_init_bank(sm, true);
	if (!ret)
		ret = mt6761_md1_shmem_init_bank(sm, false);
	if (ret)
		return ret;
	/* Complete bank writes before allowing the modem to start. */
	mb();
	sm->state = MD1_SM_WAIT_HS1;
	return 0;
}

/* Dispatch SRAM channel 15 after the IRQ ACK. Report mandatory feature gaps. */
static inline int mt6761_md1_shmem_hs1(struct mt6761_md1_shmem *sm, struct mt6761_ccif_io *io,
				       const struct mt6761_ccif_inputs *in)
{
	struct mt6761_ccif_runtime reply;
	struct mt6761_ccif_hs1 hs;
	int len, ret;

	if (sm->state != MD1_SM_WAIT_HS1 || !io || !io->ap || !in)
		return -EINVAL;
	ret = mt6761_ccif_read_hs1(io->ap, &hs);
	if (ret)
		return ret;
	len = mt6761_ccif_build_table(sm->scratch, MT6761_CCIF_RUNTIME_HALF, &hs,
				       &sm->bank, in, &reply);
	if (len < 0)
		return len;
	ret = mt6761_ccif_publish_hs(io, sm->nc, sm->bank.view.nc_size, sm->scratch, len,
				     &reply, MT6761_CCIF_BUSY_US);
	if (io->tx_fault)
		sm->state = MD1_SM_FAULT;
	else if (!ret)
		sm->state = MD1_SM_WAIT_HS2;
	return ret;
}

/* Select the exception bank only after the exception FSM has stopped normal traffic. */
static inline int mt6761_md1_shmem_exception(struct mt6761_md1_shmem *sm)
{
	if (sm->state != MD1_SM_WAIT_HS1 && sm->state != MD1_SM_WAIT_HS2 &&
	    sm->state != MD1_SM_READY)
		return -EINVAL;
	sm->fs_notify = false;
	sm->pending = false;
	sm->state = MD1_SM_EXCEPTION;
	return 0;
}

struct mt6761_md1_window {
	void __iomem *base;
	u32 size;
	bool exception;
	struct mt6761_ccif_ring ring;
};

/* Sample aligned 32-bit cursors and guards, never a whole live ring. */
static inline int mt6761_md1_shmem_window(struct mt6761_md1_shmem *sm, u32 q,
					  struct mt6761_md1_window *w)
{
	struct mt6761_ccif_ring *r = &w->ring;
	u32 off, end;
	int ret;

	if (sm->state != MD1_SM_WAIT_HS2 && sm->state != MD1_SM_READY &&
	    sm->state != MD1_SM_EXCEPTION)
		return -ESHUTDOWN;
	w->exception = sm->state == MD1_SM_EXCEPTION;
	w->size = w->exception ? MT6761_CCIF_EXP_BYTES : MT6761_CCIF_NORMAL_BYTES;
	w->base = sm->nc + (w->exception ? MT6761_CCIF_EXP_OFFSET : MT6761_CCIF_NORMAL_OFFSET);
	ret = mt6761_ccif_layout(w->exception, q, w->size, r);
	if (ret)
		return ret;
	if (!r->rx.length || !r->tx.length)
		return -ENODEV;
	end = r->tx.offset + r->tx.length;
	for (off = r->offset; off < r->rx.offset; off += 4)
		put_unaligned_le32(readl(w->base + off), sm->scratch + off);
	memcpy_fromio(sm->scratch + end, w->base + end, 8);
	ret = mt6761_ccif_parse_ring(sm->scratch, w->size, w->exception, q, r);
#ifdef __KERNEL__
	if (ret) {
		const u8 *p = sm->scratch + r->offset;

		pr_err_ratelimited("MD1 q%u descriptor rx %u/%u/%u tx %u/%u/%u markers %d/%d\n",
			q, get_unaligned_le32(p + 8), get_unaligned_le32(p + 12),
			get_unaligned_le32(p + 16), get_unaligned_le32(p + 20),
			get_unaligned_le32(p + 24), get_unaligned_le32(p + 28),
			get_unaligned_le32(p) == MT6761_CCIF_RING_HEAD &&
			get_unaligned_le32(p + 4) == MT6761_CCIF_RING_HEAD,
			get_unaligned_le32(sm->scratch + end) == MT6761_CCIF_RING_TAIL &&
			get_unaligned_le32(sm->scratch + end + 4) == MT6761_CCIF_RING_TAIL);
	}
#endif
	return ret;
}

/* Peek exactly one complete frame, leaving ownership with the modem until accepted. */
static inline int mt6761_md1_shmem_rx(struct mt6761_md1_shmem *sm, u32 q, u8 *buf, u32 capacity)
{
	struct mt6761_md1_window w;
	const struct mt6761_ccif_fifo *f = &w.ring.rx;
	struct mt6761_ccif_header h;
	u32 available, span, len, first, start;
	int ret;

	if (sm->pending)
		return -EBUSY;
	ret = mt6761_md1_shmem_window(sm, q, &w);
	if (ret)
		return ret;
	available = (f->wr + f->length - f->rd) % f->length;
	if (available < 32)
		return -EAGAIN;
	/* The peer publishes its producer cursor after the complete packet. */
	rmb();
	start = f->offset + f->rd;
	len = readl(w.base + start + 4);
	if (len < 16 || len > f->length - 24) {
#ifdef __KERNEL__
		pr_err_ratelimited("MD1 q%u invalid length %u rd %u wr %u\n",
				   q, len, f->rd, f->wr);
#endif
		return -EBADMSG;
	}
	span = (len + 23) & ~7U;
	if (span > available)
		return -EAGAIN;
	if (len > capacity)
		return -EMSGSIZE;
	first = min(span, f->length - f->rd);
	memcpy_fromio(sm->scratch + start, w.base + start, first);
	if (first != span)
		memcpy_fromio(sm->scratch + f->offset, w.base + f->offset, span - first);
	if (get_unaligned_le32(sm->scratch + start + 4) != len)
		return -EAGAIN;
	ret = mt6761_ccif_rx_peek(sm->scratch, w.size, w.exception, q, buf, capacity, &sm->next);
	if (ret < 0) {
#ifdef __KERNEL__
		u32 tail = f->offset + (f->rd + span - 8) % f->length;

		pr_err_ratelimited("MD1 q%u frame %u rd %u wr %u markers %d/%d/%d\n",
			q, len, f->rd, f->wr,
			get_unaligned_le32(sm->scratch + start) == MT6761_CCIF_PACKET_HEAD,
			get_unaligned_le32(sm->scratch + tail) == MT6761_CCIF_PACKET_TAIL,
			get_unaligned_le32(sm->scratch + tail + 4) == MT6761_CCIF_PACKET_TAIL);
#endif
		return ret;
	}
	mt6761_ccif_decode_header(buf, len, &h);
	sm->hs2 = sm->state == MD1_SM_WAIT_HS2 && !q && !h.channel && !h.data[1] &&
		  h.reserved != MT6761_CCIF_BOOT_CHECK;
	sm->queue = q;
	sm->rd = f->rd;
	sm->pending = true;
	return ret;
}

/* A failed delivery may be retried by retaining the private frame and pending slot. */
static inline int mt6761_md1_shmem_accept(struct mt6761_md1_shmem *sm)
{
	struct mt6761_md1_window w;
	int ret;

	if (!sm->pending)
		return -EINVAL;
	ret = mt6761_md1_shmem_window(sm, sm->queue, &w);
	if (ret)
		return ret;
	if (sm->rd != w.ring.rx.rd)
		return -EAGAIN;
	ret = mt6761_ccif_consume_rx(w.base, sm->scratch, w.size, w.exception, sm->queue, sm->next);
	if (ret)
		return ret;
	sm->pending = false;
	if (sm->hs2)
		sm->state = MD1_SM_READY;
	return 0;
}

static inline int mt6761_md1_shmem_tx(struct mt6761_md1_shmem *sm, struct mt6761_ccif_io *io,
				      u32 q, const u8 *frame, u32 len)
{
	struct mt6761_md1_window w;
	int ret;

	ret = mt6761_md1_shmem_window(sm, q, &w);
	if (ret)
		return ret;
	if (sm->state == MD1_SM_WAIT_HS2 && q == 4)
		ret = mt6761_ccif_publish_ring(io, w.base, sm->scratch, w.size, w.exception,
					       q, frame, len, 0, &sm->fs_notify);
	else
		ret = mt6761_ccif_publish_tx(io, w.base, sm->scratch, w.size, w.exception,
					     q, frame, len, MT6761_CCIF_BUSY_US);
	if (io && io->tx_fault)
		sm->state = MD1_SM_FAULT;
	return ret;
}
#endif
