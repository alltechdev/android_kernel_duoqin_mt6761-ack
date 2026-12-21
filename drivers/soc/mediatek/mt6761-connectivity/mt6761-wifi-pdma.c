// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016 MediaTek Inc.
 * F21 CONNAC AXI. Adapted under GPLv2 from kernel-f21
 * 04d5c9fb900818e94aae8470bc7cab57654babe6, drivers/misc/mediatek/connectivity/
 * wlan/gen4m/{chips/{connac/connac,common/cmm_asic_connac}.c,os/linux/hif/
 * {axi/axi.c,common/{hal_pdma.c,kal_pdma.c,include/hif_pdma.h}},
 * include/nic/{connac_reg,mt66xx_reg}.h}.
 */
#ifdef __KERNEL__
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/unaligned.h>
#endif
#include "mt6761-wifi-pdma.h"

#define TOKEN_DMA	BIT(0)
#define TOKEN_FW	BIT(1)

#define PDMA_DUMMY		0x40a8
#define PDMA_APSRC		0x4160
#define PDMA_SW_STATUS		0x41f0
#define PDMA_SW_ENABLE		0x41f4
#define PDMA_STATUS		0x4200
#define PDMA_MASK		0x4204
#define PDMA_GLOBAL		0x4208
#define PDMA_RESET		0x420c
#define PDMA_PAUSE		0x4224
#define PDMA_ENABLE		(BIT(0) | BIT(2))
#define PDMA_BUSY		(BIT(1) | BIT(3))
#define PDMA_SW_INT		BIT(29)
#define PDMA_ERRORS		GENMASK(5, 2)
#define PDMA_IRQ_FIELDS		(PDMA_SW_INT | GENMASK(23, 4) | GENMASK(1, 0))
#define PDMA_IRQ_ENABLE		(PDMA_SW_INT | BIT(19) | BIT(7) | BIT(4) | BIT(1) | BIT(0))
#define DESC_DONE		BIT(31)
#define DESC_LAST		BIT(30)
#define DESC_LEN(n)		((u32)(n) << 16)
#define CMD_BYTES		4096
#define DATA_BYTES		1600 /* ALIGN(1532 + 32 + 32, 8) */
#define TX_ENTRIES		256

static const struct {
	u16 base;
	u16 ext;
	u16 count;
	u16 size;
} layout[MT6761_WIFI_RINGS] = {
	/* Command uses HW ring 15 and SW extension slot 2 on this generation. */
	[MT6761_TX_DATA]   = { 0x4300, 0x4500, 256, 0 },
	[MT6761_TX_UNUSED] = { 0x4310, 0x4504, 256, 0 },
	[MT6761_TX_CMD]    = { 0x43f0, 0x4508, 256, 0 },
	[MT6761_TX_FWDL]   = { 0x4330, 0x450c, 256, 0 },
	[MT6761_RX_DATA]   = { 0x4400, 0x4580, 256, 2352 },
	[MT6761_RX_EVENT]  = { 0x4410, 0x4584, 16, 3840 },
};

static int alloc_buffer(struct mt6761_wifi_hif *h, struct mt6761_wifi_buffer *buf, size_t size)
{
	void *cpu;
	int ret = mt6761_wifi_hif_alloc(h, size, &cpu, &buf->dma);

	if (!ret)
		buf->cpu = cpu;
	return ret;
}

int mt6761_wifi_pdma_prepare(struct mt6761_wifi_pdma *p, struct mt6761_wifi_hif *h,
			      const struct mt6761_wifi_pdma_ops *ops, void *ctx)
{
	size_t saved = h->used;
	unsigned int i;
	void *cpu;
	int ret;

	if (p->hif || h->power)
		return -EBUSY;
	if (!ops || !ops->schedule || !ops->rx || !ops->done || !ops->recovery)
		return -EINVAL;
	for (i = 0; i < MT6761_WIFI_RINGS; i++) {
		struct mt6761_wifi_ring *ring = &p->rings[i];

		ret = mt6761_wifi_hif_alloc(h, layout[i].count * sizeof(*ring->desc),
					    &cpu, &ring->dma);
		if (ret)
			goto fail;
		ring->desc = cpu;
	}
	ret = alloc_buffer(h, &p->cmd, CMD_BYTES * TX_ENTRIES);
	if (ret)
		goto fail;
	for (i = MT6761_RX_DATA; i <= MT6761_RX_EVENT; i++) {
		ret = alloc_buffer(h, &p->rx[i - MT6761_RX_DATA], layout[i].size * layout[i].count);
		if (ret)
			goto fail;
	}
	ret = alloc_buffer(h, &p->data, DATA_BYTES * ARRAY_SIZE(p->data_busy));
	if (ret)
		goto fail;
	p->hif = h;
	p->ops = ops;
	p->ctx = ctx;
	atomic_set(&p->masked, 0);
	return 0;
fail:
	h->used = saved;
	memset(p, 0, sizeof(*p));
	return ret;
}

static int update(struct mt6761_wifi_pdma *p, u32 reg, u32 mask, u32 val)
{
	u32 word;
	int ret = mt6761_wifi_hif_read(p->hif, reg, &word);

	if (ret)
		return ret;
	return mt6761_wifi_hif_write(p->hif, reg, (word & ~mask) | val);
}

static int configure(struct mt6761_wifi_pdma *p, bool on)
{
	struct mt6761_wifi_hif *h = p->hif;
	unsigned int i;
	u32 cfg;
	int ret;

	ret = update(p, PDMA_MASK, PDMA_IRQ_FIELDS, on ? PDMA_IRQ_ENABLE : 0);
	if (ret)
		return ret;
	/* 36-bit, little endian FIFO, multi-DMA 2, burst 3, TX writeback. */
	if (on)
		ret = update(p, PDMA_GLOBAL, GENMASK(11, 10),
			     BIT(30) | BIT(26) | BIT(12) | BIT(11) | GENMASK(6, 4) | PDMA_ENABLE);
	else
		ret = update(p, PDMA_GLOBAL, PDMA_ENABLE, 0);
	if (ret)
		return ret;
	ret = mt6761_wifi_hif_write(h, PDMA_PAUSE, 0);
	if (ret)
		return ret;
	ret = mt6761_wifi_hif_write(h, PDMA_SW_ENABLE, PDMA_ERRORS);
	if (ret)
		return ret;
	ret = update(p, PDMA_APSRC, 0, BIT(4));
	if (ret)
		return ret;
	if (on)
		return mt6761_wifi_hif_write(h, PDMA_PAUSE, 0);
	for (i = 0; i <= 100; i++) {
		ret = mt6761_wifi_hif_read(h, PDMA_GLOBAL, &cfg);
		if (ret)
			return ret;
		if (!(cfg & (PDMA_BUSY | PDMA_ENABLE)))
			return mt6761_wifi_hif_write(h, PDMA_RESET, U32_MAX);
		if (i < 100)
			usleep_range(1000, 1100);
	}
	return -ETIMEDOUT;
}

static void rx_post(struct mt6761_wifi_pdma *p, unsigned int id, unsigned int idx)
{
	struct mt6761_wifi_desc *d = &p->rings[id].desc[idx];
	u32 size = layout[id].size;
	dma_addr_t dma = p->rx[id - MT6761_RX_DATA].dma + idx * size;

	d->ptr = cpu_to_le32(lower_32_bits(dma));
	d->ptr1 = cpu_to_le32(upper_32_bits(dma));
	d->info = 0;
	/* Transfer ownership only after the address is visible. */
	dma_wmb();
	WRITE_ONCE(d->ctrl, cpu_to_le32(DESC_LEN(size)));
}

static int program_ring(struct mt6761_wifi_pdma *p, unsigned int id)
{
	struct mt6761_wifi_ring *r = &p->rings[id];
	struct mt6761_wifi_hif *h = p->hif;
	u32 base = layout[id].base, count = layout[id].count;
	unsigned int i;
	int ret;

	r->producer = 0;
	r->consumer = 0;
	r->segmented = false;
	memset(r->desc, 0, sizeof(*r->desc) * count);
	if (layout[id].size) {
		for (i = 0; i < count; i++)
			rx_post(p, id, i);
		r->producer = count - 1;
	}
	/* Publish the coherent descriptors before writing the ring indices. */
	dma_wmb();
	ret = mt6761_wifi_hif_write(h, base, lower_32_bits(r->dma));
	if (ret)
		return ret;
	ret = mt6761_wifi_hif_write(h, base + 8, r->producer);
	if (ret)
		return ret;
	ret = mt6761_wifi_hif_write(h, base + 4, count);
	if (ret)
		return ret;
	return mt6761_wifi_hif_write(h, layout[id].ext, upper_32_bits(r->dma));
}

static irqreturn_t pdma_irq(int irq, void *ctx)
{
	struct mt6761_wifi_pdma *p = ctx;

	if (!READ_ONCE(p->accepting))
		return IRQ_NONE;
	if (!atomic_cmpxchg(&p->masked, 0, 1)) {
		disable_irq_nosync(irq);
		p->ops->schedule(p->ctx);
	}
	return IRQ_HANDLED;
}

int mt6761_wifi_pdma_stop(struct mt6761_wifi_pdma *p)
{
	int ret;

	if (!p->armed)
		return 0;
	p->caps.valid = false;
	p->running = false;
	WRITE_ONCE(p->accepting, false);
	ret = configure(p, false);
	if (ret)
		return ret;
	if (p->hif->cookie) {
		synchronize_irq(p->hif->irq);
		if (atomic_xchg(&p->masked, 0))
			enable_irq(p->hif->irq);
		ret = mt6761_wifi_hif_free_irq(p->hif);
		if (ret)
			return ret;
	}
	/* No command buffer may be scrubbed while the device can still read it. */
	memzero_explicit(p->cmd.cpu, CMD_BYTES * TX_ENTRIES);
	p->armed = false;
	return 0;
}

int mt6761_wifi_pdma_start_polling(struct mt6761_wifi_pdma *p)
{
	unsigned int i;
	int ret;

	if (!p->hif || p->armed || p->hif->cookie)
		return -EBUSY;
	if (!p->hif->power || !p->hif->driver_owned)
		return -EACCES;
	p->armed = true;
	p->unwind_error = 0;
	ret = configure(p, false);
	if (ret)
		goto fail;
	memset(p->data_busy, 0, sizeof(p->data_busy));
	memset(p->cmd_busy, 0, sizeof(p->cmd_busy));
	for (i = 0; i < MT6761_WIFI_RINGS; i++) {
		ret = program_ring(p, i);
		if (ret)
			goto fail;
	}
	ret = mt6761_wifi_hif_request_irq(p->hif, pdma_irq, p);
	if (ret)
		goto fail;
	/*
	 * Firmware download polls the rings. An interrupt before polling
	 * starts would leave the line masked by work that needs the same
	 * WMT lock. Synchronize before the handler can accept an event.
	 */
	disable_irq(p->hif->irq);
	WRITE_ONCE(p->accepting, true);
	ret = configure(p, true);
	if (!ret)
		ret = mt6761_wifi_hif_write(p->hif, PDMA_DUMMY, 0x13);
	if (ret) {
		enable_irq(p->hif->irq);
		goto fail;
	}
	p->running = true;
	return 0;
fail:
	p->unwind_error = mt6761_wifi_pdma_stop(p);
	return ret;
}

static int submit(struct mt6761_wifi_pdma *p, enum mt6761_wifi_ring_id id,
		  dma_addr_t dma, u32 len)
{
	struct mt6761_wifi_ring *r = &p->rings[id];
	struct mt6761_wifi_desc *d = &r->desc[r->producer];
	u16 next = (r->producer + 1) % TX_ENTRIES;
	int ret;

	if (next == r->consumer)
		return -ENOSPC;
	d->ptr = cpu_to_le32(lower_32_bits(dma));
	d->ptr1 = 0;
	d->info = cpu_to_le32(upper_32_bits(dma));
	WRITE_ONCE(d->ctrl, cpu_to_le32(DESC_LAST | DESC_LEN(len)));
	/* Publish the frame and descriptor before advancing CIDX. */
	dma_wmb();
	ret = mt6761_wifi_hif_write(p->hif, layout[id].base + 8, next);
	if (!ret)
		r->producer = next;
	return ret;
}

int mt6761_wifi_pdma_command(struct mt6761_wifi_pdma *p, bool download,
			      const void *buf, size_t len)
{
	enum mt6761_wifi_ring_id id = download ? MT6761_TX_FWDL : MT6761_TX_CMD;
	u16 slot = p->rings[id].producer;
	u32 offset = slot * CMD_BYTES;
	int ret;

	if (!p->running)
		return -EHOSTDOWN;
	if (!buf || !len || len > CMD_BYTES)
		return -EINVAL;
	/* FWDL and command rings share the same BSP buffer pool. */
	if (p->cmd_busy[slot])
		return -EBUSY;
	memcpy(p->cmd.cpu + offset, buf, len);
	ret = submit(p, id, p->cmd.dma + offset, len);
	if (!ret)
		p->cmd_busy[slot] = true;
	else
		memzero_explicit(p->cmd.cpu + offset, len);
	return ret;
}

int mt6761_wifi_pdma_buffer(struct mt6761_wifi_pdma *p, u16 token,
			     struct mt6761_wifi_buffer *out)
{
	if (!p->running)
		return -EHOSTDOWN;
	if (!out || token >= ARRAY_SIZE(p->data_busy))
		return -EINVAL;
	if (p->data_busy[token])
		return -EBUSY;
	out->cpu = p->data.cpu + token * DATA_BYTES;
	out->dma = p->data.dma + token * DATA_BYTES;
	return 0;
}

int mt6761_wifi_pdma_data(struct mt6761_wifi_pdma *p, u16 token)
{
	struct mt6761_wifi_buffer buf;
	u16 slot = p->rings[MT6761_TX_DATA].producer;
	int ret;

	ret = mt6761_wifi_pdma_buffer(p, token, &buf);
	if (ret)
		return ret;
	/* CONNAC has no CR4 payload prefix. The TX append references payload. */
	ret = submit(p, MT6761_TX_DATA, buf.dma, 64);
	if (!ret) {
		p->data_slot[slot] = token;
		p->data_busy[token] = TOKEN_DMA | TOKEN_FW;
	}
	return ret;
}

/*
 * CONNAC AXI, gen4m nic/nic_txd_v1.c and chips/common/cmm_asic_connac.c
 * (fillTxDescAppendByHostV2) at 9e222acca6c03c28372ff303dbb2b50cb412dbe5.
 * Single Ethernet II MSDU to the associated AP. The ring carries only the
 * long descriptor and append. N9 counts the descriptor and payload instead.
 */
int mt6761_wifi_pdma_ethernet(struct mt6761_wifi_pdma *p, u16 token,
			       const struct mt6761_wifi_peer *peer, const u8 *frame, size_t len)
{
	struct mt6761_wifi_buffer buf;
	dma_addr_t payload;
	u8 *tx;
	int ret;

	if (!peer || !frame || len < 14 || len > 1532 ||
	    peer->queue > 31 || peer->tid > 7 || peer->own_mac > 63)
		return -EINVAL;
	/* The station checks the EAPOL control port before submission. */
	if (frame[12] < 6 || (frame[12] == 0x81 && !frame[13]) ||
	    (frame[12] == 0x88 && frame[13] == 0xa8))
		return -EOPNOTSUPP;
	ret = mt6761_wifi_pdma_buffer(p, token, &buf);
	if (ret)
		return ret;
	/* The AXI ring has four high address bits but the append has three. */
	if (buf.dma > (1ULL << 35) - 64 - len)
		return -ERANGE;
	payload = buf.dma + 64;
	tx = buf.cpu;
	memset(tx, 0, 64);
	put_unaligned_le16(32 + len, tx);
	tx[2] = (12 + 4) / 2; /* EtherType offset in words including PSE header */
	tx[3] = peer->queue << 2;
	tx[4] = peer->wlan_idx;
	tx[5] = BIT(7) | BIT(4); /* long format, Ethernet II */
	tx[6] = peer->tid << 5;
	tx[7] = peer->own_mac << 2;
	put_unaligned_le16((30 << 11) | (peer->protected_frame ? BIT(1) : 0), tx + 12);
	/* gen4m nicTxDescCompose uses BMC and no-ACK on multicast.
	 * Only the exclusive SAP role uses broadcast WTBL 2. Station
	 * multicast still travels to its unicast AP on WTBL 3.
	 */
	if (peer->wlan_idx == 2 && (frame[0] & 1)) {
		tx[9] |= BIT(2);
		tx[12] |= BIT(0);
	}
	put_unaligned_le16(token | BIT(15), tx + 32);
	put_unaligned_le32(lower_32_bits(payload), tx + 40);
	put_unaligned_le16(len | (upper_32_bits(payload) << 12) | BIT(15), tx + 44);
	memcpy(tx + 64, frame, len);
	return mt6761_wifi_pdma_data(p, token);
}

static void complete_tx(struct mt6761_wifi_pdma *p, unsigned int id)
{
	struct mt6761_wifi_ring *r = &p->rings[id];
	u16 end = r->producer;

	while (r->consumer != end) {
		u16 idx = r->consumer;
		u16 slot = id == MT6761_TX_DATA ? p->data_slot[idx] : idx;

		if (!(le32_to_cpu(READ_ONCE(r->desc[idx].ctrl)) & DESC_DONE))
			break;
		/* Finish device writes before handing a buffer back. */
		dma_rmb();
		if (id == MT6761_TX_DATA) {
			p->data_busy[slot] &= ~TOKEN_DMA;
		} else {
			/* N9 commands may contain station keys or board calibration. */
			if (id == MT6761_TX_CMD)
				memzero_explicit(p->cmd.cpu + slot * CMD_BYTES, CMD_BYTES);
			p->cmd_busy[slot] = false;
		}
		r->consumer = (idx + 1) % TX_ENTRIES;
		p->ops->done(p->ctx, id, slot);
	}
}

/*
 * CONNAC format 1, gen4m include/nic/nic_rx.h HW_MAC_MSDU_REPORT
 * and hal_pdma.c halRxProcessMsduReport. DDONE retires the descriptor,
 * but firmware can still read the Ethernet payload via the TX append.
 */
static int msdu_report(struct mt6761_wifi_pdma *p, const u8 *rx, u32 len)
{
	unsigned int count, bytes, i;

	if (len < 4 || (rx[3] >> 5) != 6)
		return -ENOMSG;
	bytes = get_unaligned_le16(rx);
	count = rx[2] & 0x7f;
	if (!count || bytes > len || bytes < 8 + count * 4)
		return -EMSGSIZE;
	if ((rx[6] & 7) != 1)
		return -EPROTO;

	/* Validate the entire report before returning any storage. */
	for (i = 0; i < count; i++) {
		u16 token = get_unaligned_le16(rx + 8 + 4 * i);

		if (token >= ARRAY_SIZE(p->data_busy) || !(p->data_busy[token] & TOKEN_FW))
			return -EINVAL;
	}
	for (i = 0; i < count; i++) {
		u16 token = get_unaligned_le16(rx + 8 + 4 * i);

		p->data_busy[token] &= ~TOKEN_FW;
	}
	return 0;
}

static int complete_rx(struct mt6761_wifi_pdma *p, unsigned int id)
{
	struct mt6761_wifi_ring *r = &p->rings[id];
	bool event = id == MT6761_RX_EVENT;
	u32 count = layout[id].count, size = layout[id].size;
	unsigned int i;

	for (i = 0; i < count; i++) {
		u16 idx = r->consumer;
		u32 ctrl = le32_to_cpu(READ_ONCE(r->desc[idx].ctrl));
		u32 len = (ctrl >> 16) & 0x3fff;

		if (!(ctrl & DESC_DONE))
			break;
		/* Packet contents are visible after DDONE. */
		dma_rmb();
		if (r->segmented || !(ctrl & DESC_LAST) || !len || len > size) {
			p->dropped++;
		} else {
			const u8 *rx = p->rx[event].cpu + idx * size;
			int ret = msdu_report(p, rx, len);

			if (ret == -ENOMSG)
				p->ops->rx(p->ctx, event, rx, len);
			else if (ret)
				p->dropped++;
		}
		r->segmented = !(ctrl & DESC_LAST);
		rx_post(p, id, idx);
		r->producer = idx;
		r->consumer = (idx + 1) % count;
	}
	if (!i)
		return 0;
	/* Replenish the entire completed batch before notifying the device. */
	dma_wmb();
	return mt6761_wifi_hif_write(p->hif, layout[id].base + 8, r->producer);
}

/* Caller must retry or quiesce on errors. Keep the level IRQ masked until
 * W1C and all descriptor updates succeed, including after a wake from FW own.
 */
int mt6761_wifi_pdma_service(struct mt6761_wifi_pdma *p)
{
	struct mt6761_wifi_hif *h = p->hif;
	u32 status, sw;
	int ret;

	if (!p->running)
		return -EHOSTDOWN;
	if (!atomic_read(&p->masked))
		return 0;
	ret = mt6761_wifi_hif_read(h, PDMA_STATUS, &status);
	if (ret)
		return ret;
	ret = mt6761_wifi_hif_write(h, PDMA_STATUS, status);
	if (ret)
		return ret;
	if (status & PDMA_SW_INT) {
		ret = mt6761_wifi_hif_read(h, PDMA_SW_STATUS, &sw);
		if (ret)
			goto fault;
		if (sw & PDMA_ERRORS) {
			ret = mt6761_wifi_hif_write(h, PDMA_SW_STATUS, PDMA_ERRORS);
			if (ret)
				goto fault;
			p->running = false;
			p->ops->recovery(p->ctx, sw);
			return -EIO;
		}
	}
	if (status & BIT(7))
		complete_tx(p, MT6761_TX_FWDL);
	if (status & BIT(19))
		complete_tx(p, MT6761_TX_CMD);
	if (status & BIT(4))
		complete_tx(p, MT6761_TX_DATA);
	if (status & BIT(1)) {
		ret = complete_rx(p, MT6761_RX_EVENT);
		if (ret)
			goto fault;
	}
	if (status & BIT(0)) {
		ret = complete_rx(p, MT6761_RX_DATA);
		if (ret)
			goto fault;
	}
	atomic_set(&p->masked, 0);
	enable_irq(h->irq);
	return 0;
fault:
	/* The interrupt was already acknowledged. A retry cannot replay it. */
	p->running = false;
	return ret;
}
