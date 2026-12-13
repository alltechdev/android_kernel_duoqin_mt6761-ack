/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (C) 2026 alltechdev */
#ifndef MT6761_FIFO_H
#define MT6761_FIFO_H

#include <linux/errno.h>
#include <linux/types.h>

struct musb;
struct musb_qh;
struct usb_ep;

/* Fifteen contiguous 512-byte slots after the EP0 reservation.
 * The host starts at 64 bytes, gadget starts at 512. One role at a time.
 */
#define MT6761_FIFO_SLOTS 15
#define MT6761_FIFO_EPS 8

struct mt6761_fifo_region {
	u16 mask;
	u16 addr8;
	u8 size_code;
};

struct mt6761_fifo {
	struct mt6761_fifo_region region[MT6761_FIFO_EPS][2];
	u8 function[MT6761_FIFO_EPS][2];
	u16 used;
	bool host;
	bool saving;
	bool host_bulk_reserve;
};

/* Return the exact hardware allocation, without committing or touching IO.
 * Stock host double-buffer mode reserves two slots but initially programs
 * size code 6. The separate TX double-buffer bit is set at transfer time.
 */
static inline int mt6761_fifo_plan(u16 used, bool host, unsigned int bytes,
				   bool reserve_pair, struct mt6761_fifo_region *out)
{
	unsigned int slots = 1, first;
	u8 code = 6;

	if (!bytes || bytes > 4096 || (reserve_pair && bytes > 512))
		return -EINVAL;
	while (bytes > slots * 512) {
		slots <<= 1;
		code++;
	}
	if (reserve_pair) {
		slots = 2;
		if (!host)
			code |= 0x10;
	}
	for (first = 0; first + slots <= MT6761_FIFO_SLOTS; first++) {
		u16 mask = ((1U << slots) - 1) << first;

		if (used & mask)
			continue;
		out->mask = mask;
		out->addr8 = (host ? 8 : 64) + 64 * first;
		out->size_code = code;
		return 0;
	}
	return -ENOSPC;
}

int mt6761_fifo_init(struct musb *musb);
int mt6761_fifo_configure(struct musb *musb);
void mt6761_musb_config_ep(struct usb_ep *ep, const char *name);
void mt6761_fifo_function(struct musb *musb, u8 address, const char *name);

/* Requires musb->lock, IRQs disabled, USB clocks enabled, endpoint idle.
 * No active DMA or QMU owner may remain when a region is released.
 */
int mt6761_fifo_gadget_enable(struct musb *musb, u8 epnum, bool tx, u8 type);
void mt6761_fifo_gadget_disable(struct musb *musb, u8 epnum, bool tx);
int mt6761_host_reserve(struct musb *m, struct musb_qh *qh, bool receive);
int mt6761_fifo_host_enable(struct musb *musb, u8 epnum, bool tx,
			    unsigned int maxpacket, u8 mult, u8 type);
void mt6761_fifo_host_disable(struct musb *musb, u8 epnum, bool tx);
int mt6761_fifo_set_role(struct musb *musb, bool host);
#endif
