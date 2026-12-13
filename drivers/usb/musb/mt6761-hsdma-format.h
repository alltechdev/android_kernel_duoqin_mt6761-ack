/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6761 MUSB register formats and ownership.
 * Derived from drivers/misc/mediatek/usb20/musbhsdma.{c,h}
 * Copyright (C) 2017-2018 MediaTek Inc.
 * Copyright (C) 2026 alltechdev
 */
#ifndef MT6761_HSDMA_FORMAT_H
#define MT6761_HSDMA_FORMAT_H

#include <linux/types.h>

#define MT6761_HSDMA_CHANNELS	8
#define MT6761_HSDMA_FIRST	1
#define MT6761_HSDMA_LIMIT	0x100000U
#define MT6761_HSDMA_COUNT_MASK	0x00ffffffU
#define MT6761_HSDMA_ADDR_MASK	0xfffffffffULL
#define MT6761_HSDMA_BUS_ERROR	0x0100U

struct mt6761_hsdma_program {
	u32 address;
	u32 count;
	u16 control;
};

/*
 * With QMU active, CONTROL0 carries shared ADDR36 and burst settings.
 * The stock allocator never hands channel 0 to a transfer. Zero means full.
 */
static inline u8 mt6761_hsdma_available(u8 used)
{
	u8 index;

	for (index = MT6761_HSDMA_FIRST; index < MT6761_HSDMA_CHANNELS; ++index)
		if (!(used & (1U << index)))
			return index;

	return 0;
}

static inline bool
mt6761_hsdma_encode(struct mt6761_hsdma_program *out, u8 ep, bool tx,
		    u16 packet, u8 mode, u64 address, u32 length)
{
	if (!ep || ep > 15 || !packet || mode > 1 || !length ||
	    length > MT6761_HSDMA_LIMIT || (mode && length < packet) ||
	    address > MT6761_HSDMA_ADDR_MASK - (length - 1) ||
	    (u32)address > 0xffffffffU - (length - 1))
		return false;

	out->address = (u32)address;
	out->count = length | ((u32)(address >> 32) << 24);
	/* ADDR36, INCR16, endpoint, IRQ, mode, direction, enable. */
	out->control = 0x4609U | (ep << 4) | (mode << 2) | (tx << 1);
	return true;
}

/*
 * The DMA address advances to one byte beyond the completed payload. A
 * segment may end exactly on a 4 GiB boundary. Accept the wrapped low word
 * there with either the previous or incremented high nibble. Never infer
 * movement across an unverified boundary from a truncated pointer alone.
 */
static inline bool mt6761_hsdma_actual(u64 start, u32 length, u32 low,
				       u32 count, u32 *actual)
{
	u32 delta = low - (u32)start;
	u32 high = (count >> 24) & 0xf;
	u64 next = start + delta;

	if (!length || length > MT6761_HSDMA_LIMIT || delta > length ||
	    start > MT6761_HSDMA_ADDR_MASK - (length - 1))
		return false;
	if (high != ((next >> 32) & 0xf) &&
	    (low || delta != length || high != (start >> 32)))
		return false;
	*actual = delta;
	return true;
}

#endif
