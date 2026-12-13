// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026 alltechdev */
#include <linux/errno.h>
#include <linux/minmax.h>
#include "mt6761-qmu-gadget-plan.h"

int mt6761_qmu_gadget_plan(const struct mt6761_qmu_dma_range *ranges, u32 count,
			 u32 length, u16 maxpacket, bool transmit, bool zero,
			 int (*emit)(void *, const struct mt6761_qmu_gadget_piece *),
			 void *context)
{
	u32 range = 0, within = 0, offset = 0, pieces = 0;
	u32 limit, i;
	u64 total = 0;
	int ret;

	if (!emit || !maxpacket || maxpacket > 3072 || (length && (!ranges || !count)))
		return -EINVAL;
	if (count > 65535)
		return -E2BIG;
	for (i = 0; i < count; i++) {
		if (!ranges[i].length)
			continue;
		if (ranges[i].dma > 0xfffffffffULL ||
		    (u64)ranges[i].length - 1 > 0xfffffffffULL - ranges[i].dma)
			return -ERANGE;
		total += ranges[i].length;
	}
	if (total < length)
		return -EMSGSIZE;
	limit = (65535U / maxpacket) * maxpacket;
	do {
		struct mt6761_qmu_gadget_piece piece = { .offset = offset };
		u32 available, remaining = length - offset, consume;

		if (!remaining) {
			/* No user buffer mapping exists for this pure ZLP. */
			piece.zlp = transmit;
		} else {
			while (range < count && within == ranges[range].length) {
				range++;
				within = 0;
			}
			if (range == count)
				return -EMSGSIZE;
			available = min(ranges[range].length - within, remaining);
			if (ranges[range].dma > 0xfffffffffULL ||
			    (u64)ranges[range].length - 1 > 0xfffffffffULL - ranges[range].dma)
				return -ERANGE;
			piece.dma = ranges[range].dma + within;
			if (available < maxpacket && available < remaining) {
				piece.bounce = true;
				piece.dma = 0;
				piece.length = min_t(u32, maxpacket, remaining);
			} else if (available == remaining && remaining <= 65535) {
				piece.length = remaining;
			} else {
				piece.length = min(available / maxpacket * maxpacket, limit);
			}
			piece.zlp = transmit && zero && offset + piece.length == length &&
				    !(length % maxpacket);
		}
		if (++pieces > 65535)
			return -E2BIG;
		ret = emit(context, &piece);
		if (ret)
			return ret;
		consume = piece.length;
		while (consume) {
			u32 step;

			while (range < count && within == ranges[range].length) {
				range++;
				within = 0;
			}
			if (range == count)
				return -EMSGSIZE;
			step = min(consume, ranges[range].length - within);
			within += step;
			consume -= step;
		}
		offset += piece.length;
	} while (offset < length);
	return 0;
}
