/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026 alltechdev */
#ifndef MT6761_QMU_GADGET_PLAN_H
#define MT6761_QMU_GADGET_PLAN_H
#include <linux/types.h>

struct mt6761_qmu_dma_range {
	u64 dma;
	u32 length;
};
struct mt6761_qmu_gadget_piece {
	u64 dma;
	u32 offset;
	u32 length;
	bool bounce;
	bool zlp;
};
/*
 * One descriptor must never terminate an intermediate USB packet. A packet
 * crossing discontiguous DMA segments uses a packet-sized coherent bridge;
 * the adapter copies only that packet, never rounds a mapping past its end.
 * emit may be called twice (count, then materialize); it must report errors.
 */
int mt6761_qmu_gadget_plan(const struct mt6761_qmu_dma_range *ranges, u32 count,
			 u32 length, u16 maxpacket, bool transmit, bool zero,
			 int (*emit)(void *, const struct mt6761_qmu_gadget_piece *),
			 void *context);
#endif
