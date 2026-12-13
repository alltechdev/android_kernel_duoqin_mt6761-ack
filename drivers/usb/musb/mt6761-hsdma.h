/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (C) 2026 alltechdev */
#ifndef MT6761_HSDMA_H
#define MT6761_HSDMA_H

#include "musb_core.h"

/* The core must dispatch errors to its current URB or usb_request owner.
 * Generic musb_dma_completion() has no status parameter.
 */
typedef void (*mt6761_hsdma_error_fn)(struct musb *musb, struct dma_channel *channel,
				     u8 epnum, bool tx,
				     int status);

struct dma_controller *mt6761_host_dma_init(struct musb *m, void __iomem *base);
struct dma_controller *mt6761_hsdma_create(struct musb *musb, void __iomem *base,
					   mt6761_hsdma_error_fn error);
void mt6761_hsdma_destroy(struct dma_controller *dma);

/* Call with musb->lock held and the USB register clock running. */
void mt6761_hsdma_enable(struct dma_controller *dma);
void mt6761_hsdma_quiesce(struct dma_controller *dma);
irqreturn_t mt6761_hsdma_irq(struct dma_controller *dma);

#endif
