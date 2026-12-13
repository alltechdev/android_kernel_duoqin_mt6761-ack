/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 MUSB host isochronous packet ownership. Copyright 2026 alltechdev */
#ifndef MT6761_HOST_ISO_H
#define MT6761_HOST_ISO_H

#include "mt6761-qmu.h"
#include "mt6761-host-time.h"

struct mt6761_iso_transfer;
/* Atomic provider: READY proves publication uses this deadline, including
 * queued FIFO/descriptor state; current_time <= deadline alone is insufficient.
 * DEFER covers unknown/future opportunity, EXPIRED omits, negative loses epoch.
 * No reentry/free; the controller owns this callback through native giveback.
 */
typedef int (*mt6761_iso_classifier)(struct mt6761_iso_transfer *, u64 deadline);

struct mt6761_iso_transfer {
	struct mt6761_qmu_request request;
	struct list_head owner_node, done_node;
	int completion_status;
	bool completed, published, accepted, timed;
	struct mt6761_iso_timeline planned_from;
	struct mt6761_iso_slot_plan slots;
	mt6761_iso_classifier classify;
	struct urb *urb;
	struct musb_qh *qh;
	struct musb *musb;
	bool receive;
	struct mt6761_qmu_fragment packets[];
};

struct mt6761_iso_transfer *mt6761_iso_prepare(struct urb *urb, gfp_t flags);
int mt6761_iso_bind_time(struct mt6761_iso_transfer *, mt6761_iso_classifier);
/* Plan before usbcore linkage under the endpoint controller lock. */
int mt6761_iso_plan(struct mt6761_iso_transfer *,
 const struct mt6761_iso_timeline *, u64 now, u32 lead, bool asap);
/* Select an unexpired suffix only before backend publication. */
int mt6761_iso_begin(struct mt6761_iso_transfer *transfer, u32 skipped);
int mt6761_iso_finish(struct mt6761_iso_transfer *transfer, int status);
/* slot is the qualified hardware next-service slot if DMA is armed NOW.
 * This function does not obtain that hardware contract from a coarse clock.
 * It never invokes native giveback; caller flushes after backend return.
 */
int musb_h_iso_release_slot(struct musb *, struct mt6761_iso_transfer *, u64 slot);
int musb_h_qmu_flush(struct musb *musb);
int musb_h_qmu_quiesce(struct musb *musb, int status);

void mt6761_iso_copyback(struct urb *urb, void *dest, const void *src);

#endif
