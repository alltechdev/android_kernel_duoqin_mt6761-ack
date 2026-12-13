/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026 alltechdev */
#ifndef MT6761_QMU_H
#define MT6761_QMU_H

#include <linux/dma-mapping.h>
#include <linux/list.h>
#include <linux/spinlock.h>

#include "mt6761-qmu-format.h"

struct mt6761_qmu;
struct work_struct;

enum mt6761_qmu_role {
	MT6761_QMU_GADGET,
	MT6761_QMU_HOST,
};

/* Core supplies stable, already-mapped SG/ISO/packet-boundary fragments. */
struct mt6761_qmu_fragment {
	dma_addr_t dma;
	u32 length;
	u32 packet_index;
	bool zlp;
};

enum mt6761_qmu_fragment_time {
 MT6761_QMU_FRAGMENT_READY,
 MT6761_QMU_FRAGMENT_DEFER,
 MT6761_QMU_FRAGMENT_EXPIRED,
};

struct mt6761_qmu_request {
	const struct mt6761_qmu_fragment *fragments;
	u32 fragment_count;
	void *context;
	/* fragment_done only updates owner metadata; it must not reenter/free. */
	void (*fragment_done)(struct mt6761_qmu_request *, u32 fragment,
			      u32 actual, int status);
	/* complete runs once after retirement; native giveback may reenter. */
	void (*complete)(struct mt6761_qmu_request *, int status);
	/* Optional HOST ISO deadline classifier, immediately before HWO.
	 * No reentry/free: READY, DEFER (also for unknown clock), EXPIRED,
	 * or a negative clock/epoch error requiring STOP. Expired packets
	 * receive fragment_done(...,0,-EXDEV), never a DMA descriptor/ZLP.
	 */
	int (*fragment_time)(struct mt6761_qmu_request *, u32 fragment);
	bool is_isochronous;
	bool short_not_ok;
	/* Backend-owned fields after submit; caller may not change/free them. */
	struct list_head node;
	u64 actual;
	u64 epoch;
	u32 submitted;
	u32 retired;
	int status;
	bool queued;
};

struct mt6761_qmu_config {
	struct device *dma_device;
	void __iomem *mregs;
	void __iomem *endpoint_regs[MT6761_QMU_ENDPOINTS + 1];
	void (*ep_select)(void __iomem *mregs, u8 endpoint);
	spinlock_t *controller_lock;
	u16 ordinary_descriptors;
	u16 iso_descriptors;
	u8 iso_last_endpoint;
	/* A bounded stop deadline; target qualification must establish its value. */
	u32 stop_timeout_us;
	/* Experimental, immutable: never DMA to a gadget function's storage. */
	bool isolate_gadget_payloads;
	/* Atomic, non-reentrant: record/schedule real recovery; never inline reset. */
	void (*fatal_error)(void *context, u8 endpoint, bool receive, int error);
	void *recovery_context;
};

/* Process context: fresh idle controller, no competing DMA-mask changes. */
struct mt6761_qmu *mt6761_qmu_create(const struct mt6761_qmu_config *config);
/* Caller must prove quiescence first; refusal retains live DMA allocations. */
int mt6761_qmu_destroy(struct mt6761_qmu *qmu);
/* Immutable device-bound policy; caller retains controller lifetime. */
bool mt6761_qmu_gadget_isolated(const struct mt6761_qmu *qmu);
/* Final reference only. Drained before controller DMA teardown. */
void mt6761_qmu_defer_free(struct mt6761_qmu *qmu, struct work_struct *work);

/* All operations below require the supplied controller_lock, IRQs disabled. */
int mt6761_qmu_set_role(struct mt6761_qmu *qmu, enum mt6761_qmu_role role);
int mt6761_qmu_enable(struct mt6761_qmu *qmu, u8 endpoint, bool receive);
int mt6761_qmu_submit(struct mt6761_qmu *qmu, u8 endpoint, bool receive,
			struct mt6761_qmu_request *request);
/* Qualified timer/IRQ owner retries deferred/expired publication explicitly.
 * At most128 expired fragments are processed in one pump invocation. The
 * caller must arrange another opportunity while deferred work remains.
 */
int mt6761_qmu_pump(struct mt6761_qmu *, u8 endpoint, bool receive);
int mt6761_qmu_cancel(struct mt6761_qmu *qmu, u8 endpoint, bool receive,
			struct mt6761_qmu_request *request, int status);
int mt6761_qmu_disable(struct mt6761_qmu *qmu, u8 endpoint, bool receive,
			 int status);
/* Take this snapshot before bus and EP0 callbacks may drop the MUSB lock.
 * Dispatch exactly once under that same controller's lock.
 */
struct mt6761_qmu_irq_snapshot {
	u64 epoch;
	u64 generations[2][MT6761_QMU_ENDPOINTS + 1];
	u32 status;
	u32 rx_queue, tx_queue;
	u32 rx_endpoint, tx_endpoint;
};

void mt6761_qmu_capture(struct mt6761_qmu *qmu, u32 active_status,
			struct mt6761_qmu_irq_snapshot *snapshot);
/* Negative IRQ result means a queue could not quiesce; recovery is required. */
int mt6761_qmu_dispatch(struct mt6761_qmu *qmu,
			const struct mt6761_qmu_irq_snapshot *snapshot);
int mt6761_qmu_irq(struct mt6761_qmu *qmu, u32 active_status);
int mt6761_qmu_quiesce(struct mt6761_qmu *qmu, int status);

struct mt6761_qmu_state {
	u32 owned_descriptors;
	u32 pending_requests;
	int fault;
	bool enabled;
	bool stopping;
};
int mt6761_qmu_get_state(struct mt6761_qmu *qmu, u8 endpoint, bool receive,
			 struct mt6761_qmu_state *state);

/* HSDMA channel0 is reserved for QMU; the normal allocator may use1..7 only. */

#endif
