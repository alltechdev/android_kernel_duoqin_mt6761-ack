/* SPDX-License-Identifier: GPL-2.0-only */
/* MD6293 CCIF boot coordinator. */
#ifndef MT6761_MD1_CONTROLLER_H
#define MT6761_MD1_CONTROLLER_H

#ifdef __KERNEL__
#include <linux/workqueue.h>
#include "mt6761-md1-hif.h"
#include "mt6761-md1-budget.h"
#endif

/*
 * Copy input before returning. No callback may re-enter this controller.
 * packet runs on the HIF IRQ thread. frame and signal run on the CCIF worker.
 * flush joins external work at shutdown and must not wait for this worker.
 */
struct mt6761_md1_controller_ops {
	int (*frame)(void *data, u32 queue, const u8 *frame, u32 bytes);
	void (*packet)(void *data, u32 netif, const u8 *payload, u32 bytes);
	void (*signal)(void *data, u32 bits);
	/* Called under the controller lock only after HS2 and VCORE release. */
	void (*ready)(void *data);
	void (*status)(void *data, int type);
	void (*flush)(void *data);
};

struct mt6761_md1_controller {
	struct mt6761_md1_power power;
	struct mt6761_md1_hif hif;
	struct mt6761_md1_budget budget;
	struct mt6761_ccif_inputs inputs;
	const struct mt6761_md1_controller_ops *ops;
	void *data;
	struct mutex lock;
	struct delayed_work work;
	atomic_t pending;
	atomic_t dropped;
	unsigned long deadline;
	u64 missing;
	u8 *frame;
	u32 last_bits;
	u32 hs2_recovered;
	u32 fs_rx;
	u32 fs_tx;
	u32 fs_deferred;
	int fs_error;
	u32 ee_bits;
	enum {
		MD1_EE_IDLE,
		MD1_EE_WAIT_INIT,
		MD1_EE_WAIT_CLEAR,
		MD1_EE_FLUSH,
		MD1_EE_WAIT_RESET,
	} ee;
	u32 throttled;
	int error;
	int stop_error;
	bool active;
	bool stopping;
	bool bound;
};

int mt6761_md1_controller_bind(struct mt6761_md1_controller *c,
			      struct mt6761_md1_resources *r, struct mt6761_md1_shmem *sm,
			      const struct mt6761_md1_controller_ops *ops, void *data);
int mt6761_md1_controller_start(struct mt6761_md1_controller *c,
			       const struct mt6761_ccif_inputs *inputs);
int mt6761_md1_controller_stop(struct mt6761_md1_controller *c);
/* A frame callback returning -ENOBUFS must resume the queue when space opens. */
void mt6761_md1_controller_resume_rx(struct mt6761_md1_controller *c, u32 queue);
/* Requires a bound controller and c->lock held throughout frame preparation. */
int mt6761_md1_controller_tx_locked(struct mt6761_md1_controller *c, u32 queue,
				   const u8 *frame, u32 bytes);
int mt6761_md1_controller_tx(struct mt6761_md1_controller *c, u32 queue,
			    const u8 *frame, u32 bytes);
#endif
