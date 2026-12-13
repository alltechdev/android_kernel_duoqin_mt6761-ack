/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_AAL_SERVICE_H
#define MT6761_AAL_SERVICE_H

#include <linux/atomic.h>
#include <linux/mutex.h>
#include <linux/wait.h>
#include "mt6761_aal_uapi.h"

/* ddp_drv.h encodes two 32-bit quantities with the write direction. */
#define MT6761_AAL_GET_SIZE _IOW('x', 25, __s32[2])

struct mt6761_aal_request {
	unsigned int cmd;
	bool ack;
	u64 generation;
	union {
		__s32 value;
		struct mt6761_aal_init_regs init;
		struct mt6761_aal_param param;
		struct mt6761_aal_hist hist;
	};
};

struct mt6761_aal_service {
	struct mutex lock;
	struct mutex *transfer_lock;
	wait_queue_head_t wait;
	atomic64_t samples;
	atomic64_t epoch;
	void *owner;
	int (*run)(void *owner, struct mt6761_aal_request *request);
};

void mt6761_service_init(struct mt6761_aal_service *service, void *owner,
			 struct mutex *transfer_lock,
			 int (*run)(void *owner, struct mt6761_aal_request *request));
void mt6761_service_sample(struct mt6761_aal_service *service);
void mt6761_service_stop(struct mt6761_aal_service *service);
void mt6761_service_disconnect(struct mt6761_aal_service *service);
long mt6761_service_ioctl(struct mt6761_aal_service *service, unsigned int cmd,
			  void __user *arg);

#endif
