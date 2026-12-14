/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MTK_FPSGO_GPU_BLOCK_H
#define MTK_FPSGO_GPU_BLOCK_H

#include <linux/list.h>
#include <linux/pid.h>

struct workqueue_struct;

/* One render stream per GED window, owned by its ordered KPI worker. */
struct fpsgo_stream {
	struct list_head link;
	struct pid *renderer;
	u64 begin;
	u64 blocked;
};

int fpsgo_gpu_block_init(struct workqueue_struct *queue);
void fpsgo_gpu_block_exit(void);
int fpsgo_notify_gpu_block(int tid, unsigned long long mid, int start);
void fpsgo_comp2fstb_camera_active(int pid);
void fpsgo_stream_remove(struct fpsgo_stream *stream);
int fpsgo_cpu_budget(struct fpsgo_stream *stream, struct pid *renderer, int target);

#endif
