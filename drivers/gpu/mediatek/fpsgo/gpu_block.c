// SPDX-License-Identifier: GPL-2.0-only
/*
 * Adapted from MediaTek FPSGO v3 fpsgo_main.c, base/src/fpsgo_base.c
 * and fstb/fstb.c in alltechdev/kernel-f21 at
 * 5fdf85e75967a7044ded0471a668d072037a13b2.
 * Copyright (c) 2019 MediaTek Inc.
 */
#include <linux/ktime.h>
#include <linux/kobject.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "gpu_block.h"

struct block_event {
	struct work_struct work;
	struct pid *renderer;
	bool start;
};

static LIST_HEAD(streams);
static DEFINE_MUTEX(notify_lock);
static struct workqueue_struct *notify_queue;
static struct kobject *fpsgo_kobj;
static int perf_boost = -1;
static u64 camera_until;

void fpsgo_comp2fstb_camera_active(int pid)
{
	mutex_lock(&notify_lock);
	camera_until = ktime_get_ns() + NSEC_PER_SEC;
	mutex_unlock(&notify_lock);
}

static int camera_boost(void)
{
	lockdep_assert_held(&notify_lock);
	return ktime_get_ns() < camera_until ? 0 : -1;
}

static ssize_t gpu_block_boost_show(struct kobject *kobj,
				   struct kobj_attribute *attr, char *buf)
{
	int perf, camera;

	mutex_lock(&notify_lock);
	perf = perf_boost;
	camera = camera_boost();
	mutex_unlock(&notify_lock);
	return sysfs_emit(buf, "%d %d %d\n", max(perf, camera), perf, camera);
}

static ssize_t gpu_block_boost_store(struct kobject *kobj,
				    struct kobj_attribute *attr,
				    const char *buf, size_t count)
{
	int value;

	if (!kstrtoint(buf, 0, &value) && value >= -1 && value <= 101) {
		mutex_lock(&notify_lock);
		perf_boost = value;
		mutex_unlock(&notify_lock);
	}
	return count;
}

static struct kobj_attribute gpu_block_boost_attr = __ATTR_RW(gpu_block_boost);
static struct attribute *common_attrs[] = {
	&gpu_block_boost_attr.attr,
	NULL,
};
static const struct attribute_group common_group = {
	.name = "common",
	.attrs = common_attrs,
};

void fpsgo_stream_remove(struct fpsgo_stream *stream)
{
	if (!stream->renderer)
		return;
	list_del(&stream->link);
	put_pid(stream->renderer);
	stream->renderer = NULL;
}

/*
 * Called on the ordered GED queue. Consume each interval once and leave
 * the nominal frame period and GPU target untouched.
 */
int fpsgo_cpu_budget(struct fpsgo_stream *stream, struct pid *renderer, int target)
{
	u64 blocked;

	if (stream->renderer != renderer) {
		fpsgo_stream_remove(stream);
		stream->renderer = get_pid(renderer);
		stream->begin = 0;
		stream->blocked = 0;
		list_add(&stream->link, &streams);
	}
	blocked = stream->blocked;
	stream->blocked = 0;
	if (target > NSEC_PER_MSEC && blocked > NSEC_PER_MSEC &&
	    blocked < target - NSEC_PER_MSEC)
		return target - blocked;
	return target;
}

static void process_block(struct work_struct *work)
{
	struct block_event *event = container_of(work, struct block_event, work);
	struct fpsgo_stream *stream;
	u64 now = ktime_get_ns();

	list_for_each_entry(stream, &streams, link) {
		if (stream->renderer != event->renderer)
			continue;
		if (event->start) {
			stream->begin = now;
		} else if (stream->begin) {
			stream->blocked += now - stream->begin;
			stream->begin = 0;
		}
		break;
	}
	put_pid(event->renderer);
	kfree(event);
}

int fpsgo_notify_gpu_block(int tid, unsigned long long mid, int start)
{
	struct block_event *event;
	int boost;

	/*
	 * The GED bridge FD (mid) is not a window identifier. FPSGO
	 * selects the most recently registered stream by render TID.
	 */
	mutex_lock(&notify_lock);
	boost = max(perf_boost, camera_boost());
	if (!notify_queue || boost < 0 || boost > 100)
		goto fail;
	event = kmalloc(sizeof(*event), GFP_ATOMIC);
	if (!event)
		goto fail;
	event->renderer = find_get_pid(tid);
	event->start = start;
	INIT_WORK(&event->work, process_block);
	queue_work(notify_queue, &event->work);
	mutex_unlock(&notify_lock);
	return boost;
fail:
	mutex_unlock(&notify_lock);
	return -1;
}

int fpsgo_gpu_block_init(struct workqueue_struct *queue)
{
	int ret;

	fpsgo_kobj = kobject_create_and_add("fpsgo", kernel_kobj);
	if (!fpsgo_kobj)
		return -ENOMEM;
	ret = sysfs_create_group(fpsgo_kobj, &common_group);
	if (ret) {
		kobject_put(fpsgo_kobj);
		fpsgo_kobj = NULL;
		return ret;
	}
	mutex_lock(&notify_lock);
	notify_queue = queue;
	mutex_unlock(&notify_lock);
	return 0;
}

void fpsgo_gpu_block_exit(void)
{
	mutex_lock(&notify_lock);
	notify_queue = NULL;
	mutex_unlock(&notify_lock);
	if (!fpsgo_kobj)
		return;
	sysfs_remove_group(fpsgo_kobj, &common_group);
	kobject_put(fpsgo_kobj);
	fpsgo_kobj = NULL;
}
