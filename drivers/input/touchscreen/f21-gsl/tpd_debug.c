// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2019 MediaTek Inc.
 * Copyright 2026 alltechdev
 * Based on GT1151/tpd_debug.c from the pinned MediaTek source import.
 * Preserve normal diagnostic ABI; bound configuration and own buffer lifetime.
 */
#include <linux/fs.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

#include "f21-gsl-debug.h"
#define CREATE_TRACE_POINTS
#include "met_ftrace_touch.h"

#define TPD_TYPE_RAW_DATA 2
#define TPD_TYPE_INT_DOWN 3
#define TPD_TYPE_INT_UP 4
#define TPD_TYPE_TIMER 5
#define TPD_TYPE_REJECT1 6
#define TPD_TYPE_REJECT2 7
#define TPD_TYPE_FIST_LATENCY 8
#define SPLIT ", "
#define TPD_LOG_MAX_BYTES (16U * 1024 * 1024)

struct tpd_log_context {
	struct kref references;
	struct miscdevice misc;
	char *buffer;
	unsigned int head, tail, unit, lines, openers;
	bool detached;
};

/* Serializes configuration, the active generation and all buffer ownership.
 * No touch lifecycle/I/O lock is acquired here. Usercopy may sleep while this
 * mutex owns a record; removal never waits for procfs or IRQ while holding it.
 */
static DEFINE_MUTEX(tpd_log_lock);
static struct tpd_log_context *tpd_active_log;
static unsigned int tpd_open_files;
/* Timing/MET are independent of the sleeping record-buffer mutex. */
static DEFINE_SPINLOCK(tpd_time_lock);
static long tpd_last_2_int_time[2];
static long tpd_last_down_time;
static int tpd_start_profiling;
static int tpd_down_status;
static int tpd_debug_nr, tpd_fail_count, tpd_trial_count;
static int tpd_debug_time, tpd_em_log, tpd_em_log_to_fs, tpd_debuglog;
static int tpd_log_line_buffer = 128;
static int tpd_log_line_cnt = 10240;

static int tpd_log_config_set(const char *value, const struct kernel_param *parameter)
{
	int proposed, unit, lines, error = kstrtoint(value, 0, &proposed);

	if (error)
		return error;
	mutex_lock(&tpd_log_lock);
	unit = parameter->arg == &tpd_log_line_buffer ? proposed : tpd_log_line_buffer;
	lines = parameter->arg == &tpd_log_line_cnt ? proposed : tpd_log_line_cnt;
	if (unit < 16 || unit > 4096 || lines < 2 || lines > 65536 ||
	    (unsigned int)unit > TPD_LOG_MAX_BYTES / (unsigned int)lines)
		error = -ERANGE;
	else if (tpd_open_files)
		error = -EBUSY;
	else
		*(int *)parameter->arg = proposed;
	mutex_unlock(&tpd_log_lock);
	return error;
}

static const struct kernel_param_ops tpd_log_config_ops = {
	.set = tpd_log_config_set,
	.get = param_get_int,
};

#pragma push_macro("MODULE_PARAM_PREFIX")
#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "tpd_debug."
module_param(tpd_debug_nr, int, 0644);
module_param(tpd_fail_count, int, 0644);
module_param(tpd_trial_count, int, 0644);
module_param(tpd_debug_time, int, 0644);
module_param(tpd_em_log, int, 0664);
module_param(tpd_em_log_to_fs, int, 0664);
module_param_cb(tpd_log_line_buffer, &tpd_log_config_ops, &tpd_log_line_buffer, 0664);
module_param_cb(tpd_log_line_cnt, &tpd_log_config_ops, &tpd_log_line_cnt, 0664);
module_param(tpd_debuglog, int, 0664);
#pragma pop_macro("MODULE_PARAM_PREFIX")

static void tpd_get_time(struct timespec64 *time, long *seconds, long *micros)
{
	ktime_get_real_ts64(time);
	*seconds = time->tv_sec;
	*micros = time->tv_nsec / 1000;
}

void tpd_debug_set_time(void)
{
	struct timespec64 time;
	unsigned long flags;
	long seconds, micros;

	if (!READ_ONCE(tpd_debug_time) && !READ_ONCE(tpd_em_log))
		return;
	tpd_get_time(&time, &seconds, &micros);
	spin_lock_irqsave(&tpd_time_lock, flags);
	tpd_last_2_int_time[0] = tpd_last_2_int_time[1];
	tpd_last_2_int_time[1] = (seconds & 0xfff) * 1000000 + micros;
	if (!tpd_down_status) {
		tpd_start_profiling = 1;
		tpd_last_down_time = tpd_last_2_int_time[1];
	}
	spin_unlock_irqrestore(&tpd_time_lock, flags);
}

void tpd_enable_em_log(int enable)
{
	WRITE_ONCE(tpd_em_log, !!enable);
}
EXPORT_SYMBOL(tpd_enable_em_log);

static void tpd_log_destroy(struct kref *reference)
{
	struct tpd_log_context *context = container_of(reference, struct tpd_log_context,
						     references);

	vfree(context->buffer);
	kfree(context);
}

static int tpd_debug_log_open(struct inode *inode, struct file *file)
{
	struct tpd_log_context *context = container_of(file->private_data,
						      struct tpd_log_context, misc);
	int error = 0;

	/* misc_open holds misc_mtx through this callback. Deregistration drains
	 * opens before dropping the owner reference; close owns a separate ref.
	 */
	mutex_lock(&tpd_log_lock);
	if (context->detached) {
		error = -ENODEV;
		goto unlock;
	}
	if (!context->buffer) {
		context->unit = tpd_log_line_buffer;
		context->lines = tpd_log_line_cnt;
		context->buffer = vzalloc(context->unit * context->lines);
		if (!context->buffer) {
			error = -ENOMEM;
			goto unlock;
		}
	}
	context->head = 0;
	context->tail = 0;
	context->openers++;
	tpd_open_files++;
	kref_get(&context->references);
	file->private_data = context;
unlock:
	mutex_unlock(&tpd_log_lock);
	return error;
}

static int tpd_debug_log_release(struct inode *inode, struct file *file)
{
	struct tpd_log_context *context = file->private_data;
	char *buffer = NULL;

	mutex_lock(&tpd_log_lock);
	context->openers--;
	tpd_open_files--;
	if (!context->openers) {
		buffer = context->buffer;
		context->buffer = NULL;
	}
	mutex_unlock(&tpd_log_lock);
	vfree(buffer);
	kref_put(&context->references, tpd_log_destroy);
	return 0;
}

static ssize_t tpd_debug_log_write(struct file *file, const char __user *buffer,
				   size_t count, loff_t *position)
{
	/* The original registered write callback consumes no input. */
	return 0;
}

static ssize_t tpd_debug_log_read(struct file *file, char __user *buffer,
				  size_t count, loff_t *position)
{
	struct tpd_log_context *context = file->private_data;
	ssize_t result = 0;
	unsigned int unit;

	mutex_lock(&tpd_log_lock);
	if (context->detached) {
		result = -ENODEV;
		goto unlock;
	}
	if (context->head == context->tail && (file->f_flags & O_NONBLOCK)) {
		result = -EAGAIN;
		goto unlock;
	}
	unit = context->unit;
	while (count - result >= unit && context->head != context->tail) {
		char *record = context->buffer + context->tail * unit;

		/* Keep the verified legacy normal wrap, including default10240's
		 * effective2048-index cycle. Overflow policy is handled by store.
		 */
		context->tail = (context->tail + 1) & (context->lines - 1);
		if (copy_to_user(buffer + result, record, unit)) {
			result = -EFAULT;
			goto unlock;
		}
		result += unit;
	}
unlock:
	mutex_unlock(&tpd_log_lock);
	return result;
}

static const struct file_operations tpd_debug_log_fops = {
	.owner = THIS_MODULE,
	.open = tpd_debug_log_open,
	.release = tpd_debug_log_release,
	.read = tpd_debug_log_read,
	.write = tpd_debug_log_write,
};

int tpd_log_init(void)
{
	struct tpd_log_context *context;
	int error;

	context = kzalloc(sizeof(*context), GFP_KERNEL);
	if (!context)
		return -ENOMEM;
	kref_init(&context->references);
	context->misc.minor = MISC_DYNAMIC_MINOR;
	context->misc.name = "tpd_em_log";
	context->misc.fops = &tpd_debug_log_fops;
	error = misc_register(&context->misc);
	if (error) {
		kref_put(&context->references, tpd_log_destroy);
		return error;
	}
	mutex_lock(&tpd_log_lock);
	tpd_active_log = context;
	mutex_unlock(&tpd_log_lock);
	return 0;
}
EXPORT_SYMBOL_GPL(tpd_log_init);

void tpd_log_exit(void)
{
	struct tpd_log_context *context;

	mutex_lock(&tpd_log_lock);
	context = tpd_active_log;
	tpd_active_log = NULL;
	if (context)
		context->detached = true;
	mutex_unlock(&tpd_log_lock);
	if (!context)
		return;
	misc_deregister(&context->misc);
	kref_put(&context->references, tpd_log_destroy);
}
EXPORT_SYMBOL_GPL(tpd_log_exit);

static void tpd_time_snapshot(long *delta, int *down)
{
	unsigned long flags;

	spin_lock_irqsave(&tpd_time_lock, flags);
	*delta = (tpd_last_2_int_time[1] - tpd_last_2_int_time[0]) / 1000;
	*down = tpd_down_status;
	spin_unlock_irqrestore(&tpd_time_lock, flags);
}

/* Called with tpd_log_lock held. Never publish an unfinished record. */
static char *tpd_log_find_buffer(void)
{
	struct tpd_log_context *context = tpd_active_log;
	unsigned int next;
	char *buffer;

	if (!context || !context->buffer)
		return NULL;
	next = (context->head + 1) & (context->lines - 1);
	if (next == context->tail)
		return NULL; /* Preserve unread records rather than empty on overrun. */
	buffer = context->buffer + context->head * context->unit;
	context->head = next;
	memset(buffer, 0, context->unit);
	return buffer;
}

noinline void MET_touch(int raw_x, int raw_y,
			int cal_x, int cal_y, int p, int down)
{
	struct timespec64 t;
	long seconds, micros;
	unsigned long flags;

	tpd_get_time(&t, &seconds, &micros);
	spin_lock_irqsave(&tpd_time_lock, flags);
	if ((tpd_down_status == 0 && down == 1) ||
	    (tpd_down_status == 1 && down == 0)) {
		trace_MET_touch("EV_KEY",
				seconds, micros, "BTN_TOUCH", down);
		tpd_down_status = !tpd_down_status;
	}
	if (tpd_down_status) {
		trace_MET_touch("EV_ABS", seconds, micros, "X", raw_x);
		trace_MET_touch("EV_ABS", seconds, micros, "Y", raw_y);
	}
	spin_unlock_irqrestore(&tpd_time_lock, flags);
}

void tpd_em_log_output(int raw_x, int raw_y, int cal_x, int cal_y, int p, int down)
{
	long interrupt_delta;
	int down_status;

	tpd_time_snapshot(&interrupt_delta, &down_status);
	if (down == TPD_TYPE_INT_DOWN) {
		pr_debug("[tpd_em_log] int trigger down\n");
	} else if (down == TPD_TYPE_INT_UP) {
		pr_debug("[tpd_em_log] int trigger up\n");
	} else if (down == TPD_TYPE_TIMER) {
		pr_debug("[tpd_em_log] timer trigger\n");
	} else if (down == TPD_TYPE_RAW_DATA) {
		if (READ_ONCE(tpd_em_log) == TPD_TYPE_RAW_DATA) {
			pr_debug("[tpd_em_log] rx=%d,ry=%d,rz1=%d"
				SPLIT "rz2=%d,p=%d,r\n",
			       raw_x, raw_y, cal_x, cal_y, p);
		}
	} else if (down == TPD_TYPE_REJECT1) {
		pr_debug("[tpd_em_log] the first or last point is rejected\n");
	} else if (down == TPD_TYPE_REJECT2) {
		pr_debug
		    ("[tpd_em_log] pressure(%d) > NICE_PRESSURE(%d)"
		    SPLIT "debounce debt0:%d ms, debt1:%d ms, spl_num:%d\n",
		     raw_x, raw_y, cal_x, cal_y, p);
	} else if (down == TPD_TYPE_FIST_LATENCY) {
		pr_debug("[tpd_em_log] The first touch latency is %d ms\n",
			 raw_x / 1000);
	} else if (down && down_status == 0) {
		pr_debug("[tpd_em_log] rx=%d,ry=%d,cx=%d"
			SPLIT "cy=%d,p=%d,d(+%ld ms)\n",
		       raw_x, raw_y, cal_x, cal_y, p,
		       interrupt_delta);
	} else if (down && down_status != 0) {
		pr_debug("[tpd_em_log] rx=%d,ry=%d,cx=%d"
			SPLIT "cy=%d,p=%d,m(+%ld ms)\n",
		       raw_x, raw_y, cal_x, cal_y, p,
		       interrupt_delta);
	} else {
		pr_debug("[tpd_em_log] rx=%d,ry=%d,cx=%d"
			SPLIT "cy=%d,p=%d,u(+%ld ms)\n",
		       raw_x, raw_y, cal_x, cal_y, p,
		       interrupt_delta);
	}
}

void tpd_em_log_store(int raw_x, int raw_y, int cal_x, int cal_y, int p, int down)
{
	struct timespec64 t;
	long seconds, micros;
	char *buffer = NULL;
	long interrupt_delta;
	int down_status;

	mutex_lock(&tpd_log_lock);
	buffer = tpd_log_find_buffer();
	if (!buffer) {
		mutex_unlock(&tpd_log_lock);
		return;
	}
	tpd_get_time(&t, &seconds, &micros);
	tpd_time_snapshot(&interrupt_delta, &down_status);

	if (down == TPD_TYPE_INT_DOWN) {
		snprintf(buffer, tpd_log_line_buffer,
			 "[%5lu.%06lu][tpd_em_log] int trigger down\n",
			 (seconds & 0xFFF), micros);
	} else if (down == TPD_TYPE_INT_UP) {
		snprintf(buffer, tpd_log_line_buffer,
			 "[%5lu.%06lu][tpd_em_log] int trigger up\n",
			 (seconds & 0xFFF), micros);
	} else if (down == TPD_TYPE_TIMER) {
		snprintf(buffer, tpd_log_line_buffer,
			 "[%5lu.%06lu][tpd_em_log] timer trigger\n",
			 (seconds & 0xFFF), micros);
	} else if (down == TPD_TYPE_RAW_DATA) {
		if (READ_ONCE(tpd_em_log) == TPD_TYPE_RAW_DATA) {
			snprintf(buffer, tpd_log_line_buffer,
				 "[%5lu.%06lu][tpd_em_log]"
				 SPLIT "rx=%d,ry=%d,rz1=%d,rz2=%d,p=%d,r\n",
				 (seconds & 0xFFF), micros,
				 raw_x, raw_y, cal_x, cal_y, p);
		}
	} else if (down == TPD_TYPE_REJECT1) {
		snprintf(buffer, tpd_log_line_buffer,
			 "[%5lu.%06lu][tpd_em_log]"
			 SPLIT "the first or last point is rejected\n",
			 (seconds & 0xFFF), micros);
	} else if (down == TPD_TYPE_REJECT2) {
		snprintf(buffer, tpd_log_line_buffer,
			 "[%5lu.%06lu][tpd_em_log]"
			 SPLIT "pressure(%d) > NICE_PRESSURE(%d), "
			 SPLIT "debounce debt0:%d, debt1:%d, spl_num:%d\n",
			 (seconds & 0xFFF), micros,
			 raw_x, raw_y, cal_x, cal_y, p);
	} else if (down == TPD_TYPE_FIST_LATENCY) {
		snprintf(buffer, tpd_log_line_buffer,
			 "[%5lu.%06lu][tpd_em_log]"
			 SPLIT "The first touch latency is %d ms\n",
			 (seconds & 0xFFF), micros, raw_x / 1000);
	} else if (down && down_status == 0) {
		snprintf(buffer, tpd_log_line_buffer,
			 "[%5lu.%06lu][tpd_em_log]"
			 SPLIT "rx=%d,ry=%d,cx=%d,cy=%d,p=%d,d(+%ld ms)\n",
			 (seconds & 0xFFF), micros,
			 raw_x, raw_y, cal_x, cal_y, p,
			 interrupt_delta);
	} else if (down && down_status != 0) {
		snprintf(buffer, tpd_log_line_buffer,
			 "[%5lu.%06lu][tpd_em_log]"
			 SPLIT "rx=%d,ry=%d,cx=%d,cy=%d,p=%d,d(+%ld ms)\n",
			 (seconds & 0xFFF), micros,
			 raw_x, raw_y, cal_x, cal_y, p,
			 interrupt_delta);
	} else {
		snprintf(buffer, tpd_log_line_buffer,
			 "[%5lu.%06lu][tpd_em_log]"
			 SPLIT "rx=%d,ry=%d,cx=%d,cy=%d,p=%d,u(+%ld ms)\n",
			 (seconds & 0xFFF), micros,
			 raw_x, raw_y, cal_x, cal_y, p,
			 interrupt_delta);
	}

	mutex_unlock(&tpd_log_lock);
}

struct tpd_em_log_struct {
	struct list_head list;
	char data[128];
};

static LIST_HEAD(tpd_em_log_list);
static int tpd_em_log_first = 1;

void tpd_em_log_release(void)
{
	struct tpd_em_log_struct *entry, *next;

	mutex_lock(&tpd_log_lock);
	if (!tpd_em_log_first) {
		list_for_each_entry_safe(entry, next, &tpd_em_log_list, list) {
			list_del(&entry->list);
			kfree(entry);
		}
		tpd_em_log_first = 1;
		WRITE_ONCE(tpd_em_log_to_fs, 0);
	}
	mutex_unlock(&tpd_log_lock);
}
