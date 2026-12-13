/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * F21 /dev/touch ABI based on the MediaTek GT1151 tpd_control.c and tpd.h
 * Copyright (C) 2019 MediaTek Inc.
 * Copyright 2026 alltechdev
 */
#ifndef F21_GSL_CONTROL_H
#define F21_GSL_CONTROL_H

#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

struct f21_filter {
	u32 enable;
	u32 pixel_density;
	u32 weights[12];
	u32 speed[3];
};

#define F21_VELOCITY_X _IO('A', 0)
#define F21_VELOCITY_Y _IO('A', 1)
#define F21_FILTER _IOWR('A', 2, struct f21_filter)

/*
 * MediaTek tpd_setting.c and tpd_control.c, Copyright (C) 2019 MediaTek Inc.
 * Preserve their built-in sysfs and command line namespace independently
 * of the composite object's name. The calibration arrays and engineering
 * parameters are shared ABI storage. Stock GSL uses its own point filter.
 */
#pragma push_macro("MODULE_PARAM_PREFIX")
#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "tpd_setting."

static int tpd_calmat[8], tpd_def_calmat[8];
static unsigned int tpd_calmat_size = ARRAY_SIZE(tpd_calmat);
static unsigned int tpd_def_calmat_size = ARRAY_SIZE(tpd_def_calmat);
static int tpd_v_magnify_x = 10;
static int tpd_v_magnify_y = 10;
static int tpd_type_cap;
static int tpd_firmware_version[2];
static unsigned int tpd_firmware_version_size = ARRAY_SIZE(tpd_firmware_version);
static int tpd_mode, tpd_mode_axis;
static int tpd_mode_min = 400;
static int tpd_mode_max = 800;
static int tpd_mode_keypad_tolerance = 144;
static int tpd_em_debounce_time0 = 1;
static int tpd_em_debounce_time1 = 4;
static int tpd_em_debounce_time;
static int tpd_em_spl_num = 1;
static int tpd_em_pressure_threshold;
static int tpd_em_auto_time_interval = 10;
static int tpd_em_sample_cnt = 16;
static int tpd_load_status;
static int tpd_em_asamp = 1;

module_param_array(tpd_calmat, int, &tpd_calmat_size, 0664);
module_param_array(tpd_def_calmat, int, &tpd_def_calmat_size, 0444);
module_param(tpd_v_magnify_x, int, 0664);
module_param(tpd_v_magnify_y, int, 0664);
module_param(tpd_type_cap, int, 0444);
module_param_array(tpd_firmware_version, int, &tpd_firmware_version_size, 0444);
module_param(tpd_mode, int, 0664);
module_param(tpd_mode_axis, int, 0664);
module_param(tpd_mode_min, int, 0664);
module_param(tpd_mode_max, int, 0664);
module_param(tpd_mode_keypad_tolerance, int, 0664);
module_param(tpd_em_debounce_time0, int, 0664);
module_param(tpd_em_debounce_time1, int, 0664);
module_param(tpd_em_debounce_time, int, 0664);
module_param(tpd_em_spl_num, int, 0664);
module_param(tpd_em_pressure_threshold, int, 0664);
module_param(tpd_em_auto_time_interval, int, 0664);
module_param(tpd_em_sample_cnt, int, 0664);
module_param(tpd_load_status, int, 0664);
module_param(tpd_em_asamp, int, 0664);

#pragma pop_macro("MODULE_PARAM_PREFIX")

/* The board match fixes the panel at 480 by 640. Keep the stock
 * pre-probe defaults above and replace them when a controller binds.
 */
static void f21_touch_bound(bool bound)
{
	kernel_param_lock(THIS_MODULE);
	if (bound) {
		tpd_mode = 0;
		tpd_mode_axis = 0;
		tpd_mode_min = 640 / 2;
		tpd_mode_max = 640;
		tpd_mode_keypad_tolerance = 480 * 480 / 1600;
	}
	tpd_load_status = bound;
	tpd_type_cap = bound;
	kernel_param_unlock(THIS_MODULE);
}

static long f21_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *dest = (void __user *)arg;
	int velocity;

	if (_IOC_DIR(cmd) & _IOC_READ) {
		if (!access_ok(dest, _IOC_SIZE(cmd)))
			return -EFAULT;
	} else if (_IOC_DIR(cmd) & _IOC_WRITE) {
		if (!access_ok(dest, _IOC_SIZE(cmd)))
			return -EFAULT;
	}

	switch (cmd) {
	case F21_VELOCITY_X:
	case F21_VELOCITY_Y:
		if (!dest)
			return -EINVAL;
		velocity = cmd == F21_VELOCITY_X ? READ_ONCE(tpd_v_magnify_x) :
						   READ_ONCE(tpd_v_magnify_y);
		return copy_to_user(dest, &velocity, sizeof(velocity)) ? -EFAULT : 0;
	case F21_FILTER:
		if (!dest)
			return -EINVAL;
		return copy_to_user(dest, file->private_data,
				    sizeof(struct f21_filter)) ? -EFAULT : 0;
	default:
		return -ENOIOCTLCMD;
	}
}

#ifdef CONFIG_COMPAT
static long f21_compat_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	void __user *dest = compat_ptr(arg);

	if (!file->f_op || !file->f_op->unlocked_ioctl)
		return -ENOTTY;
	if (cmd != F21_FILTER)
		return -ENOIOCTLCMD;
	if (!dest)
		return -EINVAL;
	return file->f_op->unlocked_ioctl(file, cmd, (unsigned long)dest);
}
#endif

struct f21_control {
	struct miscdevice misc;
	struct f21_filter filter;
};

static int f21_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct f21_control *ctrl = container_of(misc, struct f21_control, misc);
	int ret;

	ret = nonseekable_open(inode, file);
	if (ret)
		return ret;
	/* misc_open holds misc_mtx through this callback. Keep only an
	 * immutable snapshot so open descriptors can outlive I2C unbind.
	 */
	file->private_data = kmemdup(&ctrl->filter, sizeof(ctrl->filter), GFP_KERNEL);
	return file->private_data ? 0 : -ENOMEM;
}

static int f21_close(struct inode *inode, struct file *file)
{
	kfree(file->private_data);
	return 0;
}

static const struct file_operations f21_control_ops = {
	.owner = THIS_MODULE,
	.open = f21_open,
	.release = f21_close,
	.unlocked_ioctl = f21_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = f21_compat_ioctl,
#endif
};

static int f21_control_register(struct f21_control *ctrl)
{
	BUILD_BUG_ON(sizeof(ctrl->filter) != 68);
	/* Measured 480x640 F21 filter. All twelve weights and all three
	 * speed thresholds are zero in the board configuration.
	 */
	ctrl->filter = (struct f21_filter){ .enable = 1, .pixel_density = 106 };
	ctrl->misc.minor = MISC_DYNAMIC_MINOR;
	ctrl->misc.name = "touch";
	ctrl->misc.fops = &f21_control_ops;
	return misc_register(&ctrl->misc);
}

#endif
