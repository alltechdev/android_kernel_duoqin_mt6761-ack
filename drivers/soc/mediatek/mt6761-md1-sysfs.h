/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * F21 CCCI ABI for ccci_mdinit, ccci_fsd, ccci_rpcd and the MediaTek RIL.
 * Based on MediaTek 4.19, alltechdev/kernel-f21 at
 * 032680ae0e12609682d8338738559392d79cbb1b, ccci_util/ccci_util_lib_sys.c,
 * ccci_util/ccci_util_lib_fo.c, eccci/ccci_modem.c and mtk_ccci_common.h.
 */
#ifndef MT6761_MD1_SYSFS_H
#define MT6761_MD1_SYSFS_H

/* Internal CCCI MD_STATE, distinct from the reduced GET_MD_STATE ioctl. */
static inline unsigned int md1_sysfs_state(const struct mt6761_md1_controller *c)
{
	if (c->stopping)
		return 7;
	if (c->stop_error || c->power.state == MD1_POWER_STUCK)
		return 0;
	if (!c->active)
		return c->power.state == MD1_POWER_IDLE ? 1 : 0;
	if (c->ee != MD1_EE_IDLE)
		return 5;
	switch (c->power.shmem->state) {
	case MD1_SM_WAIT_HS1:
		return 2;
	case MD1_SM_WAIT_HS2:
		return 3;
	case MD1_SM_READY:
		return 4;
	case MD1_SM_EXCEPTION:
		return 5;
	default:
		return 0;
	}
}

static inline int md1_sysfs_config(char *buf, u32 image_type, bool c2k)
{
	int n;

	if (!image_type)
		return -ENODATA;
	n = sysfs_emit(buf, "[modem num]:1\n[modem en]:1-0-0-0-0\n%s"
		       "[ccci_drv_ver]:V2\n[MTK_MD_CAP]:%u\n",
		       c2k ? "[MTK_ECCCI_C2K]:1\n" : "", image_type);
	return n + sysfs_emit_at(buf, n, "total:%d\n", n);
}

#ifdef __KERNEL__
struct md1_sysfs {
	struct kobject kobj;
	struct mt6761_md1 *md;
};

static struct mt6761_md1 *md1_sysfs_owner(struct kobject *kobj)
{
	return container_of(kobj, struct md1_sysfs, kobj)->md;
}

static ssize_t md1_version_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "6\n");
}

static ssize_t md1_lk_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	/* Probe rejects any LK error, missing MD1, or incompatible memory map. */
	if (!md1_sysfs_owner(kobj)->features.image_type)
		return -ENODATA;
	return sysfs_emit(buf, "LK Load MD:[Enabled](0x00000001)\nLK load MD success!\n");
}

static ssize_t md1_config_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	const struct mt6761_md1_features *f = &md1_sysfs_owner(kobj)->features;

	return md1_sysfs_config(buf, f->image_type, f->eccci_c2k);
}

static ssize_t md1_boot_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	struct mt6761_md1_controller *c = &md1_sysfs_owner(kobj)->ctrl;
	unsigned int state;

	mutex_lock(&c->lock);
	state = md1_sysfs_state(c);
	mutex_unlock(&c->lock);
	return sysfs_emit(buf, "md1:%u | md2:n/a | md3:n/a | md4:n/a | md5:n/a\n", state);
}

/* The F21 BSP's boot_md_store denies sysfs power control. The outer
 * boot_status_store consumes the zero-based selector even on denial.
 */
static ssize_t md1_boot_store(struct kobject *kobj, struct kobj_attribute *attr,
			      const char *buf, size_t count)
{
	if (count && buf[0] == '0')
		pr_debug_ratelimited("MD1 boot request denied on status interface\n");
	return count;
}

static struct kobj_attribute md1_version_attr = __ATTR(version, 0644, md1_version_show, NULL);
static struct kobj_attribute md1_lk_attr = __ATTR(lk_md, 0444, md1_lk_show, NULL);
static struct kobj_attribute md1_config_attr = __ATTR(kcfg_setting, 0444, md1_config_show, NULL);
static struct kobj_attribute md1_boot_attr = __ATTR(boot, 0660, md1_boot_show, md1_boot_store);

static struct attribute *md1_status_attrs[] = {
	&md1_version_attr.attr,
	&md1_lk_attr.attr,
	&md1_config_attr.attr,
	&md1_boot_attr.attr,
	NULL,
};
ATTRIBUTE_GROUPS(md1_status);

static void md1_status_release(struct kobject *kobj)
{
	kfree(container_of(kobj, struct md1_sysfs, kobj));
}

static const struct kobj_type md1_status_type = {
	.release = md1_status_release,
	.sysfs_ops = &kobj_sysfs_ops,
	.default_groups = md1_status_groups,
};

static void md1_status_remove(void *data)
{
	struct kobject *kobj = data;

	kobject_del(kobj);
	kobject_put(kobj);
}

static int md1_status_register(struct device *dev, struct mt6761_md1 *md)
{
	struct md1_sysfs *status;
	int ret;

	status = kzalloc(sizeof(*status), GFP_KERNEL);
	if (!status)
		return -ENOMEM;
	status->md = md;
	ret = kobject_init_and_add(&status->kobj, &md1_status_type, kernel_kobj, "ccci");
	if (ret) {
		kobject_put(&status->kobj);
		return ret;
	}
	return devm_add_action_or_reset(dev, md1_status_remove, &status->kobj);
}
#endif
#endif
