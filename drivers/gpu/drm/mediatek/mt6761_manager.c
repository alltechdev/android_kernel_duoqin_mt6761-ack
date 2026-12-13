// SPDX-License-Identifier: GPL-2.0
/*
 * F21 display manager. Session and read semantics follow MediaTek's
 * mt6765/videox/mtk_disp_mgr.c, Copyright (c) 2019 MediaTek Inc.
 */
#include <linux/fs.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/slab.h>

#include "mt6761_aal_reader.h"
#include "mt6761_manager.h"
#include "mt6761_primary.h"

struct mt6761_manager {
	struct miscdevice misc;
	struct kref refs;
	struct mt6761_primary primary;
	struct mt6761_aal_service service;
	struct mt6761_aal_listener listener;
	struct device *aal;
	int panel_index;
	bool disconnected;
};

static void mt6761_manager_free(struct kref *ref)
{
	struct mt6761_manager *mgr = container_of(ref, struct mt6761_manager, refs);

	kfree(mgr);
}

static int mt6761_manager_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct mt6761_manager *mgr = container_of(misc, struct mt6761_manager, misc);
	int ret;

	/* misc_open serializes the initial reference with misc_deregister. */
	if (READ_ONCE(mgr->disconnected))
		return -ENODEV;
	ret = nonseekable_open(inode, file);
	if (ret)
		return ret;
	kref_get(&mgr->refs);
	file->private_data = mgr;
	return 0;
}

static int mt6761_manager_release(struct inode *inode, struct file *file)
{
	struct mt6761_manager *mgr = file->private_data;

	kref_put(&mgr->refs, mt6761_manager_free);
	return 0;
}

static ssize_t mt6761_manager_read(struct file *file, char __user *buf,
				   size_t count, loff_t *pos)
{
	struct mt6761_manager *mgr = file->private_data;

	return READ_ONCE(mgr->disconnected) ? -ENODEV : 0;
}

static long mt6761_manager_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct mt6761_manager *mgr = file->private_data;

	if (READ_ONCE(mgr->disconnected))
		return -ENODEV;

	/* Stock returns the table index directly despite the _IOR encoding. */
	if (cmd == MT6761_GET_LCMINDEX)
		return mgr->panel_index;

	switch (cmd) {
	case MT6761_AAL_INIT_REG:
	case MT6761_AAL_SET_PARAM:
	case MT6761_AAL_GET_HIST:
	case MT6761_AAL_GET_SIZE:
	case MT6761_AAL_EVENTCTL:
	case MT6761_AAL_SMART_BACKLIGHT:
		return mt6761_service_ioctl(&mgr->service, cmd, (void __user *)arg);
	}

	/*
	 * Only manager-owned memory is used across user copies. A request
	 * racing detach can finish on this instance without pinning the CRTC
	 * or taking a lock across a page fault.
	 */
	return mt6761_session_ioctl(&mgr->primary.sessions, cmd, (void __user *)arg);
}

static const struct file_operations mt6761_manager_fops = {
	.owner = THIS_MODULE,
	.open = mt6761_manager_open,
	.release = mt6761_manager_release,
	.read = mt6761_manager_read,
	.unlocked_ioctl = mt6761_manager_ioctl,
#ifdef CONFIG_COMPAT
	/* Session and AAL payloads are fixed-width. GET_LCMINDEX ignores arg. */
	.compat_ioctl = compat_ptr_ioctl,
#endif
};

static void mt6761_manager_notify(void *context, bool ready)
{
	mt6761_reader_event(context, ready);
}

struct mt6761_primary *
mt6761_manager_register(struct device *parent, int panel_index,
			 const struct mt6761_manager_route *route)
{
	struct mt6761_manager *mgr;
	int ret;

	if (!route->transfer_lock || !route->aal || !route->owner || !route->run)
		return ERR_PTR(-ENODEV);
	mgr = kzalloc(sizeof(*mgr), GFP_KERNEL);
	if (!mgr)
		return ERR_PTR(-ENOMEM);
	mgr->panel_index = panel_index;
	kref_init(&mgr->refs);
	mt6761_primary_init(&mgr->primary);
	mt6761_service_init(&mgr->service, route->owner, route->transfer_lock, route->run);
	mgr->listener.notify = mt6761_manager_notify;
	mgr->listener.context = &mgr->service;
	mgr->aal = route->aal;
	ret = mtk_aal_listen_f21(mgr->aal, &mgr->listener);
	if (ret)
		goto put;
	mgr->misc.minor = MISC_DYNAMIC_MINOR;
	mgr->misc.name = "mtk_disp_mgr";
	mgr->misc.fops = &mt6761_manager_fops;
	mgr->misc.parent = parent;
	ret = misc_register(&mgr->misc);
	if (!ret)
		return &mgr->primary;
	mtk_aal_unlisten_f21(mgr->aal, &mgr->listener);
put:
	kref_put(&mgr->refs, mt6761_manager_free);
	return ERR_PTR(ret);
}

void mt6761_manager_unregister(struct mt6761_primary *primary)
{
	struct mt6761_manager *mgr = container_of(primary, struct mt6761_manager, primary);

	WRITE_ONCE(mgr->disconnected, true);
	misc_deregister(&mgr->misc);
	mt6761_service_disconnect(&mgr->service);
	mtk_aal_unlisten_f21(mgr->aal, &mgr->listener);
	mgr->aal = NULL;
	mt6761_primary_mode(primary, NULL);
	kref_put(&mgr->refs, mt6761_manager_free);
}
