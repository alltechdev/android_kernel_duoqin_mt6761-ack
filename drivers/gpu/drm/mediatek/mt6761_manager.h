/* SPDX-License-Identifier: GPL-2.0 */
#ifndef MT6761_MANAGER_H
#define MT6761_MANAGER_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define MT6761_GET_LCMINDEX _IOR('x', 56, __s32)

struct device;
struct mutex;
struct mt6761_aal_request;

struct mt6761_manager_route {
	struct device *aal;
	struct mutex *transfer_lock;
	void *owner;
	int (*run)(void *owner, struct mt6761_aal_request *request);
};

struct mutex *mt6761_manager_transfer_lock(struct device *host);
struct mt6761_primary;

/* The controller owns one reference from registration to unregister. */
struct mt6761_primary *
mt6761_manager_register(struct device *parent, int panel_index,
			 const struct mt6761_manager_route *route);
void mt6761_manager_unregister(struct mt6761_primary *primary);

#endif
