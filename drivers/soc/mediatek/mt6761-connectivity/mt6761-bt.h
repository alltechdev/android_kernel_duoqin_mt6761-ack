/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_BT_H
#define MT6761_BT_H

#include <linux/types.h>

/* STP dispatches callbacks in process context. close drains them before return. */
struct mt6761_bt_client {
	void *context;
	void (*receive)(void *context, const u8 *data, unsigned int len);
	void (*writable)(void *context);
	void (*fault)(void *context);
};

struct mt6761_bt_port {
	void *owner;
	int (*open)(void *owner, const struct mt6761_bt_client *client);
	int (*close)(void *owner);
	int (*send)(void *owner, const u8 *data, unsigned int len);
};
#endif
