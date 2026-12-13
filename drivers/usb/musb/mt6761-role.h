/* SPDX-License-Identifier: GPL-2.0-only */
/* F21 Pro shared USB data path. Copyright 2026 alltechdev */
#ifndef MT6761_MUSB_ROLE_H
#define MT6761_MUSB_ROLE_H

#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/phy/phy.h>
#include <linux/power_supply.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>

/*
 * Controller operations run in process context under the port mutex, with
 * the PHY powered. stop must also drain a partially successful start.
 * A stop error retains all DMA ownership and must be safe to retry.
 */
struct mt6761_port_ops {
	int (*start)(void *data, enum usb_role role);
	int (*stop)(void *data, enum usb_role role);
	bool (*needs_drain)(void *data);
};

struct mt6761_port {
	struct device *dev;
	struct phy *phy;
	struct power_supply *charger;
	struct usb_role_switch *sw;
	const struct mt6761_port_ops *ops;
	void *data;
	struct mutex lock;
	struct notifier_block change;
	struct delayed_work work;
	enum usb_role requested;
	enum usb_role selected;
	bool powered;
	bool started;
	bool draining;
	bool closing;
};

/* The caller owns the initialized PHY, charger reference and all lifetimes.
 * Register after controller setup. Only the lifetime owner may register or
 * close. Drain direct callers before close. Do not destroy the controller
 * on a close error. Retry close after recovering the hardware.
 */
int mt6761_port_init(struct mt6761_port *port, struct device *dev, struct phy *phy,
		     struct power_supply *charger, const struct mt6761_port_ops *ops,
		     void *data);
int mt6761_port_request(struct mt6761_port *port, enum usb_role role);
int mt6761_port_register(struct mt6761_port *port);
int mt6761_port_close(struct mt6761_port *port);

#endif
