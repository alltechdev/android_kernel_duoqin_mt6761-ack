// SPDX-License-Identifier: GPL-2.0-only
/* MT6761 MUSB data ownership during Type-C and BC1.2 changes.
 * Copyright 2026 alltechdev
 */
#include "mt6761-role.h"

static int port_stop(struct mt6761_port *p)
{
	int ret;

	if (p->selected == USB_ROLE_NONE)
		return 0;
	p->draining = true;
	if (p->started) {
		ret = p->ops->stop(p->data, p->selected);
		if (ret)
			return ret;
		p->started = false;
	}
	if (p->powered) {
		ret = phy_power_off(p->phy);
		if (ret)
			return ret;
		p->powered = false;
	}
	/* The provider excludes BC1.2 for the entire host selection. */
	ret = phy_set_mode(p->phy, PHY_MODE_USB_OTG);
	if (ret)
		return ret;
	p->selected = USB_ROLE_NONE;
	p->draining = false;
	return 0;
}

static int port_target(struct mt6761_port *p, enum usb_role *target)
{
	union power_supply_propval online, type;
	int ret;

	*target = USB_ROLE_NONE;
	if (p->requested == USB_ROLE_NONE)
		return 0;
	ret = power_supply_get_property(p->charger, POWER_SUPPLY_PROP_ONLINE, &online);
	if (ret)
		return ret;
	if (p->requested == USB_ROLE_HOST) {
		/* TCPM must finish releasing the sink before selecting host.
		 * Do not arm a deferred host start across a later detach.
		 */
		if (online.intval)
			return -EBUSY;
		*target = USB_ROLE_HOST;
		return 0;
	}
	if (!online.intval)
		return 0;
	ret = power_supply_get_property(p->charger, POWER_SUPPLY_PROP_USB_TYPE, &type);
	if (ret)
		return ret;
	if (type.intval == POWER_SUPPLY_USB_TYPE_SDP ||
	    type.intval == POWER_SUPPLY_USB_TYPE_CDP)
		*target = USB_ROLE_DEVICE;
	return 0;
}

static int port_apply(struct mt6761_port *p)
{
	enum usb_role target, check;
	int ret, error;

	lockdep_assert_held(&p->lock);
	ret = port_target(p, &target);
	/* Even a failed sample must disconnect an existing data session. */
	if (p->draining || target != p->selected ||
	    (p->started && p->ops->needs_drain && p->ops->needs_drain(p->data))) {
		error = port_stop(p);
		if (error)
			return error;
	}
	if (ret || target == USB_ROLE_NONE || target == p->selected)
		return ret;

	ret = phy_set_mode(p->phy, target == USB_ROLE_HOST ?
			   PHY_MODE_USB_HOST : PHY_MODE_USB_DEVICE);
	if (ret)
		return ret;
	p->selected = target;
	ret = phy_power_on(p->phy);
	if (ret)
		goto unwind;
	p->powered = true;

	/* PHY startup sleeps. Recheck attachment before exposing a session.
	 * A later power-supply notification always schedules another sample.
	 */
	ret = port_target(p, &check);
	if (ret || check != target)
		goto unwind;
	p->started = true;
	ret = p->ops->start(p->data, target);
	if (!ret)
		return 0;
unwind:
	error = port_stop(p);
	return error ? error : ret;
}

static int port_refresh(struct mt6761_port *p)
{
	int ret = port_apply(p);

	if (ret) {
		dev_err_ratelimited(p->dev, "USB role %u transition failed: %d\n",
				    p->requested, ret);
		if (p->requested == USB_ROLE_HOST)
			p->requested = USB_ROLE_NONE;
		queue_delayed_work(system_wq, &p->work, msecs_to_jiffies(500));
	}
	return ret;
}

static void port_worker(struct work_struct *work)
{
	struct mt6761_port *p = container_of(to_delayed_work(work), struct mt6761_port, work);

	mutex_lock(&p->lock);
	if (!p->closing)
		port_refresh(p);
	mutex_unlock(&p->lock);
}

static int port_changed(struct notifier_block *nb, unsigned long event, void *data)
{
	struct mt6761_port *p = container_of(nb, struct mt6761_port, change);

	if (event != PSY_EVENT_PROP_CHANGED || data != p->charger)
		return NOTIFY_DONE;
	mod_delayed_work(system_wq, &p->work, 0);
	return NOTIFY_OK;
}

static int port_request_locked(struct mt6761_port *p, enum usb_role role)
{
	int ret;

	lockdep_assert_held(&p->lock);
	if (role != USB_ROLE_NONE && role != USB_ROLE_HOST && role != USB_ROLE_DEVICE)
		return -EINVAL;
	if (p->closing)
		return -ESHUTDOWN;
	p->requested = role;
	ret = port_refresh(p);
	/* A failed synchronous request must never silently start later
	 * after TCPM has unwound its own role and VBUS selection.
	 */
	if (ret)
		p->requested = USB_ROLE_NONE;
	return ret;
}

int mt6761_port_request(struct mt6761_port *p, enum usb_role role)
{
	int ret;

	mutex_lock(&p->lock);
	ret = port_request_locked(p, role);
	mutex_unlock(&p->lock);
	return ret;
}

/*
 * The role class checks registration before taking its callback lock.
 * Disconnect drvdata before unregistering, so an already queued callback
 * cannot follow a pointer into a freed controller. The port mutex protects
 * an admitted callback until its last use. Never invoke the class or a
 * hardware operation while holding the lookup mutex.
 */
static DEFINE_MUTEX(port_lookup_lock);

static struct mt6761_port *port_get_locked(struct usb_role_switch *sw)
{
	struct mt6761_port *p;

	mutex_lock(&port_lookup_lock);
	p = usb_role_switch_get_drvdata(sw);
	if (p)
		mutex_lock(&p->lock);
	mutex_unlock(&port_lookup_lock);
	return p;
}

static int port_switch_set(struct usb_role_switch *sw, enum usb_role role)
{
	struct mt6761_port *p = port_get_locked(sw);
	int ret;

	if (!p)
		return -ESHUTDOWN;
	ret = port_request_locked(p, role);
	mutex_unlock(&p->lock);
	return ret;
}

static enum usb_role port_switch_get(struct usb_role_switch *sw)
{
	struct mt6761_port *p = port_get_locked(sw);
	enum usb_role role = USB_ROLE_NONE;

	if (p) {
		if (p->started && !p->draining && !p->closing)
			role = p->selected;
		mutex_unlock(&p->lock);
	}
	return role;
}

int mt6761_port_register(struct mt6761_port *p)
{
	struct usb_role_switch_desc desc = {
		.fwnode = dev_fwnode(p->dev),
		.driver_data = p,
		.set = port_switch_set,
		.get = port_switch_get,
	};
	struct usb_role_switch *sw;

	if (!desc.fwnode || p->closing)
		return -EINVAL;
	if (p->sw)
		return -EALREADY;
	sw = usb_role_switch_register(p->dev, &desc);
	if (IS_ERR(sw))
		return PTR_ERR(sw);
	p->sw = sw;
	return 0;
}

int mt6761_port_init(struct mt6761_port *p, struct device *dev, struct phy *phy,
		     struct power_supply *charger, const struct mt6761_port_ops *ops,
		     void *data)
{
	int ret;

	if (!p || !dev || IS_ERR_OR_NULL(phy) || IS_ERR_OR_NULL(charger) ||
	    !ops || !ops->start || !ops->stop)
		return -EINVAL;
	*p = (struct mt6761_port) {
		.dev = dev,
		.phy = phy,
		.charger = charger,
		.ops = ops,
		.data = data,
	};
	mutex_init(&p->lock);
	INIT_DELAYED_WORK(&p->work, port_worker);
	p->change.notifier_call = port_changed;
	ret = power_supply_reg_notifier(&p->change);
	if (ret)
		mutex_destroy(&p->lock);
	return ret;
}

/* Called only by the lifetime owner, with new external requests excluded. */
int mt6761_port_close(struct mt6761_port *p)
{
	bool first;
	int ret;

	if (p->sw) {
		mutex_lock(&port_lookup_lock);
		usb_role_switch_set_drvdata(p->sw, NULL);
		mutex_unlock(&port_lookup_lock);
		usb_role_switch_unregister(p->sw);
		p->sw = NULL;
	}
	mutex_lock(&p->lock);
	first = !p->closing;
	p->closing = true;
	p->requested = USB_ROLE_NONE;
	mutex_unlock(&p->lock);
	if (first) {
		power_supply_unreg_notifier(&p->change);
		cancel_delayed_work_sync(&p->work);
	}
	mutex_lock(&p->lock);
	ret = port_stop(p);
	mutex_unlock(&p->lock);
	if (!ret)
		mutex_destroy(&p->lock);
	return ret;
}
