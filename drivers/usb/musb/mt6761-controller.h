/* SPDX-License-Identifier: GPL-2.0-only */
/* F21 Pro MUSB registration. Copyright 2026 alltechdev */
#ifndef MT6761_MUSB_CONTROLLER_H
#define MT6761_MUSB_CONTROLLER_H

#include "mt6761-session.h"

/* The physical OF device owns the PHY, charger and data session. No
 * independently removable child can release an active controller.
 */
struct mt6761_controller {
	struct device *dev;
	struct phy *phy;
	struct power_supply *charger;
	struct mt6761_session session;
};

static inline int mt6761_controller_publish(struct mt6761_controller *owner,
					    struct musb *m)
{
	if (!owner || !owner->dev || owner->dev != m->controller ||
	    IS_ERR_OR_NULL(owner->phy) || owner->phy != m->phy ||
	    IS_ERR_OR_NULL(owner->charger))
		return -EINVAL;
	if (owner->session.musb)
		return -EBUSY;
	return mt6761_session_publish(&owner->session, m, owner->dev, owner->phy,
				       owner->charger);
}

/* Never throw away the ownership handle when draining fails. A prior
 * successful close is idempotent.
 */
static inline int mt6761_controller_close(struct mt6761_controller *owner,
					  struct musb *m)
{
	if (!owner || !owner->dev || owner->dev != m->controller)
		return -EINVAL;
	if (!owner->session.musb)
		return m->f21_session ? -EBUSY : 0;
	if (owner->session.musb != m)
		return -EINVAL;
	return mt6761_session_close(&owner->session);
}

#endif
