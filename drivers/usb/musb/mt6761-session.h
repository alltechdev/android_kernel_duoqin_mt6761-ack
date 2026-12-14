/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright 2026 alltechdev */
#ifndef MT6761_MUSB_SESSION_H
#define MT6761_MUSB_SESSION_H

#include "mt6761-role.h"

struct musb;

struct mt6761_session {
	struct mt6761_port port;
	struct musb *musb;
	struct wakeup_source *wake;
	bool pm_held;
	bool started;
	bool disconnected;
	bool faulted; /* protected by the controller spinlock */
};

/* The platform owns a zeroed session, PHY and charger. Publish after
 * both USB sides and IRQ setup. Close before either side is removed.
 * A failed close retains ownership and must be retried.
 */
int mt6761_session_publish(struct mt6761_session *s, struct musb *musb,
			   struct device *dev, struct phy *phy, struct power_supply *charger);
void mt6761_session_dma_fault(void *context, u8 ep, bool receive, int error);
void mt6761_session_qmu_fault(void *context, u8 ep, bool receive, int error);
int mt6761_session_close(struct mt6761_session *s);
#endif
