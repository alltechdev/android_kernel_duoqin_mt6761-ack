/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6761_BT_POWER_H
#define __MT6761_BT_POWER_H

#include <linux/notifier.h>

/*
 * The integrated BT controller is available only while HCI owns a WMT
 * function vote. Callbacks may sleep and must not call back into WMT.
 * Registration delivers the initial state before returning.
 */
int mt6761_bt_power_register(struct notifier_block *nb);
void mt6761_bt_power_unregister(struct notifier_block *nb);

#endif
