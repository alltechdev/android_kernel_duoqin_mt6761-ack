/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 shared USB2 PHY submodes for phy_set_mode_ext(). */
#ifndef _LINUX_PHY_MT6761_H
#define _LINUX_PHY_MT6761_H

/*
 * One charger consumer, PHY_MODE_USB_DEVICE, process context. Acquire
 * before enabling detection and release on data attach or detach.
 * Calls are idempotent. Retry failed releases before starting USB data.
 * The PHY owns the temporary clock references. The charger must not
 * request a data power reference for detection.
 */
#define MT6761_PHY_BC12_ACQUIRE	1
#define MT6761_PHY_BC12_RELEASE	2

#endif
