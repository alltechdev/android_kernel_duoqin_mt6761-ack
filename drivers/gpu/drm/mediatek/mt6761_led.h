/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_LED_H
#define MT6761_LED_H

#include <linux/leds.h>

struct drm_crtc;
struct device;
struct platform_device;

/* The bridge owns the route. All fields except class state use transfer_lock. */
struct mt6761_led {
	struct led_classdev cdev;
	struct platform_device *parent;
	struct drm_crtc *route;
	unsigned int requested;
	bool valid;
	bool dirty;
};

int mtk_crtc_brightness_f21(struct drm_crtc *crtc, struct device *host, u32 level);

#endif
