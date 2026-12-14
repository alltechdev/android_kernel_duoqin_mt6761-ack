/* SPDX-License-Identifier: GPL-2.0-only */
/* Include in mtk_dsi.c. Never take transfer_lock while holding hw_lock. */
#include <linux/of.h>
#include <linux/platform_device.h>
#include "mt6761_led.h"

static int mt6761_led_apply(struct mtk_dsi *dsi)
{
	struct mt6761_led *led = &dsi->f21_led;
	int ret;

	lockdep_assert_held(&dsi->transfer_lock);
	if (!led->route || !led->dirty)
		return 0;

	ret = mtk_crtc_brightness_f21(led->route, dsi->host.dev,
				      (led->requested * 1023 + 127) / 255);
	if (!ret)
		led->dirty = false;
	return ret;
}

static int __maybe_unused mt6761_led_set(struct led_classdev *cdev, enum led_brightness level)
{
	struct mtk_dsi *dsi = container_of(cdev, struct mtk_dsi, f21_led.cdev);
	struct mt6761_led *led = &dsi->f21_led;
	int ret;

	if ((unsigned int)level > 255)
		return -EINVAL;

	mutex_lock(&dsi->transfer_lock);
	if (!led->valid || led->requested != level) {
		led->requested = level;
		led->valid = true;
		led->dirty = true;
	}
	ret = mt6761_led_apply(dsi);
	mutex_unlock(&dsi->transfer_lock);
	return ret;
}

static int mt6761_led_register(struct mtk_dsi *dsi)
{
#if IS_REACHABLE(CONFIG_LEDS_CLASS)
	struct mt6761_led *led = &dsi->f21_led;
	struct device *parent = dsi->host.dev;
	int ret;

	*led = (struct mt6761_led) {
		.cdev = {
			.name = "lcd-backlight",
			.max_brightness = 255,
			.flags = LED_REJECT_NAME_CONFLICT,
			.brightness_set_blocking = mt6761_led_set,
		},
	};

	/*
	 * The F21 vendor interface uses the board LED controller as the
	 * class parent. Keep its unsuffixed platform name across DRM binds.
	 * DSI still owns the callback and drains it before releasing storage.
	 */
	if (of_machine_is_compatible("qin,f21-pro")) {
		struct platform_device *pdev;

		/*
		 * Android adjusts brightness through the MT6371. Keep its
		 * PWM input at full duty across modesets until a display
		 * LED client explicitly requests a different level.
		 */
		led->requested = led->cdev.max_brightness;
		led->cdev.brightness = led->requested;
		led->valid = true;
		led->dirty = true;

		pdev = platform_device_register_simple("leds-mt65xx", PLATFORM_DEVID_NONE,
						       NULL, 0);
		if (IS_ERR(pdev))
			return PTR_ERR(pdev);
		led->parent = pdev;
		parent = &pdev->dev;
	}
	ret = led_classdev_register(parent, &led->cdev);
	if (ret && led->parent) {
		platform_device_unregister(led->parent);
		led->parent = NULL;
	}
	return ret;
#else
	return -EOPNOTSUPP;
#endif
}

static void mt6761_led_unregister(struct mtk_dsi *dsi)
{
#if IS_REACHABLE(CONFIG_LEDS_CLASS)
	mutex_lock(&dsi->transfer_lock);
	dsi->f21_led.route = NULL;
	mutex_unlock(&dsi->transfer_lock);
	/* Class removal flushes work that can itself take transfer_lock. */
	led_classdev_unregister(&dsi->f21_led.cdev);
	if (dsi->f21_led.parent) {
		platform_device_unregister(dsi->f21_led.parent);
		dsi->f21_led.parent = NULL;
	}
#endif
}
