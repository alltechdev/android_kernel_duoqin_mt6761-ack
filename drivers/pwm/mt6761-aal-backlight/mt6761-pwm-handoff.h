/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_PWM_HANDOFF_H
#define MT6761_PWM_HANDOFF_H

#include <linux/pwm.h>
#include "mt6761-aal-backlight.h"

/*
 * Exclusively requested active PWM only. On success the adapter already
 * holds both clocks. Return the lease after unbind and drain. On a failed
 * bind leave the original output intact. On a normal stop the consumer
 * must then disable via the PWM core before releasing the handle.
 */
struct mt6761_aal_bl *mt6761_pwm_adopt(struct pwm_device *pwm,
				       mt6761_aal_bl_refresh_fn refresh, void *context);
int mt6761_pwm_handoff_return(struct mt6761_aal_bl *bl);

#endif
