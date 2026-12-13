/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright 2026 alltechdev. Native F21 AAL/PWM ownership contract. */
#ifndef MT6761_AAL_BACKLIGHT_H
#define MT6761_AAL_BACKLIGHT_H
#include <linux/types.h>
struct pwm_device;
struct cmdq_pkt;
struct mt6761_aal_bl;
/* Genuine display listener: PWM module16, event8 quick / event10 delayed. */
typedef int (*mt6761_aal_bl_refresh_fn)(void *context, u32 module, u32 event);
struct mt6761_aal_bl_state {
	s32 requested, enable_cache;
	u32 maximum, raw_width;
	bool has_request, cache_valid, leased, pending, faulted, force_reprogram;
	bool hardware_valid, enabled, requested_enabled;
};
/* Parent holds an exclusively requested PWM device, initially disabled, until
 * destroy succeeds. Generic PWM apply/cache is not the native vendor API.
 * Parent keeps supplier/device links and excludes detach until callers drain.
 */
struct mt6761_aal_bl *mt6761_aal_bl_create(struct pwm_device *pwm,
	mt6761_aal_bl_refresh_fn refresh, void *context);
int mt6761_aal_bl_destroy(struct mt6761_aal_bl *bl);
int mt6761_aal_bl_acquire(struct mt6761_aal_bl *bl);
int mt6761_aal_bl_release(struct mt6761_aal_bl *bl);
int mt6761_aal_bl_apply(struct mt6761_aal_bl *bl, s32 level, struct cmdq_pkt *packet);
int mt6761_aal_bl_legacy(struct mt6761_aal_bl *bl, s32 level);
int mt6761_aal_bl_get_max(struct mt6761_aal_bl *bl, s32 *maximum);
int mt6761_aal_bl_set_max(struct mt6761_aal_bl *bl, u32 maximum);
/* Fitted AAL branch ignores enable and normalizes the legal8-bit ceiling. */
int mt6761_aal_bl_limit8(struct mt6761_aal_bl *bl, s32 maximum, int enable);
/* After reacquire, restore only when real panel/display sequencing permits it. */
int mt6761_aal_bl_restore(struct mt6761_aal_bl *bl);
/* Owner must drain execution or halt before completion, including cancellation.
 * Never rewind/reuse a submitted packet. Pending work blocks release/destroy.
 */
int mt6761_aal_bl_complete(struct mt6761_aal_bl *bl, struct cmdq_pkt *packet, int status);
int mt6761_aal_bl_get_state(struct mt6761_aal_bl *bl, struct mt6761_aal_bl_state *state);
#endif
