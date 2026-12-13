/* SPDX-License-Identifier: GPL-2.0-only */
/* Native F21 color contracts. Copyright 2026 alltechdev. */
#ifndef MT6761_COLOR_H
#define MT6761_COLOR_H

#include <linux/types.h>

struct device;
struct cmdq_pkt;
struct drm_crtc_state;
struct notifier_block;
struct mtk_ccorr_mt6761_update;
struct mtk_gamma_mt6761_update;
struct mtk_ccorr_mt6761_events;

/* Layouts preserve the original fixed-width vendor payloads, profiles0 and1. */
struct mtk_ccorr_mt6761_coef {
	u32 hw_id;
	u32 coef[9];
};

struct mtk_gamma_mt6761_lut {
	u32 hw_id;
	u32 words[512];
};

/* Pure atomic checks never allocate, take a clock or access registers. */
int mtk_ccorr_mt6761_check(const struct drm_crtc_state *state);
int mtk_gamma_mt6761_check(const struct drm_crtc_state *state);
int mtk_ccorr_mt6761_check_android(const s32 matrix[16]);

/* Prepare only during commit construction. The handle is exclusive/consumed
 * by complete. Append once to an unsubmitted packet. Complete(true) only after
 * execution; complete(false) only after confirmed discard/nonexecution.
 * CPU append requires stopped scanout and cannot subsequently be unapplied.
 */
int mtk_ccorr_mt6761_prepare(struct device *dev, const struct drm_crtc_state *state,
			     struct mtk_ccorr_mt6761_update **update);
int mtk_ccorr_mt6761_prepare_pq(struct device *dev, const struct mtk_ccorr_mt6761_coef *coef,
				struct mtk_ccorr_mt6761_update **update);
int mtk_ccorr_mt6761_prepare_android(struct device *dev, const s32 matrix[16], s32 hint,
				     struct mtk_ccorr_mt6761_update **update);
int mtk_ccorr_mt6761_prepare_gain(struct device *dev, const s32 gain[3],
				  struct mtk_ccorr_mt6761_update **update);
int mtk_ccorr_mt6761_prepare_relay(struct device *dev, bool relay,
				   struct mtk_ccorr_mt6761_update **update);
int mtk_ccorr_mt6761_append(struct mtk_ccorr_mt6761_update *update, struct cmdq_pkt *packet);
int mtk_ccorr_mt6761_complete(struct mtk_ccorr_mt6761_update *update, bool applied);

int mtk_gamma_mt6761_prepare(struct device *dev, const struct drm_crtc_state *state,
			     struct mtk_gamma_mt6761_update **update);
int mtk_gamma_mt6761_prepare_vendor(struct device *dev, const struct mtk_gamma_mt6761_lut *lut,
				    struct mtk_gamma_mt6761_update **update);
int mtk_gamma_mt6761_prepare_relay(struct device *dev, bool relay,
				   struct mtk_gamma_mt6761_update **update);
int mtk_gamma_mt6761_append(struct mtk_gamma_mt6761_update *update, struct cmdq_pkt *packet);
int mtk_gamma_mt6761_complete(struct mtk_gamma_mt6761_update *update, bool applied);

int mtk_ccorr_mt6761_config(struct device *dev, u32 width, u32 height,
			    struct cmdq_pkt *packet);
int mtk_gamma_mt6761_config(struct device *dev, u32 width, u32 height,
			    struct cmdq_pkt *packet);
int mtk_ccorr_mt6761_partial(struct device *dev, u32 width, u32 height,
			     struct cmdq_pkt *packet);
int mtk_gamma_mt6761_partial(struct device *dev, u32 width, u32 height,
			     struct cmdq_pkt *packet);
int mtk_ccorr_mt6761_clock_disable(struct device *dev);
int mtk_gamma_mt6761_clock_disable(struct device *dev);

struct mtk_ccorr_mt6761_event {
	u64 sequence;
	u32 backlight;
};

/* Event references retain memory/module across provider removal. Wait is
 * bounded1..60000ms, coalesces one EOF token, and returns real errno values.
 */
struct mtk_ccorr_mt6761_events *mtk_ccorr_mt6761_events_get(struct device *dev);
void mtk_ccorr_mt6761_events_put(struct mtk_ccorr_mt6761_events *events);
int mtk_ccorr_mt6761_wait(struct mtk_ccorr_mt6761_events *events, u32 timeout_ms,
			  struct mtk_ccorr_mt6761_event *event);
int mtk_ccorr_mt6761_event_ctl(struct device *dev, bool enabled);
int mtk_ccorr_mt6761_backlight_notify(struct device *dev, u32 level1023);
/* Refresh listeners enqueue work. They must not synchronously request another
 * refresh, enable events, modify listener registration, or unbind the provider:
 * refresh_lock is held through notification and those operations reenter it.
 */
int mtk_ccorr_mt6761_register_refresh(struct device *dev, struct notifier_block *notifier);
int mtk_ccorr_mt6761_unregister_refresh(struct device *dev, struct notifier_block *notifier);
int mtk_ccorr_mt6761_request_refresh(struct device *dev);

#endif
