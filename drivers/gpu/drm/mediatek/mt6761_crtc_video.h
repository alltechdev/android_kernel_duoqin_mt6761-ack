/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_CRTC_VIDEO_H
#define MT6761_CRTC_VIDEO_H

struct device;
struct drm_crtc;
struct pwm_device;

struct pwm_device *mtk_aal_pwm_f21(struct device *dev);
int mtk_crtc_drain_f21(struct drm_crtc *crtc, struct device *dsi);
int mtk_crtc_video_f21(struct drm_crtc *crtc, struct device *dsi, bool enable);

#endif
