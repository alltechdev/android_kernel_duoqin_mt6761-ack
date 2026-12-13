/* SPDX-License-Identifier: GPL-2.0 */
#ifndef MT6761_CRTC_MANAGER_H
#define MT6761_CRTC_MANAGER_H

struct drm_device;

int mt6761_crtc_manager_bind(struct drm_device *drm);
void mt6761_crtc_manager_unbind(struct drm_device *drm);

#endif
