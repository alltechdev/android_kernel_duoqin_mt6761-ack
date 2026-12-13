/* SPDX-License-Identifier: GPL-2.0 */
#include "mt6761_crtc_manager.h"
#include "mt6761_manager.h"
#include "mt6761_aal_reader.h"

static int mt6761_crtc_service(void *owner, struct mt6761_aal_request *req)
{
#if IS_REACHABLE(CONFIG_PWM_MTK_DISP)
	struct mtk_crtc *mtk = owner;
	struct mt6761_aal_video *video = &mtk->f21_video;
	int ret = -EHOSTDOWN;

	mutex_lock(&mtk->hw_lock);
	if (!mtk->f21_primary || !mtk->enabled || !mtk->f21_color_held ||
	    mtk->f21_stop_pending || video->dsi != mtk->ddp_comp[9]->dev)
		goto out;
	if (req->cmd == MT6761_AAL_INIT_REG || req->cmd == MT6761_AAL_SET_PARAM) {
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
		ret = mt6761_queue_service(mtk, req);
#else
		ret = -EOPNOTSUPP;
#endif
		goto out;
	}
	ret = mt6761_video_ready(video);
	if (!ret)
		ret = mt6761_reader_run(video->frame.aal, req);
out:
	mutex_unlock(&mtk->hw_lock);
	return ret;
#else
	return -EOPNOTSUPP;
#endif
}

/* Stock LCM table position, independent of DSI channel and AAL profile. */
static int mt6761_panel_index(struct device *dsi)
{
	u32 channel;

	for_each_available_child_of_node_scoped(dsi->of_node, child) {
		if (of_device_is_compatible(child, "qin,f21-pro-panel") &&
		    !of_property_read_u32(child, "reg", &channel) && !channel)
			return 1;
	}
	return -ENODEV;
}

/* Bind after KMS initialization and before DRM clients can submit work. */
int mt6761_crtc_manager_bind(struct drm_device *drm)
{
	struct drm_crtc *crtc = drm_crtc_from_index(drm, 0);
	struct mt6761_manager_route route;
	struct mt6761_primary *primary;
	struct mtk_crtc *mtk;

	if (!crtc)
		return -ENODEV;
	mtk = to_mtk_crtc(crtc);
	if (!mtk->f21_scanout || mtk->ddp_comp_nr != 10 ||
	    mtk->ddp_comp[6]->id != DDP_COMPONENT_AAL0 ||
	    mtk->ddp_comp[9]->id != DDP_COMPONENT_DSI0)
		return -ENODEV;

	route.aal = mtk->ddp_comp[6]->dev;
	route.owner = mtk;
	route.transfer_lock = mt6761_manager_transfer_lock(mtk->ddp_comp[9]->dev);
	route.run = mt6761_crtc_service;
	primary = mt6761_manager_register(drm->dev, mt6761_panel_index(mtk->ddp_comp[9]->dev),
					  &route);
	if (IS_ERR(primary))
		return PTR_ERR(primary);
	mutex_lock(&mtk->hw_lock);
	mtk->f21_primary = primary;
	mutex_unlock(&mtk->hw_lock);
	return 0;
}

/* Called after atomic shutdown, including a failed DRM registration. */
void mt6761_crtc_manager_unbind(struct drm_device *drm)
{
	struct drm_crtc *crtc = drm_crtc_from_index(drm, 0);
	struct mt6761_primary *primary;
	struct mtk_crtc *mtk;

	if (!crtc)
		return;
	mtk = to_mtk_crtc(crtc);
	mutex_lock(&mtk->hw_lock);
	primary = mtk->f21_primary;
	mtk->f21_primary = NULL;
	mutex_unlock(&mtk->hw_lock);
	if (primary)
		mt6761_manager_unregister(primary);
}

static void mt6761_crtc_publish_mode(struct mtk_crtc *mtk,
				     const struct mt6761_primary_state *mode)
{
	mutex_lock(&mtk->hw_lock);
	if (mtk->f21_primary)
		mt6761_primary_mode(mtk->f21_primary, mode);
	mutex_unlock(&mtk->hw_lock);
}
