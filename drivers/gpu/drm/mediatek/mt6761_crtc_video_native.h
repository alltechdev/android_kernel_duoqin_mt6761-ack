/* SPDX-License-Identifier: GPL-2.0-only */
/* Include after to_mtk_crtc(). DSI bridge transitions take transfer_lock
 * before hw_lock. Teardown can retry close without reading the DSI host.
 */
#include "mt6761_crtc_video.h"
#include "mt6761_rdma.h"

int mtk_crtc_video_f21(struct drm_crtc *crtc, struct device *dsi, bool enable)
{
#if IS_REACHABLE(CONFIG_PWM_MTK_DISP)
	struct mtk_ddp_comp **path;
	struct pwm_device *pwm;
	struct mtk_crtc *mtk;
	int ret;

	if (!crtc || !dsi)
		return -ENODEV;
	mtk = to_mtk_crtc(crtc);
	mutex_lock(&mtk->hw_lock);
	path = mtk->ddp_comp;
	if (!mtk->f21_scanout || mtk->ddp_comp_nr != 10 ||
	    path[4]->id != DDP_COMPONENT_COLOR0 || path[6]->id != DDP_COMPONENT_AAL0 ||
	    path[9]->id != DDP_COMPONENT_DSI0 || path[9]->dev != dsi) {
		ret = -ENODEV;
		goto out;
	}
	if (!enable) {
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
		/* A timed out service write can complete after its ioctl returns. */
		if (mtk->f21_video.frame.packet) {
			if (!mtk->cmdq_client.chan) {
				ret = -ENODEV;
				goto out;
			}
			ret = mbox_flush(mtk->cmdq_client.chan, 2000);
			if (ret < 0)
				goto out;
			ret = mt6761_reap_service(mtk);
			if (ret)
				goto out;
		}
#endif
		ret = mt6761_video_close(&mtk->f21_video);
		goto out;
	}
	if (!mtk->enabled || !mtk->f21_color_held || mtk->f21_stop_pending) {
		ret = -EHOSTDOWN;
		goto out;
	}
	pwm = mtk_aal_pwm_f21(path[6]->dev);
	if (IS_ERR(pwm)) {
		ret = PTR_ERR(pwm);
		goto out;
	}
	ret = mt6761_video_open(&mtk->f21_video, path[6]->dev, path[4]->dev, dsi, pwm);
out:
	mutex_unlock(&mtk->hw_lock);
	if (enable && !ret)
		mtk_rdma_wait_frame_f21(path[3]->dev);
	return ret;
#else
	return -EOPNOTSUPP;
#endif
}
