/* SPDX-License-Identifier: GPL-2.0-only */
/* Called with the DSI transfer mutex held and the bridge route live. */
#include "mt6761_led.h"

int mtk_crtc_brightness_f21(struct drm_crtc *crtc, struct device *host, u32 level)
{
#if IS_REACHABLE(CONFIG_PWM_MTK_DISP)
	struct mtk_crtc *mtk = to_mtk_crtc(crtc);
	struct mt6761_aal_video *video = &mtk->f21_video;
	int ret;

	if (level > 1023)
		return -EINVAL;
	mutex_lock(&mtk->hw_lock);
	if (!mtk->enabled || !mtk->f21_scanout || !mtk->f21_color_held ||
	    mtk->f21_stop_pending || video->dsi != host) {
		ret = -EHOSTDOWN;
		goto out;
	}
	ret = mt6761_video_ready(video);
	if (ret)
		goto out;

	/* PQ observes the original level before AAL applies its ceiling. */
	ret = mtk_ccorr_mt6761_backlight_notify(mtk->ddp_comp[5]->dev, level);
	if (!ret)
		ret = mt6761_video_notify(video, level);
out:
	mutex_unlock(&mtk->hw_lock);
	return ret;
#else
	return -EOPNOTSUPP;
#endif
}
