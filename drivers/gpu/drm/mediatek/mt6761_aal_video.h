/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_AAL_VIDEO_H
#define MT6761_AAL_VIDEO_H

#include <linux/err.h>
#include <linux/pwm/mt6761-pwm-handoff.h>
#include "mt6761_aal_frame.h"
#include "mt6761_dsi_video.h"

/*
 * One zero-initialized session per CRTC, serialized by the display owner.
 * Hold COLOR and AAL power, the exclusive PWM request and all supplier
 * references until close succeeds. Exclude bridge transitions and DSI host
 * transfers while servicing requests. Close before disabling video output.
 */
struct mt6761_aal_video {
	struct mt6761_aal_frame frame;
	struct device *dsi;
	struct pwm_device *inherited;
	bool leased;
	bool stop_inherited;
};

/*
 * Both stock event workers leave an active video stream running. The next
 * scan consumes the update. Never reenter AAL or submit a second packet
 * from its listener. The owner still has to submit and drain the first.
 */
static inline int mt6761_video_refresh(void *context, u32 module, u32 event)
{
	struct mt6761_aal_video *v = context;

	if ((module != 10 && module != 16) ||
	    (event != MT6761_AAL_TRIGGER && event != MT6761_AAL_DELAYED_TRIGGER_33MS))
		return -EINVAL;
	if (!v->leased || !v->frame.bound)
		return -EHOSTDOWN;
	return mtk_dsi_check_video_f21(v->dsi);
}

static inline int mt6761_video_close(struct mt6761_aal_video *v)
{
	int ret;

	ret = mt6761_aal_frame_unbind(&v->frame);
	if (ret)
		return ret;
	if (v->inherited) {
		struct pwm_state off = {};

		if (v->frame.bl) {
			ret = mt6761_pwm_handoff_return(v->frame.bl);
			if (ret)
				return ret;
			v->frame.bl = NULL;
			v->leased = false;
		}
		/* Restore the generic cache through the core on normal stop.
		 * Keep the exclusive request on error so close can retry.
		 */
		if (v->stop_inherited) {
			pwm_get_state(v->inherited, &off);
			off.enabled = false;
			off.duty_cycle = 0;
			ret = pwm_apply_might_sleep(v->inherited, &off);
			if (ret)
				return ret;
		}
		*v = (struct mt6761_aal_video){};
		return 0;
	}
	if (v->leased) {
		ret = mt6761_aal_bl_release(v->frame.bl);
		if (ret)
			return ret;
		v->leased = false;
	}
	if (v->frame.bl) {
		ret = mt6761_aal_bl_destroy(v->frame.bl);
		if (ret)
			return ret;
	}
	*v = (struct mt6761_aal_video){};
	return 0;
}

static inline int mt6761_video_open(struct mt6761_aal_video *v, struct device *aal,
				    struct device *color, struct device *dsi,
				    struct pwm_device *pwm)
{
	struct mt6761_aal_bl *bl;
	bool active;
	int ret;

	if (!aal || !color || !dsi || !pwm)
		return -EINVAL;
	if (v->frame.bl || v->inherited)
		return -EBUSY;
	ret = mtk_dsi_check_video_f21(dsi);
	if (ret)
		return ret;
	active = pwm_is_enabled(pwm);
	if (active)
		bl = mt6761_pwm_adopt(pwm, mt6761_video_refresh, v);
	else
		bl = mt6761_aal_bl_create(pwm, mt6761_video_refresh, v);
	if (IS_ERR(bl))
		return PTR_ERR(bl);
	v->dsi = dsi;
	v->frame = (struct mt6761_aal_frame) {
		.aal = aal, .color = color, .bl = bl,
		.refresh = mt6761_video_refresh, .context = v,
	};
	if (active)
		v->inherited = pwm;
	else
		ret = mt6761_aal_bl_acquire(bl);
	if (!ret) {
		v->leased = true;
		ret = mt6761_aal_frame_bind(&v->frame);
	}
	if (ret)
		return mt6761_video_close(v) ?: ret;
	v->stop_inherited = !!v->inherited;
	return 0;
}

/* CPU enable writes can precede queued duty writes. Check video before
 * either entry point changes state, including a zero-level notification.
 */
static inline int mt6761_video_ready(struct mt6761_aal_video *v)
{
	if (!v->leased || !v->frame.bound)
		return -EHOSTDOWN;
	if (v->frame.packet)
		return -EBUSY;
	return mtk_dsi_check_video_f21(v->dsi);
}

static inline int mt6761_video_append(struct mt6761_aal_video *v,
				      const struct mt6761_aal_param *param,
				      struct cmdq_pkt *packet)
{
	int ret = mt6761_video_ready(v);

	return ret ?: mt6761_aal_frame_append(&v->frame, param, packet);
}

static inline int mt6761_video_notify(struct mt6761_aal_video *v, s32 level)
{
	int ret;

	if (level < 0 || level > 1023)
		return -EINVAL;
	ret = mt6761_video_ready(v);
	return ret ?: mtk_aal_notify_backlight_f21(v->frame.aal, level);
}
#endif
