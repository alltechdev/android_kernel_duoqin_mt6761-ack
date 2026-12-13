/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_AAL_FRAME_H
#define MT6761_AAL_FRAME_H

#include <linux/mailbox_client.h>
#include <linux/mailbox/mtk-cmdq-mailbox.h>
#include <linux/pwm/mt6761-aal-backlight.h>
#include "mt6761_aal.h"
#include "mt6761-color.h"

/*
 * The CRTC hardware lock serializes parameter construction, notification,
 * shutdown and completion. Keep the COLOR and PWM leases until unbind drains
 * the AAL interrupt. The listener schedules display work without reentry.
 */
struct mt6761_aal_frame {
	struct device *aal;
	struct device *color;
	struct mt6761_aal_bl *bl;
	mt6761_aal_bl_refresh_fn refresh;
	void *context;
	struct cmdq_pkt *packet;
	bool pwm_pending;
	bool bound;
};

static inline int mt6761_frame_hist(void *context, u32 *value)
{
	struct mt6761_aal_frame *f = context;

	return mtk_color_hist_read_irq_f21(f->color, value);
}

static inline int mt6761_frame_max(void *context, s32 *maximum)
{
	struct mt6761_aal_frame *f = context;

	return mt6761_aal_bl_get_max(f->bl, maximum);
}

static inline int mt6761_frame_pwm(void *context, s32 level, struct cmdq_pkt *packet)
{
	struct mt6761_aal_frame *f = context;
	size_t before;
	int ret;

	if (!packet || packet != f->packet)
		return -EINVAL;
	before = packet->cmd_buf_size;
	ret = mt6761_aal_bl_apply(f->bl, level, packet);
	/* A warm cache hit owns no packet and must not get a completion. */
	if (!ret && packet->cmd_buf_size != before)
		f->pwm_pending = true;
	return ret;
}

static inline int mt6761_frame_legacy(void *context, s32 level)
{
	struct mt6761_aal_frame *f = context;

	return mt6761_aal_bl_legacy(f->bl, level);
}

static inline int mt6761_frame_refresh(void *context, enum mt6761_aal_refresh_event event)
{
	struct mt6761_aal_frame *f = context;

	/* Stock AAL module 10 is distinct from the PWM module 16 listener. */
	return f->refresh(f->context, 10, event);
}

static inline int mt6761_aal_frame_bind(struct mt6761_aal_frame *f)
{
	const struct mt6761_aal_ops ops = {
		.context = f,
		.color_hist = mt6761_frame_hist,
		.pwm_max = mt6761_frame_max,
		.pwm_apply = mt6761_frame_pwm,
		.legacy_backlight = mt6761_frame_legacy,
		.refresh = mt6761_frame_refresh,
	};
	struct mt6761_aal_bl_state state;
	int ret;

	if (!f->aal || !f->color || !f->bl || !f->refresh)
		return -EINVAL;
	if (f->bound || f->packet)
		return -EBUSY;
	ret = mt6761_aal_bl_get_state(f->bl, &state);
	if (ret)
		return ret;
	if (!state.leased)
		return -EHOSTDOWN;
	if (state.faulted || state.pending)
		return state.faulted ? -EIO : -EBUSY;
	ret = mtk_aal_bind_ops_f21(f->aal, &ops);
	if (!ret)
		f->bound = true;
	return ret;
}

static inline int mt6761_aal_frame_unbind(struct mt6761_aal_frame *f)
{
	if (f->packet)
		return -EBUSY;
	if (f->bound)
		mtk_aal_unbind_ops_f21(f->aal);
	f->bound = false;
	return 0;
}

/* One parameter set per private packet. No other AAL operations may share
 * this packet. The caller discards the whole frame on construction failure.
 */
static inline int mt6761_aal_frame_append(struct mt6761_aal_frame *f,
					  const struct mt6761_aal_param *param,
					  struct cmdq_pkt *packet)
{
	int ret;

	if (!f->bound)
		return -ENODEV;
	if (!packet || !param)
		return -EINVAL;
	if (f->packet)
		return -EBUSY;
	f->packet = packet;
	ret = mtk_aal_set_param_f21(f->aal, param, packet);
	if (ret) {
		/* A listener can fail after PWM appended successfully but before
		 * AAL took ownership. No DMA was submitted, so cancel PWM now.
		 */
		if (f->pwm_pending)
			mt6761_aal_bl_complete(f->bl, packet, ret);
		f->pwm_pending = false;
		f->packet = NULL;
	}
	return ret;
}

/* Process context only, after confirmed completion, halt or non-submission. */
static inline int mt6761_aal_frame_finish(struct mt6761_aal_frame *f,
					  struct cmdq_pkt *packet, int status)
{
	int ret;

	if (!packet || packet != f->packet)
		return -ENOENT;
	if (f->pwm_pending) {
		ret = mt6761_aal_bl_complete(f->bl, packet, status);
		if (ret && !status)
			status = ret;
		f->pwm_pending = false;
	}
	/* PWM readback failure must prevent publication of the AAL state. */
	ret = mtk_aal_packet_complete_f21(f->aal, packet, status);
	f->packet = NULL;
	return ret;
}

#endif
