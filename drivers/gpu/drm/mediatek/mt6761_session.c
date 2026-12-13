// SPDX-License-Identifier: GPL-2.0
/*
 * F21 primary display sessions. Semantics derived from the stock F21
 * display manager and MediaTek mt6765/videox/mtk_disp_mgr.c.
 * Frame accounting follows mt6765/videox/primary_display.c.
 * Copyright (c) 2019 MediaTek Inc.
 */
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/uaccess.h>
#include "mt6761_session.h"

#define PRIMARY_TYPE	1
#define PRIMARY_BASE	(PRIMARY_TYPE << 16)
#define DSI0		2
#define RGB888_FORMAT	2
#define VIDEO_MODE	0

#define FPS_SCALE_MS	10000

int mt6761_frame_rate_interval(struct mt6761_frame_rate *rate, u32 ms)
{
	if (!ms || ms > FPS_SCALE_MS)
		return -EINVAL;

	mutex_lock(&rate->lock);
	rate->pending = 0;
	rate->interval_us = ms * 1000;
	rate->frequency = FPS_SCALE_MS / ms;
	mutex_unlock(&rate->lock);
	return 0;
}

void mt6761_frame_rate_init(struct mt6761_frame_rate *rate)
{
	memset(rate, 0, sizeof(*rate));
	mutex_init(&rate->lock);
	mt6761_frame_rate_interval(rate, 1000);
}

void mt6761_frame_rate_submit(struct mt6761_frame_rate *rate, u64 now_ns)
{
	u64 elapsed_us, scaled;

	mutex_lock(&rate->lock);
	rate->pending++;
	elapsed_us = div_u64(now_ns - rate->last_ns, 1000);
	if (elapsed_us > rate->interval_us) {
		/* The ARM64 BSP divides by the low word of elapsed_us. */
		scaled = rate->pending * rate->interval_us * rate->frequency;
		rate->hz = (u32)elapsed_us ? div_u64(scaled, (u32)elapsed_us) / 10 : 0;
		rate->last_ns = now_ns;
		rate->pending = 0;
		rate->stable = false;
	}
	mutex_unlock(&rate->lock);
}

void mt6761_frame_rate_read(struct mt6761_frame_rate *rate,
			    struct mt6761_primary_state *state)
{
	mutex_lock(&rate->lock);
	state->update_hz = rate->hz;
	state->stable = rate->stable;
	mutex_unlock(&rate->lock);
}

void mt6761_sessions_init(struct mt6761_sessions *sessions, void *owner,
			   int (*snapshot)(void *, struct mt6761_primary_state *))
{
	mutex_init(&sessions->lock);
	memset(sessions->slots, 0, sizeof(sessions->slots));
	sessions->snapshot = snapshot;
	sessions->owner = owner;
}

static int update_slot(struct mt6761_sessions *sessions,
		       struct mt6761_session_config *config, bool create)
{
	unsigned int i, empty = ARRAY_SIZE(sessions->slots);
	u32 id = config->session_id;
	int ret = -EFAULT;

	if (create) {
		if (config->type != PRIMARY_TYPE || config->device_id > 0xffff)
			return -EOPNOTSUPP;
		id = PRIMARY_BASE | config->device_id;
	} else if (id >> 16 != PRIMARY_TYPE) {
		return -EOPNOTSUPP;
	}

	mutex_lock(&sessions->lock);
	for (i = 0; i < ARRAY_SIZE(sessions->slots); i++) {
		if (sessions->slots[i] == id) {
			if (create)
				config->session_id = id;
			else
				sessions->slots[i] = 0;
			ret = 0;
			goto out;
		}
		if (!sessions->slots[i] && empty == ARRAY_SIZE(sessions->slots))
			empty = i;
	}

	if (create && empty < ARRAY_SIZE(sessions->slots)) {
		sessions->slots[empty] = id;
		config->session_id = id;
		ret = 0;
	}
out:
	mutex_unlock(&sessions->lock);
	return ret;
}

static int primary_info(struct mt6761_sessions *sessions,
			struct mt6761_session_info *info)
{
	struct mt6761_primary_state state = {};
	int ret;

	/* The BSP permits queries before the first CREATE. */
	switch ((info->session_id >> 16) & 0xff) {
	case PRIMARY_TYPE:
		break;
	case 3: /* Memory sessions require the separate OVL-to-WDMA path. */
		return -EOPNOTSUPP;
	default:
		return -1;
	}

	if (!sessions->snapshot)
		return -ENODEV;
	ret = sessions->snapshot(sessions->owner, &state);
	if (ret)
		return ret;
	if (state.layers < state.dal_enabled || state.update_hz > U32_MAX / 100)
		return -ERANGE;

	*info = (struct mt6761_session_info) {
		.maxLayerNum = state.layers - state.dal_enabled,
		.isHwVsyncAvailable = 1,
		.displayType = DSI0,
		.displayWidth = state.width,
		.displayHeight = state.height,
		.displayFormat = RGB888_FORMAT,
		.displayMode = VIDEO_MODE,
		.vsyncFPS = state.refresh_centihz,
		.physicalWidth = state.width_mm,
		.physicalHeight = state.height_mm,
		.physicalWidthUm = state.width_um,
		.physicalHeightUm = state.height_um,
		.density = state.density,
		.isConnected = 1,
		.updateFPS = state.update_hz * 100,
		.is_updateFPS_stable = state.stable,
	};
	return 0;
}

int mt6761_session_ioctl(struct mt6761_sessions *sessions, unsigned int cmd,
			  void __user *arg)
{
	struct mt6761_session_config config;
	struct mt6761_session_info info;
	int ret;

	switch (cmd) {
	case MT6761_CREATE_SESSION:
	case MT6761_DESTROY_SESSION:
		if (copy_from_user(&config, arg, sizeof(config)))
			return -EFAULT;
		if (cmd == MT6761_DESTROY_SESSION)
			return update_slot(sessions, &config, false);
		ret = update_slot(sessions, &config, true);
		/* As on stock, failed copy-back leaves a created slot intact. */
		if (copy_to_user(arg, &config, sizeof(config)))
			return -EFAULT;
		return ret;
	case MT6761_GET_SESSION_INFO:
		if (copy_from_user(&info, arg, sizeof(info)))
			return -EFAULT;
		ret = primary_info(sessions, &info);
		if (copy_to_user(arg, &info, sizeof(info)))
			return -EFAULT;
		return ret;
	default:
		return -ENOTTY;
	}
}
