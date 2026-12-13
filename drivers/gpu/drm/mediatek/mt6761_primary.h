/* SPDX-License-Identifier: GPL-2.0 */
#ifndef MT6761_PRIMARY_H
#define MT6761_PRIMARY_H

#include <linux/math64.h>
#include "mt6761_session.h"

/* The progressive F21 mode is 58.50 Hz. Preserve the fractional part. */
static inline u32 mt6761_primary_centihz(u32 clock_khz, u16 htotal, u16 vtotal)
{
	u32 pixels = (u32)htotal * vtotal;

	if (!pixels)
		return 0;
	return div_u64((u64)clock_khz * 100000 + pixels / 2, pixels);
}

/* Owned by the CRTC. Keep the session table across modesets. */
struct mt6761_primary {
	struct mt6761_sessions sessions;
	struct mt6761_frame_rate rate;
	struct mutex lock;
	struct mt6761_primary_state mode;
	bool active;
};

static inline int mt6761_primary_snapshot(void *owner,
					   struct mt6761_primary_state *state)
{
	struct mt6761_primary *display = owner;
	int ret = -EHOSTDOWN;

	mutex_lock(&display->lock);
	if (display->active) {
		*state = display->mode;
		mt6761_frame_rate_read(&display->rate, state);
		ret = 0;
	}
	mutex_unlock(&display->lock);
	return ret;
}

static inline void mt6761_primary_init(struct mt6761_primary *display)
{
	mutex_init(&display->lock);
	display->active = false;
	mt6761_frame_rate_init(&display->rate);
	mt6761_sessions_init(&display->sessions, display, mt6761_primary_snapshot);
}

static inline void mt6761_primary_mode(struct mt6761_primary *display,
				       const struct mt6761_primary_state *mode)
{
	mutex_lock(&display->lock);
	if (mode)
		display->mode = *mode;
	display->active = !!mode;
	mutex_unlock(&display->lock);
}

/* The caller serializes timestamp acquisition with the CRTC hardware lock. */
static inline void mt6761_primary_input(struct mt6761_primary *display, u64 now_ns)
{
	mutex_lock(&display->lock);
	if (display->active)
		mt6761_frame_rate_submit(&display->rate, now_ns);
	mutex_unlock(&display->lock);
}

#endif
