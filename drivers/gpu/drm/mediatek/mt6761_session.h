/* SPDX-License-Identifier: GPL-2.0 */
#ifndef MT6761_SESSION_H
#define MT6761_SESSION_H

#include <linux/mutex.h>
#include "mt6761_session_uapi.h"

/* Coherent sample from the display owner, in legacy panel units. */
struct mt6761_primary_state {
	u32 layers;
	bool dal_enabled;
	u32 width, height;
	u32 refresh_centihz;
	u32 width_mm, height_mm;
	u32 width_um, height_um;
	u32 density;
	u32 update_hz;
	bool stable;
};

/* Stock extended FPS counts primary input submissions, including the
 * one that closes the interval. Sampling does not advance the counter.
 */
struct mt6761_frame_rate {
	struct mutex lock;
	u64 last_ns;
	u64 pending;
	u32 interval_us;
	u32 frequency;
	u32 hz;
	bool stable;
};

void mt6761_frame_rate_init(struct mt6761_frame_rate *rate);
int mt6761_frame_rate_interval(struct mt6761_frame_rate *rate, u32 ms);
void mt6761_frame_rate_submit(struct mt6761_frame_rate *rate, u64 now_ns);
void mt6761_frame_rate_read(struct mt6761_frame_rate *rate,
			    struct mt6761_primary_state *state);

/* One per display manager, shared by all opens. */
struct mt6761_sessions {
	struct mutex lock;
	u32 slots[5];
	int (*snapshot)(void *owner, struct mt6761_primary_state *state);
	void *owner;
};

void mt6761_sessions_init(struct mt6761_sessions *sessions, void *owner,
			   int (*snapshot)(void *, struct mt6761_primary_state *));
int mt6761_session_ioctl(struct mt6761_sessions *sessions, unsigned int cmd,
			  void __user *arg);

#endif
