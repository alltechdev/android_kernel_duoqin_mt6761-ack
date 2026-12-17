/* SPDX-License-Identifier: GPL-2.0-only */
/* Optional F21 double tap. Times are milliseconds on CLOCK_BOOTTIME. */
#ifndef F21_GSL_TAPS_H
#define F21_GSL_TAPS_H

enum f21_tap_action { F21_TAP_IDLE, F21_TAP_HOLD, F21_TAP_WAKE };

struct f21_taps {
	u64 quiet_until, down_at, up_at;
	int x, y;
	bool down, blocked, first;
};

static inline void f21_taps_arm(struct f21_taps *s, u64 now)
{
	/* Never count a finger still on the screen during panel shutdown. */
	*s = (struct f21_taps) { .quiet_until = now + 250 };
}

static inline enum f21_tap_action
f21_taps_sample(struct f21_taps *s, u64 now, unsigned int count, int x, int y)
{
	int dx, dy, radius;

	if (s->blocked || now < s->quiet_until || count > 1)
		goto reject;
	if (!count) {
		if (!s->down)
			return F21_TAP_IDLE;
		if (now - s->down_at < 25 || now - s->down_at > 190)
			goto reject;
		s->down = false;
		s->up_at = now;
		if (!s->first) {
			s->first = true;
			return F21_TAP_IDLE;
		}
		/* Allow a later attempt if the proximity check vetoed wake. */
		s->first = false;
		s->quiet_until = now + 1500;
		return F21_TAP_WAKE;
	}
	/* Use calibrated display coordinates. Reject bezel and palm noise. */
	if (x < 12 || y < 12 || x > 468 || y > 628)
		goto reject;
	if (s->first && !s->down) {
		if (now - s->up_at < 40)
			goto reject;
		if (now - s->up_at > 330)
			s->first = false;
	}
	if (s->down || s->first) {
		radius = s->down ? 24 : 56;
		dx = x - s->x;
		dy = y - s->y;
		if (dx * dx + dy * dy > radius * radius)
			goto reject;
	}
	if (s->down) {
		if (now - s->down_at > 190)
			goto reject;
		return F21_TAP_IDLE;
	}
	s->x = x;
	s->y = y;
	s->down_at = now;
	s->down = true;
	return s->first ? F21_TAP_IDLE : F21_TAP_HOLD;

reject:
	s->first = false;
	s->down = false;
	s->blocked = count != 0;
	return F21_TAP_IDLE;
}
#endif
