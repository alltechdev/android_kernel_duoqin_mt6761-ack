/* SPDX-License-Identifier: GPL-2.0-only */
/* F21 GSL3680 protocol and type A input reporting. Copyright 2026 alltechdev. */
#ifndef F21_GSL_FRAME_H
#define F21_GSL_FRAME_H

#include <linux/errno.h>
#include <linux/input-event-codes.h>
#include <linux/types.h>

#define F21_GSL_POINTS 10
#define F21_GSL_ADDR 0x40

/* The controller status occupies the full last word at algorithm entry. */
struct gsl_touch_info {
	int x[F21_GSL_POINTS];
	int y[F21_GSL_POINTS];
	int id[F21_GSL_POINTS];
	int finger_num;
};

struct f21_gsl_history {
	u32 samples[F21_GSL_POINTS];
	u16 x[F21_GSL_POINTS], y[F21_GSL_POINTS];
};

/* Read returns the byte count, write returns zero. Both propagate errno. */
struct f21_gsl_io {
	void *ctx;
	int (*read)(void *ctx, u8 reg, u8 len, u8 *out);
	int (*write)(void *ctx, u8 reg, u8 len, const u8 *data);
	void (*event)(void *ctx, unsigned int type, unsigned int code, int value);
};

static inline int f21_gsl_read_frame(const struct f21_gsl_io *io,
				     struct gsl_touch_info *frame)
{
	u8 packet[4 + F21_GSL_POINTS * 4];
	struct gsl_touch_info decoded = { };
	unsigned int n, i;
	int ret;

	ret = io->read(io->ctx, 0x80, 4, packet);
	if (ret != 4)
		return ret < 0 ? ret : -EIO;

	n = packet[0] < F21_GSL_POINTS ? packet[0] : F21_GSL_POINTS;
	for (i = 0; i < n; i += 2) {
		ret = io->read(io->ctx, 0x84 + i * 4, 8, packet + 4 + i * 4);
		if (ret != 8)
			return ret < 0 ? ret : -EIO;
	}
	for (i = 0; i < n; i++) {
		const u8 *p = packet + 4 + i * 4;

		decoded.y[i] = p[0] | (p[1] << 8);
		decoded.x[i] = p[2] | ((p[3] & 0x0f) << 8);
		decoded.id[i] = p[3] >> 4;
	}
	decoded.finger_num = packet[0] | (packet[1] << 8) |
		(packet[2] << 16) | ((u32)packet[3] << 24);
	*frame = decoded;
	return 0;
}

static inline int f21_gsl_apply_mask(const struct f21_gsl_io *io, u32 mask)
{
	const u8 page[] = { 10, 0, 0, 0 };
	const u8 value[] = { mask, mask >> 8, mask >> 16, mask >> 24 };
	int ret;

	/* Stock tests the algorithm result as a signed 32-bit integer. */
	if ((s32)mask <= 0)
		return 0;
	ret = io->write(io->ctx, 0xf0, sizeof(page), page);
	if (!ret)
		ret = io->write(io->ctx, 0x08, sizeof(value), value);
	return ret > 0 ? -EIO : ret;
}

static inline void f21_gsl_emit(const struct f21_gsl_io *io,
				struct f21_gsl_history *h,
				const struct gsl_touch_info *frame)
{
	unsigned int i, present = 0;
	u8 count = frame->finger_num;

	for (i = 0; i < count && i < F21_GSL_POINTS; i++) {
		u8 id = frame->id[i];
		u16 x = frame->x[i], y = frame->y[i];
		unsigned int index, dx, dy;

		if (!id || id > F21_GSL_POINTS)
			continue;
		index = id - 1;
		present |= 1U << index;
		if (h->samples[index]++) {
			x = (x + h->x[index]) / 2;
			y = (y + h->y[index]) / 2;
			dx = x > h->x[index] ? x - h->x[index] : h->x[index] - x;
			dy = y > h->y[index] ? y - h->y[index] : h->y[index] - y;
			/* Small motion on the other axis accompanies a long step. */
			if (dx < 4 && (dy < 4 || dx < 2))
				x = h->x[index];
			if (dy < 4 && (dx < 4 || dy < 2))
				y = h->y[index];
		}
		h->x[index] = x;
		h->y[index] = y;
		io->event(io->ctx, EV_KEY, BTN_TOUCH, 1);
		io->event(io->ctx, EV_ABS, ABS_MT_TOUCH_MAJOR, 1);
		io->event(io->ctx, EV_ABS, ABS_MT_POSITION_X, x);
		io->event(io->ctx, EV_ABS, ABS_MT_POSITION_Y, y);
		io->event(io->ctx, EV_ABS, ABS_MT_TRACKING_ID, id);
		io->event(io->ctx, EV_SYN, SYN_MT_REPORT, 0);
	}
	for (i = 0; i < F21_GSL_POINTS; i++)
		if (!(present & (1U << i)))
			h->samples[i] = 0;
	if (!count) {
		io->event(io->ctx, EV_KEY, BTN_TOUCH, 0);
		io->event(io->ctx, EV_SYN, SYN_MT_REPORT, 0);
	}
	io->event(io->ctx, EV_SYN, SYN_REPORT, 0);
}

#endif
