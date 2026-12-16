/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * F21 camera power timings from MediaTek's MT6761 imgsensor_cfg_table.c
 * and imgsensor_hw.c (Copyright 2019 MediaTek Inc.), F21 4.19 tree.
 * Sensor IDs follow sp5508mipiraw and ov02b10ofilm_mipiraw.
 */
#ifndef F21_SENSOR_H
#define F21_SENSOR_H

#ifdef __KERNEL__
#include <linux/array_size.h>
#include <linux/errno.h>
#include <linux/types.h>
#endif

enum f21_control {
	F21_IO, F21_ANALOG, F21_CORE, F21_PDN, F21_MCLK, F21_RESET,
};

struct f21_step {
	enum f21_control control;
	unsigned int delay_ms;
};

struct f21_sensor {
	int id;
	struct f21_step steps[6];
};

/* The caller holds both sensors in reset with PDN low before applying IO. */
static const struct f21_sensor f21_rear = {
	.id = 0x5508,
	.steps = {
		{ F21_IO, 2 }, { F21_ANALOG, 7 }, { F21_CORE, 6 },
		{ F21_PDN, 0 }, { F21_MCLK, 6 }, { F21_RESET, 15 },
	},
};

static const struct f21_sensor f21_front = {
	.id = 0x002b,
	.steps = {
		{ F21_IO, 0 }, { F21_CORE, 2 }, { F21_ANALOG, 7 },
		{ F21_PDN, 6 }, { F21_MCLK, 0 }, { F21_RESET, 12 },
	},
};

struct f21_sensor_ops {
	int (*set)(void *ctx, enum f21_control control, bool enable);
	void (*wait_ms)(unsigned int delay);
	int (*read_id)(void *ctx);
};

/* Release exactly the acquired prefix, including all reverse delays. */
static inline int f21_release_steps(const struct f21_sensor *sensor,
				    const struct f21_sensor_ops *ops, void *ctx,
				    unsigned int done)
{
	int cleanup = 0;

	while (done) {
		const struct f21_step *step = &sensor->steps[--done];
		int err;

		if (step->delay_ms)
			ops->wait_ms(step->delay_ms);
		err = ops->set(ctx, step->control, false);
		if (err && !cleanup)
			cleanup = err;
	}
	return cleanup;
}

/*
 * Caller serializes both ports because their supplies are shared. A failed
 * enable must leave that step inactive. Preserve cleanup failure separately
 * so even a mismatched ID cannot trigger another probe on uncertain rails.
 */
static inline int f21_sequence(const struct f21_sensor *sensor,
			       const struct f21_sensor_ops *ops, void *ctx,
			       int *cleanup, bool retain)
{
	const struct f21_step *step;
	unsigned int done = 0;
	int ret;

	*cleanup = 0;
	while (done < ARRAY_SIZE(sensor->steps)) {
		step = &sensor->steps[done];
		ret = ops->set(ctx, step->control, true);
		if (ret)
			goto unwind;
		done++;
		if (step->delay_ms)
			ops->wait_ms(step->delay_ms);
	}

	ops->wait_ms(5);
	ret = ops->read_id(ctx);
	if (ret >= 0)
		ret = ret == sensor->id ? 0 : -ENODEV;

	if (!ret && retain)
		return 0;
unwind:
	*cleanup = f21_release_steps(sensor, ops, ctx, done);
	return ret ?: *cleanup;
}

static inline int f21_identify(const struct f21_sensor *sensor,
			       const struct f21_sensor_ops *ops, void *ctx,
			       int *cleanup)
{
	return f21_sequence(sensor, ops, ctx, cleanup, false);
}
#endif
