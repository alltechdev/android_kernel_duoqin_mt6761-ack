// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026 alltechdev. Original stock ARM64 reconstruction. */
#include "direction.h"

static gsl_s32 wrap_add(gsl_s32 a, gsl_s32 b)
{
	return (gsl_s32)((gsl_u32)a + (gsl_u32)b);
}

static gsl_s32 arm_div(gsl_s32 value, gsl_s32 divisor)
{
	if (!divisor)
		return 0;
	if ((gsl_u32)value == 0x80000000U && divisor == -1)
		return value;
	return value / divisor;
}

static gsl_u32 logical_div100(gsl_s32 value)
{
	/* Two stock gates use logical rather than arithmetic shift of SMULL. */
#ifdef __KERNEL__
	s64 product = (s64)value * 0x51eb851f;
	return (gsl_u32)((u64)product >> 37) + (gsl_u32)((u64)product >> 63);
#else
	int64_t product = (int64_t)value * 0x51eb851f;
	return (gsl_u32)((uint64_t)product >> 37) +
	       (gsl_u32)((uint64_t)product >> 63);
#endif
}

static gsl_s32 magnitude(gsl_s32 value)
{
	return value < 0 ? (gsl_s32)(0U - (gsl_u32)value) : value;
}

gsl_u32 gsl_gesture_lrud(struct gsl_gesture_tracking *state,
			 const struct gsl_gesture_direction *config)
{
	gsl_s32 count = state->count, trim, end, x_scale, y_scale, x_limit,
		y_limit;
	gsl_s32 x_min, x_max, y_min, y_max, middle_x, middle_y, previous_x,
		previous_y;
	gsl_u32 mask = 0, code = 0, i, markers = 0;

	if (state->deal & 1) {
		state->deal &= ~1;
		for (i = 0; i < (gsl_u32)(count < 0   ? 0 :
					  count > 256 ? 256 :
							count);
		     i++) {
			gsl_u32 point = state->points[i];
			gsl_u32 rotated = (point >> 16) | (point << 16);

			state->points[i] =
				(rotated & 0x0fffffffU) + (point & 0x2000U);
		}
	}
	if (!(state->deal & 4))
		return 0;
	state->deal &= ~4;
	if (count < 1 || count > 256)
		return 0;
	trim = count / 8;
	end = count - 1 - 2 * trim;
	x_scale =
		config->x_scale > 100 ? config->x_scale % 100 : config->x_scale;
	y_scale =
		config->y_scale > 100 ? config->y_scale % 100 : config->y_scale;
	x_min = x_max = previous_x = state->points[trim] >> 16;
	y_min = y_max = previous_y = state->points[trim] & 0xfffU;
	middle_x = (previous_x + (state->points[end] >> 16)) / 2;
	middle_y = (previous_y + (state->points[end] & 0xfffU)) / 2;
	x_limit = arm_div((gsl_s32)(state->sense_count << 6), x_scale);
	y_limit = arm_div((gsl_s32)(state->drive_count << 6), y_scale);
	for (i = trim + 1; (gsl_s32)i <= end; i++) {
		gsl_s32 x = state->points[i] >> 16;
		gsl_s32 y = state->points[i] & 0xfffU;
		gsl_s32 dx = x - previous_x, dy = y - previous_y;

		mask |= magnitude(x - middle_x) < x_limit ? 1U : 2U;
		mask |= magnitude(y - middle_y) < y_limit ? 0x10U : 0x20U;
		if (dx > 5)
			mask |= 0x100U;
		else if (dx < -5)
			mask |= 0x200U;
		if (dy > 5)
			mask |= 0x1000U;
		else if (dy < -5)
			mask |= 0x2000U;
		if (x < x_min)
			x_min = x;
		if (x > x_max)
			x_max = x;
		if (y < y_min)
			y_min = y;
		if (y > y_max)
			y_max = y;
		previous_x = x;
		previous_y = y;
	}
	if (mask == 0x2031 || mask == 0x2131 || mask == 0x2231 ||
	    mask == 0x2331) {
		if ((gsl_u32)wrap_add(config->y_scale, 99) >= 199U &&
		    x_max - x_min >=
			    (gsl_s32)(logical_div100(config->y_scale) << 6))
			return 0;
		code = 0xa1fc;
	} else if (mask == 0x1031 || mask == 0x1131 || mask == 0x1231 ||
		   mask == 0x1331) {
		if ((gsl_u32)wrap_add(config->y_scale, 99) >= 199U &&
		    x_max - x_min >=
			    (gsl_s32)((gsl_u32)arm_div(config->y_scale, 100)
				      << 6))
			return 0;
		code = 0xa1fd;
	} else if (mask == 0x213 || mask == 0x1213 || mask == 0x2213) {
		if ((gsl_u32)wrap_add(config->x_scale, 99) >= 199U &&
		    y_max - y_min >=
			    (gsl_s32)(logical_div100(config->x_scale) << 6))
			return 0;
		code = 0xa1fb;
	} else if (mask == 0x113 || mask == 0x1113 || mask == 0x2113 ||
		   mask == 0x3113) {
		if ((gsl_u32)wrap_add(config->x_scale, 99) >= 199U &&
		    y_max - y_min >=
			    (gsl_s32)((gsl_u32)arm_div(config->x_scale, 100)
				      << 6))
			return 0;
		code = 0xa1fa;
	} else {
		return 0;
	}
	for (i = 0; i < (gsl_u32)count; i++)
		markers += (state->points[i] >> 13) & 1U;
	if (markers > 3 && markers >= (gsl_u32)(count / 2))
		code -= 4;
	return code;
}
