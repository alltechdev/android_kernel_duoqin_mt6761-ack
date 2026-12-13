// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026 alltechdev. Original reconstruction from pinned stock
 * ARM64 GestureMain, GesturePush and GestureDistance instruction semantics.
 * Fixed-width wrapping below is intentional; no signed-overflow/shift UB. */
#include "tracking.h"

static gsl_s32 add(gsl_s32 a, gsl_s32 b)
{
	return (gsl_s32)((gsl_u32)a + (gsl_u32)b);
}

gsl_u32 gsl_gesture_distance(gsl_u32 a, gsl_u32 b, int square_root)
{
	gsl_u32 x = (a >> 16) - (b >> 16);
	gsl_u32 y = (a & 0xfffU) - (b & 0xfffU);
	gsl_u32 squared = x * x + y * y;
	gsl_u32 root = 0;
	int bit;

	if (!square_root)
		return squared;
	/* Stock uses signed comparisons and a 15-bit bounded integer root. */
	for (bit = 14; bit >= 0; bit--) {
		gsl_u32 candidate = root | (1U << bit);

		if ((gsl_s32)(candidate * candidate) <= (gsl_s32)squared)
			root = candidate;
	}
	return root;
}

void gsl_gesture_push(struct gsl_gesture_tracking *state, gsl_u32 raw)
{
	gsl_u32 point = raw & 0xffff2fffU;

	if (state->count < 0 || state->count >= GSL_GESTURE_POINTS)
		return;
	if (state->flags & 2U) {
		gsl_u32 x = (state->drive_count << 6) - (raw >> 16);

		point = ((raw & 0x2fffU) | (x << 16)) + (raw & 0x2000U);
	}
	if (state->flags & 4U) {
		gsl_u32 y = (state->sense_count << 6) - point;

		point = ((point & 0xffff0000U) | (y & 0xffffU)) +
			(point & 0x2000U);
	}
	if (state->flags & 8U)
		point = (point & 0x2000U) | ((point >> 16) & 0xfffU) |
			((point & 0xfffU) << 16);
	if (state->count && (gsl_s32)gsl_gesture_distance(
				    point, state->points[state->count - 1],
				    1) <= state->distance_min)
		return;
	state->points[state->count++] = point;
}

static void clear_motion(struct gsl_gesture_tracking *state)
{
	unsigned int i;

	for (i = 0; i < 5; i++) {
		state->shrinking[i].count = 0;
		state->growing[i].count = 0;
	}
}

void gsl_gesture_track(struct gsl_gesture_tracking *state,
		       const gsl_u32 coordinates[10], gsl_u32 reported_count)
{
	gsl_u32 x = 0, y = 0, active = 0, i, point;
	gsl_u32 threshold, change, tolerance, packed = state->multi_coefficient;
	gsl_u32 result;

	state->deal = 0;
	if (!coordinates || !state->distance_min)
		return;
	threshold = packed ? packed & 255U : 5U;
	change = packed ? (packed >> 8) & 255U : 8U;
	tolerance = packed ? (packed >> 16) & 255U : 16U;
	for (i = 0; i < 10; i++) {
		if (!coordinates[i])
			continue;
		active++;
		x += coordinates[i] >> 16;
		y += coordinates[i] & 0xfffU;
	}
	if (active >= 2 && active <= 5) {
		gsl_s32 sum = 0, mean;
		struct gsl_gesture_motion *shrinking =
			&state->shrinking[active - 1];
		struct gsl_gesture_motion *growing =
			&state->growing[active - 1];

		point = ((x / active) << 16) |
			(((y & 0xffffU) / active) & 0xfffU);
		for (i = 0; i < 10; i++)
			if (coordinates[i])
				sum = add(sum,
					  (gsl_s32)gsl_gesture_distance(
						  coordinates[i], point, 1));
		mean = sum / (gsl_s32)active;
		if (!shrinking->count) {
			shrinking->count = 1;
			shrinking->previous = mean;
		} else if (shrinking->count > 0) {
			if (mean > add(shrinking->previous, tolerance))
				shrinking->count = -1;
			else if (add(mean, change) < shrinking->previous) {
				shrinking->count = add(shrinking->count, 1);
				shrinking->previous = mean;
			}
		}
		if (!growing->count) {
			growing->count = 1;
			growing->previous = mean;
		} else if (growing->count > 0) {
			if (add(mean, tolerance) < growing->previous)
				growing->count = -1;
			else if (mean > add(growing->previous, change)) {
				growing->count = add(growing->count, 1);
				growing->previous = mean;
			}
		}
	} else if (!active) {
		gsl_s32 a = state->shrinking[3].count,
			b = state->shrinking[4].count;
		gsl_s32 c = state->growing[3].count,
			d = state->growing[4].count;

		result = (add(a, b) >= (gsl_s32)threshold && (a | b) >= 0) ?
				 0xbacfU :
				 0;
		if (add(c, d) >= (gsl_s32)threshold && (c | d) >= 0)
			result |= 0xb7d6U;
		clear_motion(state);
		state->multi_result =
			result == 0xbacfU || result == 0xb7d6U ? result : 0;
		if (state->multi_result) {
			state->deal = 2;
			return;
		}
	}
	state->multi_result = 0;
	if (!reported_count) {
		if (!state->count)
			return;
		if (state->count > 8) {
			state->deal = 0x7fffffff;
			return;
		}
		state->previous_count = state->count;
		state->count = 0;
		if ((gsl_u32)state->distance_min >= 65)
			state->distance_min = 2;
		clear_motion(state);
		return;
	}
	if (state->count < 0)
		return;
	if (reported_count == 1 && coordinates[0]) {
		gsl_gesture_push(state, coordinates[0]);
		return;
	}
	if (reported_count == 2 && coordinates[0] && coordinates[1]) {
		/* Deliberately preserve stock's packed-u32 average and marker. */
		point = ((coordinates[0] & 0xffff0fffU) +
			 (coordinates[1] & 0xffff0fffU)) >>
			1;
	} else if (reported_count == 1 && coordinates[1]) {
		point = coordinates[1];
	} else {
		state->count = -1;
		return;
	}
	gsl_gesture_push(state, (point & 0xffff0fffU) | 0x2000U);
}
