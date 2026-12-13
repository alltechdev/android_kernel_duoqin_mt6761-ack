/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026 alltechdev. Original stock-evidence reconstruction. */
#ifndef F21_GSL_GESTURE_TRACKING_H
#define F21_GSL_GESTURE_TRACKING_H
#ifdef __KERNEL__
#include <linux/types.h>
typedef u32 gsl_u32;
typedef s32 gsl_s32;
#else
#include <stdint.h>
typedef uint32_t gsl_u32;
typedef int32_t gsl_s32;
#endif
#define GSL_GESTURE_POINTS 256
struct gsl_gesture_motion {
	gsl_s32 previous;
	gsl_s32 count;
};
struct gsl_gesture_tracking {
	gsl_s32 count, previous_count, deal, distance_min;
	gsl_u32 flags, multi_coefficient, multi_result;
	gsl_u32 drive_count, sense_count;
	struct gsl_gesture_motion shrinking[5], growing[5];
	gsl_u32 points[GSL_GESTURE_POINTS];
};
/* Caller serializes this state with frame initialization/processing/accessors. */
gsl_u32 gsl_gesture_distance(gsl_u32 a, gsl_u32 b, int square_root);
/* Negative count is invalid; rejected safely instead of stock's invalid index. */
void gsl_gesture_push(struct gsl_gesture_tracking *, gsl_u32 point);
/* Tracks stock one/two-contact strokes and multi-contact motion; no recognizer
 * or template substitute is hidden here. Recognition remains a separate unit.
 * The stock caller ignores its internal GestureMain return register. */
void gsl_gesture_track(struct gsl_gesture_tracking *,
		       const gsl_u32 coordinates[10], gsl_u32 reported_count);
#endif
