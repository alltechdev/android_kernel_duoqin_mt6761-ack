/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026 alltechdev. */
#ifndef F21_GSL_GESTURE_DIRECTION_H
#define F21_GSL_GESTURE_DIRECTION_H
#include "tracking.h"
struct gsl_gesture_direction {
	gsl_s32 x_scale, y_scale;
};
/* Preserves stock in-place XY conversion, trimming and derived-contact codes.
 * Invalid count outside0..256 is rejected safely; no invalid stock read. */
gsl_u32 gsl_gesture_lrud(struct gsl_gesture_tracking *,
			 const struct gsl_gesture_direction *);
#endif
