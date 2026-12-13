/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026 alltechdev. */
#ifndef F21_GSL_GESTURE_RECOGNITION_H
#define F21_GSL_GESTURE_RECOGNITION_H
#include "direction.h"
struct gsl_gesture_model {
	gsl_s32 coefficient;
	gsl_u32 output;
	gsl_u32 coordinates[16];
};
struct gsl_gesture_recognition {
	struct gsl_gesture_direction direction;
	gsl_s32 threshold_default, threshold_external;
	gsl_u32 minimum_width, minimum_height, minimum_aspect;
	gsl_s32 cached;
	gsl_u32 double_click;
	gsl_u32 standard[32];
	/* Caller owns immutable model storage through serialized recognition. */
	const struct gsl_gesture_model *external;
	gsl_s32 external_count;
};
/* Real recognizer; default model completeness/provenance is a separate gate.
 * Stock has79 defaults. Missing37 records are deliberately not embedded here.
 * State count must be0..256; invalid states are safely reset without indexing.
 * Empty/default and external models are treated by stock threshold semantics. */
gsl_u32 gsl_gesture_obtain(struct gsl_gesture_tracking *,
			   struct gsl_gesture_recognition *,
			   const struct gsl_gesture_model *defaults,
			   gsl_u32 default_count);
#endif
