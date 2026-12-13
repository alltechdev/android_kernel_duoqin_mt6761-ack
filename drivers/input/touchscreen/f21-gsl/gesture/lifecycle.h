/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026 alltechdev. Original stock-evidence reconstruction. */
#ifndef F21_GSL_GESTURE_LIFECYCLE_H
#define F21_GSL_GESTURE_LIFECYCLE_H
#include "recognition.h"
struct gsl_gesture_click {
	gsl_u32 times[4], points[4];
	gsl_u32 minimum_down, maximum_up;
};
/* This callback MUST be the core PointDistance, including configured resolution
 * correction. GestureDistance has different coordinate semantics. Serialized. */
typedef gsl_u32 (*gsl_gesture_point_distance)(gsl_u32, gsl_u32, void *);
void gsl_gesture_double_click(struct gsl_gesture_recognition *,
			      struct gsl_gesture_click *, gsl_s32 number,
			      gsl_s32 previous, gsl_u32 point,
			      gsl_u32 timestamp, gsl_u32 average,
			      gsl_gesture_point_distance distance,
			      void *context);
/* Exactly the gesture subset of gsl_id_reg_init; leaves model registration,
 * motion distances, buffers, multi_result and click history untouched. */
void gsl_gesture_register_reset(struct gsl_gesture_tracking *,
				struct gsl_gesture_recognition *);
/* Caller invokes ONLY on the new-format, normalized 512-word configuration.
 * Old-format or NULL DataInit retains prior gesture configuration. */
void gsl_gesture_configure(struct gsl_gesture_tracking *,
			   struct gsl_gesture_recognition *,
			   struct gsl_gesture_click *,
			   const gsl_u32 configuration[512]);
/* Successful DataInit clears these buffers separately from register reset. */
void gsl_gesture_clear_buffers(struct gsl_gesture_tracking *,
			       struct gsl_gesture_recognition *);
void gsl_gesture_external(struct gsl_gesture_recognition *,
			  const struct gsl_gesture_model *, gsl_s32 count);
/* Exact core ScreenResolution conversion is supplied by the existing source
 * core. This accessor converts the retained stroke IN PLACE on every call.
 * Caller must provide non-NULL output/converter and serialize all access.
 * Negative internal lengths are safely clamped0 (stock returns an unsafe
 * unsigned length); lengths>=256 clamp255 as stock does. */
typedef gsl_u32 (*gsl_gesture_screen_resolution)(gsl_u32, void *);
gsl_u32 gsl_gesture_buffer(struct gsl_gesture_tracking *, gsl_u32 **output,
			   gsl_gesture_screen_resolution convert,
			   void *context);
#endif
