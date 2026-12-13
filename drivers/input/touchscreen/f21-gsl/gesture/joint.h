/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026 alltechdev. Original stock-evidence reconstruction. */
#ifndef F21_GSL_GESTURE_JOINT_H
#define F21_GSL_GESTURE_JOINT_H
#include "lifecycle.h"
/* Actual stock BLR ABI: X0 buffer, W1 controller word address, W2 words.
 * The legacy callback must initialize all requested words synchronously. Its
 * unsigned return is ignored by stock. Our local buffer is zero-initialized
 * to avoid stock uninitialized-stack use after short/error reads. */
typedef gsl_u32 (*gsl_gesture_iic_read)(gsl_u32 *, gsl_u32, gsl_u32);
struct gsl_gesture_joint_core {
	gsl_u32 *number, *raw_points, *state;
	/* Real source core pipeline, in order: CoordinateCorrect, PointEdge,
  * PointPointer, PointPredict, PointId, PointNewId, PointOrder, PointStretch,
  * PointFilter, GetPointNum(pr[0]). Returns writable packed pr[0]10 words;
  * updates *number. No delays/reports, normal GetFlag or extra PointCoor. */
	gsl_u32 *(*filter)(void *context);
	void *context;
};
/* Returns1 only for handled joint packet; caller then clears all124-byte
 * output touch-info fields and returns before the normal frame path. */
int gsl_gesture_joint(struct gsl_gesture_tracking *,
		      struct gsl_gesture_recognition *,
		      struct gsl_gesture_joint_core *,
		      gsl_gesture_iic_read reader);
#endif
