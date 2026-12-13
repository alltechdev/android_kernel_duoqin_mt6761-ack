/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef F21_GSL_POINT_ID_H
#define F21_GSL_POINT_ID_H
#include "gesture/joint.h"
struct gsl_touch_info;
unsigned int gsl_mask_tiaoping(void);
unsigned int gsl_version_id(void);
void gsl_alg_id_main(struct gsl_touch_info *cinfo);
void gsl_DataInit(unsigned int *config);
int gsl_PressMove(void);
void gsl_ReportPressure(unsigned int *pressure);
int gsl_TouchNear(void);

/* Serialized with gsl_DataInit and gsl_alg_id_main by the caller. The
 * caller retains the reader, model storage and returned buffer lifetime.
 */
void gsl_FunIICRead(gsl_gesture_iic_read reader);
void gsl_GestureExtern(const struct gsl_gesture_model *models, int count);
void gsl_GestureExternInt(const unsigned int *models, int count);
unsigned int gsl_GestureBuffer(unsigned int **output);
/* Board-supplied default models are required. Never silently truncate. */
unsigned int f21_gsl_recognize(const struct gsl_gesture_model models[79]);
#endif
