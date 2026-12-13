/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026 alltechdev. Original stock-evidence reconstruction. */
#include "lifecycle.h"
static void clear_times(struct gsl_gesture_click *c)
{
	unsigned int i;
	for (i = 0; i < 4; ++i)
		c->times[i] = 0;
}
void gsl_gesture_double_click(struct gsl_gesture_recognition *r,
			      struct gsl_gesture_click *c, gsl_s32 number,
			      gsl_s32 previous, gsl_u32 point,
			      gsl_u32 timestamp, gsl_u32 average,
			      gsl_gesture_point_distance distance,
			      void *context)
{
	gsl_u32 width0, width1, width2, old0, old1, old2;
	r->double_click &= 0xffffff00U;
	if (number > 1 || (number == 1 && !point) || (point & 0x1000U)) {
		clear_times(c);
		return;
	}
	if (number && !previous) {
		c->times[3] = c->times[2];
		c->times[2] = c->times[1];
		c->times[1] = c->times[0];
		c->times[0] = timestamp;
		c->points[3] = c->points[1];
		c->points[2] = c->points[0];
		c->points[0] = point;
		c->points[1] = point;
	} else if (number && previous) {
		if (distance(c->points[1], point, context) >
		    distance(c->points[1], c->points[0], context))
			c->points[0] = point;
	} else if (!number && previous) {
		old0 = c->times[0];
		old1 = c->times[1];
		old2 = c->times[2];
		c->times[3] = old2;
		c->times[2] = old1;
		c->times[1] = old0;
		c->times[0] = timestamp;
		width0 = (timestamp - old0) & 65535U;
		width1 = (old0 - old1) & 65535U;
		width2 = (old1 - old2) & 65535U;
		if (width0 < average * c->minimum_down ||
		    width2 < average * c->minimum_down ||
		    width1 > average * c->maximum_up)
			return;
		if (distance(c->points[0], c->points[1], context) > 4096U ||
		    distance(c->points[2], c->points[3], context) > 4096U ||
		    distance(c->points[1], c->points[3], context) > 16384U)
			return;
		clear_times(c);
		r->double_click |= 1U;
	}
}
void gsl_gesture_register_reset(struct gsl_gesture_tracking *s,
				struct gsl_gesture_recognition *r)
{
	unsigned int i;
	s->previous_count = s->count;
	s->count = 0;
	s->deal = 0;
	if ((gsl_u32)s->distance_min >= 65U)
		s->distance_min = 2;
	r->cached = 0;
	r->double_click &= 0xffffff00U;
	for (i = 0; i < 5; ++i) {
		s->shrinking[i].count = 0;
		s->growing[i].count = 0;
	}
}
void gsl_gesture_configure(struct gsl_gesture_tracking *s,
			   struct gsl_gesture_recognition *r,
			   struct gsl_gesture_click *c,
			   const gsl_u32 configuration[512])
{
	gsl_u32 dimensions = configuration[0x1d2], click = configuration[0x1ce];
	s->distance_min =
		configuration[0x1c9] <= 64U ? (gsl_s32)configuration[0x1c9] : 0;
	r->threshold_default =
		configuration[0x1ca] ? (gsl_s32)configuration[0x1ca] : 4095;
	r->threshold_external = (gsl_s32)configuration[0x1cb];
	r->direction.x_scale =
		configuration[0x1cc] ? (gsl_s32)configuration[0x1cc] : 4;
	r->direction.y_scale =
		configuration[0x1cd] ? (gsl_s32)configuration[0x1cd] : 4;
	c->minimum_down = click ? click & 65535U : 2U;
	c->maximum_up = click ? click >> 16 : 30U;
	s->multi_coefficient = configuration[0x1cf];
	s->flags = configuration[0x1d0];
	r->minimum_width = dimensions ? dimensions & 65535U : 128U;
	r->minimum_height = dimensions ? dimensions >> 16 : 192U;
	r->minimum_aspect = configuration[0x1d3];
}
void gsl_gesture_clear_buffers(struct gsl_gesture_tracking *s,
			       struct gsl_gesture_recognition *r)
{
	unsigned int i;
	for (i = 0; i < 256; ++i)
		s->points[i] = 0;
	for (i = 0; i < 32; ++i)
		r->standard[i] = 0;
}
void gsl_gesture_external(struct gsl_gesture_recognition *r,
			  const struct gsl_gesture_model *models, gsl_s32 count)
{
	r->external = models;
	r->external_count = count;
}

gsl_u32 gsl_gesture_buffer(struct gsl_gesture_tracking *s, gsl_u32 **output,
			   gsl_gesture_screen_resolution convert, void *context)
{
	gsl_u32 i;
	if (s->previous_count >= 256)
		s->previous_count = 255;
	if (s->previous_count < 0)
		s->previous_count = 0;
	for (i = 0; i < (gsl_u32)s->previous_count; ++i)
		s->points[i] = convert(s->points[i], context);
	*output = s->points;
	return (gsl_u32)s->previous_count;
}
