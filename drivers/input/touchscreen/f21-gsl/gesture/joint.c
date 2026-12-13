/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026 alltechdev. Original stock20150706 reconstruction. */
#include "joint.h"
static void joint_reset(struct gsl_gesture_tracking *s)
{
	unsigned int i;
	s->previous_count = s->count;
	s->count = 0;
	s->deal = 0;
	if ((gsl_u32)s->distance_min >= 65U)
		s->distance_min = 2;
	for (i = 0; i < 5; i++) {
		s->shrinking[i].count = 0;
		s->growing[i].count = 0;
	}
}
int gsl_gesture_joint(struct gsl_gesture_tracking *s,
		      struct gsl_gesture_recognition *r,
		      struct gsl_gesture_joint_core *core,
		      gsl_gesture_iic_read reader)
{
	gsl_u32 buffer[128] = { 0 }, length, i, marker = 0, *filtered, point;
	if ((*core->number & 0xff008000U) != 0x5b008000U || !reader)
		return 0;
	length = core->raw_points[1];
	if (length > 128U)
		length = 128U;
	reader(buffer, core->raw_points[0], length);
	if (length < 8U) {
		r->cached = 0x7fffffff;
		return 1;
	}
	for (i = 0; i < 10; i++)
		core->raw_points[i] = 0;
	joint_reset(s);
	for (i = 0; i < length + 5U; i++) {
		if (i < length) {
			point = buffer[i];
			*core->number = 1;
			core->raw_points[0] = point;
			if (!point || (point & 0xe0009000U)) {
				joint_reset(s);
				break;
			}
			marker = point & 0x2000U;
			*core->state |= 0x20000000U;
			point &= (*core->state & 0x800000U) ? 0xffff5fffU :
							      0x0fff5fffU;
		} else {
			point = 0;
			*core->number = 0;
			*core->state &= 0xdfffffffU;
		}
		core->raw_points[0] = point;
		filtered = core->filter(core->context);
		filtered[0] += marker;
		if (i < length + 2U)
			gsl_gesture_track(s, filtered, *core->number);
	}
	*core->number = 0;
	for (i = 0; i < 10; i++)
		core->raw_points[i] = 0;
	return 1;
}
