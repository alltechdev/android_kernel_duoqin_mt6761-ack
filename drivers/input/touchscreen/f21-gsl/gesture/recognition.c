// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026 alltechdev. Original reconstruction of stock20150706
 * gsl_obtain_gesture. No firmware, calibration or private template bytes. */
#include "recognition.h"
#define NO_MATCH 0x7fffffffU

static gsl_s32 add32(gsl_s32 a, gsl_s32 b)
{
	return (gsl_s32)((gsl_u32)a + (gsl_u32)b);
}

static gsl_s32 multiply32(gsl_s32 a, gsl_s32 b)
{
	return (gsl_s32)((gsl_u32)a * (gsl_u32)b);
}

static gsl_s32 divide32(gsl_s32 a, gsl_s32 b)
{
	if (!b)
		return 0;
	if ((gsl_u32)a == 0x80000000U && b == -1)
		return a;
	return a / b;
}

static void swap_points(struct gsl_gesture_tracking *track)
{
	gsl_u32 i;

	track->deal &= ~1;
	if (track->count < 1)
		return;
	for (i = 0; i < (gsl_u32)track->count && i < 256; i++) {
		gsl_u32 value = track->points[i];

		track->points[i] =
			(((value >> 16) | (value << 16)) & 0x0fffffffU) +
			(value & 0x2000U);
	}
}

static gsl_u32 finish(struct gsl_gesture_tracking *track,
		      struct gsl_gesture_recognition *recognition,
		      gsl_u32 result)
{
	gsl_u32 i;

	track->previous_count = track->count;
	track->count = 0;
	track->deal = 0;
	if ((gsl_u32)track->distance_min >= 65)
		track->distance_min = 2;
	for (i = 0; i < 5; i++) {
		track->shrinking[i].count = 0;
		track->growing[i].count = 0;
	}
	recognition->cached = 0;
	return result;
}

static int stretch(struct gsl_gesture_tracking *track,
		   const struct gsl_gesture_recognition *recognition)
{
	gsl_u32 i, x_max = 0, y_max = 0, x_min = 65535, y_min = 65535,
		   markers = 0;
	gsl_u32 width, height;

	if (track->count < 1 || track->count >= 256)
		return 0;
	for (i = 0; i < (gsl_u32)track->count; i++) {
		gsl_u32 point = track->points[i], x = point >> 16,
			y = point & 0xfffU;

		if (x > x_max)
			x_max = x;
		if (x < x_min)
			x_min = x;
		if (y > y_max)
			y_max = y;
		if (y < y_min)
			y_min = y;
		markers += (point >> 13) & 1U;
	}
	if (markers > (gsl_u32)(track->count / 4) || markers > 4 ||
	    x_max <= x_min + recognition->minimum_width ||
	    y_max <= y_min + recognition->minimum_height)
		return 0;
	width = x_max - x_min;
	height = y_max - y_min;
	if (!width || !height)
		return 0;
	if (recognition->minimum_aspect &&
	    (width * 100U / height < recognition->minimum_aspect ||
	     height * 100U / width < recognition->minimum_aspect))
		return 0;
	for (i = 0; i < (gsl_u32)track->count; i++) {
		gsl_u32 point = track->points[i];
		gsl_u32 x = ((point >> 16) - x_min) * 255U / width;
		gsl_u32 y = ((point & 0xfffU) - y_min) * 255U / height;

		track->points[i] = (point & 0xf000U) | (x << 16) | (y & 0xfffU);
	}
	return 1;
}

static void standardize(struct gsl_gesture_tracking *track,
			struct gsl_gesture_recognition *recognition)
{
	gsl_s32 total = 0, history = 0, length = 0, n = 0, i;

	for (i = 1; i < track->count; i++)
		total = add32(total,
			      gsl_gesture_distance(track->points[i],
						   track->points[i - 1], 1));
	recognition->standard[0] = track->points[0] & 0x0fffffffU;
	recognition->standard[31] =
		track->points[track->count - 1] & 0x0fffffffU;
	for (i = 1; i < 31; i++) {
		gsl_s32 interpolation, x, y, previous_x, previous_y, next_x,
			next_y;

		while (++n < track->count) {
			length = gsl_gesture_distance(track->points[n],
						      track->points[n - 1], 1);
			history = add32(history, length);
			if (multiply32(history, 31) >= multiply32(total, i))
				break;
		}
		if (n >= track->count || !length)
			break;
		interpolation = add32(add32(divide32(multiply32(total, i), 31),
					    -history),
				      length);
		previous_x = track->points[n - 1] >> 16;
		previous_y = track->points[n - 1] & 0xfffU;
		next_x = track->points[n] >> 16;
		next_y = track->points[n] & 0xfffU;
		x = add32(previous_x, divide32(multiply32(next_x - previous_x,
							  interpolation),
					       length));
		y = add32(previous_y, divide32(multiply32(next_y - previous_y,
							  interpolation),
					       length));
		if (x < 0)
			x = 0;
		if (y < 0)
			y = 0;
		recognition->standard[i] =
			((gsl_u32)x << 16) | ((gsl_u32)y & 0xfffU);
		n--;
		history = add32(history, -length);
	}
}

static gsl_s32 match_models(const gsl_u32 standard[32],
			    const struct gsl_gesture_model *models,
			    gsl_u32 count, gsl_s32 threshold, gsl_u32 *output)
{
	gsl_s32 best = NO_MATCH;
	gsl_u32 model, best_model = 0;

	*output = NO_MATCH;
	if (!models || !count || threshold < 1)
		return best;
	for (model = 0; model < count; model++) {
		gsl_s32 offset;

		for (offset = -2; offset <= 2; offset++) {
			gsl_s32 i, sum = 0, used = 0, score;

			for (i = 0; i < 32; i++) {
				gsl_u32 point;

				if (i + offset < 0 || i + offset >= 32)
					continue;
				point = models[model].coordinates[i / 2];
				if (i & 1)
					point >>= 8;
				point &= 0x00ff00ffU;
				sum = add32(sum, gsl_gesture_distance(
							 standard[i + offset],
							 point, 0));
				used++;
			}
			score = divide32(multiply32(divide32(sum, used),
						    models[model].coefficient),
					 16);
			if (score < best) {
				best = score;
				best_model = model;
			}
		}
	}
	if (best < threshold)
		*output = models[best_model].output;
	return best;
}

static void rotate(gsl_u32 standard[32], gsl_u32 rotation)
{
	gsl_u32 i;

	for (i = 0; i < 32; i++) {
		gsl_u32 point = standard[i];

		if (rotation == 2)
			standard[i] = (point & 0xf000U) |
				      ((point & 0xfffU) << 16) |
				      ((255U - (point >> 16)) & 0xfffU);
		else
			standard[i] =
				(((point & 0xf000U) - (point & 0xffff0000U)) &
				 ~0xfffU) |
				((255U - point) & 0xfffU);
		if (rotation != 2)
			standard[i] += 0x00ff0000U;
	}
}

gsl_u32 gsl_gesture_obtain(struct gsl_gesture_tracking *track,
			   struct gsl_gesture_recognition *recognition,
			   const struct gsl_gesture_model *defaults,
			   gsl_u32 default_count)
{
	gsl_s32 scores[4] = { NO_MATCH, NO_MATCH, NO_MATCH, NO_MATCH }, best;
	gsl_u32 outputs[4] = { NO_MATCH, NO_MATCH, NO_MATCH, NO_MATCH };
	gsl_u32 rotation, flags = track->flags, result,
			  click = recognition->double_click & 255U;

	if (recognition->cached)
		return finish(track, recognition, recognition->cached);
	if (track->multi_result)
		return finish(track, recognition, track->multi_result);
	result = click ? 42U : 0;
	recognition->cached = result;
	if (click & 1U)
		return finish(track, recognition, 42);
	if (track->deal & 1)
		swap_points(track);
	if (!(track->deal & 2))
		return 0; /* Polling an unfinished stroke does not reset it. */
	track->deal &= ~2;
	if (track->count < 0 || track->count > 256)
		return finish(track, recognition, 0);
	if (!(flags & 256U)) {
		result = gsl_gesture_lrud(track, &recognition->direction);
		if (result)
			return finish(track, recognition, result);
	}
	if ((recognition->threshold_default == 1 &&
	     recognition->threshold_external == 1) ||
	    !stretch(track, recognition)) {
		if (flags & 256U)
			result = gsl_gesture_lrud(track,
						  &recognition->direction);
		return finish(track, recognition, result);
	}
	standardize(track, recognition);
	for (rotation = 0; rotation < 4; rotation++) {
		gsl_s32 default_score, external_score;
		gsl_u32 default_output, external_output;

		if (rotation)
			rotate(recognition->standard, rotation);
		if (((flags & 0xf0U) || rotation) &&
		    (!(flags & 0xf0U) || !((flags >> rotation) & 16U)))
			continue;
		default_score = match_models(recognition->standard, defaults,
					     default_count,
					     recognition->threshold_default,
					     &default_output);
		external_score = match_models(
			recognition->standard, recognition->external,
			recognition->external_count > 0 ?
				(gsl_u32)recognition->external_count :
				0,
			recognition->threshold_external, &external_output);
		/* Stock gives external models precedence on equal scores. */
		scores[rotation] = external_score > default_score ?
					   default_score :
					   external_score;
		outputs[rotation] = external_score > default_score ?
					    default_output :
					    external_output;
	}
	best = NO_MATCH;
	for (rotation = 0; rotation < 4; rotation++)
		if (outputs[rotation] - 65U < 26U && scores[rotation] < best) {
			result = outputs[rotation];
			best = scores[rotation];
		}
	if ((gsl_u32)best != NO_MATCH)
		return finish(track, recognition, result);
	if (flags & 256U) {
		result = gsl_gesture_lrud(track, &recognition->direction);
		if (result)
			return finish(track, recognition, result);
	}
	best = scores[0];
	if ((gsl_u32)best != NO_MATCH)
		result = outputs[0];
	for (rotation = 1; rotation < 4; rotation++)
		if (scores[rotation] < best) {
			result = outputs[rotation];
			best = scores[rotation];
		}
	return finish(track, recognition, result);
}
