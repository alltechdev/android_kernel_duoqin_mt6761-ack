/* SPDX-License-Identifier: GPL-2.0-only */
/* COLOR2.0 bounded register program. Include kernel or native errno/string APIs. */
#ifndef MT6761_COLOR_PROGRAM_H
#define MT6761_COLOR_PROGRAM_H
#include "mt6761-color-pq-types.h"
#include "mt6761-color-regs.h"

#define MT6761_COLOR_MAX_WRITES 256
struct mt6761_color_write { unsigned int offset, value, mask; };
struct mt6761_color_program {
	struct mt6761_color_write writes[MT6761_COLOR_MAX_WRITES];
	unsigned int count;
	int error;
};
struct mt6761_color_state {
	struct DISP_PQ_PARAM param[2];
	struct DISPLAY_PQ_T table;
	struct DISPLAY_COLOR_REG cached;
	struct DISP_PQ_WIN_PARAM split;
	unsigned int width, height, color_window;
	int bypass[1];
	bool cached_valid;
};

#include "mt6761-color-defaults.h"
static inline void mt6761_color_state_init(struct mt6761_color_state *s)
{
	memset(s, 0, sizeof(*s));
	s->table = mt6761_color_default_table;
	s->param[0] = (struct DISP_PQ_PARAM) {
		.u4SHPGain = 2, .u4SatGain = 4, .u4PartialY = 0,
		.u4HueAdj = {9, 9, 9, 9}, .u4SatAdj = {0, 0, 0, 0},
		.u4Contrast = 4, .u4Brightness = 4,
	};
	s->color_window = 0x40106051;
	s->split.end_x = s->split.end_y = 0xffff;
}

static inline int mt6761_color_param_valid(const struct DISP_PQ_PARAM *p)
{
	unsigned int i;
	if (p->u4Brightness >= BRIGHTNESS_SIZE || p->u4Contrast >= CONTRAST_SIZE ||
	    p->u4SatGain >= GLOBAL_SAT_SIZE || p->u4PartialY >= PARTIAL_Y_INDEX)
		return -ERANGE;
	for (i = 0; i < 4; i++)
		if (p->u4HueAdj[i] >= COLOR_TUNING_INDEX ||
		    p->u4SatAdj[i] >= COLOR_TUNING_INDEX)
			return -ERANGE;
	return 0;
}

/* COLOR2.0 consumed fields are validated before packing. Stock CPU helper ORs
 * unmasked values and can corrupt adjacent fields; invalid inputs are rejected.
 * Inactive COLOR2.1/3.0/CCORR fields remain in the complete public ABI.
 */
static inline int mt6761_color_fields_valid(const struct mt6761_color_state *s)
{
 unsigned int i, j, k;
 if (s->cached_valid) {
  const struct DISPLAY_COLOR_REG *r = &s->cached;
  if (r->GLOBAL_SAT > 0x1ff || r->CONTRAST > 0x1ff || r->BRIGHTNESS > 0x7ff)
   return -ERANGE;
  for (i = 0; i < 16; i++) if (r->PARTIAL_Y[i] > 255) return -ERANGE;
  for (j = 0; j < 5; j++) for (k = 0; k < 3; k++) if (r->PURP_TONE_S[j][k] > 255) return -ERANGE;
  for (k = 0; k < 3; k++) if (r->PURP_TONE_H[k] > 255) return -ERANGE;
  for (j = 0; j < 5; j++) for (k = 0; k < 8; k++) if (r->SKIN_TONE_S[j][k] > 255) return -ERANGE;
  for (k = 0; k < 8; k++) if (r->SKIN_TONE_H[k] > 255) return -ERANGE;
  for (j = 0; j < 5; j++) for (k = 0; k < 6; k++) if (r->GRASS_TONE_S[j][k] > 255) return -ERANGE;
  for (k = 0; k < 6; k++) if (r->GRASS_TONE_H[k] > 255) return -ERANGE;
  for (j = 0; j < 5; j++) for (k = 0; k < 3; k++) if (r->SKY_TONE_S[j][k] > 255) return -ERANGE;
  for (k = 0; k < 3; k++) if (r->SKY_TONE_H[k] > 255) return -ERANGE;
 } else {
  const struct DISPLAY_PQ_T *t = &s->table;
  for (i = 0; i < 10; i++) {
   if (t->GLOBAL_SAT[i] > 0x1ff || t->CONTRAST[i] > 0x1ff || t->BRIGHTNESS[i] > 0x7ff)
    return -ERANGE;
   for (j = 0; j < 16; j++) if (t->PARTIAL_Y[i][j] > 255) return -ERANGE;
  }
  for (i = 0; i < 19; i++) {
   for (j = 0; j < 5; j++) for (k = 0; k < 3; k++) if (t->PURP_TONE_S[i][j][k] > 255) return -ERANGE;
   for (k = 0; k < 3; k++) if (t->PURP_TONE_H[i][k] > 255) return -ERANGE;
  }
  for (i = 0; i < 19; i++) {
   for (j = 0; j < 5; j++) for (k = 0; k < 8; k++) if (t->SKIN_TONE_S[i][j][k] > 255) return -ERANGE;
   for (k = 0; k < 8; k++) if (t->SKIN_TONE_H[i][k] > 255) return -ERANGE;
  }
  for (i = 0; i < 19; i++) {
   for (j = 0; j < 5; j++) for (k = 0; k < 6; k++) if (t->GRASS_TONE_S[i][j][k] > 255) return -ERANGE;
   for (k = 0; k < 6; k++) if (t->GRASS_TONE_H[i][k] > 255) return -ERANGE;
  }
  for (i = 0; i < 19; i++) {
   for (j = 0; j < 5; j++) for (k = 0; k < 3; k++) if (t->SKY_TONE_S[i][j][k] > 255) return -ERANGE;
   for (k = 0; k < 3; k++) if (t->SKY_TONE_H[i][k] > 255) return -ERANGE;
  }
 }
 return 0;
}

static inline void _color_reg_mask(void *opaque, unsigned long offset,
				   unsigned int value, unsigned int mask)
{
	struct mt6761_color_program *p = opaque;
	if (p->error)
		return;
	if (offset >= 0x1000 || (offset & 3)) {
		p->error = -EINVAL;
		return;
	}
	if (p->count == MT6761_COLOR_MAX_WRITES) {
		p->error = -E2BIG;
		return;
	}
	p->writes[p->count++] = (struct mt6761_color_write){offset, value & mask, mask};
}
static inline void _color_reg_set(void *opaque, unsigned long offset,
				  unsigned int value)
{
	_color_reg_mask(opaque, offset, value, ~0U);
}
static inline void _color_reg_set_field(void *opaque, unsigned int field,
					unsigned long offset, unsigned int value)
{
	unsigned int width = field >> 16, shift = field & 0xffff;
	unsigned int mask = (~0U >> (32 - width)) << shift;
	_color_reg_mask(opaque, offset, value << shift, mask);
}
#define C0_OFFSET 0
#define C1_OFFSET 0
#define COLOR_ID_0 0
#define COLOR_ID_1 1
#define color_get_offset(s) 0
#define is_color1_module(s) 0
#define index_of_color(s) 0
#define g_config_color21 false
#define COLOR_ERR(...) do { } while (0)
#define COLOR_DBG(...) do { } while (0)
#define PURP_TONE_START 0
#define PURP_TONE_END 2
#define SKIN_TONE_START 3
#define SKIN_TONE_END 10
#define GRASS_TONE_START 11
#define GRASS_TONE_END 16
#define SKY_TONE_START 17
#define SKY_TONE_END 19
#define SG1 0
#define SG2 1
#define SG3 2
#define SP1 3
#define SP2 4
#include "mt6761-color-selected.h"

enum mt6761_color_operation {
	MT6761_COLOR_START, MT6761_COLOR_PQ, MT6761_COLOR_RELAY,
	MT6761_COLOR_PQ_BYPASS, MT6761_COLOR_WINDOW, MT6761_COLOR_SIZE,
};
/* No writes are emitted to hardware here. Validate full program before submit. */
static inline int mt6761_color_build(struct mt6761_color_state *s,
		struct mt6761_color_program *p, enum mt6761_color_operation op)
{
	int ret = mt6761_color_param_valid(&s->param[0]);
	memset(p, 0, sizeof(*p));
	if (ret)
		return ret;
	if (op == MT6761_COLOR_START || op == MT6761_COLOR_PQ) {
		ret = mt6761_color_fields_valid(s);
		if (ret) return ret;
	}
	switch (op) {
	case MT6761_COLOR_SIZE:
		if (!s->width || !s->height || s->width > 0x3fff || s->height > 0x3fff)
			return -ERANGE;
		_color_reg_mask(p, 0xc50, s->width, 0x3fff);
		_color_reg_mask(p, 0xc54, s->height, 0x3fff);
		break;
	case MT6761_COLOR_START:
		DpEngine_COLORonInit(s, p);
		fallthrough;
	case MT6761_COLOR_PQ:
		if (s->cached_valid)
			color_write_hw_reg(s, &s->cached, p);
		else
			DpEngine_COLORonConfig(s, p);
		break;
	case MT6761_COLOR_RELAY:
		set_color_bypass(s, s->bypass[0], p);
		break;
	case MT6761_COLOR_PQ_BYPASS:
		ddp_color_bypass_color(s, s->bypass[0], p);
		break;
	case MT6761_COLOR_WINDOW:
		/* Stock treats any nonzero enable as true and ignores coordinates
		 * when disabling the split window. Normalize before any shift.
		 */
		if (s->split.split_en) {
			s->split.split_en = 1;
			if (s->split.start_x < 0 || s->split.start_y < 0 ||
			    s->split.end_x < s->split.start_x || s->split.end_y < s->split.start_y ||
			    s->split.end_x > 0xffff || s->split.end_y > 0xffff)
				return -ERANGE;
		}
		ddp_color_set_window(s, &s->split, p);
		break;
	default:
		return -EINVAL;
	}
	return p->error;
}
#endif
