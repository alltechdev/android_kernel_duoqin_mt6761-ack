/* SPDX-License-Identifier: GPL-2.0 */
/* MediaTek DISP_RSZ coefficient/phase algorithm, Copyright (c) 2019 MediaTek Inc.
 * Native bounds/64-bit arithmetic adaptation, Copyright 2026 alltechdev.
 */
#ifndef MT6761_RSZ_MATH_H
#define MT6761_RSZ_MATH_H

#define MT6761_RSZ_UNIT 32768
#define MT6761_RSZ_TILE_LOSS 4

struct mt6761_rsz_tile {
	u32 step;
	u32 int_offset;
	u32 sub_offset;
	u32 in_len;
	u32 out_len;
};

static inline int mt6761_rsz_tile_params(u32 input, u32 output, bool dual,
					 struct mt6761_rsz_tile tile[2])
{
	u32 loss = dual ? MT6761_RSZ_TILE_LOSS : 0;
	u32 step;
	s64 offset, integer, fraction, first_offset, phase;

	if (!input || !output || input > 65535 || output > 65535 || input > output)
		return -EINVAL;
	if (dual && (input < 8 || output < 2 || (input & 1) || (output & 1)))
		return -EINVAL;
	/* A one-pixel identity is relay; avoid the legacy zero denominator. */
	step = output == 1 ? MT6761_RSZ_UNIT :
		DIV_ROUND_UP_ULL((u64)MT6761_RSZ_UNIT * (input - 1), output - 1);
	first_offset = ((s64)step * (output - 1) - (s64)MT6761_RSZ_UNIT * (input - 1)) / 2;
	phase = MT6761_RSZ_UNIT - first_offset;
	fraction = -first_offset;
	integer = 0;
	if (fraction < 0) {
		integer--;
		fraction += MT6761_RSZ_UNIT;
	}
	if (fraction >= MT6761_RSZ_UNIT) {
		integer++;
		fraction -= MT6761_RSZ_UNIT;
	}
	tile[0].step = step;
	tile[0].int_offset = integer & 0xffff;
	tile[0].sub_offset = fraction & 0x1fffff;
	tile[0].in_len = dual ? input / 2 + loss : input;
	tile[0].out_len = dual ? output / 2 : output;
	if (!dual)
		return 0;

	/* Complete original right-tile phase calculation. The fitted pipeline
	 * uses one RSZ block and always selects the single-tile path.
	 */
	offset = phase + (s64)(output / 2) * step -
		 ((s64)(input / 2) - loss - !!first_offset + 1) * MT6761_RSZ_UNIT +
		 MT6761_RSZ_UNIT;
	integer = div_s64(offset, MT6761_RSZ_UNIT);
	fraction = offset - MT6761_RSZ_UNIT * integer;
	tile[1].in_len = input / 2 + loss + !!first_offset;
	if (integer & 1) {
		integer++;
		tile[1].in_len++;
	}
	tile[1].step = step;
	tile[1].int_offset = integer & 0xffff;
	tile[1].sub_offset = fraction & 0x1fffff;
	tile[1].out_len = output / 2;
	return 0;
}

#endif
