/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6761 color arithmetic, Copyright 2026 alltechdev.
 * Derived from MediaTek ddp_gamma.c, Copyright (c) 2019 MediaTek Inc.
 */
#ifndef MT6761_COLOR_MATH_H
#define MT6761_COLOR_MATH_H

#define MT6761_GAMMA_ENTRIES 512
#define MT6761_CCORR_UNITY 1024

static inline int mt6761_ccorr_multiply(const u16 a[9], const s32 b[9], u16 out[9])
{
	u16 result[9];
	unsigned int i, j, k;

	for (i = 0; i < 9; i++)
		if (a[i] > 0xfff)
			return -EINVAL;
	for (i = 0; i < 3; i++) {
		for (j = 0; j < 3; j++) {
			s64 sum = 0;

			for (k = 0; k < 3; k++) {
				s32 value = a[i * 3 + k];

				if (value > 2047)
					value -= 4096;
				sum += (s64)value * b[k * 3 + j];
			}
			/* Defined64-bit accumulation; preserve signed truncation. */
			sum = div_s64(sum, MT6761_CCORR_UNITY);
			result[i * 3 + j] = clamp_t(s64, sum, -2048, 2047) & 0xfff;
		}
	}
	memcpy(out, result, sizeof(result));
	return 0;
}

static inline int mt6761_ccorr_compose(const u16 pq[9], const s32 matrix[9],
				       const s32 gain[3], u16 out[9])
{
	u16 temp[9];
	s32 rgb[9] = { gain[0], 0, 0, 0, gain[1], 0, 0, 0, gain[2] };
	int error = mt6761_ccorr_multiply(pq, matrix, temp);

	if (error)
		return error;
	return mt6761_ccorr_multiply(temp, rgb, out);
}

static inline s32 mt6761_ccorr_drm_to_q10(u64 input)
{
	u64 magnitude = (input & ~BIT_ULL(63)) >> 22;
	bool negative = input & BIT_ULL(63);
	u64 limit = negative ? 2048 : 2047;

	if (magnitude > limit)
		magnitude = limit;
	return negative ? -(s32)magnitude : (s32)magnitude;
}

static inline bool mt6761_ccorr_is_identity(const s32 matrix[9])
{
	unsigned int i;

	for (i = 0; i < 9; i++)
		if (matrix[i] != (i % 4 ? 0 : MT6761_CCORR_UNITY))
			return false;
	return true;
}

static inline int mt6761_ccorr_android_matrix(const s32 input[16], s32 out[9])
{
	unsigned int i, j;

	for (i = 0; i < 3; i++)
		if (input[3 * 4 + i] || input[i * 4 + 3])
			return -EINVAL;
	for (i = 0; i < 3; i++)
		for (j = 0; j < 3; j++)
			out[i * 3 + j] = input[j * 4 + i];
	/* Stock support/set operations ignore the homogeneous input[15]. */
	return 0;
}

static inline bool mt6761_gamma_descending(const u32 words[MT6761_GAMMA_ENTRIES])
{
	/* Original GAMMA_LIGHT compares blue only and deliberately uses510. */
	return (words[0] & 0x3ff) > (words[510] & 0x3ff);
}

/* DRM matrices may exceed a single hardware coefficient before PQ composition.
 * Its S31.32 magnitude shifted to Q10 is at most2^41-1, so the complete3-term
 * product with signed12-bit PQ coefficients remains defined in signed64-bit.
 */
static inline s64 mt6761_ccorr_drm_wide(u64 input)
{
	s64 magnitude = (input & ~BIT_ULL(63)) >> 22;

	return input & BIT_ULL(63) ? -magnitude : magnitude;
}

static inline int mt6761_ccorr_multiply_wide(const u16 a[9], const s64 b[9], u16 out[9])
{
	u16 result[9];
	unsigned int i, j, k;

	for (i = 0; i < 9; i++) {
		if (a[i] > 0xfff || b[i] < -((1LL << 41) - 1) || b[i] > (1LL << 41) - 1)
			return -ERANGE;
	}
	for (i = 0; i < 3; i++) {
		for (j = 0; j < 3; j++) {
			s64 sum = 0;

			for (k = 0; k < 3; k++) {
				s32 value = a[i * 3 + k];

				if (value > 2047)
					value -= 4096;
				sum += value * b[k * 3 + j];
			}
			sum = div_s64(sum, MT6761_CCORR_UNITY);
			result[i * 3 + j] = clamp_t(s64, sum, -2048, 2047) & 0xfff;
		}
	}
	memcpy(out, result, sizeof(result));
	return 0;
}

static inline int mt6761_ccorr_compose_wide(const u16 pq[9], const s64 matrix[9],
					    const s32 gain[3], u16 out[9])
{
	u16 temp[9];
	s32 rgb[9] = { gain[0], 0, 0, 0, gain[1], 0, 0, 0, gain[2] };
	int error = mt6761_ccorr_multiply_wide(pq, matrix, temp);

	if (error)
		return error;
	return mt6761_ccorr_multiply(temp, rgb, out);
}

#endif
