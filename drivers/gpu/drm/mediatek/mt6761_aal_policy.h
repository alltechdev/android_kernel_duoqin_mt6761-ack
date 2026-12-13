/* SPDX-License-Identifier: GPL-2.0-only */
/* Fitted MT6761 packing from MediaTek ddp_aal.c, Copyright 2019 MediaTek Inc. */
#ifndef MT6761_AAL_POLICY_H
#define MT6761_AAL_POLICY_H
struct mt6761_aal_write { u32 offset, mask, value; };

/* u32 arithmetic preserves the actual ARM64 shift/or bit patterns, including
 * signed and overflowing legacy inputs, without C signed-shift undefinedness.
 */
static inline void mt6761_aal_dre_program(const struct mt6761_aal_param *p,
					struct mt6761_aal_write out[13])
{
	static const unsigned int first[] = { 0, 2, 4, 6, 8, 10, 12, 14 };
	static const unsigned int shift[] = { 14, 13, 12, 12, 11, 11, 11, 11 };
	const __s32 *g = p->DREGainFltStatus;
	unsigned int i;

	for (i = 0; i < 8; i++)
		out[i] = (struct mt6761_aal_write){ 0x358 + i * 4, U32_MAX,
			(u32)g[first[i]] | (u32)g[first[i] + 1] << shift[i] };
	out[8] = (struct mt6761_aal_write){ 0x378, U32_MAX,
		(u32)g[16] | (u32)g[17] << 10 | (u32)g[18] << 20 };
	out[9] = (struct mt6761_aal_write){ 0x37c, U32_MAX,
		(u32)g[19] | (u32)g[20] << 10 | (u32)g[21] << 19 };
	out[10] = (struct mt6761_aal_write){ 0x380, U32_MAX,
		(u32)g[22] | (u32)g[23] << 9 | (u32)g[24] << 18 };
	out[11] = (struct mt6761_aal_write){ 0x44c, U32_MAX,
		(u32)g[25] | (u32)g[26] << 9 | (u32)g[27] << 18 };
	out[12] = (struct mt6761_aal_write){ 0x450, U32_MAX, (u32)g[28] };
}

static inline void mt6761_aal_init_program(const struct mt6761_aal_init_regs *p,
					 struct mt6761_aal_write out[12])
{
	unsigned int i, j;

	out[0] = (struct mt6761_aal_write){ 0x3b0, BIT(4), (u32)p->dre_map_bypass << 4 };
	for (i = 0, j = 0; i < 11; i++, j += 3)
		out[i + 1] = (struct mt6761_aal_write){ 0x40c + i * 4, U32_MAX,
			(u32)p->cabc_gainlmt[j] | (u32)p->cabc_gainlmt[j + 1] << 10 |
			(u32)p->cabc_gainlmt[j + 2] << 20 };
}
#endif
