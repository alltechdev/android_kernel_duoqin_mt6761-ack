/* SPDX-License-Identifier: GPL-2.0-only */
/* Reconstructed from MediaTek clk-mt6761-pg.c, Copyright (c) 2019 MediaTek Inc. */
#ifndef MT6761_MM_SEQ_H
#define MT6761_MM_SEQ_H

#define MT6761_MM_PWR_CON 0x30c
#define MT6761_MM_STATUS 0x180
#define MT6761_MM_STATUS2 0x184
#define MT6761_MM_STATUS_MASK BIT(3)
#define MT6761_MM_SRAM_PDN BIT(8)
#define MT6761_MM_SRAM_ACK BIT(12)
#define MT6761_MM_PROT1_MASK 0x30000
#define MT6761_MM_PROT2_MASK 0xc06
#define MT6761_MM_POLL_US 10
#define MT6761_MM_TIMEOUT_US 1000000

static inline int mt6761_mm_write(struct regmap *map, unsigned int reg,
				 unsigned int value)
{
	int ret = regmap_write(map, reg, value);

	if (!ret)
		mb();
	return ret;
}

static inline int mt6761_mm_update(struct regmap *map, unsigned int reg,
				  unsigned int mask, unsigned int value)
{
	unsigned int old;
	int ret = regmap_read(map, reg, &old);

	if (ret)
		return ret;
	/* Preserve unknown bits and always write, matching the stock sequence. */
	return mt6761_mm_write(map, reg, (old & ~mask) | (value & mask));
}

static inline int mt6761_mm_poll(struct regmap *map, unsigned int reg,
				unsigned int mask, unsigned int expected)
{
	unsigned int value;

	return regmap_read_poll_timeout(map, reg, value,
			(value & mask) == expected, MT6761_MM_POLL_US,
			MT6761_MM_TIMEOUT_US);
}

/* One cleared acknowledgement is a transition, never proof of power-off. */
static inline int mt6761_spm_state(struct regmap *spm, unsigned int mask)
{
	unsigned int a, b;
	int ret;

	ret = regmap_read(spm, MT6761_MM_STATUS, &a);
	if (ret)
		return ret;
	ret = regmap_read(spm, MT6761_MM_STATUS2, &b);
	if (ret)
		return ret;
	a = !!(a & mask);
	b = !!(b & mask);
	if (a != b)
		return -EAGAIN;
	return a;
}

static inline int mt6761_spm_wait(struct regmap *spm, unsigned int mask, bool on)
{
	int state, ret;

	ret = read_poll_timeout(mt6761_spm_state, state,
		state == on || (state < 0 && state != -EAGAIN),
		MT6761_MM_POLL_US, MT6761_MM_TIMEOUT_US, false, spm, mask);
	return ret ? ret : state < 0 ? state : 0;
}

static inline int mt6761_spm_power(struct regmap *spm, unsigned int reg,
				   unsigned int mask, bool on)
{
	static const unsigned int on_masks[] = { BIT(2), BIT(3), BIT(4), BIT(1), BIT(0) };
	static const unsigned int off_masks[] = { BIT(1), BIT(4), BIT(0), BIT(2), BIT(3) };
	const unsigned int *masks = on ? on_masks : off_masks;
	unsigned int value;
	int i, ret;

	for (i = 0; i < 5; i++) {
		value = on ? (i < 2 || i == 4 ? masks[i] : 0) : (i < 2 ? masks[i] : 0);
		ret = mt6761_mm_update(spm, reg, masks[i], value);
		if (ret)
			return ret;
		if (on && i == 1) {
			ret = mt6761_spm_wait(spm, mask, true);
			if (ret)
				return ret;
		}
	}
	return on ? 0 : mt6761_spm_wait(spm, mask, false);
}

static inline int mt6761_mm_state(struct regmap *spm)
{
	return mt6761_spm_state(spm, MT6761_MM_STATUS_MASK);
}

static inline int mt6761_mm_power_sequence(struct regmap *spm, bool on)
{
	return mt6761_spm_power(spm, MT6761_MM_PWR_CON, MT6761_MM_STATUS_MASK, on);
}

static inline int mt6761_mm_isolate(struct regmap *spm, struct regmap *infra)
{
	int ret;

	ret = mt6761_mm_write(infra, 0x2a8, MT6761_MM_PROT1_MASK);
	if (ret)
		return ret;
	ret = mt6761_mm_poll(infra, 0x258, MT6761_MM_PROT1_MASK, MT6761_MM_PROT1_MASK);
	if (ret)
		return ret;
	ret = mt6761_mm_write(infra, 0x2a0, MT6761_MM_PROT2_MASK);
	if (ret)
		return ret;
	ret = mt6761_mm_poll(infra, 0x228, MT6761_MM_PROT2_MASK, MT6761_MM_PROT2_MASK);
	if (ret)
		return ret;
	ret = mt6761_mm_update(spm, MT6761_MM_PWR_CON, MT6761_MM_SRAM_PDN,
			       MT6761_MM_SRAM_PDN);
	if (ret)
		return ret;
	return mt6761_mm_poll(spm, MT6761_MM_PWR_CON, MT6761_MM_SRAM_ACK,
			      MT6761_MM_SRAM_ACK);
}

static inline int mt6761_mm_release(struct regmap *spm, struct regmap *infra)
{
	int ret;

	ret = mt6761_mm_update(spm, MT6761_MM_PWR_CON, MT6761_MM_SRAM_PDN, 0);
	if (ret)
		return ret;
	ret = mt6761_mm_poll(spm, MT6761_MM_PWR_CON, MT6761_MM_SRAM_ACK, 0);
	if (ret)
		return ret;
	/* Stock explicitly skips release-ACK checks; preserve that policy. */
	ret = mt6761_mm_write(infra, 0x2a4, MT6761_MM_PROT2_MASK);
	if (ret)
		return ret;
	return mt6761_mm_write(infra, 0x2ac, MT6761_MM_PROT1_MASK);
}

#endif
