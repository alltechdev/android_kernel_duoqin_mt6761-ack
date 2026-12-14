/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6761 MD1 MTCMOS sequence adapted from clk-mt6761-pg.c
 * (spm_mtcmos_ctrl_md1_bus_prot and spm_mtcmos_ctrl_md1_pwr).
 * Copyright (c) 2019 MediaTek Inc.
 * Original author: Owen Chen <owen.chen@mediatek.com>
 */
#ifndef MT6761_MD1_SEQ_H
#define MT6761_MD1_SEQ_H

#include "mt6761-mm-seq.h"

#define MT6761_MD1_PWR_CON	0x320
#define MT6761_MD1_SRAM_ISO_CON	0x394
#define MT6761_MD1_EXTRA_PWR_CON 0x398
#define MT6761_MD1_STATUS_MASK	BIT(0)
#define MT6761_MD1_RST_B	BIT(0)
#define MT6761_MD1_ISO		BIT(1)
#define MT6761_MD1_ON		BIT(2)
#define MT6761_MD1_ON_2ND	BIT(3)
#define MT6761_MD1_CLK_DIS	BIT(4)
#define MT6761_MD1_SRAM_PDN	BIT(8)
#define MT6761_MD1_PROT1	BIT(7)
#define MT6761_MD1_PROT2	(BIT(3) | BIT(4))
#define MT6761_MD1_PROT2_AUX	BIT(6)

static inline int mt6761_md1_state(struct regmap *spm)
{
	return mt6761_spm_state(spm, MT6761_MD1_STATUS_MASK);
}

static inline int mt6761_md1_isolate(struct regmap *spm, struct regmap *infra)
{
	int ret;

	ret = mt6761_mm_write(infra, 0x2a0, MT6761_MD1_PROT1);
	if (ret)
		return ret;
	ret = mt6761_mm_poll(infra, 0x228, MT6761_MD1_PROT1, MT6761_MD1_PROT1);
	if (ret)
		return ret;
	ret = mt6761_mm_write(infra, 0x2a0, MT6761_MD1_PROT2);
	if (ret)
		return ret;
	ret = mt6761_mm_poll(infra, 0x228, MT6761_MD1_PROT2, MT6761_MD1_PROT2);
	if (ret)
		return ret;
	ret = mt6761_mm_write(infra, 0x2a8, MT6761_MD1_PROT2_AUX);
	if (ret)
		return ret;
	ret = mt6761_mm_poll(infra, 0x258, MT6761_MD1_PROT2_AUX, MT6761_MD1_PROT2_AUX);
	if (ret)
		return ret;

	/* MD1 has no SRAM_PDN acknowledgement in the MT6761 BSP. */
	return mt6761_mm_update(spm, MT6761_MD1_PWR_CON,
				MT6761_MD1_SRAM_PDN, MT6761_MD1_SRAM_PDN);
}

static inline int mt6761_md1_release(struct regmap *spm, struct regmap *infra)
{
	int ret;

	ret = mt6761_mm_update(spm, MT6761_MD1_PWR_CON, MT6761_MD1_SRAM_PDN, 0);
	if (ret)
		return ret;
	/* The BSP clears step 2 bank 0 before bank 1 and skips release ACKs. */
	ret = mt6761_mm_write(infra, 0x2a4, MT6761_MD1_PROT2);
	if (ret)
		return ret;
	ret = mt6761_mm_write(infra, 0x2ac, MT6761_MD1_PROT2_AUX);
	if (ret)
		return ret;
	return mt6761_mm_write(infra, 0x2a4, MT6761_MD1_PROT1);
}

static inline int mt6761_md1_control(struct regmap *spm, unsigned int bit, bool set)
{
	return mt6761_mm_update(spm, MT6761_MD1_PWR_CON, bit, set ? bit : 0);
}

/* MD1 has dedicated SRAM isolation and extra power controls. Unlike MM,
 * reset is asserted at the start of power-up, never during power-down.
 */
static inline int mt6761_md1_power_sequence(struct regmap *spm, bool on)
{
	int ret;

	if (!on) {
		ret = mt6761_mm_update(spm, MT6761_MD1_EXTRA_PWR_CON, BIT(0), BIT(0));
		if (ret)
			return ret;
		ret = mt6761_md1_control(spm, MT6761_MD1_CLK_DIS, true);
		if (ret)
			return ret;
		ret = mt6761_md1_control(spm, MT6761_MD1_ISO, true);
		if (ret)
			return ret;
		ret = mt6761_mm_update(spm, MT6761_MD1_SRAM_ISO_CON, BIT(0), 0);
		if (ret)
			return ret;
		ret = mt6761_md1_control(spm, MT6761_MD1_ON, false);
		if (ret)
			return ret;
		ret = mt6761_md1_control(spm, MT6761_MD1_ON_2ND, false);
		if (ret)
			return ret;
		return mt6761_spm_wait(spm, MT6761_MD1_STATUS_MASK, false);
	}

	ret = mt6761_md1_control(spm, MT6761_MD1_RST_B, false);
	if (ret)
		return ret;
	ret = mt6761_md1_control(spm, MT6761_MD1_ON, true);
	if (ret)
		return ret;
	ret = mt6761_md1_control(spm, MT6761_MD1_ON_2ND, true);
	if (ret)
		return ret;
	ret = mt6761_spm_wait(spm, MT6761_MD1_STATUS_MASK, true);
	if (ret)
		return ret;
	ret = mt6761_mm_update(spm, MT6761_MD1_SRAM_ISO_CON, BIT(0), BIT(0));
	if (ret)
		return ret;
	ret = mt6761_md1_control(spm, MT6761_MD1_ISO, false);
	if (ret)
		return ret;
	ret = mt6761_md1_control(spm, MT6761_MD1_CLK_DIS, false);
	if (ret)
		return ret;
	ret = mt6761_md1_control(spm, MT6761_MD1_RST_B, true);
	if (ret)
		return ret;
	return mt6761_mm_update(spm, MT6761_MD1_EXTRA_PWR_CON, BIT(0), 0);
}

/*
 * Caller serializes transitions and owns modem quiescence. On failure the
 * state is unknown. Do not undo partial isolation or advance past a failed
 * acknowledgement. Both SPM status banks must agree before bus release.
 */
static inline int mt6761_md1_transition(struct regmap *spm, struct regmap *infra,
				       bool on)
{
	int ret;

	if (on) {
		ret = mt6761_md1_power_sequence(spm, true);
		if (ret)
			return ret;
		return mt6761_md1_release(spm, infra);
	}

	ret = mt6761_md1_isolate(spm, infra);
	if (ret)
		return ret;
	return mt6761_md1_power_sequence(spm, false);
}

#endif
