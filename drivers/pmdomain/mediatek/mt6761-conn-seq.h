/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6761 CONN MTCMOS sequence adapted from clk-mt6761-pg.c
 * (spm_mtcmos_ctrl_conn_bus_prot, spm_mtcmos_ctrl_conn_pwr and
 * ram_console_update).
 * Copyright (c) 2019 MediaTek Inc.
 * Original author: Owen Chen <owen.chen@mediatek.com>
 */
#ifndef MT6761_CONN_SEQ_H
#define MT6761_CONN_SEQ_H

#include "mt6761-mm-seq.h"

#define MT6761_CONN_PWR_CON	0x32c
#define MT6761_CONN_STATUS_MASK	BIT(1)
#define MT6761_CONN_PROT1	BIT(13)
#define MT6761_CONN_PROT1_AUX	BIT(18)
#define MT6761_CONN_PROT2	BIT(14)
#define MT6761_CONN_PROT2_AUX	BIT(21)

static inline int mt6761_conn_state(struct regmap *spm)
{
	return mt6761_spm_state(spm, MT6761_CONN_STATUS_MASK);
}

static inline int mt6761_conn_power_sequence(struct regmap *spm, bool on)
{
	return mt6761_spm_power(spm, MT6761_CONN_PWR_CON, MT6761_CONN_STATUS_MASK, on);
}

static inline int mt6761_conn_protect(struct regmap *infra, bool aux,
				      unsigned int mask)
{
	int ret = mt6761_mm_write(infra, aux ? 0x2a8 : 0x2a0, mask);

	if (ret)
		return ret;
	return mt6761_mm_poll(infra, aux ? 0x258 : 0x228, mask, mask);
}

/*
 * Stock pulses the first protection bit on a stalled step 1. Retry once
 * with the BSP's 1 ms recovery budget. Require the outstanding bank's ACK
 * too, even when the BSP debug callback would have skipped it.
 */
static inline int mt6761_conn_step1(struct regmap *infra, bool aux)
{
	unsigned int mask = aux ? MT6761_CONN_PROT1_AUX : MT6761_CONN_PROT1;
	unsigned int val;
	int ret;

	ret = mt6761_mm_write(infra, aux ? 0x2a8 : 0x2a0, mask);
	if (ret)
		return ret;
	ret = mt6761_mm_poll(infra, aux ? 0x258 : 0x228, mask, mask);
	if (ret != -ETIMEDOUT)
		return ret;
	ret = mt6761_mm_write(infra, 0x2a4, MT6761_CONN_PROT1);
	if (ret)
		return ret;
	ret = mt6761_mm_write(infra, 0x2a0, MT6761_CONN_PROT1);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(infra, 0x228, val,
				       val & MT6761_CONN_PROT1, 1, 1000);
	if (ret || !aux)
		return ret;
	return mt6761_mm_poll(infra, 0x258, mask, mask);
}

static inline int mt6761_conn_isolate(struct regmap *infra)
{
	int ret;

	ret = mt6761_conn_step1(infra, false);
	if (ret)
		return ret;
	ret = mt6761_conn_step1(infra, true);
	if (ret)
		return ret;
	ret = mt6761_conn_protect(infra, false, MT6761_CONN_PROT2);
	if (ret)
		return ret;
	return mt6761_conn_protect(infra, true, MT6761_CONN_PROT2_AUX);
}

static inline int mt6761_conn_release(struct regmap *infra)
{
	int ret;

	/* Reverse the stages, retaining bank order. No release ACK in the BSP. */
	ret = mt6761_mm_write(infra, 0x2a4, MT6761_CONN_PROT2);
	if (ret)
		return ret;
	ret = mt6761_mm_write(infra, 0x2ac, MT6761_CONN_PROT2_AUX);
	if (ret)
		return ret;
	ret = mt6761_mm_write(infra, 0x2a4, MT6761_CONN_PROT1);
	if (ret)
		return ret;
	return mt6761_mm_write(infra, 0x2ac, MT6761_CONN_PROT1_AUX);
}

/* Caller serializes transitions and quiesces WMT clients before isolation. */
static inline int mt6761_conn_transition(struct regmap *spm, struct regmap *infra,
					bool on)
{
	int ret;

	if (on) {
		ret = mt6761_conn_power_sequence(spm, true);
		if (ret)
			return ret;
		return mt6761_conn_release(infra);
	}

	ret = mt6761_conn_isolate(infra);
	if (ret)
		return ret;
	return mt6761_conn_power_sequence(spm, false);
}

#endif
