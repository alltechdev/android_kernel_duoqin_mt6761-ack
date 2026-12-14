/* SPDX-License-Identifier: GPL-2.0-only */
/* Based on MediaTek clk-mt6761-pg.c, Copyright (c) 2019 MediaTek Inc. */
#ifndef MT6761_MFG_SEQ_H
#define MT6761_MFG_SEQ_H

#include "mt6761-mm-seq.h"

#define MT6761_MFG_PROT1 BIT(25)
#define MT6761_MFG_PROT2 (BIT(21) | BIT(22))

struct mt6761_mfg_domain {
	unsigned int control;
	unsigned int status;
	bool sram;
	bool protect;
};

static const struct mt6761_mfg_domain mt6761_mfg_async = { 0x334, BIT(23), false, false };
static const struct mt6761_mfg_domain mt6761_mfg = { 0x338, BIT(4), true, true };
static const struct mt6761_mfg_domain mt6761_mfg_core0 = { 0x34c, BIT(7), true, false };

static inline int mt6761_mfg_protect(struct regmap *infra, unsigned int mask)
{
	int ret = mt6761_mm_write(infra, 0x2a0, mask);

	if (ret)
		return ret;
	return mt6761_mm_poll(infra, 0x228, mask, mask);
}

/* Parent sequencing and clock ownership belong to genpd. */
static inline int mt6761_mfg_transition(struct regmap *spm, struct regmap *infra,
					const struct mt6761_mfg_domain *domain, bool on)
{
	int ret;

	if (on) {
		ret = mt6761_spm_power(spm, domain->control, domain->status, true);
		if (ret)
			return ret;
	} else if (domain->protect) {
		ret = mt6761_mfg_protect(infra, MT6761_MFG_PROT1);
		if (ret)
			return ret;
		ret = mt6761_mfg_protect(infra, MT6761_MFG_PROT2);
		if (ret)
			return ret;
	}

	if (domain->sram) {
		ret = mt6761_mm_update(spm, domain->control, BIT(8), on ? 0 : BIT(8));
		if (ret)
			return ret;
		ret = mt6761_mm_poll(spm, domain->control, BIT(12), on ? 0 : BIT(12));
		if (ret)
			return ret;
	}

	if (!on)
		return mt6761_spm_power(spm, domain->control, domain->status, false);
	if (!domain->protect)
		return 0;

	/* Stock releases the two protection stages in reverse order. */
	ret = mt6761_mm_write(infra, 0x2a4, MT6761_MFG_PROT2);
	if (ret)
		return ret;
	return mt6761_mm_write(infra, 0x2a4, MT6761_MFG_PROT1);
}

#endif
