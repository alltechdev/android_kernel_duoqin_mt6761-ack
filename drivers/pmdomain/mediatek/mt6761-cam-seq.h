/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 CAM timings from clk-mt6761-pg.c, Copyright 2019 MediaTek Inc. */
#ifndef MT6761_CAM_SEQ_H
#define MT6761_CAM_SEQ_H

#include "mt6761-mm-seq.h"

#define MT6761_CAM_PWR_CON	0x344
#define MT6761_CAM_STATUS	BIT(25)
#define MT6761_CAM_SRAM_PDN	(BIT(8) | BIT(9))
#define MT6761_CAM_SRAM_ACK	(BIT(12) | BIT(13))

/*
 * The MM parent must stay active. Enter protection before dropping the
 * LARB2, CAM and two SMI bridge clocks. Reverse those clock votes before
 * releasing protection. The SMI map belongs to SMI common, not SCPSYS.
 */
static inline int mt6761_cam_isolate(struct regmap *spm, struct regmap *infra,
				     struct regmap *smi)
{
	int ret;

	ret = mt6761_mm_write(infra, 0x2a8, BIT(19));
	if (ret)
		return ret;
	ret = mt6761_mm_poll(infra, 0x258, BIT(19), BIT(19));
	if (ret)
		return ret;
	ret = mt6761_mm_write(infra, 0x2a0, BIT(20));
	if (ret)
		return ret;
	ret = mt6761_mm_poll(infra, 0x228, BIT(20), BIT(20));
	if (ret)
		return ret;
	ret = mt6761_mm_write(smi, 0x3c4, BIT(2));
	if (ret)
		return ret;
	ret = mt6761_mm_poll(smi, 0x3c0, BIT(2), BIT(2));
	if (ret)
		return ret;
	ret = mt6761_mm_update(spm, MT6761_CAM_PWR_CON, MT6761_CAM_SRAM_PDN,
			       MT6761_CAM_SRAM_PDN);
	if (ret)
		return ret;
	return mt6761_mm_poll(spm, MT6761_CAM_PWR_CON, MT6761_CAM_SRAM_ACK,
			       MT6761_CAM_SRAM_ACK);
}

static inline int mt6761_cam_release(struct regmap *spm, struct regmap *infra,
				     struct regmap *smi)
{
	unsigned int bank;
	int ret;

	/* Both banks power down together but each wake needs its own ack. */
	for (bank = 0; bank < 2; bank++) {
		ret = mt6761_mm_update(spm, MT6761_CAM_PWR_CON, BIT(8 + bank), 0);
		if (ret)
			return ret;
		ret = mt6761_mm_poll(spm, MT6761_CAM_PWR_CON, BIT(12 + bank), 0);
		if (ret)
			return ret;
	}

	ret = mt6761_mm_write(infra, 0x2a4, BIT(20));
	if (ret)
		return ret;
	ret = mt6761_mm_write(smi, 0x3c8, BIT(2));
	if (ret)
		return ret;
	return mt6761_mm_write(infra, 0x2ac, BIT(19));
}
#endif
