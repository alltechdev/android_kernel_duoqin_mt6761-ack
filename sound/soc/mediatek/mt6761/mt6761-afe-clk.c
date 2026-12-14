// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 audio front-end runtime clocks.
 * Sequence derived from MediaTek's MT6765 mtk-auddrv-clk.c (4.19).
 * Copyright (c) 2019 MediaTek Inc.
 * Original author: Michael Hsiao <michael.hsiao@mediatek.com>
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "mt6761-afe-clk.h"

#define AUDIO_TOP_CON0		0x0000
#define AUDIO_DCM_ENABLE	BIT(29)

enum {
	INFRA_AUDIO,
	AUDIO_MUX,
	BUS_MUX,
	AFE,
	DAC,
	DAC_PREDIS,
	MTKAIF_26M,
	SYSPLL1_D4,
	CLK26M,
	NUM_CLKS,
};

struct mt6761_afe_clocks {
	struct device *dev;
	struct regmap *audsys;
	struct clk_bulk_data data[NUM_CLKS];
};

static const char * const clk_names[NUM_CLKS] = {
	[INFRA_AUDIO] = "aud_infra_clk",
	[AUDIO_MUX] = "top_mux_audio",
	[BUS_MUX] = "top_mux_audio_int",
	[AFE] = "aud_afe_clk",
	[DAC] = "aud_dac_clk",
	[DAC_PREDIS] = "aud_dac_predis_clk",
	[MTKAIF_26M] = "mtkaif_26m_clk",
	[SYSPLL1_D4] = "top_sys_pll1_d4",
	[CLK26M] = "top_clk26m_clk",
};

/* Share the audsys syscon with the gate provider for AUDIO_TOP_CON0 RMW. */
struct mt6761_afe_clocks *mt6761_afe_clk_init(struct device *dev,
					     struct regmap *audsys)
{
	struct mt6761_afe_clocks *clks;
	int i, ret;

	clks = devm_kzalloc(dev, sizeof(*clks), GFP_KERNEL);
	if (!clks)
		return ERR_PTR(-ENOMEM);

	clks->dev = dev;
	clks->audsys = audsys;
	for (i = 0; i < NUM_CLKS; i++)
		clks->data[i].id = clk_names[i];

	ret = devm_clk_bulk_get(dev, NUM_CLKS, clks->data);
	if (ret)
		return ERR_PTR(ret);

	return clks;
}

/*
 * Called once per runtime PM transition. ADC, TML and APLL clocks are
 * stream-specific and must be released before suspending the core.
 */
int mt6761_afe_clk_resume(struct mt6761_afe_clocks *clks)
{
	struct clk_bulk_data *c = clks->data;
	struct clk *old_audio, *old_bus;
	int ret;

	ret = clk_bulk_prepare_enable(BUS_MUX - INFRA_AUDIO, &c[INFRA_AUDIO]);
	if (ret)
		return ret;

	old_audio = clk_get_parent(c[AUDIO_MUX].clk);
	old_bus = clk_get_parent(c[BUS_MUX].clk);
	if (IS_ERR_OR_NULL(old_audio) || IS_ERR_OR_NULL(old_bus)) {
		ret = PTR_ERR_OR_ZERO(old_audio) ?: PTR_ERR_OR_ZERO(old_bus) ?: -ENODEV;
		goto disable_audio;
	}

	ret = clk_set_parent(c[AUDIO_MUX].clk, c[CLK26M].clk);
	if (ret)
		goto disable_audio;

	ret = clk_prepare_enable(c[BUS_MUX].clk);
	if (ret)
		goto restore_audio;

	ret = clk_set_parent(c[BUS_MUX].clk, c[SYSPLL1_D4].clk);
	if (ret)
		goto disable_bus;

	ret = clk_bulk_prepare_enable(SYSPLL1_D4 - AFE, &c[AFE]);
	if (ret)
		goto restore_bus;

	ret = regmap_update_bits(clks->audsys, AUDIO_TOP_CON0,
				 AUDIO_DCM_ENABLE, AUDIO_DCM_ENABLE);
	if (!ret)
		return 0;

	clk_bulk_disable_unprepare(SYSPLL1_D4 - AFE, &c[AFE]);
restore_bus:
	if (clk_set_parent(c[BUS_MUX].clk, old_bus))
		dev_err(clks->dev, "Cannot restore AFE bus parent\n");
disable_bus:
	clk_disable_unprepare(c[BUS_MUX].clk);
restore_audio:
	if (clk_set_parent(c[AUDIO_MUX].clk, old_audio))
		dev_err(clks->dev, "Cannot restore audio parent\n");
disable_audio:
	clk_bulk_disable_unprepare(BUS_MUX - INFRA_AUDIO, &c[INFRA_AUDIO]);

	return ret;
}

/* The caller must stop DMA and mask and acknowledge interrupts first. */
int mt6761_afe_clk_suspend(struct mt6761_afe_clocks *clks)
{
	struct clk_bulk_data *c = clks->data;
	int ret;

	/* Keep the powered state intact if the idle parent cannot be set. */
	ret = clk_set_parent(c[BUS_MUX].clk, c[CLK26M].clk);
	if (ret)
		return ret;

	clk_bulk_disable_unprepare(SYSPLL1_D4 - AFE, &c[AFE]);
	clk_disable_unprepare(c[BUS_MUX].clk);
	clk_bulk_disable_unprepare(BUS_MUX - INFRA_AUDIO, &c[INFRA_AUDIO]);

	return 0;
}
