/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6761_AFE_CLK_H
#define __MT6761_AFE_CLK_H

struct device;
struct mt6761_afe_clocks;
struct regmap;

struct mt6761_afe_clocks *mt6761_afe_clk_init(struct device *dev,
					     struct regmap *audsys);
int mt6761_afe_clk_resume(struct mt6761_afe_clocks *clks);
int mt6761_afe_clk_suspend(struct mt6761_afe_clocks *clks);

#endif
