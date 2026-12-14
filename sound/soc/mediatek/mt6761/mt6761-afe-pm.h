/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_AFE_PM_H
#define MT6761_AFE_PM_H

#include <linux/types.h>

struct mt6761_afe_power {
	struct device *dev;
	struct regmap *map;
	struct mt6761_afe_clocks *clks;
	bool clocks_on;
	bool afe_on;
};

int mt6761_afe_power_up(struct mt6761_afe_power *power);
int mt6761_afe_power_down(struct mt6761_afe_power *power);

#endif
