/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_CONSYS_POWER_H
#define MT6761_CONSYS_POWER_H

#include "mt6761-consys-resources.h"
#include "mt6761-wmt-patch.h"

struct mt6761_consys_power {
	struct mt6761_consys_resources res;
	struct mt6761_wmt_bundle bundle;
	struct device *domain;
	struct regmap *pwrap;
	struct pinctrl *pins;
	struct pinctrl_state *on;
	struct pinctrl_state *off;
	struct pinctrl *gps_pins;
	struct pinctrl_state *gps_init;
	struct pinctrl_state *gps_high;
	void __iomem *misc_on;
	void __iomem *afe;
	unsigned long held;
	unsigned int vcn28_en;
	unsigned int vcn28_cfg;
	bool ready;
	bool calibrated;
};

/*
 * Owner serializes transitions, starts with a zeroed object and quiesces
 * BTIF before shutdown. If power_on fails with held != 0, retry power_off
 * before removing the consumer or making a fresh attempt.
 */
int mt6761_consys_power_init(struct platform_device *pdev, struct mt6761_consys_power *p);
int mt6761_consys_power_on(struct mt6761_consys_power *p);
int mt6761_consys_calibrated(struct mt6761_consys_power *p);
int mt6761_consys_gps_lna(struct mt6761_consys_power *p, bool on);
int mt6761_consys_gps_supply(struct mt6761_consys_power *p, bool on);
int mt6761_consys_power_off(struct mt6761_consys_power *p);

#endif
