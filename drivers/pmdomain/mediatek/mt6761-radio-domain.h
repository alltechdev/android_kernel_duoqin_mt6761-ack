/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_RADIO_DOMAIN_H
#define MT6761_RADIO_DOMAIN_H

struct device;
struct generic_pm_domain;
struct regmap;

int mt6761_radio_register(struct device *dev, struct regmap *spm,
			  struct regmap *infra, struct generic_pm_domain **domains,
			  unsigned int id);

#endif
