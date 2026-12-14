/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_MFG_DOMAIN_H
#define MT6761_MFG_DOMAIN_H

#include <linux/types.h>

struct device;
struct generic_pm_domain;
struct regmap;

int mt6761_mfg_register(struct device *dev, struct regmap *spm, struct regmap *infra,
			struct generic_pm_domain **domains);

/* Call after synchronous runtime PM transitions on the attached MFG device. */
int mt6761_mfg_check_state(struct device *mfg, bool on);

#endif
