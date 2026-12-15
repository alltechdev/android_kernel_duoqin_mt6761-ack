/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_CAM_DOMAIN_H
#define MT6761_CAM_DOMAIN_H

#include <linux/types.h>

struct device;
struct device_node;
struct generic_pm_domain;
struct regmap;

#define MT6761_CAM_ID 8

int mt6761_cam_register(struct device *dev, struct device_node *node,
			 struct regmap *spm, struct regmap *infra,
			 struct generic_pm_domain *parent,
			 struct generic_pm_domain **domain);
bool mt6761_cam_busy(struct generic_pm_domain *domain);
bool mt6761_cam_ready_for_clients(struct generic_pm_domain *domain);
int mt6761_cam_attach(struct generic_pm_domain *domain, struct device *supplier,
		      struct regmap *smi);
#endif
