/* SPDX-License-Identifier: GPL-2.0-only */
/* Shared MT6371 PMU transaction and hidden-register ownership. */
#ifndef _LINUX_MFD_MT6371_H
#define _LINUX_MFD_MT6371_H
#include <linux/device.h>

/* Lock order: child mutex, PMU transaction lock, hidden lease lock, regmap. */
int mt6371_pmu_lock(struct device *child);
void mt6371_pmu_unlock(struct device *child);
int mt6371_hidden_get(struct device *child);
/* On error the caller retains its lease and must retry release. */
int mt6371_hidden_put(struct device *child);
#endif
