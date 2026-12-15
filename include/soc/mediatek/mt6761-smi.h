/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_MT6761_SMI_H
#define __SOC_MEDIATEK_MT6761_SMI_H

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct device;
struct regmap;

/* Never replace the translation table under inherited display DMA. */
#if IS_ENABLED(CONFIG_MTK_SCPSYS_MT6761)
int mt6761_mm_attach_smi(struct device *dev, struct regmap *smi);
bool mt6761_mm_dma_ready(struct device *larb);
bool mt6761_lk_active(void);
void mt6761_lk_release(void);
#else
static inline bool mt6761_lk_active(void)
{
	return false;
}

static inline void mt6761_lk_release(void)
{
}

static inline bool mt6761_mm_dma_ready(struct device *larb)
{
	return false;
}
#endif

#if IS_REACHABLE(CONFIG_MTK_SMI)
int mt6761_smi_claim_display(void);
#else
static inline int mt6761_smi_claim_display(void)
{
	return -ENODEV;
}
#endif

/*
 * Synchronize all fitted NONSEC_CON MMU bit0 fields with the bound master's
 * mask. May sleep; takes/releases its own runtime-PM reference. The caller
 * must serialize mask/bank mutation and synchronize against component unbind,
 * quiesce affected DMA, and restore/resynchronize its mask if an error occurs.
 * In particular, a failed write may have changed a prefix of the port array.
 * Does not replace the master's long-lived runtime-PM vote during DMA.
 * Only bank0 is proved on MT6761; a selected nonzero bank returns EOPNOTSUPP.
 */
int mt6761_smi_larb_sync(struct device *larb_dev);

#endif
