/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_SSPM_H
#define MT6761_SSPM_H

#include <linux/types.h>

/* Message numbers of the F21 Pro BSP, sspm_ipi_pin.h. */
enum mt6761_sspm_id {
	MT6761_SSPM_PLATFORM,
	MT6761_SSPM_CPU_DVFS,
	MT6761_SSPM_QOS,
	MT6761_SSPM_TEST,
	MT6761_SSPM_FHCTL,
	MT6761_SSPM_MCDI,
	MT6761_SSPM_SLEEP,
	MT6761_SSPM_PMIC,
	MT6761_SSPM_PPM,
	MT6761_SSPM_THERMAL,
	MT6761_SSPM_UPOWER,
	MT6761_SSPM_CM,
	MT6761_SSPM_IDS
};

/*
 * Both wait for the answer and return 0, or a negative error: -ENODEV without
 * a usable SSPM, -EBUSY while the same message is under way, -EIO after an
 * earlier timeout. The second one works with interrupts off. The answer itself
 * is in reply. The firmware can refuse there, often with a negative number.
 */
int mt6761_sspm_call(enum mt6761_sspm_id id, const u32 *msg, unsigned int words, u32 *reply);
int mt6761_sspm_call_polled(enum mt6761_sspm_id id, const u32 *msg, unsigned int words,
			    u32 *reply);

#endif
