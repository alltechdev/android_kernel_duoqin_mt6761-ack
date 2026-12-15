/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6761 CM4 shared memory policy. See MediaTek 4.19 set_scp_mpu(),
 * emi/submodule/mpu_v1.c and emi/mt6761/mt_emi_api.h. The secure monitor
 * accepts physical page numbers but returns DRAM-relative pages.
 */
#ifndef MT6761_SCP_MPU_H
#define MT6761_SCP_MPU_H

#include <linux/errno.h>
#include <linux/types.h>

#define CM4_REGION	6
#define CM4_PAGE_BASE	0x4000
#define CM4_FORBID_ALL	0xb6db6dU
#define CM4_AP_AND_SCP	(CM4_FORBID_ALL & ~(7U | (7U << 9)))

struct cm4_policy {
	u32 first;
	u32 last;
	u32 permissions[2];
};

static inline int cm4_policy_check(const struct cm4_policy *state, u32 base)
{
	u32 first = (base >> 16) - CM4_PAGE_BASE;

	if ((base & 0xffffff) || base < 0x40000000 || base > 0x8f000000)
		return -EINVAL;
	if (!state->first && !state->last && !state->permissions[0] &&
	    !state->permissions[1])
		return -ENOENT;
	if (state->first != first || state->last != first + 47)
		return -EBUSY;
	if (state->permissions[0] != CM4_AP_AND_SCP ||
	    state->permissions[1] != CM4_FORBID_ALL)
		return -EACCES;
	return 0;
}

#endif
