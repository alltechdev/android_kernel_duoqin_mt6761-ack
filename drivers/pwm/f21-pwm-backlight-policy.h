/* SPDX-License-Identifier: GPL-2.0-only */
/* F21 stock display brightness policy, reconstructed from pinned ARM64 instructions. */
#ifndef F21_PWM_BACKLIGHT_POLICY_H
#define F21_PWM_BACKLIGHT_POLICY_H

/* Consumer policy, independent of the PWM provider's raw hardware duty API. */
static inline int f21_pwm_backlight_map(int level, u32 maximum, u32 *width)
{
	u32 adjusted = (u32)level;

	if (maximum > 1023 || !width)
		return -EINVAL;
	if (level > 0)
		adjusted += 20U;
	if (adjusted & BIT(31))
		adjusted = 0;
	if (adjusted > maximum)
		adjusted = maximum;
	*width = adjusted;
	return 0;
}

#endif
