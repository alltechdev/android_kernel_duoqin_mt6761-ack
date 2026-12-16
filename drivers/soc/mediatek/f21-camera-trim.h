/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef F21_CAMERA_TRIM_H
#define F21_CAMERA_TRIM_H

#include <linux/types.h>

static inline u32 f21_trim_pair(u32 word, unsigned int shift)
{
	return ((word >> shift) & 0x1f) * 0x101;
}

/*
 * Two adjacent PHY banks, each with registers 0x08 and 0x0c.
 * Preserve the non-trim bits and leave both banks alone on missing data.
 */
static inline bool f21_camera_trim(unsigned int port, const u32 words[4],
				   u32 regs[2][2])
{
	static const unsigned char fields[3][2][4] = {
		{ { 0, 27, 22, 17 }, { 0, 12, 7, 2 } },
		{ { 1, 27, 22, 17 }, { 2, 27, 22, 17 } },
		{ { 2, 12, 7, 2 }, { 3, 27, 22, 20 } },
	};
	unsigned int bank;

	if (port >= 3 || !words[fields[port][0][0]] ||
	    !words[fields[port][1][0]])
		return false;

	for (bank = 0; bank < 2; bank++) {
		const unsigned char *f = fields[port][bank];
		u32 word = words[f[0]];

		regs[bank][0] = (regs[bank][0] & ~0x1f1f1f1fU) |
				f21_trim_pair(word, f[1]) |
				(f21_trim_pair(word, f[2]) << 16);
		regs[bank][1] = (regs[bank][1] & ~0x1f1fU) |
				f21_trim_pair(word, f[3]);
	}
	return true;
}

#endif
