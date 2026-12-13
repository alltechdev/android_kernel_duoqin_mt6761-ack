/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6371 event reconstruction, preserving the MediaTek 2019 PMU IRQ filters. */
#ifndef __MT6371_IRQ_EVENTS_H
#define __MT6371_IRQ_EVENTS_H
static const u8 mt6371_irq_rising[16] = {
	0xf1, 0xf8, 0xf0, 0xf8, 0xff, 0xe3, 0xfb, 0xf8,
	0xf8, 0xcf, 0x3f, 0xe0, 0x80, 0xff, 0xc0, 0xf8,
};
static const u8 mt6371_irq_falling[16] = {
	0xf1, 0xf8, 0xf0, 0x80, 0x00, 0x00, 0x00, 0x00,
	0xf8, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};
/* Mask application remains in regmap-IRQ, after this exact stock operation. */
static inline void mt6371_reconstruct_events(u8 *events, const u8 *before,
					   const u8 *after)
{
	unsigned int i;

	for (i = 0; i < 16; i++) {
		u8 changed = before[i] ^ after[i];
		u8 valid = (after[i] & mt6371_irq_rising[i]) |
			   (~after[i] & mt6371_irq_falling[i]);

		events[i] |= changed & valid;
	}
}
#endif
