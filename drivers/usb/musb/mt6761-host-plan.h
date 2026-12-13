/* SPDX-License-Identifier: GPL-2.0-only */
/* F21 USB endpoint groups after successful mt_usb_probe. Copyright 2026 alltechdev */
#ifndef MT6761_MUSB_HOST_PLAN_H
#define MT6761_MUSB_HOST_PLAN_H

#define MT6761_ISO_LAST_EP	1
#define MT6761_ISO_DESCRIPTORS	248
#define MT6761_DATA_DESCRIPTORS	36

/* Bits 0..7 represent EP1..8 in the requested direction. Stock reserves
 * the large ring for ISO first. A fallback outside group A loses QMU.
 * Bulk and interrupt use every ordinary endpoint before borrowing EP1.
 */
static inline int mt6761_host_choose(unsigned int busy, int iso)
{
	unsigned int i;

	for (i = 0; i < 8; i++) {
		unsigned int bit = iso ? i : (i + MT6761_ISO_LAST_EP) % 8;

		if (!(busy & (1U << bit)))
			return bit + 1;
	}
	return 0;
}

#endif
