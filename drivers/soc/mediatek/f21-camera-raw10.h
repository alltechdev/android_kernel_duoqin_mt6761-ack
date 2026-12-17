/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef F21_CAMERA_RAW10_H
#define F21_CAMERA_RAW10_H

#include "f21-camera-frame.h"

enum f21_raw10 {
	F21_RAW10_UNKNOWN,
	F21_RAW10_LE,
	F21_RAW10_BE,
	F21_RAW10_CSI,
};

#define F21_PACKED_LINE (1600U / 4 * 5)
#define F21_PACKED_BYTES (F21_PACKED_LINE * F21_FRONT_ROWS)

/*
 * Input is the verified, private snapshot after shutdown. The caller
 * guarantees separate VB2 storage. Skip all padding bytes per row.
 * V4L2 10P stores four high octets then four low pairs, first pair at bit 0.
 */
#define F21_REAR_LINE (2592U / 4 * 5)
#define F21_REAR_BYTES (F21_REAR_LINE * F21_REAR_ROWS)

static inline int f21_pack_raw10(bool rear, enum f21_raw10 packing, const u8 *src, size_t length,
				 u8 *dst, size_t capacity)
{
	const unsigned int rows = rear ? F21_REAR_ROWS : F21_FRONT_ROWS;
	const unsigned int stride = rear ? F21_REAR_STRIDE : F21_FRONT_STRIDE;
	const unsigned int bytes = rear ? F21_REAR_LINE : F21_PACKED_LINE;
	unsigned int x, y;

	if (!src || !dst || length != f21_frame_span(rear) || capacity < bytes * rows)
		return -EINVAL;
	if (packing != F21_RAW10_LE && packing != F21_RAW10_BE && packing != F21_RAW10_CSI)
		return -EOPNOTSUPP;
	for (y = 0; y < rows; y++, src += stride, dst += bytes) {
		if (packing == F21_RAW10_CSI) {
			memcpy(dst, src, bytes);
			continue;
		}
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ && __SIZEOF_LONG__ == 8
		/* Both native widths give an even number of five-byte groups.
		 * Pack two at once, using one 32-bit lane per group. The high
		 * octet of pixel four is already in the fifth input byte.
		 */
		if (packing == F21_RAW10_LE && !(bytes % 10)) {
			for (x = 0; x < bytes; x += 10) {
				const u8 *p = src + x;
				u8 *d = dst + x;
				unsigned long v, high, low;
				unsigned int a, b;

				memcpy(&a, p, 4);
				memcpy(&b, p + 5, 4);
				v = a | (unsigned long)b << 32;
				high = ((v >> 2) & 0x000000ff000000ffUL) |
				       ((v >> 4) & 0x0000ff000000ff00UL) |
				       ((v >> 6) & 0x00ff000000ff0000UL) |
				       (unsigned long)p[4] << 24 | (unsigned long)p[9] << 56;
				/* Only the bottom byte of each folded lane is used. */
				low = v & 0xc0300c03c0300c03UL;
				low |= low >> 16;
				low |= low >> 8;
				a = high;
				b = high >> 32;
				memcpy(d, &a, 4);
				d[4] = low;
				memcpy(d + 5, &b, 4);
				d[9] = low >> 32;
			}
			continue;
		}
#endif
		for (x = 0; x < bytes; x += 5) {
			const u8 *p = src + x;
			u8 *d = dst + x;

			if (packing == F21_RAW10_LE) {
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
				/* Five-byte groups are unaligned. Never read beyond p[4]. */
				unsigned int v, high, low;

				memcpy(&v, p, 4);
				high = ((v >> 2) & 0xff) | ((v >> 4) & 0xff00) |
				       ((v >> 6) & 0xff0000) | (unsigned int)p[4] << 24;
				memcpy(d, &high, 4);

				/*
				 * The low pairs start at bits 0, 10, 20 and 30.
				 * Their positions within a byte are disjoint, so
				 * fold the four masked bytes into the last octet.
				 */
				low = v & 0xc0300c03U;
				low |= low >> 16;
				d[4] = low | (low >> 8);
#else
				d[0] = p[0] >> 2 | p[1] << 6;
				d[1] = p[1] >> 4 | p[2] << 4;
				d[2] = p[2] >> 6 | p[3] << 2;
				d[3] = p[4];
				d[4] = (p[0] & 3) | (p[1] & 12) | (p[2] & 48) | (p[3] & 192);
#endif
			} else {
				d[0] = p[0];
				d[1] = p[1] << 2 | p[2] >> 6;
				d[2] = p[2] << 4 | p[3] >> 4;
				d[3] = p[3] << 6 | p[4] >> 2;
				d[4] = p[1] >> 6 | (p[2] & 48) >> 2 |
				       (p[3] & 12) << 2 | (p[4] & 3) << 6;
			}
		}
	}
	return bytes * rows;
}

static inline int f21_pack_front(enum f21_raw10 packing, const u8 *src, size_t length,
				 u8 *dst, size_t capacity)
{
	return f21_pack_raw10(false, packing, src, length, dst, capacity);
}

#endif
