/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef F21_CAMERA_SENINF_H
#define F21_CAMERA_SENINF_H

#include "f21-camera-csi.h"

/* F21 default CSI-2 input only. No mux output, IRQ handler or DMA. */
struct f21_seninf_field {
	u32 offset;
	u32 mask;
	u32 bits;
};

static inline int f21_seninf_apply(const struct f21_csi_io *io, u32 base,
				   const struct f21_seninf_field *fields,
				   unsigned int count, bool cleanup)
{
	unsigned int i;
	int err = 0;

	for (i = 0; i < count; i++) {
		int ret = io->update(io->ctx, false, base + fields[i].offset,
				     fields[i].mask, fields[i].bits);

		if (ret && !cleanup)
			return ret;
		if (ret && !err)
			err = ret;
	}
	return err;
}

static inline int f21_seninf_input(const struct f21_csi_io *io, bool rear, bool on)
{
	const struct f21_seninf_field top[] = {
		{ 0, 1, 0 },
		{ 0, 0x700, 0x200 },
		{ 0, 0x80000000, on ? 0x80000000 : 0 },
	};
	const struct f21_seninf_field input[] = {
		{ 0x200, 1, on },
		{ 0x200, 0x70000000, 0 },
		{ 0x200, 0xf000, 0 },
		{ 0x204, 0x40, on ? 0x40 : 0 },
		{ 0x204, 0x20, 0 },
		{ 0xa00, 0x1f, 0 },
	};
	int ret, err;

	ret = f21_seninf_apply(io, rear ? 0x24 : 0x1c, top, ARRAY_SIZE(top), !on);
	if (on && ret)
		return ret;
	err = f21_seninf_apply(io, rear ? 0x4000 : 0, input, ARRAY_SIZE(input) - on, !on);
	return ret ?: err;
}

static inline int f21_seninf_lanes(const struct f21_csi_io *io, bool rear)
{
	static const struct f21_seninf_field mapping[] = {
		{ 0x824, 0x03000000, 0x01000000 },
		{ 0x824, 0x0c000000, 0x08000000 },
		{ 0x824, 0x30000000, 0 },
		{ 0x824, 0xc0000000, 0xc0000000 },
	};
	const struct f21_seninf_field settings[] = {
		{ 0xa0c, ~0U, 0 },
		{ 0xa08, ~0U, 0x1500 },
		{ 0xa00, 0x08000000, 0 },
		{ 0xa00, 0x80, 0 },
		{ 0xa00, rear ? 0x13 : 0x11, rear ? 0x13 : 0x11 },
		{ 0xa00, 0x02000000, 0x02000000 },
		{ 0xa40, 0xff, 0x1b },
		{ 0xa74, 0x400, 0 },
		{ 0xa74, 0x800, 0 },
		{ 0xa74, 7, 3 },
		{ 0xae8, 0xff, 0 },
		{ 0xae8, 0x700, 0 },
		{ 0xb20, 0xffff, 0xff00 },
		{ 0xb20, 0xffff0000, 0x1d0000 },
		{ 0xa20, 1, 0 },
		{ 0xa18, ~0U, 0x8000001a },
		{ 0xa10, ~0U, ~0U },
		{ 0xa14, ~0U, ~0U },
		{ 0xb10, ~0U, 0x1f },
	};
	u32 base = rear ? 0x4000 : 0;
	int ret;

	ret = f21_seninf_apply(io, base, mapping, ARRAY_SIZE(mapping), false);
	if (ret)
		return ret;
	io->wait(30);
	return f21_seninf_apply(io, base, settings, ARRAY_SIZE(settings), false);
}

#endif
