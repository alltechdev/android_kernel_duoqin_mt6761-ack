/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef F21_CAMERA_MUX_H
#define F21_CAMERA_MUX_H

#include "f21-camera-seninf.h"

/* F21 main raw path. No change to the downstream CAM or CAMSV selection. */
static inline int f21_mux_raw(const struct f21_csi_io *io, bool rear, bool two_pixels)
{
	const struct f21_seninf_field fields[] = {
		{ 0x008, 0xf, rear ? 4 : 0 },
		{ 0xd00, 0x80000000, 0x80000000 },
		{ 0xd00, 0xf000, 0x8000 },
		{ 0xd3c, 3, 1 },
		{ 0xd3c, 0x10, 0 },
		{ 0xd00, 0x100, two_pixels ? 0x100 : 0 },
		{ 0xd00, 0x30000000, 0x20000000 },
		{ 0xd00, 0x0fc00000, 0x06c00000 },
		{ 0xd00, 0x003f0000, 0x001f0000 },
		{ 0xd00, 0x400, 0 },
		{ 0xd00, 0x200, 0 },
		{ 0xd00, 3, 3 },
		{ 0xd00, 3, 0 },
		{ 0xd3c, 0x100, 0x100 },
	};

	return f21_seninf_apply(io, 0, fields, ARRAY_SIZE(fields), false);
}

/* Always disable before changing the source, including failed setups. */
static inline int f21_mux_restore(const struct f21_csi_io *io, u32 sel, u32 ctrl, u32 ext)
{
	const struct f21_seninf_field fields[] = {
		{ 0xd00, 0x80000000, 0 },
		{ 0xd3c, 0x113, ext & 0x113 },
		{ 0x008, 0xf, sel & 0xf },
		{ 0xd00, 0xbffff703, ctrl & 0xbffff703 },
	};

	return f21_seninf_apply(io, 0, fields, ARRAY_SIZE(fields), true);
}

#endif
