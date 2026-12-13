/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 DPHY timing derived from MediaTek2019 ddp_dsi.c.
 * Native DRM adaptation, Copyright 2026 alltechdev.
 */
#ifndef MTK_DSI_MT6761_H
#define MTK_DSI_MT6761_H

/* Rate is the actual CCF lane bit rate. Round up to the legacy MHz units. */
static inline void mt6761_dsi_dphy_words(unsigned long rate, u32 words[4])
{
	u32 mhz = DIV_ROUND_UP(rate, 1000000);
	u32 ui = 1000 / mhz + 1;
	u32 cycle = 8000 / mhz + 1;
	u32 trail = max(1U, (4 * ui + 80) * mhz / 8000 + 1);
	u32 prepare = max(1U, (64 + 5 * ui) / cycle + 1);
	u32 zero = (200 + 10 * ui) / cycle;
	u32 lpx = max(1U, mhz * 75 / 8000 + 1);
	u32 clk_trail = max(2U, 100 * mhz / 8000 + 1);
	u32 clk_zero = 400 / cycle;
	u32 clk_prepare = max(1U, 80 * mhz / 8000);
	u32 clk_post = (96 + 52 * ui) / cycle;

	if (prepare < zero)
		zero -= prepare;
	words[0] = lpx | (prepare << 8) | (zero << 16) | (trail << 24);
	words[1] = 4 * lpx | ((3 * lpx / 2) << 8) | (5 * lpx << 16) | (2 * lpx << 24);
	words[2] = BIT(8) | (clk_zero << 16) | (clk_trail << 24);
	words[3] = clk_prepare | (clk_post << 8) | (2 * lpx << 16);
}

/* Original CPU-path video words are rounded to4bytes after packet overhead. */
static inline int mt6761_dsi_video_words(u32 hsync, u32 hback, u32 hfront,
					 u32 bytes_per_pixel, bool sync_pulse, u32 words[3])
{
	u32 sync = hsync * bytes_per_pixel;
	u32 back = (hback + (sync_pulse ? 0 : hsync)) * bytes_per_pixel;
	u32 front = hfront * bytes_per_pixel;

	if (sync < 10 || back < 10 || front < 12)
		return -EINVAL;
	words[0] = round_up(sync - (sync_pulse ? 10 : 4), 4);
	words[1] = round_up(back - 10, 4);
	words[2] = round_up(front - 12, 4);
	if (words[0] > 4095 || words[1] > 4095 || words[2] > 4095)
		return -ERANGE;
	return 0;
}

#endif
