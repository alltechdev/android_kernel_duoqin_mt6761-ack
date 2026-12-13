/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2019 MediaTek Inc. Author: Joey Pan <joey.pan@mediatek.com> */
/* Exact F21 service ABI, adapted to fixed-width names for native/compat users. */
#ifndef MT6761_AAL_UAPI_H
#define MT6761_AAL_UAPI_H
#include <linux/types.h>
#include <linux/ioctl.h>
#define MT6761_AAL_HIST_BINS 33
#define MT6761_AAL_DRE_POINTS 29
#define MT6761_AAL_FORCE_UPDATE 1
struct mt6761_aal_init_regs {
	/* DRE */
	__s32 dre_map_bypass;
	/* ESS */
	__s32 cabc_gainlmt[33];
	/* DRE 3.0 Reg. */
	__s32 dre_s_lower;
	__s32 dre_s_upper;
	__s32 dre_y_lower;
	__s32 dre_y_upper;
	__s32 dre_h_lower;
	__s32 dre_h_upper;
	__s32 dre_h_slope;
	__s32 dre_s_slope;
	__s32 dre_y_slope;
	__s32 dre_x_alpha_base;
	__s32 dre_x_alpha_shift_bit;
	__s32 dre_y_alpha_base;
	__s32 dre_y_alpha_shift_bit;
	__s32 act_win_x_end;
	__s32 dre_blk_x_num;
	__s32 dre_blk_y_num;
	__s32 dre_blk_height;
	__s32 dre_blk_width;
	__s32 dre_blk_area;
	__s32 dre_blk_area_min;
	__s32 hist_bin_type;
	__s32 dre_flat_length_slope;
	__s32 dre_flat_length_th;
	__s32 act_win_y_start;
	__s32 act_win_y_end;
	__s32 blk_num_x_start;
	__s32 blk_num_x_end;
	__s32 blk_cnt_x_start;
	__s32 blk_cnt_x_end;
	__s32 blk_num_y_start;
	__s32 blk_num_y_end;
	__s32 blk_cnt_y_start;
	__s32 blk_cnt_y_end;
	__s32 last_tile_x_flag;
	__s32 last_tile_y_flag;
};

struct mt6761_aal_param {
	__s32 DREGainFltStatus[MT6761_AAL_DRE_POINTS];
	__s32 cabc_fltgain_force;	/* 10-bit ; [0,1023] */
	__s32 cabc_gainlmt[33];
	__s32 FinalBacklight;	/* 10-bit ; [0,1023] */
	__s32 allowPartial;
	__s32 refreshLatency;	/* DISP_AAL_REFRESH_LATENCY */
	__aligned_u64 dre30_gain;
};

struct mt6761_aal_hist {
	__u32 serviceFlags;
	__s32 backlight;
	__s32 colorHist;
	__u32 maxHist[MT6761_AAL_HIST_BINS];
	__s32 requestPartial;
	__aligned_u64 dre30_hist;
	__u32 panel_type;
	__s32 essStrengthIndex;
	__s32 ess_enable;
	__s32 dre_enable;
	__u32 yHist[MT6761_AAL_HIST_BINS];
};
#define MT6761_AAL_EVENTCTL _IOW('x', 15, __s32)
#define MT6761_AAL_GET_HIST _IOR('x', 16, struct mt6761_aal_hist)
#define MT6761_AAL_SET_PARAM _IOW('x', 17, struct mt6761_aal_param)
#define MT6761_AAL_INIT_REG _IOW('x', 18, struct mt6761_aal_init_regs)
#define MT6761_AAL_SMART_BACKLIGHT _IOW('x', 19, __s32)
#endif
