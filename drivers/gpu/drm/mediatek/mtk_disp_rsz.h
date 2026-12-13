/* SPDX-License-Identifier: GPL-2.0-only */
/* Native MT6761 DISP_RSZ0 component API. Copyright 2026 alltechdev. */
#ifndef MTK_DISP_RSZ_H
#define MTK_DISP_RSZ_H

#include <linux/types.h>

struct device;
struct cmdq_pkt;

/* Pure validation for atomic_check: no allocation, clocks, MMIO or CMDQ. */
int mtk_rsz_check_scale(u32 in_w, u32 in_h, u32 out_w, u32 out_h, unsigned int bpc);
/*
 * The caller exclusively owns a not-yet-submitted packet. On error it must
 * discard the overall failed program; on success it must drain execution
 * before the final clock disable. NULL selects synchronous CPU writes.
 */
int mtk_rsz_config_scale(struct device *dev, u32 in_w, u32 in_h, u32 out_w,
			 u32 out_h, unsigned int bpc, struct cmdq_pkt *packet);
int mtk_rsz_clk_enable(struct device *dev);
void mtk_rsz_clk_disable(struct device *dev);
void mtk_rsz_config(struct device *dev, unsigned int width, unsigned int height,
		    unsigned int vrefresh, unsigned int bpc, struct cmdq_pkt *packet);
void mtk_rsz_start(struct device *dev);
void mtk_rsz_stop(struct device *dev);

#endif
