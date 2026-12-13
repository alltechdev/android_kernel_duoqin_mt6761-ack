/* SPDX-License-Identifier: GPL-2.0-only */
/* Native MT6761 OVL extensions. Copyright 2026 alltechdev. */
#ifndef MTK_DISP_OVL_MT6761_H
#define MTK_DISP_OVL_MT6761_H

#include <linux/types.h>

struct device;
struct cmdq_pkt;
struct mtk_plane_state;

/* Caller exclusively owns an unsubmitted packet and drains it before poweroff. */
int mtk_ovl_mt6761_layer_config(struct device *dev, unsigned int idx,
				struct mtk_plane_state *state, struct cmdq_pkt *packet);
int mtk_ovl_mt6761_ext_config(struct device *dev, unsigned int ext, unsigned int phy,
			      struct mtk_plane_state *state, struct cmdq_pkt *packet);
int mtk_ovl_mt6761_config_lc(struct device *dev, bool enabled, unsigned int x,
			     unsigned int y, unsigned int w, unsigned int h,
			    struct cmdq_pkt *packet);
int mtk_ovl_mt6761_golden_config(struct device *dev, bool realtime,
				 struct cmdq_pkt *packet);

/* One atomic program: ROI plus complete realtime/decoupled golden settings. */
int mtk_ovl_mt6761_config(struct device *dev, unsigned int w, unsigned int h,
			  unsigned int bpc, bool realtime, struct cmdq_pkt *packet);

struct mtk_ovl_mt6761_dim {
	u32 color;
	u16 alpha;
	u32 x;
	u32 y;
	u32 width;
	u32 height;
	bool enabled;
};

int mtk_ovl_mt6761_config_dim(struct device *dev, unsigned int idx,
			      const struct mtk_ovl_mt6761_dim *dim,
			     struct cmdq_pkt *packet);

/* Exact stock packed RGBA4444 top/bottom masks; reserved slot3 and ext slot2. */
struct mtk_ovl_mt6761_corner {
	dma_addr_t top_addr;
	dma_addr_t bottom_addr;
	u32 pitch;
	u32 width;
	u32 top_y;
	u32 top_height;
	u32 bottom_y;
	u32 bottom_height;
	bool enabled;
};

int mtk_ovl_mt6761_config_corner(struct device *dev,
				 const struct mtk_ovl_mt6761_corner *corner,
				struct cmdq_pkt *packet);

#endif
