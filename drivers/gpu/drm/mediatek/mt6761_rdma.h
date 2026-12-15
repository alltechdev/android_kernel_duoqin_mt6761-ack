/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 RDMA policy derived from MediaTek ddp_rdma_ex.c (c) 2019 MediaTek. */
#ifndef MT6761_RDMA_H
#define MT6761_RDMA_H

#include <linux/types.h>

struct device;
struct platform_driver;
extern struct platform_driver mt6761_disp_rdma_driver;
struct cmdq_pkt;

/* Explicit policy inputs: SRAM flags require exclusive ownership by caller.
 * RDMA0's stock consume-rate calculation uses 60Hz regardless of context fps.
 * Panel bpp is independent of the memory input format. Zero debug values use
 * the original 4/6/7/30/35us defaults; urgent values are in tenths of a us.
 */
struct mt6761_rdma_golden {
	u32 dst_width, dst_height, rdma_width, rdma_height, bpp;
	u32 mmsys_clk;
	bool is_dc, is_wrot_sram, is_rsz_sram, video;
	u32 ultra_low_us, ultra_high_us, pre_high_us, urgent_low_us, urgent_high_us;
};

struct mt6761_rdma_config {
	u32 width, height, format, pitch;
	u64 address;
	bool memory, secure; /* secure handle translation requires a real secure CMDQ provider */
	u32 yuv_range; /* stock 0=BT601 full, 1=BT601 limited, 2=BT709 */
	u32 left, right, top, bottom;
	struct mt6761_rdma_golden golden;
};

int mtk_rdma_check_f21(const struct mt6761_rdma_config *config);
int mtk_rdma_config_f21(struct device *dev, const struct mt6761_rdma_config *config,
			struct cmdq_pkt *packet);

/* The caller owns one not-yet-submitted packet. On append failure the packet
 * suffix is rolled back. Submit/drain or halt the whole packet before calling
 * completion; a queued configuration is not reported as hardware-applied.
 */
int mtk_rdma_packet_complete_f21(struct device *dev, struct cmdq_pkt *packet,
			       int execution_status);
int mtk_rdma_start_f21(struct device *dev);
int mtk_rdma_stop_f21(struct device *dev);
int mtk_rdma_reset_f21(struct device *dev);
int mtk_rdma_clk_disable_f21(struct device *dev);

/* Raw register representation matches stock color-matrix/pre/post ABI. */
struct mt6761_rdma_matrix {
	u32 coefficient[9], pre[3], post[3];
};
int mtk_rdma_matrix_set_f21(struct device *dev, const struct mt6761_rdma_matrix *matrix,
			   struct cmdq_pkt *packet);
int mtk_rdma_matrix_enable_f21(struct device *dev, bool enable, struct cmdq_pkt *packet);
int mtk_rdma_target_line_f21(struct device *dev, u32 line, struct cmdq_pkt *packet);
/* Queue only after stream EOF, then drain/halt and use packet_complete_f21. */
int mtk_rdma_reset_cmdq_f21(struct device *dev, struct cmdq_pkt *packet);

/* IRQ callbacks execute in hard-IRQ context and must not sleep. Unregister and
 * counts access are process-context operations; unregister synchronizes IRQ.
 */
void mtk_rdma_register_irq_cb_f21(struct device *dev,
				void (*callback)(u32 status, void *data), void *data);
void mtk_rdma_unregister_irq_cb_f21(struct device *dev);
void mtk_rdma_wait_frame_f21(struct device *dev);
int mtk_rdma_irq_counts_f21(struct device *dev, u32 counts[7]);

#endif
