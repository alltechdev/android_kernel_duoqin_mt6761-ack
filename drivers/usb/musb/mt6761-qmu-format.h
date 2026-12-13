/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026 alltechdev */
#ifndef MT6761_QMU_FORMAT_H
#define MT6761_QMU_FORMAT_H

#include <linux/types.h>

#define MT6761_QMU_ENDPOINTS 8U
#define MT6761_QMU_STRIDE 64U
#define MT6761_QMU_MAX_LENGTH 65535U
#define MT6761_QMU_HWO 0x01U
#define MT6761_QMU_IOC 0x80U
#define MT6761_QMU_ZLP 0x20U

/* MediaTek GPL ABI: TX high-address byte2; RX high-address byte14. */
struct mt6761_qmu_gpd {
	u8 flags;
	u8 checksum;
	__le16 tx_high_rx_allow;
	__le32 next;
	__le32 buffer;
	__le16 length;
	u8 rx_high_tx_ext;
	u8 zlp;
};

/* Returns an unowned descriptor. Caller publishes HWO after a DMA barrier. */
int mt6761_qmu_gpd_build(struct mt6761_qmu_gpd *gpd, bool receive,
			u64 buffer, u32 length, u64 next, bool zlp, bool ioc);
u64 mt6761_qmu_gpd_next(const struct mt6761_qmu_gpd *gpd, bool receive);
u64 mt6761_qmu_gpd_buffer(const struct mt6761_qmu_gpd *gpd, bool receive);
u32 mt6761_qmu_gpd_received(const struct mt6761_qmu_gpd *gpd);

#endif
