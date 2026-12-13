// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2026 alltechdev
 * Original checked implementation from the MediaTek GPL QMU descriptor ABI.
 * The complete source origin/evidence is in research/ack-port/usb/qmu/.
 */
#include <linux/build_bug.h>
#include <asm/byteorder.h>
#include <linux/errno.h>
#include <linux/string.h>

#include "mt6761-qmu-format.h"

int mt6761_qmu_gpd_build(struct mt6761_qmu_gpd *gpd, bool receive,
			u64 buffer, u32 length, u64 next, bool zlp, bool ioc)
{
	u8 *bytes = (u8 *)gpd;
	u8 high, sum = MT6761_QMU_HWO;
	unsigned int i;

	BUILD_BUG_ON(sizeof(*gpd) != 16);
	if (!gpd || length > MT6761_QMU_MAX_LENGTH)
		return -EINVAL;
	/* Real rings have 32-bit SAR/CPR and 64-byte aligned slots. */
	if (!next || next > 0xffffffffULL || next & (MT6761_QMU_STRIDE - 1))
		return -ERANGE;
	if (buffer > 0xfffffffffULL ||
	    (length && length - 1 > 0xfffffffffULL - buffer))
		return -ERANGE;
	memset(gpd, 0, sizeof(*gpd));
	gpd->flags = ioc ? MT6761_QMU_IOC : 0;
	gpd->next = cpu_to_le32((u32)next);
	gpd->buffer = cpu_to_le32((u32)buffer);
	high = ((next >> 32) << 4) | ((buffer >> 32) & 15);
	if (receive) {
		gpd->tx_high_rx_allow = cpu_to_le16(length);
		gpd->rx_high_tx_ext = high;
	} else {
		gpd->tx_high_rx_allow = cpu_to_le16(high);
		gpd->length = cpu_to_le16(length);
		gpd->zlp = zlp || !length ? MT6761_QMU_ZLP : 0;
	}
	/* Include future HWO in checksum while the descriptor remains unowned. */
	for (i = 0; i < sizeof(*gpd); i++)
		sum += bytes[i];
	gpd->checksum = 255 - sum;
	return 0;
}

u64 mt6761_qmu_gpd_next(const struct mt6761_qmu_gpd *gpd, bool receive)
{
	u8 high = receive ? gpd->rx_high_tx_ext :
		(u8)le16_to_cpu(gpd->tx_high_rx_allow);

	return le32_to_cpu(gpd->next) | (u64)(high >> 4) << 32;
}

u64 mt6761_qmu_gpd_buffer(const struct mt6761_qmu_gpd *gpd, bool receive)
{
	u8 high = receive ? gpd->rx_high_tx_ext :
		(u8)le16_to_cpu(gpd->tx_high_rx_allow);

	return le32_to_cpu(gpd->buffer) | (u64)(high & 15) << 32;
}

u32 mt6761_qmu_gpd_received(const struct mt6761_qmu_gpd *gpd)
{
	return le16_to_cpu(gpd->length);
}
