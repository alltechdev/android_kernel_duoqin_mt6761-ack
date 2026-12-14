/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_WMT_PATCH_H
#define MT6761_WMT_PATCH_H

#include "mt6761-wmt-session.h"

struct firmware;

enum mt6761_wmt_image {
	MT6761_RAM_BT,
	MT6761_RAM_WIFI,
	MT6761_RAM_MCU,
	MT6761_PATCH_MCU,
	MT6761_IMAGE_COUNT
};

struct mt6761_wmt_ram {
	const u8 *data;
	unsigned int size;
	unsigned int offset;
	unsigned int build_offset;
};

struct mt6761_wmt_bundle {
	const struct firmware *images[MT6761_IMAGE_COUNT];
	struct mt6761_wmt_ram ram[MT6761_PATCH_MCU];
	struct mt6761_wmt_patch patch;
	u16 hw;
	u16 rom;
};

/*
 * Owner serializes access. Start with a zeroed bundle. Supply platform SoC
 * identity, polled CONSYS IP, MCU HW/FW IDs and actual reserved EMI size.
 * Stage the three validated RAM views in enum order before starting WMT.
 * Firmware-backed pointers remain valid until release after WMT startup.
 */
int mt6761_wmt_patch_load(struct mt6761_wmt_bundle *bundle, struct device *dev,
			  u16 soc, u32 ip, u16 hw, u16 rom, size_t emi_size);
int mt6761_wmt_patch_select(void *context, const struct mt6761_wmt_versions *versions,
			    const struct mt6761_wmt_patch **patches, unsigned int *count);
void mt6761_wmt_patch_release(struct mt6761_wmt_bundle *bundle);

#endif
