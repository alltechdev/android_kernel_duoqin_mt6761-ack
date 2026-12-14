// SPDX-License-Identifier: GPL-2.0-only
/*
 * F21 4.19 reference 032680ae0e12609682d8338738559392d79cbb1b
 * drivers/misc/mediatek/connectivity/wmt/common_main/
 * core/{wmt_core,wmt_ic_soc}.c, core/include/wmt_core.h,
 * platform/{mt6761.c,include/mt6761.h}, linux/wmt_dev.c.
 *
 * F21 USA 6.1.3 vendor/bin/wmt_launcher, SHA-256
 * cce022d07302994ff155dfba76202cafffe64572f47bbed272eaa1e84bba15a1.
 * Its 0x3214 table dispatches 0x6761 to soc1_0 at 0x37d4. 0x34e0,
 * 0x3554 and 0x5bf8 select by ROM low byte. 0x5cf4 and 0x5d2c split
 * count/sequence. 0x5d68 and 0x6148 clear the address low byte.
 */
#ifdef __KERNEL__
#include <crypto/sha2.h>
#include <linux/errno.h>
#include <linux/firmware.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#endif

#include "mt6761-wmt-patch.h"

struct wmt_image_spec {
	const char *name;
	unsigned int size;
	u32 address;
	unsigned int build_offset;
	u8 type;
	u8 digest[SHA256_DIGEST_SIZE];
};

static const struct wmt_image_spec specs[MT6761_IMAGE_COUNT] = {
	[MT6761_RAM_BT] = {
		.name = "soc1_0_ram_bt_1_1_hdr.bin",
		.size = 570973, .address = 0xf0080000, .build_offset = 0x68300, .type = 0,
		.digest = {
			0x38, 0x4e, 0xda, 0xa4, 0x98, 0x6e, 0xb4, 0x7b,
			0x75, 0x74, 0xdb, 0x02, 0xcd, 0x89, 0x91, 0x7d,
			0x57, 0xac, 0x9a, 0x91, 0x8d, 0x71, 0x32, 0x0a,
			0xdd, 0x94, 0xd6, 0xb0, 0x47, 0xd6, 0x6e, 0xfc,
		},
	},
	[MT6761_RAM_WIFI] = {
		.name = "soc1_0_ram_wifi_1_1_hdr.bin",
		.size = 195220, .address = 0xf0140000, .build_offset = 0x68310, .type = 3,
		.digest = {
			0x8b, 0x1d, 0x63, 0x3b, 0x52, 0xd9, 0xee, 0xd1,
			0x21, 0x65, 0x9d, 0xd1, 0xb8, 0xc1, 0xb5, 0xd0,
			0x8b, 0x1c, 0x0b, 0x41, 0x71, 0x25, 0x73, 0x54,
			0xcf, 0xd0, 0x5d, 0x8e, 0x01, 0xfe, 0xec, 0xd9,
		},
	},
	[MT6761_RAM_MCU] = {
		.name = "soc1_0_ram_mcu_1_1_hdr.bin",
		.size = 104704, .address = 0xf0000000, .build_offset = 0x68320, .type = 4,
		.digest = {
			0xf2, 0xeb, 0x81, 0x25, 0xdb, 0x5a, 0x41, 0x56,
			0x43, 0x9e, 0xf6, 0xa1, 0xc4, 0xd1, 0xb0, 0xe3,
			0x32, 0xc7, 0x1f, 0x6f, 0x0a, 0x97, 0xf2, 0x85,
			0xb6, 0x10, 0x5b, 0x90, 0x9e, 0x22, 0xbe, 0x05,
		},
	},
	[MT6761_PATCH_MCU] = {
		.name = "soc1_0_patch_mcu_1_1_hdr.bin",
		.size = 26638, .address = 0x1c000, .build_offset = 0x68330, .type = 4,
		.digest = {
			0x5b, 0x04, 0x2b, 0xbf, 0x37, 0x34, 0x98, 0xd2,
			0xd0, 0x61, 0x8a, 0xfd, 0x21, 0x68, 0xc6, 0x56,
			0x15, 0xa5, 0x8e, 0xdb, 0x36, 0xd5, 0x0b, 0xb1,
			0x43, 0x26, 0x4f, 0xa6, 0xf2, 0x43, 0xc1, 0xa1,
		},
	},
};

/* The 26608-byte PDA payload has a little-endian ones' complement sum.
 * Verify the whole file separately since the header controls placement.
 */
static bool wmt_pda_checksum(const u8 *data, size_t size)
{
	u32 sum = 0;
	size_t i;

	for (i = 30; i < size; i += 2)
		sum += get_unaligned_le16(data + i);
	while (sum >> 16)
		sum = (sum & 0xffff) + (sum >> 16);
	return (u16)~sum == get_unaligned_le16(data + 28);
}

static int wmt_validate(const struct firmware *fw, enum mt6761_wmt_image index,
			u16 hw, u16 rom, size_t emi_size)
{
	const struct wmt_image_spec *spec = &specs[index];
	u8 digest[SHA256_DIGEST_SIZE];
	const u8 *p = fw->data;
	u32 offset;

	if (fw->size != spec->size)
		return -EMSGSIZE;
	if (memcmp(p + 16, "ALPS", 4) || get_unaligned_be16(p + 20) != (hw & 0xff00) ||
	    get_unaligned_be16(p + 22) != rom)
		return -ENOEXEC;
	/* Only a single 1-of-1 image per type is present in this build. */
	if (p[24] != 0x11 || (get_unaligned_le32(p + 24) & ~0xffU) != spec->address)
		return -EPROTO;
	if (index == MT6761_PATCH_MCU) {
		if (!wmt_pda_checksum(p, fw->size))
			return -EBADMSG;
	} else {
		if (p[31] != spec->type)
			return -EPROTO;
		/* mtk_wcn_soc_rom_patch_dwn uses sizeof(struct wmt_rom_patch)
		 * (48, including u4CRC[4]) and a strict upper bound.
		 */
		offset = spec->address & 0xffffff;
		if (offset >= emi_size || fw->size - 48 >= emi_size - offset)
			return -ERANGE;
	}
	if (spec->build_offset + 16 > emi_size)
		return -ERANGE;
	sha256(p, fw->size, digest);
	return memcmp(spec->digest, digest, sizeof(digest)) ? -EBADMSG : 0;
}

void mt6761_wmt_patch_release(struct mt6761_wmt_bundle *bundle)
{
	unsigned int i;

	for (i = 0; i < MT6761_IMAGE_COUNT; i++)
		release_firmware(bundle->images[i]);
	memset(bundle, 0, sizeof(*bundle));
}

int mt6761_wmt_patch_load(struct mt6761_wmt_bundle *bundle, struct device *dev,
			  u16 soc, u32 ip, u16 hw, u16 rom, size_t emi_size)
{
	unsigned int i;
	int ret;

	if (bundle->images[0])
		return -EBUSY;
	/* wmt_core_hw_check uses the platform SoC instead of the HCR when
	 * the IP version is available. E1 and E2 share the E1 patch family.
	 */
	if (soc != 0x6761 || ip != 0x10020300 || (hw != 0x8a00 && hw != 0x8a01))
		return -ENODEV;
	for (i = 0; i < MT6761_IMAGE_COUNT; i++) {
		const struct firmware *fw;

		ret = request_firmware_direct(&fw, specs[i].name, dev);
		if (ret)
			goto fail;
		bundle->images[i] = fw;
		ret = wmt_validate(fw, i, hw, rom, emi_size);
		if (ret)
			goto fail;
	}
	for (i = 0; i < MT6761_PATCH_MCU; i++) {
		bundle->ram[i].data = bundle->images[i]->data + 48;
		bundle->ram[i].size = bundle->images[i]->size - 48;
		bundle->ram[i].offset = specs[i].address & 0xffffff;
		bundle->ram[i].build_offset = specs[i].build_offset;
	}
	bundle->patch.file = bundle->images[MT6761_PATCH_MCU]->data;
	bundle->patch.size = bundle->images[MT6761_PATCH_MCU]->size;
	put_unaligned_le32(specs[MT6761_PATCH_MCU].address, bundle->patch.address);
	bundle->hw = hw;
	bundle->rom = rom;
	return 0;
fail:
	mt6761_wmt_patch_release(bundle);
	return ret;
}

int mt6761_wmt_patch_select(void *context, const struct mt6761_wmt_versions *versions,
			    const struct mt6761_wmt_patch **patches, unsigned int *count)
{
	const struct mt6761_wmt_bundle *bundle = context;

	*count = 0;
	*patches = NULL;
	if (!bundle->patch.file)
		return -ENOENT;
	if (versions->hw_version != bundle->hw || versions->rom_version != bundle->rom)
		return -ENODEV;
	*patches = &bundle->patch;
	*count = 1;
	return 0;
}
