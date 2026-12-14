// SPDX-License-Identifier: GPL-2.0-only
/*
 * F21 subset of AWINIC's ACF v1 and binary register formats.
 * Based on kernel-f21 00c2d766931a8289e35a21788546995c2373fe3b
 * sound/soc/codecs/aw87xxx/{aw87xxx_acf_bin,aw87xxx_bin_parse,aw87xxx_device}.c
 * Copyright (c) 2021 AWINIC Technology CO., LTD
 * Author: Barry <zhaozhongbo@awinic.com>
 */
#include <crypto/sha2.h>
#include <linux/hex.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "f21-amp.h"

#define ACF_HEADER	80
#define ACF_ENTRY	64
#define ACF_COUNT	4
#define BIN_HEADER	60

/* Stock ACF digests from reference-aw87391/live41.json. No generic fallback. */
static const struct f21_family families[] = {
	{
		.id = 0x59, .firmware = F21_FW_59, .product = "aw87359",
		.digest = "c9b51f923ca2f6ee4e41c57bfaa6df030834a8670ab017e5ba82d6258ed40534",
		.size = 592, .speaker_reg = 2, .speaker_mask = BIT(2),
		.max_reg = 0x70, .active_pairs = 22, .off_pairs = 2,
	}, {
		.id = 0xc1, .firmware = F21_FW_C1, .product = "aw87391",
		.digest = "d1bc9c4198ce253fd627b961c1c74a7dabf990c568320a63e39ee62b1741e853",
		.size = 818, .speaker_reg = 1, .speaker_mask = BIT(3),
		.max_reg = 0x7f, .active_pairs = 31, .off_pairs = 1,
	},
};

const struct f21_family *f21_family_by_id(u8 id)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(families); i++)
		if (families[i].id == id)
			return &families[i];
	return NULL;
}

static u8 acf_crc(const u8 *p, unsigned int size)
{
	unsigned int i;
	u8 crc = 0;

	while (size--) {
		crc ^= *p++;
		for (i = 0; i < 8; i++)
			crc = (crc >> 1) ^ ((crc & 1) ? 0x8c : 0);
	}
	return crc;
}

static bool valid_bin(const u8 *p, unsigned int size, u32 type)
{
	unsigned int i;
	u32 sum = 0;

	if (size < BIN_HEADER || get_unaligned_le32(p + 4) != 0x01000000 ||
	    get_unaligned_le32(p + 8) != type || get_unaligned_le32(p + 12) != 1)
		return false;
	for (i = 4; i < size; i++)
		sum += p[i];
	return sum == get_unaligned_le32(p);
}

static int parse_profile(struct f21_acf *acf, unsigned int id, unsigned int type,
			 const u8 *p, unsigned int size)
{
	const struct f21_family *f = acf->family;
	unsigned int i, count;
	int speaker = -1, enabled = -1;
	enum f21_mode mode;

	switch (id) {
	case 0:
		mode = F21_MUSIC;
		break;
	case 10:
		mode = F21_RECEIVER;
		break;
	case 11:
		mode = F21_OFF;
		break;
	default:
		return -EINVAL;
	}
	if (acf->profiles[mode].data)
		return -EINVAL;
	count = mode == F21_OFF ? f->off_pairs : f->active_pairs;
	if (f->id == 0xc1) {
		if (type != 4 || size != 64 + 2 * count || !valid_bin(p, size, 0) ||
		    get_unaligned_le32(p + 16) != size - BIN_HEADER ||
		    memcmp(p + 24, "AW87391", 8) || get_unaligned_le32(p + 32) != 1 ||
		    get_unaligned_le32(p + 36) != 1 || get_unaligned_le32(p + 40) != 0x58 ||
		    get_unaligned_le32(p + 60) != count)
			return -EINVAL;
		p += 64;
	} else if (type || size != 2 * count) {
		return -EINVAL;
	}

	/* Preserve repeated registers. Neither stock file contains delay opcodes. */
	for (i = 0; i < count; i++) {
		u8 reg = p[2 * i], val = p[2 * i + 1];

		if (!reg || reg > f->max_reg)
			return -EINVAL;
		if (reg == 1)
			enabled = val & 1;
		if (reg == f->speaker_reg)
			speaker = !!(val & f->speaker_mask);
	}
	if (enabled != (mode != F21_OFF) ||
	    (mode != F21_OFF && speaker != (mode == F21_MUSIC)))
		return -EINVAL;

	acf->profiles[mode].count = count;
	acf->profiles[mode].data = p;
	return 0;
}

/* Entries point into the firmware buffer, which must outlive the profiles. */
int f21_parse_acf(struct f21_acf *acf, const struct f21_family *family,
		  const u8 *data, size_t len)
{
	struct f21_acf next = { .family = family };
	u8 expected[SHA256_DIGEST_SIZE], actual[SHA256_DIGEST_SIZE];
	unsigned int pos = ACF_HEADER + ACF_COUNT * ACF_ENTRY;
	unsigned int i;

	if (!family || len != family->size || len < pos ||
	    get_unaligned_le32(data) != 0x0a15f908 ||
	    get_unaligned_le32(data + 52) != ACF_ENTRY * ACF_COUNT ||
	    get_unaligned_le32(data + 56) != ACF_COUNT ||
	    get_unaligned_le32(data + 60) != ACF_HEADER ||
	    get_unaligned_le32(data + 64) != 1)
		return -EINVAL;

	for (i = 0; i < ACF_COUNT; i++) {
		const u8 *entry = data + ACF_HEADER + ACF_ENTRY * i;
		unsigned int type = get_unaligned_le32(entry + 28);
		unsigned int size = get_unaligned_le32(entry + 32);
		const u8 *p = data + pos;

		if (get_unaligned_le32(entry) != 2 || memcmp(entry + 4, family->product, 8) ||
		    get_unaligned_le16(entry + 20) || get_unaligned_le32(entry + 22) != U32_MAX ||
		    get_unaligned_le32(entry + 36) != pos || size > len - pos ||
		    acf_crc(p, size) != get_unaligned_le32(entry + 40))
			return -EINVAL;
		if (!i) {
			/* Legacy monitor metadata is separate from the register pairs. */
			if (type != 10 || size != 164 || !valid_bin(p, size, 0x20000) ||
			    get_unaligned_le32(p + 64) != 3000 || get_unaligned_le32(p + 68) != 5 ||
			    get_unaligned_le32(p + 72) != 6)
				return -EINVAL;
		} else if (parse_profile(&next, get_unaligned_le16(entry + 26), type, p, size)) {
			return -EINVAL;
		}
		pos += size;
	}
	if (pos != len || hex2bin(expected, family->digest, sizeof(expected)))
		return -EINVAL;

	sha256(data, len, actual);
	if (memcmp(actual, expected, sizeof(actual)))
		return -EBADMSG;
	*acf = next;
	return 0;
}
