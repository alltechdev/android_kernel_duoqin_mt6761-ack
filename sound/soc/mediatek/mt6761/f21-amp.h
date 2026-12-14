/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef F21_AMP_H
#define F21_AMP_H

#include <linux/types.h>

#define F21_FW_59 "aw87xxx_acf_aw87359.bin"
#define F21_FW_C1 "aw87xxx_acf_aw87391.bin"

enum f21_mode {
	F21_OFF,
	F21_MUSIC,
	F21_RECEIVER,
	F21_MODES,
};

struct f21_family {
	const char *firmware;
	const char *product;
	const char *digest;
	unsigned int size;
	u8 id;
	u8 speaker_reg;
	u8 speaker_mask;
	u8 max_reg;
	u8 active_pairs;
	u8 off_pairs;
};

struct f21_profile {
	const u8 *data;
	unsigned int count;
};

struct f21_acf {
	struct f21_profile profiles[F21_MODES];
	const struct f21_family *family;
};

const struct f21_family *f21_family_by_id(u8 id);
int f21_parse_acf(struct f21_acf *acf, const struct f21_family *family,
		  const u8 *data, size_t len);

#endif
