/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_MD1_FEATURES_H
#define MT6761_MD1_FEATURES_H

#include "mt6761-ccif-runtime.h"

struct mt6761_md1_power;
struct mt6761_md1_shmem;

struct mt6761_md1_features {
	struct md1_layout layout;
	struct mt6761_ccif_bank4 bank;
	u32 support;
	u32 c2k_mode;
	u32 image_type;
	bool eccci_c2k;
	u8 boot_mode;
	bool cleared;
	/* SET_BOOT_DATA and IPC time zone, initially zero as in CCCI. */
	u8 logging_mode;
	u32 sbp;
	u32 dump_mask;
	s32 timezone;
	s32 dst;
};

/* F21 eccci/ccci_modem.c: ccci_md_set_boot_data and get_booting_start_id.
 * The log selector occupies only bits 15:8 of BOOT_INFO. SBP is a full word.
 */
static inline int mt6761_md1_boot_config(struct mt6761_md1_features *f, const u32 data[16])
{
	/* Raw port dumps and custom register capture are not supported. */
	if (data[2] != ~0U && data[2] != 0xffff && data[2] != 0)
		return -EOPNOTSUPP;
	f->logging_mode = data[0] & 0xff;
	f->sbp = data[1];
	f->dump_mask = data[2] == ~0U ? f->dump_mask : data[2];
	return 0;
}

int mt6761_md1_features_parse(struct mt6761_md1_features *f, const u8 *tags,
			      u32 len, u32 count);
int mt6761_md1_features_clear(struct mt6761_md1_features *f, struct mt6761_md1_power *p);
int mt6761_md1_features_prepare(const struct mt6761_md1_features *f,
				const struct mt6761_md1_shmem *sm,
				struct mt6761_ccif_inputs *in);

#endif
