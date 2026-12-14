/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6761 DVFSRC tables from drivers/soc/mediatek/mtk-dvfsrc.c
 * Copyright (c) 2019 MediaTek Inc.
 */
#ifndef MT6761_DVFSRC_H
#define MT6761_DVFSRC_H

#define MT6761_DVFSRC_SW_REQ 0x04
#define MT6761_DVFSRC_LEVEL 0xdc
#define MT6761_VCORE_MASK GENMASK(3, 2)

struct mt6761_setting {
	u32 offset;
	u32 value;
};

struct mt6761_level {
	u32 vcore;
	u32 dram;
};

/* Preserve repeated writes to BASIC_CONTROL and the original MMIO order. */
static const struct mt6761_setting mt6761_lp4[] = {
	{ 0x00c, 0x00240009 },
	{ 0x014, 0x09000000 },
	{ 0x018, 0x003e362c },
	{ 0x024, 0x00000033 },
	{ 0x028, 0x0000004c },
	{ 0x03c, 0x00000007 },
	{ 0x040, 0x00000038 },
	{ 0x044, 0x000080c0 },
	{ 0x078, 0x000080c0 },
	{ 0x048, 0x000c0000 },
	{ 0x050, 0x00000036 },
	{ 0x084, 0x20000000 },
	{ 0x0d8, 0x00000014 },
	{ 0x09c, 0x00000003 },
	{ 0x0e0, 0x00010000 },
	{ 0x0e4, 0x00020101 },
	{ 0x0e8, 0x01020012 },
	{ 0x0ec, 0x02120112 },
	{ 0x0f0, 0x00230013 },
	{ 0x0f4, 0x01230113 },
	{ 0x0f8, 0x02230213 },
	{ 0x0fc, 0x03230323 },
	{ 0x300, 0x20000000 },
	{ 0x604, 0x0000000c },
	{ 0x180, 0x0000407f },
	{ 0x000, 0x0000407b },
	{ 0x000, 0x0000017b },
	{ 0x300, 0x00000000 },
};

static const struct mt6761_setting mt6761_lp3[] = {
	{ 0x00c, 0x00240009 },
	{ 0x014, 0x09000000 },
	{ 0x018, 0x00000020 },
	{ 0x024, 0x00000026 },
	{ 0x028, 0x00000033 },
	{ 0x03c, 0x00000007 },
	{ 0x040, 0x00000038 },
	{ 0x044, 0x000080c0 },
	{ 0x050, 0x00000020 },
	{ 0x084, 0x20000000 },
	{ 0x0d8, 0x00000014 },
	{ 0x09c, 0x00000003 },
	{ 0x0e0, 0x00010000 },
	{ 0x0e4, 0x00020101 },
	{ 0x0e8, 0x01020012 },
	{ 0x0ec, 0x02120112 },
	{ 0x0f0, 0x00230013 },
	{ 0x0f4, 0x01230113 },
	{ 0x0f8, 0x02230213 },
	{ 0x0fc, 0x03230323 },
	{ 0x300, 0x20000000 },
	{ 0x604, 0x0000000c },
	{ 0x180, 0x0000407f },
	{ 0x000, 0x0000407b },
	{ 0x000, 0x0000017b },
	{ 0x300, 0x00000000 },
};

static const struct mt6761_level mt6761_levels[] = {
	{ 0, 0 },
	{ 1, 0 },
	{ 1, 0 },
	{ 2, 0 },
	{ 2, 1 },
	{ 2, 0 },
	{ 2, 1 },
	{ 2, 1 },
	{ 3, 1 },
	{ 3, 2 },
	{ 3, 1 },
	{ 3, 2 },
	{ 3, 1 },
	{ 3, 2 },
	{ 3, 2 },
	{ 3, 2 },
};

static inline int mt6761_settings(u32 firmware, const struct mt6761_setting **table)
{
	switch (firmware) {
	case 0:
	case 1:
	case 3:
	case 4:
		*table = mt6761_lp4;
		return ARRAY_SIZE(mt6761_lp4);
	case 2:
		*table = mt6761_lp3;
		return ARRAY_SIZE(mt6761_lp3);
	default:
		return -EINVAL;
	}
}

/* The DRAM vote shares SW_REQ. Only replace the two VCORE bits. */
static inline int mt6761_vcore_request(u32 old, u32 gear, u32 *request)
{
	if (gear > 3)
		return -EINVAL;
	*request = (old & ~MT6761_VCORE_MASK) | (gear << 2);
	return 0;
}

/* A valid acknowledgement requires an idle target and one current level. */
static inline bool mt6761_vcore_ready(u32 status, u32 gear)
{
	u32 current_level = status >> 16;

	if ((status & 0xffff) || !is_power_of_2(current_level))
		return false;
	return mt6761_levels[__ffs(current_level)].vcore >= gear;
}

#endif
