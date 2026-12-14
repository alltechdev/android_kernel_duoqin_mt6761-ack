/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2017 MediaTek Inc.
 * F21 Pro 4.19 at 032680ae0e12609682d8338738559392d79cbb1b.
 * drivers/misc/mediatek/base/power/{pbm_v4/mtk_pbm.c,mdpm_v1/mtk_mdpm_common.c,
 * mdpm_v1/mt6761/mtk_mdpm_platform.c,include/mdpm_v1/mt6761/mtk_mdpm_platform.h,
 * spm/mt6761/mtk_spm_vcore_dvfs.c} and eccci/{ccci_modem.c,modem_sys1.c}.
 */
#ifndef MT6761_MD1_BUDGET_H
#define MT6761_MD1_BUDGET_H

#ifdef __KERNEL__
#include <linux/io.h>
#include <linux/regmap.h>
#endif

#define MD1_DBM_END		0x10000
#define MD1_DBM_WORDS		40
#define MD1_DBM_START		(MD1_DBM_END - (MD1_DBM_WORDS + 4) * 4)
#define MD1_DBM_GUARD		0x44444444
#define MD1_SPM_DVFS_CON	0x43c
#define MD1_BOOT_MW		4000
#define MD1_FLASH_MW		3500

/* All inputs are mW. A sleeping GPU reports zero load. */
struct mt6761_pbm_load {
	u32 dlpt;
	u32 leakage;
	u32 cpu;
	u32 gpu;
	u32 cpu_floor;
	bool flash;
};

/*
 * Serialized by the MD1 worker. apply() commits the pair atomically or
 * returns an error without changing either limit. gpu == 0 skips the GPU.
 */
struct mt6761_md1_budget {
	struct regmap *spm;
	void __iomem *dbm;
	int (*apply)(void *data, u32 cpu, u32 gpu);
	void *data;
	struct mt6761_pbm_load load;
	u32 previous[5];
	u32 modem_mw;
	bool on;
	bool ready;
};

static inline int mt6761_md1_budget_init(struct mt6761_md1_budget *b, struct regmap *spm,
					 void __iomem *nc, size_t size)
{
	if (!b || !spm || !nc || size < MD1_DBM_END)
		return -EINVAL;
	if (b->dbm)
		return -EBUSY;
	b->spm = spm;
	b->dbm = nc + MD1_DBM_START;
	/* hpf_ctrl.switch_md1 starts asserted until the first MD power-off. */
	b->on = true;
	b->modem_mw = MD1_BOOT_MW;
	return 0;
}

/* Run after HS1 table validation, before ringing H2D_SRAM. */
static inline int mt6761_md1_budget_hs1(struct mt6761_md1_budget *b)
{
	static const u8 levels[][7] = {
		/* Table index followed by the six section thresholds. */
		{  0, 31, 29, 27, 21, 15, 0 },
		{  1, 21, 20, 19, 16, 13, 0 },
		{  2, 20, 18, 16, 14, 11, 0 },
		{  3, 20, 18, 16, 14, 11, 0 },
		{ 15, 21, 19, 18, 16, 13, 0 },
		{ 16, 23, 22, 20, 17, 16, 0 },
	};
	u32 words[MD1_DBM_WORDS + 4] = {};
	unsigned int i, j;

	if (!b || !b->dbm || !b->on)
		return -EINVAL;
	if (b->ready)
		return -EALREADY;
	words[0] = words[1] = MD1_DBM_GUARD;
	words[42] = words[43] = MD1_DBM_GUARD;
	for (i = 0; i < ARRAY_SIZE(levels); i++)
		for (j = 0; j < 6; j++)
			words[2 + 20 + levels[i][0]] |= (u32)levels[i][j + 1] << (5 * j);

	for (i = 0; i < ARRAY_SIZE(words); i++)
		writel_relaxed(words[i], b->dbm + 4 * i);
	/* Drain WC writes before validating the block and publishing H2D_SRAM. */
	wmb();
	for (i = 0; i < ARRAY_SIZE(words); i++)
		if (readl(b->dbm + 4 * i) != words[i])
			return -EIO;
	memset(b->previous, 0, sizeof(b->previous));
	b->ready = true;
	return 0;
}

/* Highest-power matching scenario wins. Sum the two LTE uplinks, then
 * take the largest applicable radio total. Only consume selected counters.
 */
static inline u32 mt6761_md1_meter(u32 status, void __iomem *dbm, u32 *previous)
{
	static const struct {
		u8 mask;
		u8 radios;
		u16 base;
	} modes[] = {
		{ 0x00, 0x0c,   1 }, /* standby */
		{ 0x01, 0x0c, 210 }, /* LTE 1CC */
		{ 0x02, 0x0d,  36 }, /* GSM */
		{ 0x04, 0x12,  78 }, /* 3G / C2K talking */
		{ 0x08, 0x1e,   2 }, /* paging */
		{ 0x10, 0x12, 190 }, /* data */
		{ 0x20, 0x10,  27 }, /* C2K SHDR */
		{ 0xc0, 0x0c, 342 }, /* LTE 2CC */
	};
	/* MT6761 MAX_POWER PA + RF in descending transmit sections. */
	static const u16 power[][6] = {
		{  840,  428,  340,  288, 172, 132 },
		{ 1903, 1414, 1108,  752, 486, 323 },
		{ 2223, 1755, 1303,  781, 550, 384 },
		{ 2223, 1755, 1303,  781, 550, 384 },
		{ 2394, 1858, 1456, 1077, 845, 639 },
	};
	static const u8 table[] = { 0, 1, 2, 3, 16 };
	unsigned int i, j, mode = 0;
	u32 tx[5] = {};

	for (i = 1; i < ARRAY_SIZE(modes); i++)
		if ((modes[i].mask & status) && modes[i].base >= modes[mode].base)
			mode = i;

	for (i = 0; i < ARRAY_SIZE(table); i++) {
		u32 word, changed;

		if (!(modes[mode].radios & BIT(i)))
			continue;
		word = readl(dbm + 4 * (2 + table[i]));
		changed = word ^ previous[i];
		for (j = 0; j < 6; j++) {
			if (!(changed & (0x1fU << (5 * j))))
				continue;
			tx[i] = power[i][j];
			previous[i] = word;
			break;
		}
	}
	return modes[mode].base + max(max(tx[0], tx[1]), max(tx[2] + tx[3], tx[4]));
}

static inline int mt6761_md1_allocate(struct mt6761_md1_budget *b,
				       const struct mt6761_pbm_load *load, u32 modem)
{
	u64 reserved = (u64)load->leakage + modem + (load->flash ? MD1_FLASH_MW : 0);
	u32 left = reserved < load->dlpt ? load->dlpt - reserved : 0;
	u32 cpu = left, gpu = 0;

	/* PBM v4 does not set limits before the first nonzero DLPT report. */
	if (!load->dlpt)
		return 0;
	if (!b->apply)
		return -EOPNOTSUPP;
	if (load->gpu) {
		u64 ratio = ((u64)left * 1000) / ((u64)load->cpu + load->gpu);

		cpu = ratio ? ratio * load->cpu / 1000 : 1;
		gpu = ratio ? ratio * load->gpu / 1000 : 1;
		if (cpu < load->cpu_floor)
			gpu = left > load->cpu_floor ? left - load->cpu_floor : 1;
		gpu = max(gpu, 1U);
	}
	cpu = max(max(cpu, load->cpu_floor), 1U);
	return b->apply(b->data, cpu, gpu);
}

/* KR_MD1 callback. Preserve prior state if applying a transition fails. */
static inline int mt6761_md1_budget_set(void *data, bool on)
{
	struct mt6761_md1_budget *b = data;
	u32 modem = on ? MD1_BOOT_MW : 0;
	int ret;

	if (!b || !b->dbm)
		return -EINVAL;
	if (b->on == on)
		return 0;
	ret = mt6761_md1_allocate(b, &b->load, modem);
	if (ret)
		return ret;
	b->on = on;
	b->modem_mw = modem;
	b->ready = false;
	return 0;
}

/* Invoke on PBM input changes. A failed sample cannot consume TX deltas. */
static inline int mt6761_md1_budget_update(struct mt6761_md1_budget *b,
					    const struct mt6761_pbm_load *load)
{
	u32 previous[5], status, modem;
	int ret;

	if (!b || !b->dbm || !load)
		return -EINVAL;
	modem = b->on ? MD1_BOOT_MW : 0;
	memcpy(previous, b->previous, sizeof(previous));
	if (b->on && b->ready) {
		if (readl(b->dbm) != MD1_DBM_GUARD || readl(b->dbm + 4) != MD1_DBM_GUARD ||
		    readl(b->dbm + 168) != MD1_DBM_GUARD || readl(b->dbm + 172) != MD1_DBM_GUARD)
			return -EIO;
		ret = regmap_read(b->spm, MD1_SPM_DVFS_CON, &status);
		if (ret)
			return ret;
		modem = mt6761_md1_meter(status, b->dbm, previous);
	}
	ret = mt6761_md1_allocate(b, load, modem);
	if (ret)
		return ret;
	memcpy(b->previous, previous, sizeof(previous));
	b->load = *load;
	b->modem_mw = modem;
	return 0;
}

#endif
