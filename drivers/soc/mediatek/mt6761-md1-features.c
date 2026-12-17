// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016-2019 MediaTek Inc.
 * Adapted from F21 Pro 4.19 at 032680ae0e12609682d8338738559392d79cbb1b,
 * drivers/misc/mediatek/{ccci_util/ccci_util_lib_fo.c,eccci/ccci_modem.c,
 * eccci/ccci_rtc.c,eccci/port/port_smem.c}.
 */
#ifdef __KERNEL__
#include <linux/io.h>
#include <linux/mm.h>
#include <linux/of.h>
#include <asm/cacheflush.h>
#include "mt6761-md1-power.h"
#endif
#include "mt6761-md1-features.h"

/* F21 stock CONFIG_MTK_MD1_SUPPORT=9 (Lf/Lt/W/G), MD3 and C2K LTE mode off.
 * LK's image type (10 on the phone) is independent of this selection.
 */
#define F21_MD1_SUPPORT	9

static int md1_world_mode(u32 support, u32 *world)
{
	static const u8 legacy[] = {
		0x1b, 0x1d, 0x1f, 0x3d, 0x3f, 0x0b, 0x15,
		0x35, 0x3b, 0x2b, 0x0d, 0x2d, 0x13, 0x33,
	};
	u32 rat;

	if ((s32)support > 0 && (support & 0x5a000000) == 0x5a000000)
		rat = support & 63;
	else if (support >= 8 && support - 8 < ARRAY_SIZE(legacy))
		rat = legacy[support - 8];
	else
		return -EOPNOTSUPP;
	if (!rat)
		return -EINVAL;
	if (rat == 0x39 || rat == 0x25)
		rat = 0x3d;
	/* AP G, T, W, LT, LF, C -> MD G, T, C, W, LT, LF. */
	*world = (rat & 3) | ((rat & 0x1c) << 1) | ((rat & 0x20) >> 3);
	return 0;
}

static int md1_boot_id(u8 *id)
{
	struct device_node *chosen;
	const u8 *tag;
	u32 mode = 0;
	int len;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		chosen = of_find_node_by_path("/chosen@0");
	if (chosen) {
		tag = of_get_property(chosen, "atag,boot", &len);
		if (tag && len >= 16)
			mode = get_unaligned_le32(tag + 8);
		of_node_put(chosen);
		if (tag && len < 16)
			return -EINVAL;
	}
	if (mode == 1 || mode == 5)
		return -EOPNOTSUPP; /* META requires its own atag,mdinfo selection */
	*id = mode == 4 || mode == 6 ? 2 : 0;
	return 0;
}

int mt6761_md1_features_parse(struct mt6761_md1_features *f, const u8 *tags,
			      u32 len, u32 count)
{
	static const char * const names[] = {
		"opt_using_lk_val", "opt_md1_support", "opt_md3_support", "opt_c2k_lte_mode",
		"opt_eccci_c2k",
	};
	struct mt6761_md1_features next = {
		.support = F21_MD1_SUPPORT,
		.eccci_c2k = true,
		.dump_mask = 0xffff,
	};
	u32 opts[ARRAY_SIZE(names)] = { 0, F21_MD1_SUPPORT, 0, 0, 1 };
	u32 i, j, pos = 0, seen = 0, world;
	int ret;

	if (!f)
		return -EINVAL;
	ret = mt6761_ccif_parse_bank4(tags, len, count, &next.layout, &next.bank);
	if (ret)
		return ret;
	/* The complete v3 list, offsets and string bounds have been checked. */
	for (i = 0; i < count; i++) {
		const u8 *p = tags + pos;

		pos = get_unaligned_le32(p + 72);
		/* The header image type used by ccci_mdinit is distinct from
		 * the LK memory descriptor type and the radio mode selector.
		 */
		if (!strcmp((const char *)p, "md1_chk")) {
			const u8 *header = p + 76;

			if ((seen & BIT(ARRAY_SIZE(names))) || get_unaligned_le32(p + 68) < 24 ||
			    memcmp(header, "CHECK_HEADER", 12))
				return -EINVAL;
			seen |= BIT(ARRAY_SIZE(names));
			next.image_type = get_unaligned_le32(header + 20);
			continue;
		}
		for (j = 0; j < ARRAY_SIZE(names); j++) {
			if (strcmp((const char *)p, names[j]))
				continue;
			if ((seen & BIT(j)) || get_unaligned_le32(p + 68) != 4)
				return -EINVAL;
			seen |= BIT(j);
			opts[j] = get_unaligned_le32(p + 76);
			break;
		}
	}
	if ((s32)opts[0] > 0) {
		if (opts[2] || opts[3] > 2)
			return -EOPNOTSUPP;
		next.support = opts[1];
		next.c2k_mode = opts[3];
		next.eccci_c2k = (s32)opts[4] > 0;
	}
	ret = md1_world_mode(next.support, &world);
	if (ret)
		return ret;
	ret = md1_boot_id(&next.boot_mode);
	if (ret)
		return ret;
	*f = next;
	return 0;
}

static bool md1_same_bank(const struct mt6761_md1_features *f,
			  const struct mt6761_md1_shmem *sm)
{
	const struct mt6761_ccif_bank4 *a = &f->bank, *b = &sm->bank;

	return sm->nc && a->image_base == b->image_base && a->image_size == b->image_size &&
		a->cache_offset == b->cache_offset && a->dfd == b->dfd &&
		a->udc_nc == b->udc_nc && a->udc_cache == b->udc_cache &&
		a->pos == b->pos && a->padding == b->padding && a->phy == b->phy &&
		a->mtee == b->mtee && a->view.nc_base == b->view.nc_base &&
		a->view.nc_size == b->view.nc_size && a->view.cache_base == b->view.cache_base &&
		a->view.cache_size == b->view.cache_size;
}

static void md1_clear_cache(void *base, u32 len)
{
	memset(base, 0, len);
	dcache_clean_inval_poc((unsigned long)base, (unsigned long)base + len);
}

/*
 * The F21 MD6293 firmware expects CCB dimensions before HS2. The BSP
 * preserves this block because ccci_mdinit sets it up via the CCB ports.
 * Without those ports the AP must supply the same geometry before reset
 * release. Adapted from MediaTek's 2016 eccci/port/port_smem.c and
 * port_smem.h at the revision above. Only the 20 assigned 64-byte slots
 * are ours. Leave the remainder of the 4 KiB control region untouched.
 */
static void md1_ccb_init(void __iomem *control)
{
	static const struct {
		u32 dl_page, dl_count;
		u32 ul_page, ul_count;
	} slots[] = {
		{ 1024, 32, 1024, 32 },		/* DHL control */
		{ 20 * 1024, 6, 128, 1 },	/* exceptions */
		{ 512, 72, 1024, 32 },		/* protocol */
		{ 512, 64, 128, 1 },		/* hardware loggers */
		{ 512, 64, 128, 1 },
		{ 512, 256, 128, 1 },
		[6 ... 16] = { 128, 1, 128, 1 },
		[17] = { 128, 5, 128, 1 },	/* padding */
		[18] = { 512, 32, 1024, 16 },	/* monitor */
		[19] = { 65 * 1024, 8, 63 * 1024, 8 }, /* META */
	};
	u8 header[64] = {};
	unsigned int i;

	/* Each half starts with an empty guard and four empty indices.
	 * The modem fills in the leading guard when it opens the buffer.
	 */
	put_unaligned_le32(0xeeff0011, header + 28);
	put_unaligned_le32(0xeeff0011, header + 60);
	for (i = 0; i < ARRAY_SIZE(slots); i++) {
		put_unaligned_le32(slots[i].dl_page, header + 20);
		put_unaligned_le32(slots[i].dl_page * slots[i].dl_count, header + 24);
		put_unaligned_le32(slots[i].ul_page, header + 52);
		put_unaligned_le32(slots[i].ul_page * slots[i].ul_count, header + 56);
		memcpy_toio(control + i * sizeof(header), header, sizeof(header));
	}
}

/*
 * First boot only, under the controller owner's lock. Caller verified each LK
 * reservation against the live DT before mapping sm. Limit writes to the
 * measured F21 MD6293 layout. The NC rings have their own initializer.
 */
int mt6761_md1_features_clear(struct mt6761_md1_features *f, struct mt6761_md1_power *p)
{
	const struct md1_region *cache;
	struct mt6761_md1_shmem *sm;
	void __iomem *nc;
	void *map;
	u64 addr;
	int ret;

	if (!f || !p || !p->res || !p->spm || !p->shmem)
		return -EINVAL;
	if (f->cleared)
		return -EALREADY;
	sm = p->shmem;
	if (p->state != MD1_POWER_IDLE || p->res->access.state != MD1_OFF ||
	    p->res->cldma.state != CLDMA_STOPPED || sm->state != MD1_SM_MAPPED ||
	    sm->pending || p->domain || p->hif)
		return -EBUSY;
	cache = &f->layout.cache;
	if (!md1_same_bank(f, sm) || !mt6761_ccif_valid_region(cache) ||
	    f->layout.nc.size != 0x170000 || f->bank.view.nc_size != f->layout.nc.size ||
	    cache->size != 0x1600000 || f->bank.view.cache_size != cache->size ||
	    (cache->base & (PAGE_SIZE - 1)) || f->bank.cache_offset != 0x6000000 ||
	    f->bank.dfd != 448 * 1024 || f->bank.udc_nc || f->bank.udc_cache ||
	    f->bank.phy || f->bank.pos || f->bank.padding)
		return -ERANGE;
	for (addr = cache->base; addr < cache->base + cache->size; addr += PAGE_SIZE) {
		unsigned long pfn = addr >> PAGE_SHIFT;

		if (pfn_is_map_memory(pfn) && (!pfn_valid(pfn) || !PageReserved(pfn_to_page(pfn))))
			return -EBUSY;
	}
	map = memremap(cache->base, cache->size, MEMREMAP_WB);
	if (!map)
		return -ENOMEM;
	ret = mt6761_md1_check_domain(p, false);
	if (ret)
		goto out;
	/* Exclude the force-assert/DBM gap, audio and both rings. */
	nc = sm->nc;
	memset_io(nc, 0, 63 * 1024);
	memset_io(nc + 64 * 1024 - 176, 0, 176 + 32 * 1024);
	md1_ccb_init(nc + 96 * 1024);
	memset_io(nc + 100 * 1024, 0, 8 * 1024);
	memset_io(nc + MT6761_CCIF_DFD_OFFSET, 0, f->bank.dfd);
	md1_clear_cache(map, MT6761_CCIF_CCB_USED);
	md1_clear_cache(map + MT6761_CCIF_RAW_OFFSET, cache->size - MT6761_CCIF_RAW_OFFSET);
	/* Publish the cleared ranges before releasing the MD reset. */
	wmb();
	f->cleared = true;
out:
	memunmap(map);
	return ret;
}

int mt6761_md1_features_prepare(const struct mt6761_md1_features *f,
				const struct mt6761_md1_shmem *sm,
				struct mt6761_ccif_inputs *in)
{
	struct mt6761_ccif_inputs next = {};
	int ret;

	if (!f || !sm || !in || !md1_same_bank(f, sm))
		return -EINVAL;
	if (!f->cleared || sm->state != MD1_SM_MAPPED || sm->pending)
		return -EBUSY;
	if (f->c2k_mode > 2)
		return -EINVAL;
	ret = md1_world_mode(f->support, &next.world_mode);
	if (ret)
		return ret;
	if (f->layout.type < 8)
		next.world_mode = 0;
	next.c2k_flags = f->c2k_mode << 1;
	next.boot_mode = f->boot_mode;
	next.logging_mode = f->logging_mode;
	next.sbp = f->sbp;
	next.timezone = f->timezone;
	next.dst = f->dst;
	/* The F21 DT has no md_ccci_rtc consumer. The BSP therefore selects
	 * 32K-less mode. Memory records describe the initialized reservations,
	 * independent of the individual AP clients. The controller adds its
	 * live transport features. Never advertise sequence/polling here.
	 */
	next.ready = BIT_ULL(MT6761_RT_EXCEPTION) | BIT_ULL(MT6761_RT_DMA_REMAP) |
		BIT_ULL(MT6761_RT_32K_LESS) | BIT_ULL(MT6761_RT_GPS_CLOCK) |
		BIT_ULL(MT6761_RT_SBP) | BIT_ULL(MT6761_RT_C2K) | BIT_ULL(MT6761_RT_SCP) |
		BIT_ULL(MT6761_RT_CCB) | BIT_ULL(MT6761_RT_DHL) | BIT_ULL(MT6761_RT_NETD) |
		BIT_ULL(MT6761_RT_USB) | BIT_ULL(MT6761_RT_EPOF) | BIT_ULL(MT6761_RT_LWA) |
		BIT_ULL(MT6761_RT_AUDIO) | BIT_ULL(MT6761_RT_MULTI_MPU) |
		BIT_ULL(MT6761_RT_CONSYS) | BIT_ULL(MT6761_RT_MTEE);
	*in = next;
	return 0;
}
