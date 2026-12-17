/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2016-2019 MediaTek Inc.
 * MD6293 ABI adapted from the F21 Pro 4.19 kernel at
 * 032680ae0e12609682d8338738559392d79cbb1b, drivers/misc/mediatek:
 * ccci_util/ccci_util_lib_fo.c, eccci/{ccci_modem.c,inc/ccci_modem.h,
 * ccci_common_config.h,inc/ccci_bm.h,hif/ccci_hif_ccif.c,port/port_smem.c}.
 *
 * Only ordinary, private RAM is accessed. The caller validates the LK
 * reservations against the live DT before publishing anything to MD1.
 */
#ifndef MT6761_CCIF_RUNTIME_H
#define MT6761_CCIF_RUNTIME_H

#include "mt6761-ccif-ring.h"
#include "mt6761-md1.h"

enum mt6761_ccif_feature {
	MT6761_RT_BOOT = 0,
	MT6761_RT_EXCEPTION = 1,
	MT6761_RT_CCIF = 2,
	MT6761_RT_DMA_REMAP = 5,
	MT6761_RT_32K_LESS = 6,
	MT6761_RT_RANDOM = 7,
	MT6761_RT_GPS_CLOCK = 8,
	MT6761_RT_SBP = 9,
	MT6761_RT_CCCI = 10,
	MT6761_RT_TIME = 11,
	MT6761_RT_C2K = 12,
	MT6761_RT_IMAGE = 13,
	MT6761_RT_SCP = 14,
	MT6761_RT_CCB = 15,
	MT6761_RT_DHL = 16,
	MT6761_RT_NETD = 17,
	MT6761_RT_USB = 18,
	MT6761_RT_EPOF = 19,
	MT6761_RT_MTU = 20,
	MT6761_RT_LWA = 25,
	MT6761_RT_AUDIO = 26,
	MT6761_RT_MULTI_MPU = 27,
	MT6761_RT_CCIF_EXP = 28,
	MT6761_RT_PHY = 29,
	MT6761_RT_CONSYS = 30,
	MT6761_RT_MTEE = 32,
	MT6761_RT_POS = 33,
	MT6761_RT_UDC = 34,
};

struct mt6761_ccif_bank4 {
	struct mt6761_ccif_runtime view;
	u32 image_base;
	u32 image_size;
	u32 cache_offset;
	u32 dfd;
	u32 udc_nc;
	u32 udc_cache;
	u32 pos;
	u32 padding;
	u32 phy;
	u32 mtee;
};

struct mt6761_ccif_inputs {
	/* Bit N means the AP driver actually implements and has initialized N. */
	u64 ready;
	u64 seconds;
	s32 timezone;
	s32 dst;
	u32 random_seed;
	u32 sbp;
	u32 world_mode;
	u32 c2k_flags;
	u8 boot_mode;
	u8 logging_mode;
};

#define MT6761_CCIF_BANK4_BASE		0x40000000U
#define MT6761_CCIF_AUDIO_OFFSET	(108U * 1024)
#define MT6761_CCIF_AUDIO_BYTES		(52U * 1024)
#define MT6761_CCIF_DFD_OFFSET		0x100000U
#define MT6761_CCIF_RAW_OFFSET		0x200000U
/* port_smem.c sizes after rounding each DHL, monitor and META user to 4 KiB. */
#define MT6761_CCIF_CCB_USED		((448U + 32 + 1024) * 1024)

static inline bool mt6761_ccif_valid_region(const struct md1_region *r)
{
	return r->size && r->base && r->base <= (1ULL << 32) - r->size;
}

static inline bool mt6761_ccif_overlap(const struct md1_region *a, const struct md1_region *b)
{
	return a->base < b->base + b->size && b->base < a->base + a->size;
}

/* 4.19 ccci_md_config: MD-view NC uses a 32 MiB remap, cache a 1 MiB remap. */
static inline int mt6761_ccif_translate(const struct md1_layout *layout,
					struct mt6761_ccif_bank4 *bank)
{
	struct mt6761_ccif_runtime view = {};
	u64 cache, nc_used;

	if (!layout || !bank)
		return -EINVAL;
	if (!mt6761_ccif_valid_region(&layout->image) ||
	    !mt6761_ccif_valid_region(&layout->nc) ||
	    !mt6761_ccif_valid_region(&layout->cache) ||
	    mt6761_ccif_overlap(&layout->image, &layout->nc) ||
	    mt6761_ccif_overlap(&layout->image, &layout->cache) ||
	    mt6761_ccif_overlap(&layout->nc, &layout->cache))
		return -ERANGE;

	nc_used = (u64)MT6761_CCIF_DFD_OFFSET + bank->dfd + bank->udc_nc +
		  bank->pos + bank->padding + bank->phy;
	if (nc_used > layout->nc.size || bank->image_size > layout->image.size ||
	    layout->cache.size < (u64)MT6761_CCIF_RAW_OFFSET + bank->udc_cache ||
	    !bank->cache_offset || (bank->cache_offset & 0xfffff))
		return -ERANGE;
	view.nc_base = MT6761_CCIF_BANK4_BASE + (layout->nc.base & 0x1ffffff);
	view.nc_size = layout->nc.size;
	cache = (u64)MT6761_CCIF_BANK4_BASE + bank->cache_offset + (layout->cache.base & 0xfffff);
	if ((u64)view.nc_base + view.nc_size > cache ||
	    cache + layout->cache.size > (1ULL << 32))
		return -ERANGE;
	view.cache_base = cache;
	view.cache_size = layout->cache.size;
	bank->image_base = layout->image.base;
	bank->view = view;
	return 0;
}

/* md1_parse_tags validates the complete v3 tag chain before this second pass. */
static inline int mt6761_ccif_parse_bank4(const u8 *tags, u32 len, u32 count,
					  struct md1_layout *layout,
					  struct mt6761_ccif_bank4 *bank)
{
	struct mt6761_ccif_bank4 b = { .cache_offset = 0x08000000, .dfd = 448 * 1024 };
	struct md1_layout parsed;
	u32 i, pos = 0, seen = 0;
	int ret;

	if (!tags || !layout || !bank)
		return -EINVAL;
	ret = md1_parse_tags(tags, len, count, &parsed);
	if (ret)
		return ret;
	for (i = 0; i < count; i++) {
		const char *name = (const char *)tags + pos;
		const u8 *p = tags + pos + 76;
		u32 n = get_unaligned_le32(tags + pos + 68);
		u32 bit, value = n == 4 ? get_unaligned_le32(p) : 0;

		pos = get_unaligned_le32(tags + pos + 72);
		/* The misspelling of cache is part of the LK wire ABI. */
		if (!strcmp(name, "md1_smem_cahce_offset")) {
			bit = 1;
			b.cache_offset = value;
		} else if (!strcmp(name, "md1img")) {
			bit = 2;
			b.image_size = value;
		} else if (!strcmp(name, "smem_dfd_size")) {
			bit = 4;
			b.dfd = value;
		} else if (!strcmp(name, "md1_phy_cap")) {
			bit = 8;
			b.phy = value;
		} else if (!strcmp(name, "smem_amms_pos_size")) {
			bit = 16;
			b.pos = value;
		} else if (!strcmp(name, "smem_align_padding_size")) {
			bit = 32;
			b.padding = value;
		} else if (!strcmp(name, "mtee_support")) {
			bit = 64;
			b.mtee = value;
		} else if (!strcmp(name, "udc_layout")) {
			if (n != 8)
				return -EINVAL;
			bit = 128;
			b.udc_nc = get_unaligned_le32(p);
			b.udc_cache = get_unaligned_le32(p + 4);
		} else {
			continue;
		}
		if ((seen & bit) || (bit != 128 && n != 4))
			return -EINVAL;
		seen |= bit;
	}
	ret = mt6761_ccif_translate(&parsed, &b);
	if (ret)
		return ret;
	*layout = parsed;
	*bank = b;
	return 0;
}

/* Return payload bytes or -EOPNOTSUPP. All numeric payloads are LE32 words. */
static inline int mt6761_ccif_payload(u8 id, const struct mt6761_ccif_bank4 *b,
				       const struct mt6761_ccif_inputs *in, u32 words[4])
{
	const struct mt6761_ccif_runtime *rt = &b->view;
	u32 nc = rt->nc_base, cache = rt->cache_base;
	u32 raw = rt->cache_size - MT6761_CCIF_RAW_OFFSET - b->udc_cache;
	u32 udc = nc + MT6761_CCIF_DFD_OFFSET + b->dfd;
	u32 phy = udc + b->udc_nc + b->pos + b->padding;
	struct mt6761_ccif_ring last;
	int ret;

	memset(words, 0, 4 * sizeof(u32));
	switch (id) {
	case MT6761_RT_BOOT:
		/* CCCI_CONTROL_RX = 0. Attributes and ready ID are reserved. */
		words[1] = (in->logging_mode << 8) | in->boot_mode;
		return 16;
	case MT6761_RT_EXCEPTION:
		words[0] = nc;
		words[1] = 64 * 1024;
		return 8;
	case MT6761_RT_CCIF:
		/* md_ccif_ring_buf_init replaces only the normal bank's size. */
		ret = mt6761_ccif_layout(false, MT6761_CCIF_QUEUES - 1,
					 MT6761_CCIF_NORMAL_BYTES, &last);
		if (ret)
			return ret;
		words[0] = nc + MT6761_CCIF_NORMAL_OFFSET;
		words[1] = last.tx.offset + last.tx.length + 8;
		return 8;
	case MT6761_RT_CCIF_EXP:
		words[0] = nc + MT6761_CCIF_EXP_OFFSET;
		words[1] = MT6761_CCIF_EXP_BYTES;
		return 8;
	case MT6761_RT_DMA_REMAP:
	case MT6761_RT_32K_LESS:
	case MT6761_RT_GPS_CLOCK:
	case MT6761_RT_EPOF:
		/* These stock capability records have 16 reserved bytes. */
		return 16;
	case MT6761_RT_RANDOM:
		words[0] = in->random_seed;
		return 16;
	case MT6761_RT_SBP:
		words[0] = in->sbp;
		words[1] = in->world_mode;
		return 16;
	case MT6761_RT_CCCI:
		words[0] = 3; /* RX sequence checks and MD status polling */
		return 16;
	case MT6761_RT_TIME:
		words[0] = (u32)in->seconds;
		words[1] = in->seconds >> 32;
		words[2] = in->timezone;
		words[3] = in->dst;
		return 16;
	case MT6761_RT_C2K:
		words[0] = in->c2k_flags;
		return 16;
	case MT6761_RT_IMAGE:
		if (!b->image_size)
			return -EOPNOTSUPP;
		words[0] = b->image_base;
		words[1] = b->image_size;
		return 8;
	case MT6761_RT_SCP:
		words[0] = nc + 64 * 1024;
		words[1] = 32 * 1024;
		return 8;
	case MT6761_RT_CCB:
		words[0] = nc + 96 * 1024;
		words[1] = 4096;
		words[2] = cache;
		words[3] = MT6761_CCIF_CCB_USED;
		return 16;
	case MT6761_RT_DHL:
	case MT6761_RT_CONSYS:
		if (!raw)
			return -EOPNOTSUPP;
		/* For 6293 RAW_MD_CONSYS retains its original zero offset. */
		words[0] = cache + (id == MT6761_RT_DHL ? MT6761_CCIF_RAW_OFFSET : 0);
		words[1] = raw;
		return 8;
	case MT6761_RT_NETD:
	case MT6761_RT_USB:
		words[0] = nc + (id == MT6761_RT_NETD ? 100 : 104) * 1024;
		words[1] = 4096;
		return 8;
	case MT6761_RT_MTU:
		words[0] = 3584 - 16; /* NET_RX_BUF minus CCCI header */
		return 4;
	case MT6761_RT_LWA:
		/* Stock MD6293 reports an empty LWA range before PHY capture. */
		words[0] = phy;
		return 8;
	case MT6761_RT_AUDIO:
		words[0] = nc + MT6761_CCIF_AUDIO_OFFSET;
		words[1] = MT6761_CCIF_AUDIO_BYTES;
		return 8;
	case MT6761_RT_MULTI_MPU:
		return 0;
	case MT6761_RT_PHY:
		if (!b->phy)
			return -EOPNOTSUPP;
		words[0] = phy;
		words[1] = b->phy;
		return 8;
	case MT6761_RT_MTEE:
		words[0] = b->mtee;
		return 4;
	case MT6761_RT_POS:
		if (!b->pos)
			return -EOPNOTSUPP;
		words[0] = udc + b->udc_nc;
		words[1] = b->pos;
		return 8;
	case MT6761_RT_UDC:
		if (!b->udc_nc || !b->udc_cache)
			return -EOPNOTSUPP;
		words[0] = udc;
		words[1] = b->udc_nc;
		words[2] = cache + rt->cache_size - b->udc_cache;
		words[3] = b->udc_cache;
		return 16;
	default:
		return -EOPNOTSUPP;
	}
}

/*
 * Serialize all 64 records into the AP half of runtime SMEM. Pass a bank
 * returned by mt6761_ccif_parse_bank4(). No cursor or reply is published
 * on failure. Use the returned view with mt6761_ccif_build_reply().
 */
static inline int mt6761_ccif_build_table(u8 *dst, u32 room, const struct mt6761_ccif_hs1 *hs,
					   const struct mt6761_ccif_bank4 *bank,
					   const struct mt6761_ccif_inputs *in,
					   struct mt6761_ccif_runtime *reply)
{
	struct mt6761_ccif_runtime result;
	u8 status[64], sizes[64];
	u32 i, j, used = 0, words[4];

	if (!dst || !hs || !bank || !in || !reply)
		return -EINVAL;
	result = bank->view;
	result.multi_mpu = false;
	for (i = 0; i < 64; i++) {
		u8 request = hs->features[i];
		u8 mask = request & 15;
		int len = 0;

		status[i] = 0;
		if (mask > 4)
			return -EPROTO;
		if (!mask) {
			status[i] = request;
		} else if (mask >= 2) {
			len = -EOPNOTSUPP;
			if ((in->ready & (1ULL << i)) && (mask != 3 || request == 3))
				len = mt6761_ccif_payload(i, bank, in, words);
			if (len < 0) {
				if (mask == 2)
					return len;
				status[i] = 1;
				len = 0;
			} else {
				/* AP version 0. Stock echoes mandatory MD versions. */
				status[i] = mask == 2 ? request : 2;
				if (i == MT6761_RT_MULTI_MPU)
					result.multi_mpu = true;
			}
		}
		/* MD NOT_SUPPORT (1) leaves the stock zeroed response intact. */
		sizes[i] = len;
		used += 8 + len;
	}
	if (used > room || used > MT6761_CCIF_RUNTIME_HALF)
		return -ENOSPC;
	used = 0;
	for (i = 0; i < 64; i++) {
		dst[used] = i;
		dst[used + 1] = status[i];
		put_unaligned_le16(0, dst + used + 2);
		put_unaligned_le32(sizes[i], dst + used + 4);
		if (sizes[i]) {
			mt6761_ccif_payload(i, bank, in, words);
			for (j = 0; j < sizes[i] / 4; j++)
				put_unaligned_le32(words[j], dst + used + 8 + j * 4);
		}
		used += 8 + sizes[i];
	}
	*reply = result;
	return used;
}

#endif /* MT6761_CCIF_RUNTIME_H */
