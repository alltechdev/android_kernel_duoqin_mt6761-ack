/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 LK v3 modem handoff, decoded from the MediaTek CCCI wire ABI. */
#ifndef MT6761_MD1_H
#define MT6761_MD1_H

#include <linux/errno.h>
#include <linux/string.h>
#include <linux/unaligned.h>

struct md1_region {
	u64 base;
	u32 size;
};

struct md1_layout {
	struct md1_region image;
	struct md1_region nc;
	struct md1_region cache;
	u8 type;
};

static inline int md1_parse_tags(const u8 *buf, u32 len, u32 count,
				 struct md1_layout *layout)
{
	struct md1_layout result = {};
	const u8 *hdr = NULL, *smem = NULL, *cache = NULL, *ccb = NULL;
	u32 pos = 0, n = 0, i, off, size, next;
	u64 base;

	if (!len || len >= 65536 || !count || count > len / 76)
		return -EINVAL;

	for (i = 0; i < count; i++) {
		const char *name;
		const u8 *data;

		if (len - pos < 76)
			return -EINVAL;
		name = (const char *)buf + pos;
		if (!memchr(name, 0, 64))
			return -EINVAL;
		off = get_unaligned_le32(buf + pos + 64);
		size = get_unaligned_le32(buf + pos + 68);
		next = get_unaligned_le32(buf + pos + 72);
		if (off != pos + 76 || size > len - off ||
		    next != ((off + size + 7) & ~7U) || next > len)
			return -EINVAL;
		data = buf + off;
		if (!strcmp(name, "hdr_count")) {
			if (n || size != 4)
				return -EINVAL;
			n = get_unaligned_le32(data);
			if (n != 1)
				return -EOPNOTSUPP;
		} else if (!strcmp(name, "hdr_tbl_inf")) {
			if (hdr || size < 24)
				return -EINVAL;
			hdr = data;
		} else if (!strcmp(name, "smem_layout")) {
			if (smem || size < 36)
				return -EINVAL;
			smem = data;
		} else if (!strcmp(name, "ccb_info")) {
			if (ccb || size < 12)
				return -EINVAL;
			ccb = data;
		} else if (!strcmp(name, "md1_bank4_cache_info")) {
			if (cache || size < 20)
				return -EINVAL;
			cache = data;
		}
		pos = next;
	}

	if (pos != len || !n || !hdr || !smem || (!cache && !ccb))
		return -ENODATA;
	if (hdr[12] || hdr[13])
		return -ENODEV;

	result.image.base = get_unaligned_le64(hdr);
	result.image.size = get_unaligned_le32(hdr + 8);
	result.type = hdr[14];
	base = get_unaligned_le64(smem);
	off = get_unaligned_le32(smem + 8);
	result.nc.base = base + off;
	result.nc.size = get_unaligned_le32(smem + 12);
	size = get_unaligned_le32(smem + 32);
	if (result.nc.base < base || off > size || result.nc.size > size - off)
		return -ERANGE;
	result.cache.base = get_unaligned_le64(cache ? cache : ccb);
	result.cache.size = get_unaligned_le32(cache ? cache + 12 : ccb + 8);
	*layout = result;
	return 0;
}

#endif
