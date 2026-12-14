/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The Qin F21 Pro LK inserts the MD6293 noncacheable window without no-map.
 * The AP driver needs a write-combining mapping, as in MediaTek 4.19
 * drivers/misc/mediatek/ccci_util/ccci_util_lib_fo.c (ccci_map_phy_addr).
 * Never create that mapping alongside a normal cacheable linear alias.
 */
#ifndef MT6761_F21_MD1_RESERVE_H
#define MT6761_F21_MD1_RESERVE_H

#ifdef __KERNEL__
#include <linux/init.h>
#include <linux/libfdt.h>
#include <linux/memblock.h>
#endif

#define F21_MD1_NC_BASE	0x7a000000ULL
#define F21_MD1_NC_SIZE	0x00170000ULL

static bool __init f21_md1_prop(const void *fdt, int node, const char *key,
				const void *value, int bytes)
{
	int len;
	const char *p = fdt_getprop(fdt, node, key, &len);

	return p && len == bytes && !memcmp(p, value, bytes);
}

static bool __init f21_md1_overlap(u64 base, u64 size)
{
	if (size > ~0ULL - base)
		return true;
	return size && base < F21_MD1_NC_BASE + F21_MD1_NC_SIZE &&
	       base + size > F21_MD1_NC_BASE;
}

/* Require the measured board identity and one unambiguous static LK tuple. */
static bool __init f21_md1_window(const void *fdt)
{
	const fdt32_t cells = cpu_to_fdt32(2);
	static const char board[] = "qin,f21-pro\0mediatek,mt6761";
	static const char compat[] = "mediatek,ap_md_nc_smem";
	int parent, child, len, i, nr;
	bool found = false;
	u64 base, size;

	if (!fdt || !f21_md1_prop(fdt, 0, "compatible", board, sizeof(board)))
		return false;
	parent = fdt_path_offset(fdt, "/reserved-memory");
	if (parent < 0 || !f21_md1_prop(fdt, 0, "#address-cells", &cells, sizeof(cells)) ||
	    !f21_md1_prop(fdt, 0, "#size-cells", &cells, sizeof(cells)) ||
	    !f21_md1_prop(fdt, parent, "#address-cells", &cells, sizeof(cells)) ||
	    !f21_md1_prop(fdt, parent, "#size-cells", &cells, sizeof(cells)) ||
	    !f21_md1_prop(fdt, parent, "ranges", "", 0))
		return false;

	nr = fdt_num_mem_rsv(fdt);
	if (nr < 0)
		return false;
	for (i = 0; i < nr; i++)
		if (fdt_get_mem_rsv(fdt, i, &base, &size) || f21_md1_overlap(base, size))
			return false;

	fdt_for_each_subnode(child, fdt, parent) {
		bool target = f21_md1_prop(fdt, child, "compatible", compat, sizeof(compat));
		const fdt32_t *reg = fdt_getprop(fdt, child, "reg", &len);

		if (target) {
			if (found || !reg || len != 16 ||
			    fdt_getprop(fdt, child, "no-map", NULL) ||
			    fdt_getprop(fdt, child, "reusable", NULL) ||
			    fdt_getprop(fdt, child, "size", NULL) ||
			    (fdt_getprop(fdt, child, "status", NULL) &&
			     !f21_md1_prop(fdt, child, "status", "okay", 5) &&
			     !f21_md1_prop(fdt, child, "status", "ok", 3)))
				return false;
			found = true;
		}
		if (!reg)
			continue;
		if (len <= 0 || len % 16)
			return false;
		for (; len; len -= 16, reg += 4) {
			base = ((u64)fdt32_to_cpu(reg[0]) << 32) | fdt32_to_cpu(reg[1]);
			size = ((u64)fdt32_to_cpu(reg[2]) << 32) | fdt32_to_cpu(reg[3]);
			if (target) {
				if (base != F21_MD1_NC_BASE || size != F21_MD1_NC_SIZE)
					return false;
			} else if (f21_md1_overlap(base, size)) {
				return false;
			}
		}
	}
	return found && child == -FDT_ERR_NOTFOUND;
}

/* Kernel, initrd and FDT are already reserved. Leave OF's normal reservation intact. */
static void __init f21_md1_reserve(const void *fdt)
{
	if (!f21_md1_window(fdt) ||
	    !memblock_is_region_memory(F21_MD1_NC_BASE, F21_MD1_NC_SIZE) ||
	    memblock_is_region_reserved(F21_MD1_NC_BASE, F21_MD1_NC_SIZE) ||
	    !memblock_is_map_memory(F21_MD1_NC_BASE))
		return;
	if (memblock_mark_nomap(F21_MD1_NC_BASE, F21_MD1_NC_SIZE))
		pr_err("F21 MD1 shared memory exclusion failed\n");
	else
		pr_info("F21 MD1 excluded 0x7a000000-0x7a16ffff from linear map\n");
}
#endif
