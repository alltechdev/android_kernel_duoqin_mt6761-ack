/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef F21_CAMERA_CACHE_H
#define F21_CAMERA_CACHE_H

/*
 * One contiguous IOVA, independently backed pages and a cacheable CPU alias.
 * A new allocation starts in the DMA domain. A CPU access always needs a
 * matching acquire, including readback after a previous CPU write.
 */
static bool f21_cache_acquire(struct f21_frame_slot *s)
{
	if (!s->table || !s->dma_dev || !s->page || s->cpu)
		return false;
	dma_sync_sgtable_for_cpu(s->dma_dev, s->table, DMA_BIDIRECTIONAL);
	invalidate_kernel_vmap_range(s->page, s->size);
	mb();
	s->cpu = true;
	return true;
}

static bool f21_cache_release(struct f21_frame_slot *s)
{
	if (!s->table || !s->dma_dev || !s->page || !s->cpu)
		return false;
	flush_kernel_vmap_range(s->page, s->size);
	dma_sync_sgtable_for_device(s->dma_dev, s->table, DMA_BIDIRECTIONAL);
	mb();
	s->cpu = false;
	return true;
}

/* Never call this on an address programmed into CAMSV. */
static void f21_cache_discard_unused(struct f21_frame_slot *s)
{
	if (s->cpu)
		f21_cache_release(s);
	if (s->page)
		dma_vunmap_noncontiguous(s->dma_dev, s->page);
	if (s->table)
		dma_free_noncontiguous(s->dma_dev, s->size, s->table, DMA_BIDIRECTIONAL);
	*s = (struct f21_frame_slot){};
}

static int f21_cache_alloc(struct device *dev, struct f21_frame_slot *s, size_t size)
{
	struct sg_table *table;
	dma_addr_t addr;

	if (s->page || s->table || !size || size > U32_MAX || !IS_ALIGNED(size, PAGE_SIZE))
		return -EINVAL;
	table = dma_alloc_noncontiguous(dev, size, DMA_BIDIRECTIONAL, GFP_KERNEL, 0);
	if (!table)
		return -ENOMEM;
	*s = (struct f21_frame_slot){ .dma_dev = dev, .table = table, .size = size };
	if (!table->sgl || table->nents != 1 || !table->orig_nents ||
	    sg_dma_len(table->sgl) != size)
		goto bad;
	addr = sg_dma_address(table->sgl);
	if (!addr || !IS_ALIGNED(addr, PAGE_SIZE) || addr > U32_MAX - (size - 1))
		goto bad;
	s->dma = addr;
	s->page = dma_vmap_noncontiguous(dev, size, table);
	if (!s->page || !is_vmalloc_addr(s->page) ||
	    !IS_ALIGNED((unsigned long)s->page, PAGE_SIZE))
		goto bad;
	return 0;
bad:
	f21_cache_discard_unused(s);
	return -EIO;
}

/* Compare every IOMMU translation to the backing page of the CPU alias. */
static bool f21_cache_match(struct f21_frame_slot *s, size_t off, phys_addr_t phys)
{
	struct page *page;

	if (!s->cpu || off >= s->size || !phys || !IS_ALIGNED(phys, PAGE_SIZE))
		return false;
	page = vmalloc_to_page(s->page + off);
	return page && page_to_phys(page) == phys;
}

/*
 * Only the original idle mapping diagnostic calls this. Neither test IOVA
 * is programmed into a hardware register. No address or payload is logged.
 */
static int f21_cache_probe(struct device *dev)
{
	const size_t size = PAGE_ALIGN(2592U * 2 * 1944) + 2 * PAGE_SIZE;
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct f21_frame_slot slots[2] = {};
	u64 before, handoff = 0, scan = 0;
	unsigned int i, pass;
	int ret = -ENODEV;
	size_t off;

	if (!domain || !iommu_is_dma_domain(domain))
		return ret;
	for (i = 0; i < 2; i++) {
		struct f21_frame_slot *s = &slots[i];

		ret = f21_cache_alloc(dev, s, size);
		if (ret)
			goto out;
		ret = -EIO;
		if (!f21_slots_disjoint(s, &slots[i ^ 1]) || !f21_cache_acquire(s))
			goto out;
		for (off = 0; off < size; off += PAGE_SIZE) {
			phys_addr_t phys = iommu_iova_to_phys(domain, s->dma + off);
			u32 *p = s->page + off;
			u32 tag = 0x55aa00ff ^ (off / PAGE_SIZE) ^ (i << 30);

			if (!f21_cache_match(s, off, phys))
				goto out;
			WRITE_ONCE(p[0], tag);
			WRITE_ONCE(p[PAGE_SIZE / sizeof(*p) - 1], ~tag);
		}
		if (!f21_cache_release(s))
			goto out;
	}
	/* Both tag sets must survive the complete round trip. */
	for (i = 0; i < 2; i++) {
		struct f21_frame_slot *s = &slots[i];

		if (!f21_cache_acquire(s))
			goto out;
		for (off = 0; off < size; off += PAGE_SIZE) {
			u32 *p = s->page + off;
			u32 tag = 0x55aa00ff ^ (off / PAGE_SIZE) ^ (i << 30);

			if (READ_ONCE(p[0]) != tag ||
			    READ_ONCE(p[PAGE_SIZE / sizeof(*p) - 1]) != ~tag)
				goto out;
		}
		memset(s->page, 0xa5, size);
	}
	for (pass = 0; pass < 3; ++pass) {
		before = ktime_get_ns();
		for (i = 0; i < 2; i++)
			if (!f21_cache_release(&slots[i]))
				goto out;
		handoff += ktime_get_ns() - before;
		if (pass == 1)
			fsleep(5000);
		before = ktime_get_ns();
		for (i = 0; i < 2; i++)
			if (!f21_cache_acquire(&slots[i]))
				goto out;
		handoff += ktime_get_ns() - before;
		before = ktime_get_ns();
		for (i = 0; i < 2; i++)
			if (!f21_slot_clean(&slots[i]))
				goto out;
		scan += ktime_get_ns() - before;
	}
	ret = 0;
out:
	for (i = 0; i < 2; i++)
		f21_cache_discard_unused(&slots[i]);
	dev_dbg(dev, "cache-check bytes=%zu pages=%zu pairs=%u sync=%llu scan=%llu rc=%d\n",
		 size, size / PAGE_SIZE, ret ? 0 : 3, handoff, scan, ret);
	return ret;
}

#endif
