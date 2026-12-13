/* SPDX-License-Identifier: GPL-2.0-only */
/* Exact staged RDMA0 golden arithmetic from MediaTek ddp_rdma_ex.c (c) 2019. */
#ifndef MT6761_RDMA_GOLDEN_H
#define MT6761_RDMA_GOLDEN_H

#define MT6761_RDMA_GOLDEN_REGS 13
struct mt6761_rdma_pair { u32 offset, value; };

/* Pure preparation: reject unrepresentable/unsafe profiles before any I/O.
 * Stock's sub-16-byte frame subtraction underflows; its negative fill margin
 * triggers WARN. These cases cannot be turned into a working FIFO profile.
 */
static inline int mt6761_rdma_golden(const struct mt6761_rdma_golden *c,
				    struct mt6761_rdma_pair *out)
{
	u64 fill, consume, tmp, frame;
	u32 bytes, fifo, off, low_us, high_us, pre_us, urgent_lo_us, urgent_hi_us;
	u32 pre_low, pre_high, ultra_low, issue, valid, sodi_low, sodi_high;
	u32 dvfs_pre_low, dvfs_pre_high, dvfs_ultra_low, urgent_low, urgent_high;
	u32 force;

	if (!c || !out || !c->dst_width || !c->dst_height || !c->rdma_width ||
	    !c->rdma_height || c->dst_width > 4095 || c->dst_height > 4095 ||
	    c->rdma_width > 4095 || c->rdma_height > 4095 || c->bpp < 8 || c->bpp > 32)
		return -EINVAL;
	bytes = c->bpp / 8;
	low_us = c->ultra_low_us ? c->ultra_low_us : 4;
	high_us = c->ultra_high_us ? c->ultra_high_us : 6;
	pre_us = c->pre_high_us ? c->pre_high_us : 7;
	urgent_lo_us = c->urgent_low_us ? c->urgent_low_us : 30;
	urgent_hi_us = c->urgent_high_us ? c->urgent_high_us : 35;
	/* Original inputs are u32; bound before additions/products can wrap. */
	if (low_us > 4095 || high_us > 4095 || pre_us > 4095 ||
	    urgent_lo_us > 4095 || urgent_hi_us > 4095)
		return -ERANGE;
	fill = 960 * (c->mmsys_clk == 1 ? 457 : 230);
	if (!c->is_dc)
		fill = div_u64(fill * 3, 16);
	fill = DIV_ROUND_UP(div_u64(fill, 100), 10);
	consume = (u64)c->dst_width * c->dst_height * 60 * bytes;
	consume = div_u64(consume, 1000);
	consume = div_u64(consume * 1250, 16000);
	consume = DIV_ROUND_UP(div_u64(consume, 100), 10);
	fifo = c->is_wrot_sram ? 2048 : c->is_rsz_sram ? 736 : 384;
	off = c->is_wrot_sram ? 50 : c->is_rsz_sram ? 10 : 0;
	pre_low = (high_us + off) * consume;
	pre_high = (pre_us + off) * consume;
	ultra_low = (low_us + off) * consume;
	if (pre_low >= fifo || fill < consume)
		return -ERANGE;
	issue = min(fifo - pre_low, 255U);
	frame = div_u64((u64)c->rdma_width * c->rdma_height * bytes, 16);
	if (!frame)
		return -ERANGE;
	valid = min_t(u64, pre_low, frame - 1);
	sodi_low = DIV_ROUND_UP((low_us * 10 + 50) * consume, 10);
	tmp = div_u64(5000 * (fill - consume), 100);
	tmp = DIV_ROUND_UP(tmp, 10);
	sodi_high = tmp > fifo ? pre_high : max_t(u64, pre_high, fifo - tmp);
	dvfs_pre_low = (high_us + off + 2) * consume;
	dvfs_pre_high = (pre_us + off + 2) * consume;
	dvfs_ultra_low = (low_us + off + 2) * consume;
	urgent_low = DIV_ROUND_UP(urgent_lo_us * consume, 10);
	urgent_high = DIV_ROUND_UP(urgent_hi_us * consume, 10);
	if (pre_low > 4095 || pre_high > 4095 || ultra_low > 4095 ||
	    valid > 4095 || sodi_low > 4095 || sodi_high > 4095 ||
	    dvfs_pre_low > 4095 || dvfs_pre_high > 4095 || dvfs_ultra_low > 4095 ||
	    urgent_low > 4095 || urgent_high > 4095)
		return -ERANGE;
	force = c->video ? BIT(31) : BIT(30);
	out[0] = (struct mt6761_rdma_pair){ 0x30, pre_low | pre_high << 16 | force };
	out[1] = (struct mt6761_rdma_pair){ 0x34, ultra_low | pre_low << 16 | force };
	out[2] = (struct mt6761_rdma_pair){ 0x3c, issue };
	out[3] = (struct mt6761_rdma_pair){ 0x40,
		(c->video ? 0 : valid) | fifo << 16 | BIT(31) };
	out[4] = (struct mt6761_rdma_pair){ 0xa8, sodi_low | sodi_high << 16 };
	out[5] = (struct mt6761_rdma_pair){ 0xac, pre_low | pre_low << 16 };
	out[6] = (struct mt6761_rdma_pair){ 0xc0, BIT(16) };
	out[7] = (struct mt6761_rdma_pair){ 0xd0, dvfs_pre_low | dvfs_pre_high << 16 };
	out[8] = (struct mt6761_rdma_pair){ 0xd4, dvfs_ultra_low | dvfs_pre_low << 16 };
	out[9] = (struct mt6761_rdma_pair){ 0xd8, urgent_low | urgent_high << 16 };
	out[10] = (struct mt6761_rdma_pair){ 0xdc, urgent_low | urgent_high << 16 };
	out[11] = (struct mt6761_rdma_pair){ 0xe8, urgent_low | urgent_high << 16 };
	out[12] = (struct mt6761_rdma_pair){ 0xb0,
		c->is_wrot_sram ? 1 : c->is_rsz_sram ? 2 : 0 };
	return 0;
}
#endif
