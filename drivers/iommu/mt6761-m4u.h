/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef MT6761_M4U_H
#define MT6761_M4U_H

/* MT6761 has a single bank and a 32-bit IOVA aperture. The four stock
 * leaf formats put PA[33:32] in descriptor bits 4 and 9 respectively.
 */
#define MT6761_M4U_OAS			34
#define MT6761_M4U_IDLE			0x044
#define MT6761_M4U_IDLE_ENABLE		BIT(0)
#define MT6761_M4U_THROTTLE_DISABLE	GENMASK(11, 10)
#define MT6761_M4U_COHERENCE		0x080
#define MT6761_M4U_IN_ORDER_WRITE	0x084
#define MT6761_M4U_WALK_DISABLE		0x088

static inline bool mt6761_m4u_valid_port(u32 id)
{
	static const u8 ports[] = { 8, 11, 24 };
	u32 larb = id >> 5;

	/* Check the full specifier before the generic five-bit larb mask. */
	return larb < ARRAY_SIZE(ports) && MTK_M4U_TO_PORT(id) < ports[larb];
}

/*
 * The BSP rounds the inclusive last byte up to a 4 KiB boundary.
 * Invalidate the whole bank if this endpoint would wrap through zero.
 */
static inline bool mt6761_m4u_range_end(u64 iova, u64 size, u32 *end)
{
	if (iova > U32_MAX || size <= 1 || size - 1 > U32_MAX - iova)
		return false;

	*end = ALIGN(iova + size - 1, SZ_4K);
	return *end > iova;
}

/*
 * Only the non-secure translation table belongs to Linux. Leave the
 * secure base at 0x004 to firmware. Call with clients quiesced and
 * restore these settings on resume before accepting fault interrupts.
 */
static inline void mt6761_m4u_setup(void __iomem *base, u32 ttbr, u64 protect)
{
	u32 val;

	writel(ttbr, base + REG_MMU_PT_BASE_ADDR);
	val = readl(base + REG_MMU_CTRL_REG);
	writel(val | F_MMU_TF_PROT_TO_PROGRAM_ADDR, base + REG_MMU_CTRL_REG);
	writel(GENMASK(1, 0), base + MT6761_M4U_COHERENCE);
	writel(0, base + MT6761_M4U_WALK_DISABLE);
	writel(lower_32_bits(protect) | upper_32_bits(protect), base + REG_MMU_IVRP_PADDR);
	writel(0, base + REG_MMU_DCM_DIS);
	writel(0, base + MT6761_M4U_IN_ORDER_WRITE);
	writel(0, base + REG_MMU_MISC_CTRL);

	/* Generic WR_THROT_EN uses different bits on newer hardware. */
	val = readl(base + REG_MMU_WR_LEN_CTRL);
	writel(val & ~MT6761_M4U_THROTTLE_DISABLE, base + REG_MMU_WR_LEN_CTRL);
	val = readl(base + MT6761_M4U_IDLE);
	writel(val & ~MT6761_M4U_IDLE_ENABLE, base + MT6761_M4U_IDLE);
}

#endif
