/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 MUSB host registers. Derived from MediaTek usb20/mtk_musb_reg.h
 * and musb_host.c. Copyright 2026 alltechdev.
 */
#ifndef MT6761_MUSB_IO_H
#define MT6761_MUSB_IO_H

#define MT6761_RXTOG		0x80
#define MT6761_TXTOG		0x84
#define MT6761_TARGET		0x480

static inline u32 mt6761_busctl_offset(u8 ep, u16 offset)
{
	return MT6761_TARGET + 8 * ep + offset;
}

static inline u16 mt6761_get_toggle(struct musb_qh *qh, int out)
{
	struct musb_hw_ep *hw = qh->hw_ep;

	return musb_readl(hw->musb->mregs, out ? MT6761_TXTOG : MT6761_RXTOG) &
	       BIT(hw->epnum);
}

static inline u16 mt6761_set_toggle(struct musb_qh *qh, int out, struct urb *urb)
{
	struct musb_hw_ep *hw = qh->hw_ep;
	void __iomem *base = hw->musb->mregs;
	u32 reg = out ? MT6761_TXTOG : MT6761_RXTOG;
	u32 enable = BIT(hw->epnum);
	u32 value = usb_gettoggle(urb->dev, qh->epnum, out) ? enable : 0;

	/* High half enables only the physical endpoint being updated.
	 * Drop the write enable in a second 32-bit store, even for DATA0.
	 */
	musb_writel(base, reg, (enable << 16) | value);
	musb_writel(base, reg, value);
	return 0; /* No generic CSR toggle bits on this controller. */
}

static inline void mt6761_target(struct musb *m, u8 ep, bool out, struct musb_qh *qh)
{
	void __iomem *base = m->mregs;
	u32 off = mt6761_busctl_offset(ep, out ? MUSB_TXFUNCADDR : MUSB_RXFUNCADDR);
	u16 addr = qh->addr_reg;
	u16 hub;

	/* Stock samples POWER and the indexed TXTYPE before writing the
	 * address. Bit 8 carries the high-speed/full-speed split indication.
	 */
	if (out) {
		u8 power = musb_readb(base, MUSB_POWER);
		u8 type = musb_readb(base, 0x10 + MUSB_TXTYPE);

		if ((power & MUSB_POWER_HSMODE) && (type & 0xc0) == 0x80)
			addr |= BIT(8);
	}
	musb_writew(base, off, addr);
	hub = musb_readw(base, off + 2);
	musb_writew(base, off + 2, (hub & 0xff00) | qh->h_addr_reg);
	hub = musb_readw(base, off + 2);
	musb_writew(base, off + 2, (hub & 0xff) | (qh->h_port_reg << 8));
}

/* Preserve the split bit and the paired hub address and port across PM.
 * The generic context stores only the low byte of each function address.
 */
static inline void mt6761_target_context(void __iomem *base, u8 ep, u16 words[4],
					 bool restore)
{
	u32 off = mt6761_busctl_offset(ep, 0);
	int i;

	for (i = 0; i < 4; i++, off += 2) {
		if (restore)
			musb_writew(base, off, words[i]);
		else
			words[i] = musb_readw(base, off);
	}
}

static inline u8 mt6761_clearb(void __iomem *base, u32 offset)
{
	u8 pending = musb_readb(base, offset);

	musb_writeb(base, offset, pending);
	return pending;
}

static inline u16 mt6761_clearw(void __iomem *base, u32 offset)
{
	u16 pending = musb_readw(base, offset);

	musb_writew(base, offset, pending);
	return pending;
}

#endif
