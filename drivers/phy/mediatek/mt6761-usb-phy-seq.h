/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright (C) 2018 MediaTek Inc.
 * MT6761 sequences adapted from committed BSP usb20/mt6765/usb20_phy.c.
 * Caller supplies phy_read/phy_write/phy_delay; offsets are from SIF+0x800.
 */
#ifndef F21_MT6761_USB_PHY_SEQ_H
#define F21_MT6761_USB_PHY_SEQ_H

static void phy_set(struct mt6761_usb_phy *p, unsigned int reg, u32 mask)
{
	phy_write(p, reg, phy_read(p, reg) | mask);
}

static void phy_clear(struct mt6761_usb_phy *p, unsigned int reg, u32 mask)
{
	phy_write(p, reg, phy_read(p, reg) & ~mask);
}

static inline void phy_bc12_acquire(struct mt6761_usb_phy *p)
{
	phy_delay(p, 50);
	phy_set(p, 0x18, BIT(23));
}

static inline void phy_bc12_release(struct mt6761_usb_phy *p)
{
	phy_clear(p, 0x18, BIT(23));
	phy_delay(p, 1);
}

static void phy_device_mode(struct mt6761_usb_phy *p)
{
	phy_clear(p, 0x6c, 0x10);
	phy_set(p, 0x6c, 0x2f);
	phy_set(p, 0x6c, 0x3f00);
}

static void phy_host_mode(struct mt6761_usb_phy *p)
{
	phy_clear(p, 0x6c, 0x12);
	phy_set(p, 0x6c, 0x2d);
	phy_set(p, 0x6c, 0x3f00);
}

static void phy_idle_mode(struct mt6761_usb_phy *p)
{
	phy_set(p, 0x6c, 0x11);
	phy_clear(p, 0x6c, 0x2e);
	phy_set(p, 0x6c, 0x3f00);
}

/* Reserved for the separate reset path, never ordinary enable. */
static inline void phy_power_sequence(struct mt6761_usb_phy *p)
{
	phy_delay(p, 50);
	phy_clear(p, 0x68, BIT(26));
	phy_clear(p, 0x6c, BIT(16));
	phy_clear(p, 0x20, BIT(9) | BIT(8));
	phy_clear(p, 0x18, BIT(23));
	phy_set(p, 0x20, BIT(18));
	phy_clear(p, 0x20, BIT(16) | BIT(17));
	phy_set(p, 0x18, BIT(20));
	phy_clear(p, 0x68, BIT(18));
	phy_clear(p, 0x18, 0xffU << 24);
	phy_set(p, 0x18, 0x40U << 24);
	phy_delay(p, 800);
}

static void phy_save_sequence(struct mt6761_usb_phy *p)
{
	phy_clear(p, 0x68, BIT(26));
	phy_clear(p, 0x6c, BIT(16));
	phy_clear(p, 0x20, BIT(9));
	phy_clear(p, 0x20, BIT(8));
	phy_clear(p, 0x18, BIT(23));
	phy_clear(p, 0x18, BIT(20));
	phy_set(p, 0x68, BIT(3));
	phy_set(p, 0x68, BIT(18));
	phy_set(p, 0x68, BIT(6) | BIT(7));
	phy_clear(p, 0x68, 3U << 4);
	phy_set(p, 0x68, BIT(4));
	phy_set(p, 0x68, BIT(2));
	phy_clear(p, 0x68, 0xfU << 10);
	phy_set(p, 0x68, BIT(20) | BIT(21) | BIT(19) | BIT(17) | BIT(23));
	phy_delay(p, 800);
	phy_clear(p, 0x68, BIT(3));
	phy_delay(p, 1);
	phy_idle_mode(p);
}

/* Frequency-meter calibration and efuse/tuning are separate, after this. */
static void phy_recover_sequence(struct mt6761_usb_phy *p)
{
	phy_delay(p, 50);
	phy_clear(p, 0x1c, BIT(12));
	phy_clear(p, 0x68, BIT(26));
	phy_clear(p, 0x6c, BIT(16));
	phy_clear(p, 0x20, BIT(9));
	phy_clear(p, 0x20, BIT(8));
	phy_clear(p, 0x68, BIT(18));
	phy_clear(p, 0x68, BIT(6) | BIT(7));
	phy_clear(p, 0x68, 3U << 4);
	phy_clear(p, 0x68, BIT(2));
	phy_clear(p, 0x68, 0xfU << 10);
	phy_clear(p, 0x68, BIT(20) | BIT(21) | BIT(19) | BIT(17) | BIT(23));
	phy_clear(p, 0x18, BIT(23));
	phy_set(p, 0x18, BIT(20));
	phy_clear(p, 0x18, 0xffU << 24);
	phy_set(p, 0x18, 0x40U << 24);
	phy_delay(p, 800);
	phy_device_mode(p);
}

#endif
