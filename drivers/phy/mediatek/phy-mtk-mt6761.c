// SPDX-License-Identifier: GPL-2.0
/* Copyright (C) 2018 MediaTek Inc.
 * Native ACK provider adapted from BSP usb20/mt6765/usb20_phy.c.
 * F21 candidate: no runtime qualification; see ../../../USB.md.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/phy/phy-mt6761.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/unaligned.h>

struct mt6761_usb_phy {
	struct device *dev;
	void __iomem *sif;
	void __iomem *sram_ctrl;
	struct clk_bulk_data clocks[2];
	struct clk *parent;
	enum phy_mode mode;
	u32 efuse;
	s32 vrt, term, enhance;
	bool powered;
	bool bc12_active;
};

static u32 phy_read(struct mt6761_usb_phy *p, unsigned int reg)
{
	return readl(p->sif + 0x800 + reg);
}

static void phy_write(struct mt6761_usb_phy *p, unsigned int reg, u32 value)
{
	writel(value, p->sif + 0x800 + reg);
}

static void phy_delay(struct mt6761_usb_phy *p, unsigned int us)
{
	udelay(us);
}

#include "mt6761-usb-phy-seq.h"

static void mt6761_slew_calibrate(struct mt6761_usb_phy *p)
{
	u32 status, output, value = 4;
	u32 scaled;
	int ret;

	phy_set(p, 0x14, BIT(15));
	udelay(1);
	phy_set(p, 0x710, BIT(8));
	phy_set(p, 0x700, 4U << 8);
	phy_set(p, 0x700, BIT(24));
	/* Stock waits up to three seconds for the low byte to equal one. */
	ret = readl_poll_timeout(p->sif + 0xf10, status,
				(status & 0xff) == 1, 100, 3000000);
	output = ret ? 0 : phy_read(p, 0x70c);
	if (!ret) {
		/* Stock AArch64 UDIV returns zero for a zero divisor. The
		 * rounding step uses the truncated byte even for low counts.
		 * Preserve both details without undefined C division.
		 */
		scaled = output ? (1024U * 48 * 28) / output : 0;
		value = (u8)(scaled / 1000);
		if (scaled - value * 1000 >= 500)
			value++;
		value &= 7;
	} else {
		dev_warn(p->dev, "USB slew calibration timed out, using code 4\n");
	}
	phy_clear(p, 0x700, BIT(24));
	phy_clear(p, 0x710, BIT(8));
	phy_clear(p, 0x14, 7U << 12);
	phy_set(p, 0x14, value << 12);
	phy_clear(p, 0x14, BIT(15));
}

static void mt6761_apply_tuning(struct mt6761_usb_phy *p)
{
	if (p->efuse) {
		phy_clear(p, 0x04, 0x1fU << 19);
		phy_set(p, 0x04, (p->efuse + 2) << 19);
	}
	phy_set(p, 0x18, 0xf0);
	if (p->vrt >= 0) {
		phy_clear(p, 0x04, 7U << 12);
		phy_set(p, 0x04, p->vrt << 12);
	}
	if (p->term >= 0) {
		phy_clear(p, 0x04, 7U << 8);
		phy_set(p, 0x04, p->term << 8);
	}
	if (p->enhance >= 0) {
		phy_clear(p, 0x18, 3U << 30);
		phy_set(p, 0x18, (u32)p->enhance << 30);
	}
}

/* The MT6761 enable path programs one MBIST word before PHY recovery. */
static void mt6761_sram_setup(struct mt6761_usb_phy *p)
{
	writel(0x093cc01b, p->sram_ctrl);
	usleep_range(1000, 1100);
}

static int mt6761_phy_init(struct phy *phy)
{
	struct mt6761_usb_phy *p = phy_get_drvdata(phy);

	mt6761_sram_setup(p);
	return 0;
}

static int mt6761_enable_clocks(struct mt6761_usb_phy *p)
{
	int ret;

	ret = clk_set_parent(p->clocks[0].clk, p->parent);
	if (ret)
		return ret;
	return clk_bulk_prepare_enable(ARRAY_SIZE(p->clocks), p->clocks);
}

/*
 * Firmware may leave BC1.2 connected even though no Linux consumer
 * owns it yet. Complete the stock release before the MT6357 detector
 * can obtain this PHY. A normal unowned release would be a no-op.
 */
static int mt6761_bc12_handoff(struct mt6761_usb_phy *p)
{
	int ret;

	ret = mt6761_enable_clocks(p);
	if (ret)
		return ret;
	phy_bc12_release(p);
	if (phy_read(p, 0x18) & BIT(23))
		ret = -EIO;
	clk_bulk_disable_unprepare(ARRAY_SIZE(p->clocks), p->clocks);
	return ret;
}

/* Serialized with power and role changes by the generic PHY mutex. */
static int mt6761_bc12(struct mt6761_usb_phy *p, bool acquire)
{
	int ret;

	if (p->bc12_active == acquire)
		return 0;
	if (p->powered || (acquire && p->mode == PHY_MODE_USB_HOST))
		return -EBUSY;
	ret = mt6761_enable_clocks(p);
	if (ret)
		return ret;
	if (acquire)
		phy_bc12_acquire(p);
	else
		phy_bc12_release(p);
	clk_bulk_disable_unprepare(ARRAY_SIZE(p->clocks), p->clocks);
	p->bc12_active = acquire;
	return 0;
}

static int mt6761_power_on(struct phy *phy)
{
	struct mt6761_usb_phy *p = phy_get_drvdata(phy);
	int ret;

	if (p->bc12_active)
		return -EBUSY;
	ret = mt6761_enable_clocks(p);
	if (ret)
		return ret;
	/* mt_usb_enable waits 10 ms, sets up SRAM, then calls recover
	 * directly. usb_phy_poweron belongs to the separate IP reset path.
	 */
	usleep_range(10000, 11000);
	mt6761_sram_setup(p);
	phy_recover_sequence(p);
	mt6761_slew_calibrate(p);
	mt6761_apply_tuning(p);
	if (p->mode == PHY_MODE_USB_HOST)
		phy_host_mode(p);
	else if (p->mode == PHY_MODE_USB_OTG)
		phy_idle_mode(p);
	p->powered = true;
	return 0;
}

static int mt6761_power_off(struct phy *phy)
{
	struct mt6761_usb_phy *p = phy_get_drvdata(phy);

	phy_save_sequence(p);
	p->powered = false;
	clk_bulk_disable_unprepare(ARRAY_SIZE(p->clocks), p->clocks);
	return 0;
}

static int mt6761_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	struct mt6761_usb_phy *p = phy_get_drvdata(phy);

	if (submode) {
		if (mode != PHY_MODE_USB_DEVICE ||
		    (submode != MT6761_PHY_BC12_ACQUIRE &&
		     submode != MT6761_PHY_BC12_RELEASE))
			return -EINVAL;
		return mt6761_bc12(p, submode == MT6761_PHY_BC12_ACQUIRE);
	}
	if (mode != PHY_MODE_USB_HOST && mode != PHY_MODE_USB_DEVICE &&
	    mode != PHY_MODE_USB_OTG)
		return -EINVAL;
	if (p->bc12_active && mode != PHY_MODE_USB_OTG)
		return -EBUSY;
	p->mode = mode;
	if (!p->powered)
		return 0;
	if (mode == PHY_MODE_USB_HOST)
		phy_host_mode(p);
	else if (mode == PHY_MODE_USB_DEVICE)
		phy_device_mode(p);
	else
		phy_idle_mode(p);
	return 0;
}

static const struct phy_ops mt6761_ops = {
	.init = mt6761_phy_init,
	.power_on = mt6761_power_on,
	.power_off = mt6761_power_off,
	.set_mode = mt6761_set_mode,
	.owner = THIS_MODULE,
};

static int mt6761_read_tuning(struct device *dev, const char *name,
			      s32 *value, u32 maximum)
{
	u32 raw;
	int ret;

	*value = -1;
	if (!device_property_present(dev, name))
		return 0;
	ret = device_property_read_u32(dev, name, &raw);
	if (ret)
		return ret;
	if (raw > maximum)
		return -ERANGE;
	*value = raw;
	return 0;
}

static int mt6761_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6761_usb_phy *p;
	struct phy_provider *provider;
	struct nvmem_cell *cell;
	struct resource *res;
	struct phy *phy;
	size_t length;
	void *data;
	int ret;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->dev = dev;
	p->mode = PHY_MODE_USB_DEVICE;
	p->sif = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(p->sif))
		return PTR_ERR(p->sif);
	if (resource_size(res) < 0xf14)
		return -EINVAL;
	p->sram_ctrl = devm_platform_get_and_ioremap_resource(pdev, 1, &res);
	if (IS_ERR(p->sram_ctrl))
		return PTR_ERR(p->sram_ctrl);
	if (resource_size(res) != sizeof(u32))
		return -EINVAL;
	p->clocks[0].id = "mcu";
	p->clocks[1].id = "main";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(p->clocks), p->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "USB clocks unavailable\n");
	p->parent = devm_clk_get(dev, "univpll");
	if (IS_ERR(p->parent))
		return dev_err_probe(dev, PTR_ERR(p->parent), "USB parent unavailable\n");
	cell = devm_nvmem_cell_get(dev, "efuse_idx107");
	if (IS_ERR(cell))
		return dev_err_probe(dev, PTR_ERR(cell), "USB calibration unavailable\n");
	data = nvmem_cell_read(cell, &length);
	if (IS_ERR(data))
		return dev_err_probe(dev, PTR_ERR(data), "USB calibration read failed\n");
	if (length != sizeof(u32)) {
		kfree(data);
		return -EINVAL;
	}
	p->efuse = get_unaligned_le32(data) & 0x1f;
	kfree(data);
	/* Stock adds2 without masking; do not corrupt the neighboring field. */
	if (p->efuse > 29)
		return dev_err_probe(dev, -ERANGE, "USB calibration margin exceeds field\n");
	ret = mt6761_read_tuning(dev, "mediatek,vrt-ref", &p->vrt, 7);
	if (!ret)
		ret = mt6761_read_tuning(dev, "mediatek,term-ref", &p->term, 7);
	if (!ret)
		ret = mt6761_read_tuning(dev, "mediatek,enhance", &p->enhance, 3);
	if (ret)
		return dev_err_probe(dev, ret, "Invalid USB tuning\n");
	phy = devm_phy_create(dev, NULL, &mt6761_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);
	phy_set_drvdata(phy, p);
	ret = mt6761_bc12_handoff(p);
	if (ret)
		return dev_err_probe(dev, ret, "USB BC1.2 handoff failed\n");
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id mt6761_phy_match[] = {
	{ .compatible = "mediatek,mt6761-usb-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6761_phy_match);

static struct platform_driver mt6761_phy_driver = {
	.probe = mt6761_phy_probe,
	.driver = {
		.name = "mt6761-usb-phy",
		.of_match_table = mt6761_phy_match,
	},
};
module_platform_driver(mt6761_phy_driver);
MODULE_DESCRIPTION("MT6761 native USB2 PHY candidate");
MODULE_LICENSE("GPL");
