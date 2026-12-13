// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2022 Richtek Technology Corp.
 *
 * Author: ChiYuan Huang <cy_huang@richtek.com>
 */

#include <linux/bits.h>
#include <linux/bitfield.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/mfd/core.h>
#include <linux/mfd/mt6371.h>
#include <linux/limits.h>
#include <linux/mutex.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/regmap.h>

#include "mt6370.h"
#include "mt6371-irq-events.h"

#define MT6370_REG_DEV_INFO	0x100
#define MT6370_REG_CHG_IRQ1	0x1C0
#define MT6370_REG_CHG_MASK1	0x1E0
#define MT6370_REG_MAXADDR	0x20F
#define MT6371_REG_IRQ_IND	0x10B
#define MT6371_REG_IRQ_MASK	0x10C
#define MT6371_REG_CHG_STATUS	0x1D0
/* Software-only reconstructed event bank; never sent to either I2C slave. */
#define MT6371_REG_EVENTS	0x200

#define MT6370_VENID_MASK	GENMASK(7, 4)

#define MT6370_NUM_IRQREGS	16
#define MT6370_USBC_I2CADDR	0x4E
#define MT6370_MAX_ADDRLEN	2

#define MT6370_VENID_RT5081	0x8
#define MT6370_VENID_RT5081A	0xA
#define MT6370_VENID_MT6370	0xE
#define MT6370_VENID_MT6371	0xF
#define MT6370_VENID_MT6372P	0x9
#define MT6370_VENID_MT6372CP	0xB

/* Exact MediaTek 2019 hidden passcode; one shared owner across MFD children. */
static const u8 mt6371_hidden_password[] = { 0x96, 0x69, 0xc3, 0x3c };

static struct mt6370_info *mt6371_child_info(struct device *child)
{
	struct mt6370_info *info;

	if (!child || !child->parent)
		return ERR_PTR(-ENODEV);
	info = dev_get_drvdata(child->parent);
	if (!info)
		return ERR_PTR(-ENODEV);
	if (!info->mt6371)
		return ERR_PTR(-EOPNOTSUPP);
	return info;
}

int mt6371_pmu_lock(struct device *child)
{
	struct mt6370_info *info = mt6371_child_info(child);

	if (IS_ERR(info))
		return PTR_ERR(info);
	mutex_lock(&info->transaction_lock);
	return 0;
}
EXPORT_SYMBOL_GPL(mt6371_pmu_lock);

void mt6371_pmu_unlock(struct device *child)
{
	struct mt6370_info *info = mt6371_child_info(child);

	if (WARN_ON(IS_ERR(info)))
		return;
	mutex_unlock(&info->transaction_lock);
}
EXPORT_SYMBOL_GPL(mt6371_pmu_unlock);

int mt6371_hidden_get(struct device *child)
{
	struct mt6370_info *info = mt6371_child_info(child);
	int ret = 0, restore;

	if (IS_ERR(info))
		return PTR_ERR(info);
	mutex_lock(&info->hidden_lock);
	if (info->hidden_uncertain) {
		/* A failed last close belongs to its original lease holder. */
		if (info->hidden_users) {
			ret = -EAGAIN;
			goto out;
		}
		ret = regmap_write(info->regmap, 0x107, 0);
		if (ret)
			goto out;
		info->hidden_uncertain = false;
	}
	if (info->hidden_users == UINT_MAX) {
		ret = -EOVERFLOW;
		goto out;
	}
	if (!info->hidden_users) {
		ret = regmap_bulk_write(info->regmap, 0x107,
					mt6371_hidden_password,
					sizeof(mt6371_hidden_password));
		if (ret) {
			/* A partial bus write may have unlocked the PMU. */
			restore = regmap_write(info->regmap, 0x107, 0);
			info->hidden_uncertain = !!restore;
			goto out;
		}
	}
	info->hidden_users++;
out:
	mutex_unlock(&info->hidden_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6371_hidden_get);

int mt6371_hidden_put(struct device *child)
{
	struct mt6370_info *info = mt6371_child_info(child);
	int ret = 0;

	if (IS_ERR(info))
		return PTR_ERR(info);
	mutex_lock(&info->hidden_lock);
	if (!info->hidden_users) {
		ret = -EINVAL;
		goto out;
	}
	if (info->hidden_users == 1) {
		ret = regmap_write(info->regmap, 0x107, 0);
		if (ret) {
			info->hidden_uncertain = true;
			goto out;
		}
		info->hidden_uncertain = false;
	}
	info->hidden_users--;
out:
	mutex_unlock(&info->hidden_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6371_hidden_put);

/* MT6371 E4 stock reads around the shared ADC event byte at0x1c5. */
static int mt6371_snapshot_events(void *context)
{
	struct mt6370_info *info = context;
	u8 before[MT6370_NUM_IRQREGS], after[MT6370_NUM_IRQREGS];
	unsigned int indicator;
	int ret, restore;

	memset(info->events, 0, sizeof(info->events));
	ret = regmap_write(info->regmap, MT6371_REG_IRQ_MASK, 0xfe);
	if (ret)
		goto restore;
	ret = regmap_read(info->regmap, MT6371_REG_IRQ_IND, &indicator);
	if (ret)
		goto restore;
	ret = regmap_bulk_read(info->regmap, MT6371_REG_CHG_STATUS,
			       before, sizeof(before));
	if (ret)
		goto restore;
	ret = regmap_bulk_read(info->regmap, MT6370_REG_CHG_IRQ1,
			       info->events, 5);
	if (ret)
		goto restore;
	ret = regmap_bulk_read(info->regmap, MT6370_REG_CHG_IRQ1 + 6,
			       info->events + 6, 10);
	if (ret)
		goto restore;
	ret = regmap_bulk_read(info->regmap, MT6371_REG_CHG_STATUS,
			       after, sizeof(after));
	if (ret)
		goto restore;
	mt6371_reconstruct_events(info->events, before, after);
restore:
	/* Unlike the BSP failure path, always attempt to release the global mask. */
	restore = regmap_write(info->regmap, MT6371_REG_IRQ_MASK, 0);
	if (!ret)
		ret = restore;
	info->event_error = ret;
	if (ret)
		dev_err_ratelimited(info->dev, "MT6371 IRQ snapshot failed: %d\n", ret);
	return ret;
}

static int mt6371_init_irq(struct mt6370_info *info)
{
	u8 bytes[MT6370_NUM_IRQREGS];
	int ret, restore;

	/* Exact BSP cold-probe order, before any ADC child can own an event. */
	ret = regmap_write(info->regmap, MT6371_REG_IRQ_MASK, 0xfe);
	if (ret)
		goto restore;
	memset(bytes, 0xff, sizeof(bytes));
	ret = regmap_bulk_write(info->regmap, MT6370_REG_CHG_MASK1,
				bytes, sizeof(bytes));
	if (ret)
		goto restore;
	ret = regmap_bulk_read(info->regmap, MT6370_REG_CHG_IRQ1,
			       bytes, sizeof(bytes));
restore:
	restore = regmap_write(info->regmap, MT6371_REG_IRQ_MASK, 0);
	return ret ?: restore;
}

static const struct regmap_irq mt6370_irqs[] = {
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_DIRCHGON, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_TREG, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_AICR, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_MIVR, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_PWR_RDY, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_FL_CHG_VINOVP, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_VSYSUV, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_VSYSOV, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_VBATOV, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_VINOVPCHG, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_TS_BAT_COLD, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_TS_BAT_COOL, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_TS_BAT_WARM, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_TS_BAT_HOT, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_TS_STATC, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_FAULT, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_STATC, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_TMR, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_BATABS, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_ADPBAD, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_RVP, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_TSHUTDOWN, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_IINMEAS, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_ICCMEAS, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHGDET_DONE, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_WDTMR, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_SSFINISH, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_RECHG, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_TERM, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHG_IEOC, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_ADC_DONE, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_PUMPX_DONE, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_BST_BATUV, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_BST_MIDOV, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_BST_OLP, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_ATTACH, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_DETACH, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_HVDCP_STPDONE, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_HVDCP_VBUSDET_DONE, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_HVDCP_DET, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_CHGDET, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_DCDT, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_DIRCHG_VGOK, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_DIRCHG_WDTMR, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_DIRCHG_UC, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_DIRCHG_OC, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_DIRCHG_OV, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_OVPCTRL_SWON, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_OVPCTRL_UVP_D, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_OVPCTRL_UVP, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_OVPCTRL_OVP_D, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_OVPCTRL_OVP, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_FLED_STRBPIN, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_FLED_TORPIN, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_FLED_TX, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_FLED_LVF, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_FLED2_SHORT, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_FLED1_SHORT, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_FLED2_STRB, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_FLED1_STRB, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_FLED2_STRB_TO, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_FLED1_STRB_TO, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_FLED2_TOR, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_FLED1_TOR, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_OTP, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_VDDA_OVP, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_VDDA_UV, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_LDO_OC, 8),
	REGMAP_IRQ_REG_LINE(MT6371_IRQ_ISINK4_SHORT, 8),
	REGMAP_IRQ_REG_LINE(MT6371_IRQ_ISINK3_SHORT, 8),
	REGMAP_IRQ_REG_LINE(MT6371_IRQ_ISINK2_SHORT, 8),
	REGMAP_IRQ_REG_LINE(MT6371_IRQ_ISINK1_SHORT, 8),
	REGMAP_IRQ_REG_LINE(MT6371_IRQ_ISINK4_OPEN, 8),
	REGMAP_IRQ_REG_LINE(MT6371_IRQ_ISINK3_OPEN, 8),
	REGMAP_IRQ_REG_LINE(MT6371_IRQ_ISINK2_OPEN, 8),
	REGMAP_IRQ_REG_LINE(MT6371_IRQ_ISINK1_OPEN, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_BLED_OCP, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_BLED_OVP, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_DSV_VNEG_OCP, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_DSV_VPOS_OCP, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_DSV_BST_OCP, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_DSV_VNEG_SCP, 8),
	REGMAP_IRQ_REG_LINE(MT6370_IRQ_DSV_VPOS_SCP, 8),
};

static const struct regmap_irq_chip mt6370_irq_chip = {
	.name		= "mt6370-irqs",
	.status_base	= MT6370_REG_CHG_IRQ1,
	.mask_base	= MT6370_REG_CHG_MASK1,
	.num_regs	= MT6370_NUM_IRQREGS,
	.irqs		= mt6370_irqs,
	.num_irqs	= ARRAY_SIZE(mt6370_irqs),
};

static const struct resource mt6370_regulator_irqs[] = {
	DEFINE_RES_IRQ_NAMED(MT6370_IRQ_DSV_VPOS_SCP, "db_vpos_scp"),
	DEFINE_RES_IRQ_NAMED(MT6370_IRQ_DSV_VNEG_SCP, "db_vneg_scp"),
	DEFINE_RES_IRQ_NAMED(MT6370_IRQ_DSV_BST_OCP, "db_vbst_ocp"),
	DEFINE_RES_IRQ_NAMED(MT6370_IRQ_DSV_VPOS_OCP, "db_vpos_ocp"),
	DEFINE_RES_IRQ_NAMED(MT6370_IRQ_DSV_VNEG_OCP, "db_vneg_ocp"),
	DEFINE_RES_IRQ_NAMED(MT6370_IRQ_LDO_OC, "ldo_oc"),
};

static const struct mfd_cell mt6370_devices[] = {
	MFD_CELL_OF("mt6370-adc",
		    NULL, NULL, 0, 0, "mediatek,mt6370-adc"),
	MFD_CELL_OF("mt6370-charger",
		    NULL, NULL, 0, 0, "mediatek,mt6370-charger"),
	MFD_CELL_OF("mt6370-flashlight",
		    NULL, NULL, 0, 0, "mediatek,mt6370-flashlight"),
	MFD_CELL_OF("mt6370-indicator",
		    NULL, NULL, 0, 0, "mediatek,mt6370-indicator"),
	MFD_CELL_OF("mt6370-tcpc",
		    NULL, NULL, 0, 0, "mediatek,mt6370-tcpc"),
	MFD_CELL_RES("mt6370-regulator", mt6370_regulator_irqs),
};

static const struct resource mt6371_bled_irqs[] = {
	DEFINE_RES_IRQ_NAMED(MT6370_IRQ_BLED_OCP, "bled_ocp"),
};

static const struct mfd_cell mt6371_devices[] = {
	MFD_CELL_OF("mt6370-adc",
		    NULL, NULL, 0, 0, "mediatek,mt6371-adc"),
	MFD_CELL_OF("mt6370-charger",
		    NULL, NULL, 0, 0, "mediatek,mt6371-charger"),
	MFD_CELL_OF("mt6370-flashlight",
		    NULL, NULL, 0, 0, "mediatek,mt6370-flashlight"),
	MFD_CELL_OF("mt6370-indicator",
		    NULL, NULL, 0, 0, "mediatek,mt6370-indicator"),
	MFD_CELL_OF("mt6370-tcpc",
		    NULL, NULL, 0, 0, "mediatek,mt6371-tcpc"),
	MFD_CELL_RES("mt6370-regulator", mt6370_regulator_irqs),
	MFD_CELL_OF("mt6370-backlight", mt6371_bled_irqs, NULL, 0, 0,
		    "mediatek,mt6371-f21-backlight"),
};

static const struct mfd_cell mt6370_exclusive_devices[] = {
	MFD_CELL_OF("mt6370-backlight",
		    NULL, NULL, 0, 0, "mediatek,mt6370-backlight"),
};

static const struct mfd_cell mt6372_exclusive_devices[] = {
	MFD_CELL_OF("mt6370-backlight",
		    NULL, NULL, 0, 0, "mediatek,mt6372-backlight"),
};

static int mt6370_check_vendor_info(struct device *dev, struct regmap *rmap,
				    int *vid)
{
	unsigned int devinfo;
	int ret;

	ret = regmap_read(rmap, MT6370_REG_DEV_INFO, &devinfo);
	if (ret)
		return ret;

	*vid = FIELD_GET(MT6370_VENID_MASK, devinfo);
	switch (*vid) {
	case MT6370_VENID_RT5081:
	case MT6370_VENID_RT5081A:
	case MT6370_VENID_MT6370:
	case MT6370_VENID_MT6371:
	case MT6370_VENID_MT6372P:
	case MT6370_VENID_MT6372CP:
		return 0;
	default:
		dev_err(dev, "Unknown Vendor ID 0x%02x\n", devinfo);
		return -ENODEV;
	}
}

static int mt6370_regmap_read(void *context, const void *reg_buf,
			      size_t reg_size, void *val_buf, size_t val_size)
{
	struct mt6370_info *info = context;
	const u8 *u8_buf = reg_buf;
	u8 bank_idx, bank_addr;
	int ret;

	if (reg_size != MT6370_MAX_ADDRLEN || !val_size ||
	    val_size > I2C_SMBUS_BLOCK_MAX)
		return -EINVAL;
	bank_idx = u8_buf[0];
	bank_addr = u8_buf[1];
	if (bank_idx == 2) {
		if (!info->mt6371 || bank_addr + val_size > sizeof(info->events))
			return -EINVAL;
		if (info->event_error)
			return info->event_error;
		memcpy(val_buf, info->events + bank_addr, val_size);
		return 0;
	}
	if (bank_idx >= MT6370_MAX_I2C || bank_addr + val_size > 0x100)
		return -EINVAL;

	ret = i2c_smbus_read_i2c_block_data(info->i2c[bank_idx], bank_addr,
					    val_size, val_buf);
	if (ret < 0)
		return ret;

	if (ret != val_size)
		return -EIO;

	return 0;
}

static int mt6370_regmap_write(void *context, const void *data, size_t count)
{
	struct mt6370_info *info = context;
	const u8 *u8_buf = data;
	u8 bank_idx, bank_addr;
	int len = count - MT6370_MAX_ADDRLEN;

	if (count <= MT6370_MAX_ADDRLEN || len > I2C_SMBUS_BLOCK_MAX)
		return -EINVAL;
	bank_idx = u8_buf[0];
	bank_addr = u8_buf[1];
	if (bank_idx >= MT6370_MAX_I2C || bank_addr + len > 0x100)
		return -EINVAL;

	return i2c_smbus_write_i2c_block_data(info->i2c[bank_idx], bank_addr,
					      len, data + MT6370_MAX_ADDRLEN);
}

static const struct regmap_bus mt6370_regmap_bus = {
	.read		= mt6370_regmap_read,
	.write		= mt6370_regmap_write,
	.max_raw_read	= I2C_SMBUS_BLOCK_MAX,
	.max_raw_write	= I2C_SMBUS_BLOCK_MAX,
};

static const struct regmap_config mt6370_regmap_config = {
	.reg_bits		= 16,
	.val_bits		= 8,
	.reg_format_endian	= REGMAP_ENDIAN_BIG,
	.max_register		= MT6370_REG_MAXADDR,
};

static int mt6370_probe(struct i2c_client *i2c)
{
	struct mt6370_info *info;
	struct i2c_client *usbc_i2c;
	struct regmap *regmap;
	struct device *dev = &i2c->dev;
	struct regmap_irq_chip *irq_chip;
	int ret, vid;

	info = devm_kzalloc(dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	info->dev = dev;
	mutex_init(&info->transaction_lock);
	mutex_init(&info->hidden_lock);
	i2c_set_clientdata(i2c, info);

	usbc_i2c = devm_i2c_new_dummy_device(dev, i2c->adapter,
					     MT6370_USBC_I2CADDR);
	if (IS_ERR(usbc_i2c))
		return dev_err_probe(dev, PTR_ERR(usbc_i2c),
				     "Failed to register USBC I2C client\n");

	/* Assign I2C client for PMU and TypeC */
	info->i2c[MT6370_PMU_I2C] = i2c;
	info->i2c[MT6370_USBC_I2C] = usbc_i2c;

	regmap = devm_regmap_init(dev, &mt6370_regmap_bus,
				  info, &mt6370_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap),
				     "Failed to init regmap\n");

	info->regmap = regmap;
	ret = mt6370_check_vendor_info(dev, regmap, &vid);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to check vendor info\n");

	info->mt6371 = vid == MT6370_VENID_MT6371;
	if (device_is_compatible(dev, "mediatek,mt6371") && !info->mt6371)
		return dev_err_probe(dev, -ENODEV, "MT6371 vendor ID mismatch\n");
	irq_chip = devm_kmemdup(dev, &mt6370_irq_chip, sizeof(*irq_chip), GFP_KERNEL);
	if (!irq_chip)
		return -ENOMEM;
	if (info->mt6371) {
		ret = mt6371_init_irq(info);
		if (ret)
			return dev_err_probe(dev, ret, "MT6371 IRQ initialization failed\n");
		irq_chip->status_base = MT6371_REG_EVENTS;
		irq_chip->handle_pre_irq = mt6371_snapshot_events;
		irq_chip->irq_drv_data = info;
	}
	ret = devm_regmap_add_irq_chip(dev, regmap, i2c->irq,
				       IRQF_ONESHOT, -1, irq_chip,
				       &info->irq_data);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to add irq chip\n");

	/* The explicit MT6371 table owns its fitted BLED child. */
	if (info->mt6371) {
		ret = 0;
	} else {
		switch (vid) {
		case MT6370_VENID_MT6372P:
		case MT6370_VENID_MT6372CP:
			ret = devm_mfd_add_devices(dev, PLATFORM_DEVID_AUTO,
						   mt6372_exclusive_devices,
						   ARRAY_SIZE(mt6372_exclusive_devices),
						   NULL, 0,
						   regmap_irq_get_domain(info->irq_data));
			break;
		default:
			ret = devm_mfd_add_devices(dev, PLATFORM_DEVID_AUTO,
						   mt6370_exclusive_devices,
						   ARRAY_SIZE(mt6370_exclusive_devices),
						   NULL, 0,
						   regmap_irq_get_domain(info->irq_data));
			break;
		}
	}

	if (ret)
		return dev_err_probe(dev, ret, "Failed to add the exclusive devices\n");

	return devm_mfd_add_devices(dev, PLATFORM_DEVID_AUTO,
				    info->mt6371 ? mt6371_devices : mt6370_devices,
				    info->mt6371 ? ARRAY_SIZE(mt6371_devices) :
					   ARRAY_SIZE(mt6370_devices),
				    NULL, 0,
				    regmap_irq_get_domain(info->irq_data));
}

static const struct of_device_id mt6370_match_table[] = {
	{ .compatible = "mediatek,mt6370" },
	{ .compatible = "mediatek,mt6371" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6370_match_table);

static struct i2c_driver mt6370_driver = {
	.driver = {
		.name = "mt6370",
		.of_match_table = mt6370_match_table,
	},
	.probe = mt6370_probe,
};
module_i2c_driver(mt6370_driver);

MODULE_AUTHOR("ChiYuan Huang <cy_huang@richtek.com>");
MODULE_DESCRIPTION("MediaTek MT6370 SubPMIC Driver");
MODULE_LICENSE("GPL v2");
