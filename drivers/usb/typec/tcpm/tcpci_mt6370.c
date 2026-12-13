// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2022 Richtek Technology Corp.
 *
 * Author: ChiYuan Huang <cy_huang@richtek.com>
 */

#include <linux/bits.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/power_supply.h>
#include <linux/unaligned.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/tcpci.h>
#include <linux/usb/tcpm.h>

#define MT6370_REG_SYSCTRL8	0x9B

#define MT6370_AUTOIDLE_MASK	BIT(3)

#define MT6370_VENDOR_ID	0x29CF
#define MT6370_TCPC_DID_A	0x2170
#define MT6371_TCPC_DID		0x3072
#define MT6371_REG_MT_STATUS	0x97
#define MT6371_REG_MT_INT	0x98
#define MT6371_REG_MT_MASK	0x99
#define MT6371_REG_BMC_CTRL	0x90
#define MT6371_VSAFE0V		BIT(1)
#define MT6371_WAKEUP		BIT(0)
#define MT6371_VCONN_OV		BIT(7)
#define MT6371_VCONN_OC		BIT(1)
#define MT6371_DISCHARGE	BIT(5)

struct mt6370_priv {
	struct device *dev;
	struct regulator *vbus;
	struct power_supply *charger;
	bool mt6371;
	u16 device_id;
	struct tcpci *tcpci;
	struct tcpci_data tcpci_data;
};

static const struct reg_sequence mt6370_reg_init[] = {
	REG_SEQ(0xA0, 0x1, 1000),
	REG_SEQ(0x81, 0x38, 0),
	REG_SEQ(0x82, 0x82, 0),
	REG_SEQ(0xBA, 0xFC, 0),
	REG_SEQ(0xBB, 0x50, 0),
	REG_SEQ(0x9E, 0x8F, 0),
	REG_SEQ(0xA1, 0x5, 0),
	REG_SEQ(0xA2, 0x4, 0),
	REG_SEQ(0xA3, 0x4A, 0),
	REG_SEQ(0xA4, 0x01, 0),
	REG_SEQ(0x95, 0x01, 0),
	REG_SEQ(0x80, 0x71, 0),
	REG_SEQ(0x9B, 0x3A, 1000),
};

static int mt6370_tcpc_init(struct tcpci *tcpci, struct tcpci_data *data)
{
	struct mt6370_priv *priv = container_of(data, struct mt6370_priv, tcpci_data);
	__le16 did;
	int ret;

	ret = regmap_register_patch(data->regmap, mt6370_reg_init,
				    ARRAY_SIZE(mt6370_reg_init));
	if (ret)
		return ret;

	ret = regmap_raw_read(data->regmap, TCPC_BCD_DEV, &did, sizeof(u16));
	if (ret)
		return ret;

	if (le16_to_cpu(did) == MT6370_TCPC_DID_A)
		return regmap_write(data->regmap, TCPC_FAULT_CTRL, 0x80);

	if (priv->mt6371) {
		/* Exact MT6371 stock vendor interrupt initialization. */
		ret = regmap_write(data->regmap, MT6371_REG_MT_INT, 0xff);
		if (ret)
			return ret;
		ret = regmap_write(data->regmap, TCPC_FAULT_STATUS_MASK,
				   MT6371_VCONN_OV | MT6371_VCONN_OC);
		if (ret)
			return ret;
		return regmap_write(data->regmap, MT6371_REG_MT_MASK,
				    MT6371_VSAFE0V | MT6371_WAKEUP);
	}
	return 0;
}

static bool mt6371_is_vbus_vsafe0v(struct tcpci *tcpci, struct tcpci_data *data)
{
	unsigned int status;
	int ret = regmap_read(data->regmap, MT6371_REG_MT_STATUS, &status);

	return !ret && (status & MT6371_VSAFE0V);
}

static int mt6370_tcpc_set_vconn(struct tcpci *tcpci, struct tcpci_data *data,
				 bool enable)
{
	struct mt6370_priv *priv = container_of(data, struct mt6370_priv, tcpci_data);
	int ret;

	ret = regmap_update_bits(data->regmap, MT6370_REG_SYSCTRL8,
				 MT6370_AUTOIDLE_MASK,
				 enable ? 0 : MT6370_AUTOIDLE_MASK);
	if (ret || !enable || !priv->mt6371)
		return ret;
	/* Stock restores both VCONN protections whenever VCONN is enabled. */
	return regmap_write(data->regmap, TCPC_FAULT_STATUS_MASK,
			    MT6371_VCONN_OV | MT6371_VCONN_OC);
}

static int mt6370_tcpc_set_vbus(struct tcpci *tcpci, struct tcpci_data *data,
				bool source, bool sink)
{
	struct mt6370_priv *priv = container_of(data, struct mt6370_priv, tcpci_data);
	union power_supply_propval value = { .intval = sink && !source };
	int ret;

	if (source && sink)
		return -EINVAL;
	ret = regulator_is_enabled(priv->vbus);
	if (ret < 0)
		return ret;
	/* Disable local sourcing before any potentially slow detector cleanup. */
	if (ret && !source) {
		ret = regulator_disable(priv->vbus);
		if (ret)
			return ret;
	}
	if (priv->mt6371) {
		/* ONLINEfalse synchronously releases the real MT6357 detector/PHY. */
		ret = power_supply_set_property(priv->charger, POWER_SUPPLY_PROP_ONLINE, &value);
		if (ret)
			return ret;
	}
	ret = regulator_is_enabled(priv->vbus);
	if (ret < 0)
		return ret;
	if (!ret && source)
		return regulator_enable(priv->vbus);
	return 0;
}

static irqreturn_t mt6370_irq_handler(int irq, void *dev_id)
{
	struct mt6370_priv *priv = dev_id;
	struct regmap *map = priv->tcpci_data.regmap;
	unsigned int vendor, mask, fault;
	int ret;

	if (!priv->mt6371)
		return tcpci_irq(priv->tcpci);
	ret = regmap_read(map, MT6371_REG_MT_INT, &vendor);
	if (ret)
		goto failed;
	ret = regmap_read(map, MT6371_REG_MT_MASK, &mask);
	if (ret)
		goto failed;
	vendor &= mask;
	ret = regmap_read(map, TCPC_FAULT_STATUS, &fault);
	if (ret)
		goto failed;
	if (fault & MT6371_VCONN_OV) {
		ret = regmap_update_bits(map, MT6371_REG_BMC_CTRL,
					 MT6371_DISCHARGE, 0);
		if (ret)
			goto failed;
	}
	if (fault & MT6371_VCONN_OC) {
		ret = regmap_write(map, TCPC_FAULT_STATUS_MASK, MT6371_VCONN_OV);
		if (ret)
			goto failed;
	}
	if (fault & (MT6371_VCONN_OV | MT6371_VCONN_OC)) {
		ret = regmap_write(map, TCPC_FAULT_STATUS, fault);
		if (ret)
			goto failed;
	}
	if (vendor) {
		ret = regmap_write(map, MT6371_REG_MT_INT, vendor);
		if (ret)
			goto failed;
		if (vendor & MT6371_VSAFE0V)
			tcpm_vbus_change(tcpci_get_tcpm_port(priv->tcpci));
		if (vendor & MT6371_WAKEUP)
			tcpm_cc_change(tcpci_get_tcpm_port(priv->tcpci));
	}
	tcpci_irq(priv->tcpci);
	return IRQ_HANDLED;
failed:
	dev_err_ratelimited(priv->dev, "MT6371 vendor IRQ failed: %d\n", ret);
	return IRQ_HANDLED;
}

static int mt6370_check_vendor_info(struct mt6370_priv *priv)
{
	struct regmap *regmap = priv->tcpci_data.regmap;
	__le16 raw;
	u16 value;
	int ret;

	ret = regmap_raw_read(regmap, TCPC_VENDOR_ID, &raw, sizeof(raw));
	if (ret)
		return ret;
	value = le16_to_cpu(raw);
	if (value != MT6370_VENDOR_ID)
		return dev_err_probe(priv->dev, -ENODEV, "Vendor ID mismatch: %04x\n", value);
	if (!priv->mt6371)
		return 0;
	/* Keep the exact three product IDs accepted by the stock generation.
	 * The fitted DID3072 is measured; its product ID is not yet observed.
	 */
	ret = regmap_raw_read(regmap, TCPC_PRODUCT_ID, &raw, sizeof(raw));
	if (ret)
		return ret;
	value = le16_to_cpu(raw);
	if (value != 0x5081 && value != 0x5101 && value != 0x6372)
		return dev_err_probe(priv->dev, -ENODEV, "Product ID mismatch: %04x\n", value);
	ret = regmap_raw_read(regmap, TCPC_BCD_DEV, &raw, sizeof(raw));
	if (ret)
		return ret;
	priv->device_id = le16_to_cpu(raw);
	if (priv->device_id != MT6371_TCPC_DID)
		return dev_err_probe(priv->dev, -ENODEV, "Unqualified MT6371 DID: %04x\n", priv->device_id);
	return 0;
}

static void mt6370_unregister_tcpci_port(void *tcpci)
{
	tcpci_unregister_port(tcpci);
}

static int mt6370_tcpc_probe(struct platform_device *pdev)
{
	struct mt6370_priv *priv;
	struct device *dev = &pdev->dev;
	int irq, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->mt6371 = device_is_compatible(dev, "mediatek,mt6371-tcpc");

	priv->tcpci_data.regmap = dev_get_regmap(dev->parent, NULL);
	if (!priv->tcpci_data.regmap)
		return dev_err_probe(dev, -ENODEV, "Failed to init regmap\n");

	ret = mt6370_check_vendor_info(priv);
	if (ret)
		return ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	/* Assign TCPCI feature and ops */
	priv->tcpci_data.auto_discharge_disconnect = 1;
	priv->tcpci_data.init = mt6370_tcpc_init;
	priv->tcpci_data.set_vconn = mt6370_tcpc_set_vconn;
	if (priv->mt6371) {
		priv->tcpci_data.is_vbus_vsafe0v = mt6371_is_vbus_vsafe0v;
		priv->tcpci_data.vendor_alert_mask = TCPC_ALERT_FAULT;
	}

	priv->vbus = devm_regulator_get_optional(dev, "vbus");
	if (!IS_ERR(priv->vbus))
		priv->tcpci_data.set_vbus = mt6370_tcpc_set_vbus;
	else if (priv->mt6371 || PTR_ERR(priv->vbus) != -ENODEV)
		return dev_err_probe(dev, PTR_ERR(priv->vbus), "VBUS regulator unavailable\n");

	if (priv->mt6371) {
		priv->charger = devm_power_supply_get_by_reference(dev, "charger");
		if (IS_ERR(priv->charger))
			return dev_err_probe(dev, PTR_ERR(priv->charger), "Charger unavailable\n");
		if (!priv->charger)
			return -EPROBE_DEFER;
	}

	priv->tcpci = tcpci_register_port(dev, &priv->tcpci_data);
	if (IS_ERR(priv->tcpci))
		return dev_err_probe(dev, PTR_ERR(priv->tcpci),
				     "Failed to register tcpci port\n");

	ret = devm_add_action_or_reset(dev, mt6370_unregister_tcpci_port, priv->tcpci);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL, mt6370_irq_handler,
					IRQF_ONESHOT, dev_name(dev), priv);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to allocate irq\n");

	ret = device_init_wakeup(dev, true);
	if (ret)
		return ret;
	ret = dev_pm_set_wake_irq(dev, irq);
	if (ret) {
		device_init_wakeup(dev, false);
		return ret;
	}

	return 0;
}

static void mt6370_tcpc_remove(struct platform_device *pdev)
{
	dev_pm_clear_wake_irq(&pdev->dev);
	device_init_wakeup(&pdev->dev, false);
}

static const struct of_device_id mt6370_tcpc_devid_table[] = {
	{ .compatible = "mediatek,mt6370-tcpc" },
	{ .compatible = "mediatek,mt6371-tcpc" },
	{}
};
MODULE_DEVICE_TABLE(of, mt6370_tcpc_devid_table);

static struct platform_driver mt6370_tcpc_driver = {
	.driver = {
		.name = "mt6370-tcpc",
		.of_match_table = mt6370_tcpc_devid_table,
	},
	.probe = mt6370_tcpc_probe,
	.remove = mt6370_tcpc_remove,
};
module_platform_driver(mt6370_tcpc_driver);

MODULE_AUTHOR("ChiYuan Huang <cy_huang@richtek.com>");
MODULE_DESCRIPTION("MT6370 USB Type-C Port Controller Interface Driver");
MODULE_LICENSE("GPL v2");
