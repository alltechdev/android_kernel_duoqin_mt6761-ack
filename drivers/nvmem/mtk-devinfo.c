// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2020 MediaTek Inc.
 * Author: Mac Lu <mac.lu@mediatek.com>
 *
 * MT6761 adaptation to current NVMEM APIs. Preserve the reference boot-firmware
 * ATAG data source; the legacy DT MMIO reg property is not a proven substitute.
 */
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#define MTK_DEVINFO_MAX_WORDS 300U

struct mtk_devinfo_priv {
	u8 *data;
	size_t size;
};

static int mtk_devinfo_parse_dt(struct mtk_devinfo_priv *priv, struct device *dev)
{
	struct device_node *chosen;
	const u8 *tag;
	u32 count;
	int length, ret = 0;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		chosen = of_find_node_by_path("/chosen@0");
	if (!chosen)
		return dev_err_probe(dev, -ENXIO, "No firmware chosen node\n");

	tag = of_get_property(chosen, "atag,devinfo", &length);
	if (!tag || length < sizeof(u32)) {
		ret = dev_err_probe(dev, -ENXIO, "No valid firmware devinfo header\n");
		goto put_node;
	}
	/* The boot ATAG is a little-endian struct, not an OF big-endian cell list. */
	count = get_unaligned_le32(tag);
	if (!count || count > MTK_DEVINFO_MAX_WORDS ||
	    count > (length - sizeof(u32)) / sizeof(u32)) {
		ret = dev_err_probe(dev, -EINVAL, "Invalid firmware devinfo length\n");
		goto put_node;
	}
	priv->size = count * sizeof(u32);
	priv->data = devm_kmemdup(dev, tag + sizeof(u32), priv->size, GFP_KERNEL);
	if (!priv->data)
		ret = -ENOMEM;
put_node:
	of_node_put(chosen);
	return ret;
}

static int mtk_devinfo_read(void *context, unsigned int reg, void *val, size_t bytes)
{
	struct mtk_devinfo_priv *priv = context;

	if (!IS_ALIGNED(reg, sizeof(u32)) || !IS_ALIGNED(bytes, sizeof(u32)) ||
	    reg > priv->size || bytes > priv->size - reg)
		return -EINVAL;
	memcpy(val, priv->data + reg, bytes);
	return 0;
}

static int mtk_devinfo_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_devinfo_priv *priv;
	struct nvmem_config config = {};
	struct nvmem_device *nvmem;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	ret = mtk_devinfo_parse_dt(priv, dev);
	if (ret)
		return ret;

	config.name = "mtk-devinfo";
	config.dev = dev;
	config.owner = THIS_MODULE;
	config.priv = priv;
	config.size = priv->size;
	config.stride = sizeof(u32);
	config.word_size = sizeof(u32);
	config.read_only = true;
	config.reg_read = mtk_devinfo_read;
	config.add_legacy_fixed_of_cells = true;
	nvmem = devm_nvmem_register(dev, &config);
	return PTR_ERR_OR_ZERO(nvmem);
}

static const struct of_device_id mtk_devinfo_of_match[] = {
	{ .compatible = "mediatek,devinfo" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_devinfo_of_match);

static struct platform_driver mtk_devinfo_driver = {
	.probe = mtk_devinfo_probe,
	.driver = {
		.name = "mediatek,devinfo",
		.of_match_table = mtk_devinfo_of_match,
	},
};

static int __init mtk_devinfo_init(void)
{
	return platform_driver_register(&mtk_devinfo_driver);
}
subsys_initcall(mtk_devinfo_init);

static void __exit mtk_devinfo_exit(void)
{
	platform_driver_unregister(&mtk_devinfo_driver);
}
module_exit(mtk_devinfo_exit);

MODULE_AUTHOR("Mac Lu <mac.lu@mediatek.com>");
MODULE_DESCRIPTION("MediaTek boot-firmware device information NVMEM provider");
MODULE_LICENSE("GPL v2");
