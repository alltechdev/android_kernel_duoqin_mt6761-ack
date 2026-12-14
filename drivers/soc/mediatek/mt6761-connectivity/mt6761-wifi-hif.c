// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016 MediaTek Inc.
 * F21 Pro CONNAC AXI transport. Adapted under GPLv2 from kernel-f21
 * 04d5c9fb900818e94aae8470bc7cab57654babe6, drivers/misc/mediatek/connectivity/
 * wlan/gen4m/{chips/connac/connac.c,chips/common/cmm_asic_connac.c,
 * os/linux/hif/axi/axi.c,os/linux/hif/common/{kal,hal}_pdma.c}.
 */
#ifdef __KERNEL__
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>

#include "mt6761-consys-power.h"
#endif
#include "mt6761-wifi-hif.h"

#define WIFI_AXI_BASE		0x18000000
#define WIFI_POOL_SIZE		(SZ_2M + SZ_1M)
#define WIFI_LPCTL		0x7000
#define WIFI_FW_OWN		BIT(0)
#define WIFI_CLR_OWN		BIT(1)
#define WIFI_DEADFEED		0xdeadfeed

/*
 * The DT aperture overlaps several CONSYS users. Claim only the Wi-Fi
 * subranges. Omit the reserved 0x5000 page and the overlapping aliases
 * in the BSP's 0x50000000 range. The mailbox is one read-only word.
 */
static const struct {
	u32 chip;
	u32 bus;
	u32 len;
} banks[WIFI_BANKS] = {
	[WIFI_PDMA]	= { 0x50000000, 0x04000, 0x01000 },
	[WIFI_DMASHDL]	= { 0x5000a000, 0x06000, 0x01000 },
	[WIFI_HOST_CSR]	= { 0x000e0000, 0x07000, 0x01000 },
	[WIFI_PLE]	= { 0x82060000, 0x08000, 0x04000 },
	[WIFI_PSE]	= { 0x82068000, 0x0c000, 0x02000 },
	[WIFI_PP]	= { 0x8206c000, 0x0e000, 0x02000 },
	[WIFI_PHY]	= { 0x82070000, 0x10000, 0x10000 },
	[WIFI_LMAC]	= { 0x820f0000, 0x20000, 0x10000 },
	[WIFI_WTBL]	= { 0x820e0000, 0x30000, 0x10000 },
	[WIFI_RAM]	= { 0x40000000, 0x70000, 0x10000 },
	[WIFI_MAILBOX]	= { 0x81030100, 0xa3100, 0x00004 },
	[WIFI_ON]	= { 0x820d0000, 0xae000, 0x01000 },
};

static void wifi_release_pool(void *data)
{
	of_reserved_mem_device_release(data);
}

static int wifi_get_pool(struct mt6761_wifi_hif *h)
{
	struct device *dev = h->dev;
	struct device_node *node;
	struct reserved_mem *mem;
	int ret;

	node = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!node)
		return -EINVAL;
	mem = of_reserved_mem_lookup(node);
	if (!of_device_is_available(node) || !of_device_is_compatible(node, "shared-dma-pool") ||
	    !of_property_read_bool(node, "no-map") || of_property_read_bool(node, "reusable"))
		mem = NULL;
	of_node_put(node);
	if (!mem || mem->size != WIFI_POOL_SIZE || !IS_ALIGNED(mem->base, SZ_16M) ||
	    mem->base < 0x40000000ULL || mem->base > 0xc0000000ULL - WIFI_POOL_SIZE)
		return -EINVAL;

	ret = of_reserved_mem_device_init(dev);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, wifi_release_pool, dev);
	if (ret)
		return ret;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(36));
	if (ret)
		return ret;

	/* The coherent pool allocator rounds each request to a power of two. */
	h->pool[0] = dmam_alloc_coherent(dev, SZ_2M, &h->dma[0], GFP_KERNEL);
	if (!h->pool[0])
		return -ENOMEM;
	h->pool[1] = dmam_alloc_coherent(dev, SZ_1M, &h->dma[1], GFP_KERNEL);
	if (!h->pool[1])
		return -ENOMEM;
	if (h->dma[0] != mem->base || h->dma[1] != mem->base + SZ_2M)
		return -ERANGE;
	return 0;
}

int mt6761_wifi_hif_get(struct platform_device *pdev, struct mt6761_wifi_hif *h)
{
	struct device *dev = &pdev->dev;
	struct mt6761_wifi_hif next = { .dev = dev };
	struct resource *res;
	unsigned int i;
	u32 spec[3];
	void *group;
	int ret;

	if (h->dev)
		return -EBUSY;
	if (!of_device_is_compatible(dev->of_node, "mediatek,mt6761-wifi"))
		return -ENODEV;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != WIFI_AXI_BASE || resource_size(res) != SZ_1M)
		return -EINVAL;
	ret = of_property_read_u32_array(dev->of_node, "interrupts", spec, 3);
	if (ret || spec[0] || spec[1] != 212 || spec[2] != IRQ_TYPE_LEVEL_LOW)
		return -EINVAL;
	next.irq = platform_get_irq(pdev, 0);
	if (next.irq < 0)
		return next.irq;

	group = devres_open_group(dev, NULL, GFP_KERNEL);
	if (!group)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(banks); i++) {
		struct resource bank = DEFINE_RES_MEM(res->start + banks[i].bus, banks[i].len);

		next.bank[i] = devm_ioremap_resource(dev, &bank);
		if (IS_ERR(next.bank[i])) {
			ret = PTR_ERR(next.bank[i]);
			goto fail;
		}
	}
	ret = wifi_get_pool(&next);
	if (ret)
		goto fail;
	devres_remove_group(dev, group);
	*h = next;
	return 0;
fail:
	devres_release_group(dev, group);
	return ret;
}

/* Preallocate descriptors and buffers before WMT function-on. Never infer
 * virtual adjacency across two independent DMA allocations.
 */
int mt6761_wifi_hif_alloc(struct mt6761_wifi_hif *h, size_t len, void **cpu, dma_addr_t *dma)
{
	size_t pos = h->used;
	unsigned int idx;
	size_t offset;

	if (!h->dev || !len || !cpu || !dma)
		return -EINVAL;
	if (h->power)
		return -EBUSY;
	if (len > SZ_2M)
		return -ENOSPC;
	len = ALIGN(len, 8);
	if (pos < SZ_2M && len > SZ_2M - pos)
		pos = SZ_2M;
	if (len > WIFI_POOL_SIZE - pos)
		return -ENOSPC;
	idx = pos >= SZ_2M;
	offset = idx ? pos - SZ_2M : pos;
	*cpu = h->pool[idx] + offset;
	*dma = h->dma[idx] + offset;
	h->used = pos + len;
	return 0;
}

static int wifi_active(const struct mt6761_wifi_hif *h)
{
	const struct mt6761_consys_power *p = h->power;

	if (!p || !p->ready || !pm_runtime_active(p->res.dev) || !pm_runtime_active(p->domain))
		return -EHOSTDOWN;
	return h->fault ? -EIO : 0;
}

int mt6761_wifi_hif_start(struct mt6761_wifi_hif *h, const struct mt6761_consys_power *power)
{
	int ret;

	if (!h->dev || !power || !power->res.dev || !power->domain || !power->res.misc_off)
		return -EINVAL;
	if (h->power)
		return -EBUSY;
	h->power = power;
	h->fault = false;
	h->driver_owned = false;
	ret = wifi_active(h);
	if (ret)
		h->power = NULL;
	return ret;
}

/* During firmware ownership only LPCTL can be read, including during wake. */
static int wifi_owner(struct mt6761_wifi_hif *h, u32 *val)
{
	int ret = wifi_active(h);

	if (ret)
		return ret;
	*val = readl(h->bank[WIFI_HOST_CSR]);
	if (*val == WIFI_DEADFEED || *val == U32_MAX) {
		h->fault = true;
		h->driver_owned = false;
		return -EIO;
	}
	h->driver_owned = !(*val & WIFI_FW_OWN);
	return 0;
}

/* One handshake attempt. The caller owns the sleepable retry deadline. */
int mt6761_wifi_hif_own(struct mt6761_wifi_hif *h, bool driver)
{
	u32 val;
	int ret = wifi_owner(h, &val);

	if (ret || driver == h->driver_owned)
		return ret;
	writel(driver ? WIFI_CLR_OWN : WIFI_FW_OWN, h->bank[WIFI_HOST_CSR]);
	ret = wifi_owner(h, &val);
	return ret ?: (driver == h->driver_owned ? 0 : -EAGAIN);
}

static int wifi_address(struct mt6761_wifi_hif *h, u32 reg, bool write, void __iomem **addr)
{
	unsigned int i;
	u32 val;
	int ret;

	if (!IS_ALIGNED(reg, 4))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(banks); i++) {
		u32 base = reg < 0x40000 ? banks[i].bus : banks[i].chip;

		if (reg < base || reg - base >= banks[i].len)
			continue;
		if ((i == WIFI_HOST_CSR && reg == base) || (write && i == WIFI_MAILBOX))
			return -EPERM;
		ret = wifi_owner(h, &val);
		if (ret)
			return ret;
		if (!h->driver_owned)
			return -EACCES;
		*addr = h->bank[i] + (reg - base);
		return 0;
	}
	return -ERANGE;
}

int mt6761_wifi_hif_read(struct mt6761_wifi_hif *h, u32 reg, u32 *val)
{
	void __iomem *addr;
	u32 word;
	int ret;

	if (!val)
		return -EINVAL;
	if (reg == WIFI_LPCTL || reg == banks[WIFI_HOST_CSR].chip)
		return wifi_owner(h, val);
	ret = wifi_address(h, reg, false, &addr);
	if (ret)
		return ret;
	word = readl(addr);
	/* Confirm the sentinel via CONSYS's shared CHIP_ID mapping. */
	if (word == WIFI_DEADFEED && readl(h->power->res.misc_off + 0x10) == WIFI_DEADFEED) {
		h->fault = true;
		h->driver_owned = false;
		return -EIO;
	}
	*val = word;
	return 0;
}

int mt6761_wifi_hif_write(struct mt6761_wifi_hif *h, u32 reg, u32 val)
{
	void __iomem *addr;
	int ret = wifi_address(h, reg, true, &addr);

	if (ret)
		return ret;
	writel(val, addr);
	return 0;
}

int mt6761_wifi_hif_request_irq(struct mt6761_wifi_hif *h, irq_handler_t handler, void *cookie)
{
	int ret = wifi_active(h);

	if (ret)
		return ret;
	if (!handler || !cookie)
		return -EINVAL;
	if (h->cookie)
		return -EBUSY;
	ret = devm_request_irq(h->dev, h->irq, handler, IRQF_SHARED, "mt6761-wifi", cookie);
	if (ret)
		return ret;
	ret = enable_irq_wake(h->irq);
	if (ret) {
		devm_free_irq(h->dev, h->irq, cookie);
		return ret;
	}
	h->cookie = cookie;
	return 0;
}

int mt6761_wifi_hif_free_irq(struct mt6761_wifi_hif *h)
{
	int ret;

	if (!h->cookie)
		return 0;
	ret = disable_irq_wake(h->irq);
	if (ret)
		return ret;
	devm_free_irq(h->dev, h->irq, h->cookie);
	h->cookie = NULL;
	return 0;
}

int mt6761_wifi_hif_stop(struct mt6761_wifi_hif *h)
{
	int ret = mt6761_wifi_hif_free_irq(h);

	if (ret)
		return ret;
	h->driver_owned = false;
	h->power = NULL;
	return 0;
}
