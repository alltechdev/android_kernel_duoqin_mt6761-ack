// SPDX-License-Identifier: GPL-2.0-only
/* MT6761 single-device MUSB platform binding. Copyright 2026 alltechdev */
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/property.h>
#include <linux/usb/of.h>
#include "musb_core.h"
#include "mt6761-platform.h"
#include "mt6761-irq.h"
#include "mt6761-hsdma.h"

/* Keep the register clock independent of the data PHY power vote. BC1.2
 * can then own the pins while an idle controller saves its PM context.
 * CCF shares the same clocks with the PHY provider.
 */
struct mt6761_resources {
	struct mt6761_controller owner;
	struct clk_bulk_data clocks[2];
	struct clk *univpll;
	u64 *original_mask;
	u64 coherent_mask;
	u64 stream_mask;
	bool clocked;
};

int mt6761_register_clocks_on(struct mt6761_controller *owner)
{
	struct mt6761_resources *r = container_of(owner, struct mt6761_resources, owner);
	int ret;

	if (r->clocked)
		return 0;
	ret = clk_set_parent(r->clocks[0].clk, r->univpll);
	if (ret)
		return ret;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(r->clocks), r->clocks);
	if (!ret)
		r->clocked = true;
	return ret;
}

void mt6761_register_clocks_off(struct mt6761_controller *owner)
{
	struct mt6761_resources *r = container_of(owner, struct mt6761_resources, owner);

	if (r->clocked) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(r->clocks), r->clocks);
		r->clocked = false;
	}
}

static void mt6761_release(void *data)
{
	struct mt6761_resources *r = data;
	struct device *dev = r->owner.dev;

	mt6761_register_clocks_off(&r->owner);
	phy_exit(r->owner.phy);
	dev->dma_mask = r->original_mask;
	dev->coherent_dma_mask = r->coherent_mask;
}

static int mt6761_init(struct musb *m)
{
	struct mt6761_controller *owner = m->f21_owner;
	u16 version;
	int ret;

	if (!owner || owner->dev != m->controller)
		return -EINVAL;
	ret = mt6761_register_clocks_on(owner);
	if (ret)
		return ret;
	m->phy = owner->phy;
	version = musb_readw(m->mregs, MUSB_HWVERS);
	if (!version || version == 0xffff)
		return -EIO;
	/* Mask the shared interrupt before any engine is registered. */
	musb_writel(m->mregs, MT6761_L1_MASK, 0);
	return musb_readl(m->mregs, MT6761_L1_MASK) ? -EIO : 0;
}

static int mt6761_exit(struct musb *m)
{
	/* The final runtime PM put can still save register context.
	 * The managed resource action releases the last clock vote.
	 */
	m->phy = NULL;
	return 0;
}

static int mt6761_set_mode(struct musb *m, u8 mode)
{
	if (mode != MUSB_OTG)
		return -EOPNOTSUPP;
	return m->port_mode == MUSB_OTG ? 0 : -EINVAL;
}

static const struct musb_platform_ops mt6761_ops = {
	.quirks = MUSB_MT6761 | MUSB_INDEXED_EP | MUSB_DMA_INVENTRA | MUSB_PRESERVE_SESSION,
	.init = mt6761_init,
	.exit = mt6761_exit,
	.dma_init = mt6761_host_dma_init,
	.dma_exit = mt6761_hsdma_destroy,
	.set_mode = mt6761_set_mode,
};

static const struct musb_hdrc_config mt6761_config = {
	.multipoint = true,
	.dyn_fifo = true,
	.num_eps = 16,
	.ram_bits = 11,
	.maximum_speed = USB_SPEED_HIGH,
};

int mt6761_platform_prepare(struct device *dev, struct musb_hdrc_platform_data *plat)
{
	struct mt6761_resources *r;
	int ret;

	if (usb_get_dr_mode(dev) != USB_DR_MODE_OTG ||
	    !device_property_read_bool(dev, "usb-role-switch") || !dev->dma_mask)
		return -EINVAL;
	r = devm_kzalloc(dev, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	r->owner.dev = dev;
	r->owner.phy = devm_phy_get(dev, "usb");
	if (IS_ERR(r->owner.phy))
		return PTR_ERR(r->owner.phy);
	r->owner.charger = devm_power_supply_get_by_reference(dev, "charger");
	if (IS_ERR(r->owner.charger))
		return PTR_ERR(r->owner.charger);
	if (!r->owner.charger)
		return -EPROBE_DEFER;
	r->clocks[0].id = "mcu";
	r->clocks[1].id = "main";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(r->clocks), r->clocks);
	if (ret)
		return ret;
	r->univpll = devm_clk_get(dev, "univpll");
	if (IS_ERR(r->univpll))
		return PTR_ERR(r->univpll);
	ret = phy_init(r->owner.phy);
	if (ret)
		return ret;
	/* OF can alias the two masks. QMU requires separate 36-bit streaming
	 * and 32-bit coherent masks before the HCD or gadget can map buffers.
	 */
	r->original_mask = dev->dma_mask;
	r->coherent_mask = dev->coherent_dma_mask;
	r->stream_mask = *dev->dma_mask;
	dev->dma_mask = &r->stream_mask;
	ret = devm_add_action_or_reset(dev, mt6761_release, r);
	if (ret)
		return ret;
	ret = dma_set_mask(dev, DMA_BIT_MASK(36));
	if (ret)
		return ret;
	ret = dma_set_coherent_mask(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	*plat = (struct musb_hdrc_platform_data) {
		.mode = MUSB_OTG,
		.config = &mt6761_config,
		.platform_ops = &mt6761_ops,
		.board_data = &r->owner,
	};
	return 0;
}
