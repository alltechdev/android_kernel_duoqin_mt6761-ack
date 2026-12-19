// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2019 MediaTek Inc.
 * Adapted from F21 4.19 at 032680ae0e12609682d8338738559392d79cbb1b,
 * drivers/misc/mediatek/btif/common/{mtk_btif,mtk_btif_exp,btif_plat,
 * btif_dma_plat}.c. This is the shared CONSYS transport below STP/WMT.
 */
#ifdef __KERNEL__
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeirq.h>
#include <linux/slab.h>
#endif

#include "mt6761-btif-platform.h"
#include "mt6761-btif.h"
#include "mt6761-btif-dma.h"

/* The F21 Pro BSP holds the phone awake this long for a Bluetooth event. */
#define BTIF_AWAKE_MS	100

enum btif_window {
	BTIF_CORE,
	BTIF_TX,
	BTIF_RX,
	BTIF_WINDOWS,
};

struct btif_channel {
	struct mt6761_btif_dma dma;
	u8 *ring;
	dma_addr_t addr;
};

struct mt6761_btif_port {
	struct device *dev;
	struct device *consys;
	struct mutex lifecycle;
	struct mutex io;
	struct clk_bulk_data clocks[2];
	void __iomem *regs[BTIF_WINDOWS];
	int irq[BTIF_WINDOWS];
	struct mt6761_btif pio;
	struct btif_channel tx;
	struct btif_channel rx;
	struct mt6761_btif_client client;
	u8 *buffer;
	bool use_dma;
	bool active;
};

static irqreturn_t btif_irq_thread(int irq, void *data)
{
	struct mt6761_btif_port *port = data;
	struct mt6761_btif_batch batch;
	const u8 *bytes = port->buffer;
	int ret = 0;

	mutex_lock(&port->io);
	if (!port->active)
		goto out;
	if (!port->use_dma) {
		if (!mt6761_btif_irq(&port->pio, &batch))
			goto out;
		ret = batch.received;
		bytes = batch.rx;
	} else if (irq == port->irq[BTIF_RX]) {
		ret = mt6761_btif_dma_rx(&port->rx.dma, port->buffer, BTIF_VFF_BYTES);
	} else if (irq == port->irq[BTIF_TX]) {
		ret = mt6761_btif_dma_tx_irq(&port->tx.dma);
		if (ret == -EAGAIN)
			ret = 0;
	}
out:
	mutex_unlock(&port->io);
	/* IRQF_ONESHOT protects the RX buffer. Close waits for both callbacks. */
	if (ret > 0) {
		pm_wakeup_event(port->dev, BTIF_AWAKE_MS);
		port->client.receive(port->client.context, bytes, ret);
	}
	if (ret < 0)
		port->client.fault(port->client.context, ret);
	return IRQ_HANDLED;
}

int mt6761_btif_write_data(struct mt6761_btif_port *port, const u8 *data, unsigned int len)
{
	int ret;

	mutex_lock(&port->io);
	if (!port->active)
		ret = -ESHUTDOWN;
	else if (port->use_dma)
		ret = mt6761_btif_dma_tx(&port->tx.dma, data, len);
	else
		ret = mt6761_btif_enqueue(&port->pio, data, len);
	mutex_unlock(&port->io);
	return ret;
}

bool mt6761_btif_port_idle(struct mt6761_btif_port *port)
{
	bool idle;

	mutex_lock(&port->io);
	idle = port->active && mt6761_btif_idle(&port->pio) &&
	       (!port->use_dma || (mt6761_btif_dma_tx_idle(&port->tx.dma) &&
				   !mt6761_vff_snapshot(&port->rx.dma) &&
				   !readl(port->rx.dma.base + BTIF_VFF_INTERNAL)));
	mutex_unlock(&port->io);
	return idle;
}

int mt6761_btif_port_wake(struct mt6761_btif_port *port)
{
	int ret = 0;

	mutex_lock(&port->io);
	if (port->active)
		mt6761_btif_wake(&port->pio);
	else
		ret = -ESHUTDOWN;
	mutex_unlock(&port->io);
	return ret;
}

static int btif_start_channel(struct mt6761_btif_port *port, struct btif_channel *ch,
			      enum btif_window window)
{
	ch->ring = dma_alloc_coherent(port->dev, BTIF_VFF_BYTES, &ch->addr, GFP_KERNEL);
	if (!ch->ring)
		return -ENOMEM;
	return mt6761_btif_dma_start(&ch->dma, port->regs[window], ch->ring,
				     ch->addr, BTIF_VFF_BYTES, window == BTIF_TX);
}

static int btif_stop_channel(struct mt6761_btif_port *port, struct btif_channel *ch)
{
	int ret;

	if (ch->dma.base) {
		ret = mt6761_btif_dma_stop(&ch->dma);
		if (ret)
			return ret;
	}
	if (ch->ring) {
		dma_free_coherent(port->dev, BTIF_VFF_BYTES, ch->ring, ch->addr);
		ch->ring = NULL;
	}
	return 0;
}

/* Called with lifecycle held and no IRQ thread touching either channel. */
static int btif_power_down(struct mt6761_btif_port *port)
{
	int tx_err, rx_err;

	mt6761_btif_update(&port->pio, MT6761_BTIF_IER,
			    MT6761_BTIF_IER_TX | MT6761_BTIF_IER_RX, false);
	mt6761_btif_update(&port->pio, MT6761_BTIF_DMA_EN,
			    MT6761_BTIF_DMA_TX | MT6761_BTIF_DMA_RX, false);
	tx_err = btif_stop_channel(port, &port->tx);
	rx_err = btif_stop_channel(port, &port->rx);
	if (tx_err || rx_err)
		return tx_err ?: rx_err;
	clk_bulk_disable_unprepare(port->use_dma ? 2 : 1, port->clocks);
	pm_runtime_put(port->consys);
	put_device(port->consys);
	port->consys = NULL;
	return 0;
}

int mt6761_btif_open(struct mt6761_btif_port *port, struct device *consys,
		     const struct mt6761_btif_client *client, bool use_dma)
{
	int ret;

	if (!client || !client->receive || !client->fault || !consys ||
	    !of_device_is_compatible(consys->of_node, "mediatek,mt6761-consys"))
		return -EINVAL;

	mutex_lock(&port->lifecycle);
	if (port->consys) {
		ret = -EBUSY;
		goto out;
	}
	/* Never power up CONSYS on behalf of an uninitialized WMT stack. */
	ret = pm_runtime_get_if_in_use(consys);
	if (ret <= 0) {
		ret = ret ?: -EHOSTDOWN;
		goto out;
	}
	ret = clk_bulk_prepare_enable(use_dma ? 2 : 1, port->clocks);
	if (ret) {
		pm_runtime_put(consys);
		goto out;
	}

	port->consys = get_device(consys);
	port->use_dma = use_dma;
	mt6761_btif_init_pio(&port->pio, port->regs[BTIF_CORE]);
	if (use_dma) {
		mt6761_btif_update(&port->pio, MT6761_BTIF_IER, MT6761_BTIF_IER_RX, false);
		ret = btif_start_channel(port, &port->tx, BTIF_TX);
		if (!ret)
			ret = btif_start_channel(port, &port->rx, BTIF_RX);
		if (ret) {
			ret = btif_power_down(port) ?: ret;
			goto out;
		}
		mt6761_btif_update(&port->pio, MT6761_BTIF_DMA_EN,
				    MT6761_BTIF_DMA_TX | MT6761_BTIF_DMA_RX, true);
	}

	mutex_lock(&port->io);
	port->client = *client;
	port->active = true;
	mutex_unlock(&port->io);
	if (use_dma) {
		enable_irq(port->irq[BTIF_RX]);
		enable_irq(port->irq[BTIF_TX]);
	} else {
		enable_irq(port->irq[BTIF_CORE]);
	}
out:
	mutex_unlock(&port->lifecycle);
	return ret;
}

int mt6761_btif_close(struct mt6761_btif_port *port)
{
	bool active;
	int ret = 0;

	mutex_lock(&port->lifecycle);
	if (!port->consys)
		goto out;
	mutex_lock(&port->io);
	active = port->active;
	port->active = false;
	mutex_unlock(&port->io);
	/* Allow a running receive callback to finish a reentrant write. */
	if (active) {
		if (port->use_dma) {
			disable_irq(port->irq[BTIF_TX]);
			disable_irq(port->irq[BTIF_RX]);
		} else {
			disable_irq(port->irq[BTIF_CORE]);
		}
		port->client = (struct mt6761_btif_client){};
	}
	ret = btif_power_down(port);
out:
	mutex_unlock(&port->lifecycle);
	return ret;
}

static int btif_probe(struct platform_device *pdev)
{
	static const char * const names[] = { "btif", "tx-dma", "rx-dma" };
	struct device *dev = &pdev->dev;
	struct mt6761_btif_port *port;
	int i, ret;

	port = devm_kzalloc(dev, sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;
	port->buffer = devm_kmalloc(dev, BTIF_VFF_BYTES, GFP_KERNEL);
	if (!port->buffer)
		return -ENOMEM;
	port->dev = dev;
	mutex_init(&port->lifecycle);
	mutex_init(&port->io);
	port->clocks[0].id = "btifc";
	port->clocks[1].id = "apdmac";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(port->clocks), port->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "BTIF clocks unavailable\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	for (i = 0; i < BTIF_WINDOWS; i++) {
		struct resource *res;

		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, names[i]);
		if (!res || resource_size(res) < (i ? 0x80 : 0x1000))
			return -EINVAL;
		port->regs[i] = devm_ioremap_resource(dev, res);
		if (IS_ERR(port->regs[i]))
			return PTR_ERR(port->regs[i]);
		port->irq[i] = platform_get_irq_byname(pdev, names[i]);
		if (port->irq[i] < 0)
			return port->irq[i];
		ret = devm_request_threaded_irq(dev, port->irq[i], NULL, btif_irq_thread,
						IRQF_ONESHOT | IRQF_NO_AUTOEN, names[i], port);
		if (ret)
			return dev_err_probe(dev, ret, "Cannot request %s IRQ\n", names[i]);
	}
	/*
	 * Firmware data ends system sleep, as with the F21 Pro BSP. The link
	 * layer expects an acknowledgement and gives up without one.
	 */
	ret = devm_device_init_wakeup(dev);
	if (!ret)
		ret = devm_pm_set_wake_irq(dev, port->irq[BTIF_RX]);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot wake on received data\n");
	platform_set_drvdata(pdev, port);
	return 0;
}

static void btif_shutdown(struct platform_device *pdev)
{
	int ret = mt6761_btif_close(platform_get_drvdata(pdev));

	if (ret)
		dev_err(&pdev->dev, "BTIF stop failed, retaining DMA resources: %d\n", ret);
}

static const struct of_device_id btif_of_match[] = {
	{ .compatible = "mediatek,mt6761-btif" },
	{}
};

static struct platform_driver btif_platform_driver = {
	.probe = btif_probe,
	.remove = btif_shutdown,
	.shutdown = btif_shutdown,
	.driver = {
		.name = "mt6761-btif",
		.of_match_table = btif_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(btif_platform_driver);

struct mt6761_btif_port *mt6761_btif_port_get(struct platform_device *pdev)
{
	struct mt6761_btif_port *port = ERR_PTR(-EPROBE_DEFER);

	device_lock(&pdev->dev);
	if (pdev->dev.driver == &btif_platform_driver.driver && device_is_bound(&pdev->dev))
		port = platform_get_drvdata(pdev);
	device_unlock(&pdev->dev);
	return port;
}

MODULE_DESCRIPTION("MT6761 CONSYS BTIF transport");
MODULE_LICENSE("GPL");
