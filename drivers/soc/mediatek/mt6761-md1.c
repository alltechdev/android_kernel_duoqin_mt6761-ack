// SPDX-License-Identifier: GPL-2.0-only
/* MT6761 modem image and shared-memory handoff from Little Kernel. */
#include <linux/io.h>
#include <linux/kobject.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include "mt6761-ccif-runtime.h"
#include "mt6761-md1-resources.h"
#include "mt6761-md1-shmem.h"
#include "mt6761-md1-controller.h"
#include "mt6761-md1-features.h"
#include "mt6761-md1-ports.h"
#include "mt6761-md1-rpc.h"
#include "mt6761-md1-net.h"

struct mt6761_md1 {
	struct mt6761_md1_features features;
	struct mt6761_md1_ports *ports;
	struct mt6761_md1_rpc rpc;
	struct mt6761_md1_net *net;
	struct mt6761_md1_resources res;
	struct mt6761_md1_shmem shmem;
	struct mt6761_md1_controller ctrl;
	struct mutex lifecycle;
	bool shutdown;
};

#include "mt6761-md1-sysfs.h"

static int md1_check_region(const char *compat, const struct md1_region *region)
{
	struct device_node *np;
	struct resource res;
	int ret;

	np = of_find_compatible_node(NULL, NULL, compat);
	if (!np)
		return -ENOENT;
	ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (ret)
		return ret;
	if (!region->size || region->base < res.start || region->base > res.end ||
	    region->size - 1 > res.end - region->base)
		return -ERANGE;
	return 0;
}

static int md1_dispatch(void *data, u32 queue, const u8 *frame, u32 bytes)
{
	struct mt6761_md1 *md = data;
	int ret;

	ret = mt6761_md1_ports_frame(md->ports, queue, frame, bytes);
	if (ret == -ENOENT)
		ret = mt6761_md1_rpc_frame(&md->rpc, queue, frame, bytes);
	if (ret == -ENOENT) {
		dev_warn_ratelimited(md->res.dev, "unclaimed CCCI RX %u on queue %u\n",
				     get_unaligned_le16(frame + 8), queue);
		return -ENOTCONN;
	}
	return ret;
}

static void md1_packet(void *data, u32 id, const u8 *payload, u32 bytes)
{
	struct mt6761_md1 *md = data;

	mt6761_md1_net_packet(md->net, id, payload, bytes);
}

static void md1_status_event(void *data, int type)
{
	struct mt6761_md1 *md = data;

	mt6761_md1_ports_status(md->ports, type);
}

static void md1_ready(void *data)
{
	struct mt6761_md1 *md = data;

	mt6761_md1_net_ready(md->net);
}

static void md1_flush(void *data)
{
	struct mt6761_md1 *md = data;

	mt6761_md1_net_flush(md->net);
	mt6761_md1_ports_flush(md->ports);
	mt6761_md1_rpc_reset(&md->rpc);
}

int mt6761_md1_set_boot_data(void *data, const u32 words[16])
{
	struct mt6761_md1 *md = data;
	int ret;

	mutex_lock(&md->lifecycle);
	ret = md->shutdown ? -ESHUTDOWN : mt6761_md1_boot_config(&md->features, words);
	mutex_unlock(&md->lifecycle);
	return ret;
}

static int md1_control(void *data, bool on);

static void md1_signal(void *data, u32 bits)
{
	struct mt6761_md1 *md = data;
	int ret;

	if (!(bits & BIT(16)) || md->ctrl.ee != MD1_EE_IDLE)
		return;
	ret = mt6761_md1_monitor_send(md->ports, MD1_MONITOR_EXCEPTION);
	if (ret)
		dev_warn_ratelimited(md->res.dev, "MD1 exception notification: %d\n", ret);
}

static const struct mt6761_md1_controller_ops md1_ops = {
	.signal = md1_signal,
	.frame = md1_dispatch,
	.packet = md1_packet,
	.ready = md1_ready,
	.status = md1_status_event,
	.flush = md1_flush,
};

static int mt6761_md1_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct md1_region tags;
	struct mt6761_md1 *md;
	struct md1_layout *layout;
	const u8 *info;
	void *buf;
	u32 count;
	int len, ret;

	/* The CCCI descriptor is little-endian, unlike ordinary DT cells. */
	info = of_get_property(dev->of_node, "ccci,modem_info_v2", &len);
	if (!info || len < 32 || get_unaligned_le32(info + 16) != 3)
		return dev_err_probe(dev, -EINVAL, "missing LK v3 handoff\n");
	if (get_unaligned_le32(info + 12) || get_unaligned_le32(info + 28) ||
	    !(get_unaligned_le32(info + 24) & 1))
		return dev_err_probe(dev, -ENODEV, "LK did not load MD1\n");

	tags.base = get_unaligned_le64(info);
	tags.size = get_unaligned_le32(info + 8);
	count = get_unaligned_le32(info + 20);
	ret = md1_check_region("mediatek,ccci_tag_mem", &tags);
	if (ret || tags.size >= 65536)
		return dev_err_probe(dev, -ERANGE, "invalid tag reservation\n");
	md = devm_kzalloc(dev, sizeof(*md), GFP_KERNEL);
	if (!md)
		return -ENOMEM;
	layout = &md->features.layout;
	buf = memremap(tags.base, tags.size, MEMREMAP_WB);
	if (!buf)
		return dev_err_probe(dev, -ENOMEM, "cannot map CCCI tags\n");
	ret = mt6761_md1_features_parse(&md->features, buf, tags.size, count);
	memunmap(buf);
	if (ret)
		return dev_err_probe(dev, ret, "invalid CCCI layout\n");

	ret = md1_check_region("mediatek,md_mem_usage", &layout->image);
	if (!ret)
		ret = md1_check_region("mediatek,ap_md_nc_smem", &layout->nc);
	if (!ret)
		ret = md1_check_region("mediatek,ap_md_c_smem", &layout->cache);
	if (ret)
		return dev_err_probe(dev, ret, "MD1 outside LK reservations\n");

	ret = mt6761_md1_get_resources(pdev, &md->res);
	if (ret)
		return dev_err_probe(dev, ret, "MD1 transport resources unavailable\n");
	/* The CPU alias has to be excluded before paging_init(). Never clear
	 * shared memory here; the modem needs to be halted before ring setup.
	 */
	ret = mt6761_md1_shmem_map(dev, &md->shmem, layout, &md->features.bank);
	if (ret)
		return dev_err_probe(dev, ret, "MD1 shared memory unavailable\n");
	md->ports = mt6761_md1_ports_alloc(dev, &md->ctrl);
	if (IS_ERR(md->ports))
		return PTR_ERR(md->ports);
	ret = mt6761_md1_rpc_init(&md->rpc, dev, md->ports);
	if (ret)
		return dev_err_probe(dev, ret, "MD1 RPC ADC unavailable\n");
	ret = mt6761_md1_controller_bind(&md->ctrl, &md->res, &md->shmem, &md1_ops, md);
	if (ret)
		return dev_err_probe(dev, ret, "MD1 controller unavailable\n");
	md->net = mt6761_md1_net_register(dev, &md->ctrl.hif, &md->rpc);
	if (IS_ERR(md->net))
		return dev_err_probe(dev, PTR_ERR(md->net), "MD1 networking unavailable\n");
	mutex_init(&md->lifecycle);
	ret = md1_status_register(dev, md);
	if (ret)
		return dev_err_probe(dev, ret, "CCCI status registration failed\n");
	ret = mt6761_md1_ports_register(md->ports, md1_control);
	if (ret)
		return dev_err_probe(dev, ret, "MD1 character ports unavailable\n");
	platform_set_drvdata(pdev, md);
	dev_info(dev, "MD1 bank4 cache offset %#x, DFD %u, UDC %u + %u bytes\n",
		 md->features.bank.cache_offset, md->features.bank.dfd,
		 md->features.bank.udc_nc, md->features.bank.udc_cache);
	dev_info(dev, "MD1 type %u, %u tags, image %u, shared %u + %u bytes\n",
		 layout->type, count, layout->image.size, layout->nc.size,
		 layout->cache.size);
	return 0;
}

static int md1_start(struct mt6761_md1 *md)
{
	struct mt6761_ccif_inputs inputs;
	int ret;

	lockdep_assert_held(&md->lifecycle);
	mutex_lock(&md->ctrl.lock);
	if (md->ctrl.active || md->ctrl.stop_error || md->ctrl.stopping) {
		mutex_unlock(&md->ctrl.lock);
		return -EBUSY;
	}
	ret = md->features.cleared ? 0 :
		mt6761_md1_features_clear(&md->features, &md->ctrl.power);
	if (!ret)
		ret = mt6761_md1_features_prepare(&md->features, &md->shmem, &inputs);
	mutex_unlock(&md->ctrl.lock);
	if (ret) {
		dev_err(md->res.dev, "MD1 runtime setup failed: %d\n", ret);
		return ret;
	}
	dev_info(md->res.dev, "MD1 world mode %#x, boot mode %u\n",
		 inputs.world_mode, inputs.boot_mode);
	return mt6761_md1_controller_start(&md->ctrl, &inputs);
}

static int md1_control(void *data, bool on)
{
	struct mt6761_md1 *md = data;
	int ret;

	mutex_lock(&md->lifecycle);
	if (md->shutdown)
		ret = -ESHUTDOWN;
	else if (on)
		ret = md1_start(md);
	else
		ret = mt6761_md1_controller_stop(&md->ctrl);
	mutex_unlock(&md->lifecycle);
	return ret;
}

/* Exercise the boot handshake separately from the Android radio service. */
static ssize_t modem_power_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct mt6761_md1 *md = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	ret = mt6761_md1_manual_power(md->ports, on);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(modem_power);

static struct attribute *md1_attrs[] = {
	&dev_attr_modem_power.attr,
	NULL,
};
ATTRIBUTE_GROUPS(md1);

static void mt6761_md1_shutdown(struct platform_device *pdev)
{
	struct mt6761_md1 *md = platform_get_drvdata(pdev);
	int ret;

	mutex_lock(&md->lifecycle);
	md->shutdown = true;
	ret = mt6761_md1_controller_stop(&md->ctrl);
	mutex_unlock(&md->lifecycle);
	if (ret)
		dev_err(&pdev->dev, "MD1 shutdown failed: %d\n", ret);
}

static const struct of_device_id mt6761_md1_match[] = {
	{ .compatible = "mediatek,mddriver-mt6761" },
	{}
};

static struct platform_driver mt6761_md1_driver = {
	.probe = mt6761_md1_probe,
	.shutdown = mt6761_md1_shutdown,
	.driver = {
		.name = "mt6761-md1",
		.suppress_bind_attrs = true,
		.dev_groups = md1_groups,
		.of_match_table = mt6761_md1_match,
	},
};
builtin_platform_driver(mt6761_md1_driver);
