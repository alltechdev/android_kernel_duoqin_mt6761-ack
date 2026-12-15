// SPDX-License-Identifier: GPL-2.0-only
/*
 * F21 Pro CM4 preload check. Layout from MediaTek MT6761 LK mt_scp.c,
 * verify_load_scp_image(), and the F21 USA 6.1.3 tinysys partition.
 * Boot only from a verified TCM handoff. Release the boot clock after
 * CM4 calibration as in MediaTek cm4/v01/scp_helper.c (scp_A_notify_ws).
 */
#include <crypto/sha2.h>
#include <dt-bindings/clock/mt6761-clk.h>
#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/workqueue.h>
#include <linux/hex.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/sizes.h>

#include "mt6761-scp-abi.h"
#include "mt6761-scp-mpu.h"
#include "mt6761-scp-sensor.h"

static bool __init scp_image_matches(const void __iomem *src, size_t len,
				     const char *hex)
{
	u8 expected[SHA256_DIGEST_SIZE], digest[SHA256_DIGEST_SIZE], buf[256];
	struct sha256_ctx ctx;

	if (hex2bin(expected, hex, sizeof(expected)))
		return false;

	sha256_init(&ctx);
	while (len) {
		size_t n = min(len, sizeof(buf));

		memcpy_fromio(buf, src, n);
		sha256_update(&ctx, buf, n);
		src += n;
		len -= n;
	}
	sha256_final(&ctx, digest);
	return !memcmp(digest, expected, sizeof(digest));
}

#define CM4_HOST_IRQ	0x1c
#define CM4_SPM_IRQ	0x20
#define CM4_DOORBELL	0x28
#define CM4_IPC		BIT(0)
#define CM4_WDT		BIT(8)
#define CM4_EMI_SMC	MTK_SIP_SMC_CMD(0x50b)

struct cm4 {
	void __iomem *tcm;
	void __iomem *cfg;
	struct work_struct calibrated;
	struct device *dev;
	struct clk *boot_clk;
	int irq;
	bool ready;
	bool sensors;
	bool fault;
	bool started;
	struct regmap *infra;
	struct delayed_work configure;
	struct completion reply;
	spinlock_t lock;
	u32 pending;
	int result;
	u32 response[CM4_SENSOR_PACKET / 4];
	void __iomem *fifo;
	u32 shared;
};

static u32 cm4_region_field(unsigned int field, unsigned int group)
{
	struct arm_smccc_res res;

	arm_smccc_smc(CM4_EMI_SMC, 2, field, CM4_REGION, group, 0, 0, 0, &res);
	return res.a0;
}

static int cm4_region_status(u32 base)
{
	struct cm4_policy policy = {
		.first = cm4_region_field(0, 0),
		.last = cm4_region_field(1, 0),
		.permissions = { cm4_region_field(2, 0), cm4_region_field(2, 1) },
	};

	return cm4_policy_check(&policy, base);
}

static int cm4_protect(u32 base)
{
	const u32 permissions[] = { CM4_AP_AND_SCP, CM4_FORBID_ALL };
	struct arm_smccc_res res;
	int i, ret = cm4_region_status(base);

	/* Never replace an occupied region or relax its existing policy. */
	if (ret != -ENOENT)
		return ret;
	for (i = 1; i >= 0; i--) {
		u32 first = base >> 16;
		u32 last = first + 47;

		arm_smccc_smc(CM4_EMI_SMC, 0, first | (CM4_REGION << 24),
			      last | (i << 24), permissions[i], 0, 0, 0, &res);
		if (res.a0)
			return -EIO;
	}
	return cm4_region_status(base);
}

/* The infrastructure register is shared. Only clear bits from our own
 * request, and reject a pre-existing transaction or a missing cookie.
 */
static int cm4_awake(struct cm4 *scp, unsigned int bit)
{
	unsigned int value;
	int ret;

	ret = regmap_read(scp->infra, 0xb14, &value);
	if (ret || (value & 0xff))
		return ret ?: -EBUSY;
	ret = regmap_write(scp->infra, 0xb14, 0xa0 | bit);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(scp->infra, 0xb14, value,
				       !(value & bit) || (value & 0xf0) != 0xa0,
				       10, 1000000);
	if (!ret && (value & 0xf0) != 0xa0)
		ret = -EPROTO;
	if (regmap_write(scp->infra, 0xb18, 0xa0 | bit))
		return -EIO;
	return ret;
}

/* The boot work is the only sender. One outstanding message at a time. */
static int cm4_query(struct cm4 *scp, u32 type, u32 action, u32 arg)
{
	void __iomem *tx = scp->tcm + CM4_TX_OFFSET;
	u32 request[CM4_SENSOR_PACKET / 4] = { type | (action << 8), arg };
	unsigned long flags;
	int ret, unlock;

	if (READ_ONCE(scp->fault))
		return -EIO;
	ret = cm4_awake(scp, BIT(0));
	if (ret)
		return ret;
	if (readl(scp->cfg + CM4_DOORBELL) & BIT(0)) {
		ret = -EBUSY;
		goto release;
	}

	spin_lock_irqsave(&scp->lock, flags);
	if (scp->fault) {
		ret = -EIO;
		goto unlock_tx;
	}
	reinit_completion(&scp->reply);
	scp->result = -EINPROGRESS;
	scp->pending = request[0];
	__iowrite32_copy(tx + 16, request, ARRAY_SIZE(request));
	writel(sizeof(request), tx + 4);
	writel(CM4_SENSOR, tx);
	if (readl(tx) != CM4_SENSOR) {
		ret = -EIO;
		goto unlock_tx;
	}
	/* Complete mailbox writes and ID readback before ringing the doorbell. */
	mb();
	writel(BIT(0), scp->cfg + CM4_DOORBELL);
	readl(scp->cfg + CM4_DOORBELL);
unlock_tx:
	spin_unlock_irqrestore(&scp->lock, flags);
release:
	unlock = cm4_awake(scp, BIT(1));
	if (!ret)
		ret = unlock;
	if (!ret && !wait_for_completion_timeout(&scp->reply, msecs_to_jiffies(500)))
		ret = -ETIMEDOUT;
	spin_lock_irqsave(&scp->lock, flags);
	scp->pending = 0;
	if (!ret)
		ret = scp->fault ? -EIO : scp->result;
	spin_unlock_irqrestore(&scp->lock, flags);
	if (!ret && !cm4_sensor_response(sizeof(scp->response), scp->response[0],
					 type, action))
		ret = -EPROTO;
	return ret;
}

static bool cm4_sensor_reply(struct cm4 *scp, void __iomem *payload, u32 length, u32 first)
{
	unsigned long flags;
	bool matched = false;

	spin_lock_irqsave(&scp->lock, flags);
	if (scp->pending && length >= 2 && (first & 0xffff) == scp->pending) {
		if (length == sizeof(scp->response)) {
			__ioread32_copy(scp->response, payload, ARRAY_SIZE(scp->response));
			scp->result = 0;
		} else {
			scp->result = -EPROTO;
		}
		scp->pending = 0;
		matched = true;
	}
	spin_unlock_irqrestore(&scp->lock, flags);
	return matched;
}

static void cm4_sensor_boot(struct work_struct *work)
{
	struct cm4 *scp = container_of(to_delayed_work(work), struct cm4, configure);
	static const struct {
		u32 type;
		const char *name;
	} devices[] = { { 4, "stk3311_l" }, { 7, "stk3311_p" } };
	int ret, i;

	writel(0, scp->fifo);
	writel(0, scp->fifo + 4);
	writel(CM4_FIFO_BYTES, scp->fifo + 8);
	writel(0, scp->fifo + 12);
	/* Publish the FIFO header before sending its address to the CM4. */
	wmb();
	ret = cm4_query(scp, 0, CM4_SENSOR_CONFIG, scp->shared);
	pr_info("MT6761 SCP: sensor FIFO configuration result=%d\n", ret);
	if (ret)
		return;
	for (i = 0; i < ARRAY_SIZE(devices); i++) {
		ret = cm4_query(scp, devices[i].type, 5, 12);
		if (!ret && scp->response[1] != 12)
			ret = -EPROTO;
		pr_info("MT6761 SCP: sensor %u info result=%d stock match=%d\n",
			devices[i].type, ret,
			!ret && !strncmp((char *)&scp->response[2], devices[i].name, 16));
		if (ret)
			return;
	}
}

/* MediaTek cm4/v01/scp_ipi.c and scp_irq.c use distinct awake, SPM
 * and IPC acknowledgements.
 */
static irqreturn_t cm4_receive(int irq, void *data)
{
	struct cm4 *scp = data;
	void __iomem *rx = scp->tcm + CM4_RX_OFFSET;
	u32 status = readl(scp->cfg + CM4_HOST_IRQ);
	u32 id, length, word;
	bool matched = false;
	unsigned long flags;

	if ((status & CM4_WDT) || !(status & CM4_IPC)) {
		spin_lock_irqsave(&scp->lock, flags);
		WRITE_ONCE(scp->fault, true);
		scp->pending = 0;
		spin_unlock_irqrestore(&scp->lock, flags);
		disable_irq_nosync(irq);
		complete(&scp->reply);
		pr_err("MT6761 SCP: IRQ stopped, watchdog=%d\n", !!(status & CM4_WDT));
		return IRQ_HANDLED;
	}

	id = readl(rx);
	length = readl(rx + 4);
	if (!cm4_valid_message(id, length)) {
		pr_warn_ratelimited("MT6761 SCP: invalid mailbox frame\n");
		goto ack;
	}

	word = length >= 2 ? readl(rx + 16) : 0;
	if (id == CM4_READY) {
		WRITE_ONCE(scp->ready, word == CM4_TCM_SIZE);
		pr_info("MT6761 SCP: READY size match=%d\n", word == CM4_TCM_SIZE);
	} else if (id == CM4_ERROR_INFO && length == 40) {
		/* MediaTek scp_err_info.h. Keep the context string private. */
		pr_warn_ratelimited("MT6761 SCP: error case=%u sensor=%u\n",
				    word, readl(rx + 20));
	} else if (id == CM4_SENSOR && cm4_sensor_initialized(length, word)) {
		WRITE_ONCE(scp->sensors, true);
		pr_info("MT6761 SCP: sensor runtime initialized\n");
	} else if (id == CM4_SENSOR) {
		matched = cm4_sensor_reply(scp, rx + 16, length, word);
	} else {
		pr_info_ratelimited("MT6761 SCP: IPI %u length %u\n", id, length);
	}
	writel(BIT(2), scp->cfg + CM4_DOORBELL);
ack:
	writel(1, scp->cfg + CM4_SPM_IRQ);
	writel(CM4_IPC, scp->cfg + CM4_HOST_IRQ);
	if (id == CM4_READY && READ_ONCE(scp->ready))
		schedule_work(&scp->calibrated);
	if (matched) {
		readl(scp->cfg + CM4_HOST_IRQ);
		complete(&scp->reply);
	}
	if (scp->ready && scp->sensors && !scp->started) {
		scp->started = true;
		schedule_delayed_work(&scp->configure, msecs_to_jiffies(100));
	}
	return IRQ_HANDLED;
}

static void cm4_release_clock(void *data)
{
	clk_disable_unprepare(data);
	clk_put(data);
}

static void cm4_calibrated(struct work_struct *work)
{
	struct cm4 *scp = container_of(work, struct cm4, calibrated);

	/* One boot reference, even if the firmware repeats READY. */
	if (!scp->boot_clk || READ_ONCE(scp->fault))
		return;
	devm_release_action(scp->dev, cm4_release_clock, scp->boot_clk);
	scp->boot_clk = NULL;
	pr_info("MT6761 SCP: boot clock released after READY\n");
}

static int cm4_start(struct platform_device *pdev, void __iomem *tcm,
		     void __iomem *cfg, u32 shared, struct clk *clk)
{
	struct cm4 *scp;
	int ret;

	scp = devm_kzalloc(&pdev->dev, sizeof(*scp), GFP_KERNEL);
	if (!scp)
		return -ENOMEM;
	scp->dev = &pdev->dev;
	scp->boot_clk = clk;
	ret = devm_work_autocancel(&pdev->dev, &scp->calibrated, cm4_calibrated);
	if (ret)
		return ret;
	scp->tcm = tcm;
	scp->cfg = cfg;
	scp->shared = shared;
	scp->infra = syscon_regmap_lookup_by_compatible("mediatek,mt6761-infracfg");
	if (IS_ERR(scp->infra))
		return PTR_ERR(scp->infra);
	scp->fifo = devm_ioremap_wc(&pdev->dev, shared, SZ_1M);
	if (!scp->fifo)
		return -ENOMEM;
	init_completion(&scp->reply);
	spin_lock_init(&scp->lock);
	ret = devm_delayed_work_autocancel(&pdev->dev, &scp->configure, cm4_sensor_boot);
	if (ret)
		return ret;
	scp->irq = platform_get_irq(pdev, 0);
	if (scp->irq < 0)
		return scp->irq;
	if (readl(cfg + CM4_HOST_IRQ) & CM4_WDT)
		return -EBUSY;
	ret = cm4_protect(shared);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "CM4 shared region\n");
	writel(CM4_IPC, cfg + CM4_HOST_IRQ);
	ret = devm_request_irq(&pdev->dev, scp->irq, cm4_receive, 0, "mt6761-cm4", scp);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, scp);
	__iowrite32_copy(tcm + CM4_TX_OFFSET, (u32[CM4_SLOT_SIZE / 4]) {},
			 CM4_SLOT_SIZE / 4);
	/* Ensure the transmit slot is empty before the CM4 leaves reset. */
	wmb();
	writel(1, cfg);
	pr_info("MT6761 SCP: shared policy verified, reset released\n");
	return 0;
}

/* LK enables the SRAM banks before copying the loader. Never power them
 * back up here, since a power loss also invalidates the loader contents.
 */
static int __init scp_check_tcm(struct platform_device *pdev, void __iomem *image,
				u32 base, u32 shared)
{
	struct of_phandle_args spec = { .args_count = 1, .args = { CLK_TOP_SCP_SEL } };
	const unsigned long start[] = { 0x10500000, 0x105c0000, 0x105c4000 };
	const unsigned int size[] = { CM4_TCM_SIZE, 0x3000, 0x1000 };
	void __iomem *map[3] = {}, *info;
	struct device_node *np = pdev->dev.of_node;
	struct resource res;
	struct clk *clk;
	bool matches = true, valid;
	int i, ret = -EINVAL;

	if (!of_device_is_available(np) || !of_node_name_eq(np, "scp"))
		return -ENODEV;
	for (i = 0; i < ARRAY_SIZE(map); i++) {
		if (of_address_to_resource(np, i, &res) || res.start != start[i] ||
		    resource_size(&res) != size[i])
			return -EINVAL;
		map[i] = devm_platform_ioremap_resource(pdev, i);
		if (IS_ERR(map[i]))
			return PTR_ERR(map[i]);
	}

	spec.np = of_find_compatible_node(NULL, NULL, "mediatek,mt6761-topckgen");
	if (!spec.np)
		return -ENODEV;
	clk = of_clk_get_from_provider(&spec);
	of_node_put(spec.np);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	ret = clk_prepare_enable(clk);
	if (ret)
		goto put;
	if (clk_get_rate(clk) != 26000000) {
		ret = -ERANGE;
		goto disable;
	}
	if ((readl(map[1]) & 1) || readl(map[2] + 0x2c) ||
	    readl(map[2] + 0x80) || readl(map[2] + 0x94)) {
		ret = -EBUSY;
		goto disable;
	}

	for (i = 0; i < CM4_DESCRIPTOR; i += 4)
		if (readl(map[0] + i) != readl(image + i)) {
			matches = false;
			break;
		}

	info = map[0] + CM4_DESCRIPTOR;
	valid = cm4_valid_copy(base, readl(info), readl(info + 4),
			       readl(info + 8), readl(info + 12),
			       readl(image + CM4_DESCRIPTOR + 40),
			       readl(image + CM4_DESCRIPTOR + 44));
	pr_info("MT6761 SCP: reset held, SRAM powered, TCM loader match=%d descriptor match=%d\n",
		matches, valid);
	if (!matches || !valid) {
		ret = -ENODATA;
		goto disable;
	}
	ret = devm_add_action_or_reset(&pdev->dev, cm4_release_clock, clk);
	if (ret)
		return ret;
	return cm4_start(pdev, map[0], map[1], shared, clk);
disable:
	clk_disable_unprepare(clk);
put:
	clk_put(clk);
	return ret;
}

static int __init scp_check_preload(struct platform_device *pdev)
{
	struct device_node *np;
	struct reserved_mem *fw, *shared;
	struct resource res;
	void __iomem *image;
	bool loader, rtos;
	int ret;

	if (!of_machine_is_compatible("qin,f21-pro"))
		return 0;

	np = of_find_compatible_node(NULL, NULL, "mediatek,SCP-reserved");
	if (!np)
		return -ENODEV;
	fw = of_reserved_mem_lookup(np);
	ret = of_address_to_resource(np, 0, &res);
	if (!of_property_read_bool(np, "no-map") || !of_device_is_available(np))
		ret = -EINVAL;
	of_node_put(np);
	if (ret || !fw || fw->base != res.start || fw->size != resource_size(&res) ||
	    fw->size != 6 * SZ_1M || !IS_ALIGNED(fw->base, SZ_1M))
		return -EINVAL;

	np = of_find_compatible_node(NULL, NULL, "mediatek,reserve-memory-scp_share");
	if (!np)
		return -ENODEV;
	if (!of_property_read_bool(np, "no-map") || !of_device_is_available(np)) {
		of_node_put(np);
		return -EINVAL;
	}
	shared = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!shared || shared->size != 3 * SZ_1M || !IS_ALIGNED(shared->base, SZ_16M) ||
	    shared->base < 0x40000000 || shared->base > 0x90000000 - shared->size ||
	    (shared->base <= res.end && shared->base + shared->size > res.start))
		return -EINVAL;

	image = ioremap_wc(fw->base, 0x800 + 0x84410);
	if (!image)
		return -ENOMEM;
	loader = scp_image_matches(image, 0x438,
			"f975f95addbe5aabab87874fbd1718dd470848e68445481c188345937b457d42");
	rtos = scp_image_matches(image + 0x800, 0x84410,
			"8ab9d251aeadc89577cfc5e5f1b4d589f1080ecb4e60f0883fe13105d581a93f");
	if (loader && rtos && res.end <= U32_MAX)
		ret = scp_check_tcm(pdev, image, fw->base, shared->base);
	else
		ret = -ENODATA;
	iounmap(image);

	pr_info("MT6761 SCP: separate shared memory, LK loader match=%d firmware match=%d\n",
		loader, rtos);
	return ret;
}

static const struct of_device_id cm4_match[] = {
	{ .compatible = "mediatek,scp" },
	{}
};

static struct platform_driver cm4_driver = {
	.driver = {
		.name = "mt6761-cm4",
		.of_match_table = cm4_match,
		.suppress_bind_attrs = true,
	},
};

static int __init mt6761_scp_handoff(void)
{
	int ret;

	if (!of_machine_is_compatible("qin,f21-pro"))
		return 0;
	ret = platform_driver_probe(&cm4_driver, scp_check_preload);
	if (ret)
		pr_warn("MT6761 SCP: startup unavailable (%d)\n", ret);
	return ret;
}
late_initcall(mt6761_scp_handoff);
