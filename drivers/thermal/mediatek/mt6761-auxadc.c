// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 TC0. Sequence and calibration derived from MediaTek's 4.19
 * mtk_tc.c and mtk_ts_cpu_noBank.c, Copyright (C) 2019 MediaTek Inc.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/hwmon.h>
#include <linux/iio/consumer.h>
#include <linux/iio/iio.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/thermal.h>
#include <linux/unaligned.h>

#include "auxadc-regs.h"
#include "mt6761-thermal.h"

#define MT6761_STATUS		0x010
#define MT6761_BUFFER_OFF	GENMASK(29, 28)

struct mt6761_tc {
	void __iomem *base;
	void __iomem *adc;
	void __iomem *mixed;
	u32 phys;
	u32 adc_phys;
	u32 mixed_phys;
	struct reset_control *reset;
	struct clk *clk;
	struct mt6761_calibration cal;
	struct thermal_zone_device *zone;
	struct mutex lock;
	int irq;
	int critical_mc;
	bool running;
	bool started;
	bool irq_enabled;
};

static int mt6761_read_raw(struct mt6761_tc *tc, int i)
{
	return readl(tc->base + TEMP_MSR0 + 4 * i) & 0xfff;
}

static int mt6761_get_temp(struct thermal_zone_device *zone, int *temp)
{
	struct mt6761_tc *tc = thermal_zone_device_priv(zone);
	int i, lowest = INT_MAX;

	guard(mutex)(&tc->lock);
	if (!tc->running)
		return -EAGAIN;

	/*
	 * The positive slope is shared by all three points. Temperature
	 * decreases monotonically with calibrated delta, even with integer
	 * rounding. Convert only the smallest delta to millidegrees.
	 */
	for (i = 0; i < 3; i++) {
		int raw = mt6761_read_raw(tc, i);

		if (raw)
			lowest = min(lowest, mt6761_point_delta(&tc->cal, i, raw));
	}

	if (lowest == INT_MAX)
		return -EAGAIN;

	*temp = mt6761_delta_mc(&tc->cal, lowest);
	return 0;
}

static const struct thermal_zone_device_ops mt6761_zone_ops = {
	.get_temp = mt6761_get_temp,
};

static umode_t mt6761_visible(const void *data, enum hwmon_sensor_types type,
			      u32 attr, int channel)
{
	return 0444;
}

static int mt6761_hwmon_read(struct device *dev, enum hwmon_sensor_types type,
			     u32 attr, int channel, long *val)
{
	struct mt6761_tc *tc = dev_get_drvdata(dev);
	int raw;

	guard(mutex)(&tc->lock);
	if (!tc->running)
		return -EAGAIN;
	raw = mt6761_read_raw(tc, channel);
	if (!raw)
		return -EAGAIN;

	*val = mt6761_millicelsius(&tc->cal, channel, raw);
	return 0;
}

static int mt6761_label(struct device *dev, enum hwmon_sensor_types type,
			 u32 attr, int channel, const char **val)
{
	static const char * const names[] = { "CPU", "GPU", "SoC" };

	*val = names[channel];
	return 0;
}

static const struct hwmon_ops mt6761_hwmon_ops = {
	.is_visible = mt6761_visible,
	.read = mt6761_hwmon_read,
	.read_string = mt6761_label,
};

static const struct hwmon_channel_info * const mt6761_channels[] = {
	HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT | HWMON_T_LABEL,
			   HWMON_T_INPUT | HWMON_T_LABEL, HWMON_T_INPUT | HWMON_T_LABEL),
	NULL
};

static const struct hwmon_chip_info mt6761_chip = {
	.ops = &mt6761_hwmon_ops,
	.info = mt6761_channels,
};

static irqreturn_t mt6761_irq(int irq, void *data)
{
	struct mt6761_tc *tc = data;
	u32 status = readl(tc->base + MT6761_STATUS);

	if (!status)
		return IRQ_NONE;

	writel(status, tc->base + MT6761_STATUS);
	if (status & MT6761_HOT_IRQ)
		thermal_zone_device_update(tc->zone, THERMAL_EVENT_UNSPECIFIED);

	return IRQ_HANDLED;
}

static int mt6761_start(struct mt6761_tc *tc)
{
	void __iomem *buf = tc->mixed + APMIXED_SYS_TS_CON0;
	int ret;

	guard(mutex)(&tc->lock);
	ret = clk_prepare_enable(tc->clk);
	if (ret)
		return ret;
	ret = reset_control_reset(tc->reset);
	if (ret) {
		clk_disable_unprepare(tc->clk);
		return ret;
	}

	tc->started = true;
	writel(readl(buf) & ~MT6761_BUFFER_OFF, buf);
	readl(buf);
	udelay(200);
	if (readl(buf) & MT6761_BUFFER_OFF)
		return -EIO;

	ret = mt6761_thermal_prime(tc->base, tc->phys);
	if (ret)
		return ret;
	ret = mt6761_thermal_start(tc->base, tc->adc, tc->adc_phys, tc->mixed_phys);
	if (ret)
		return ret;
	/* Discard only the synthetic conversion status before arming. */
	writel(readl(tc->base + MT6761_STATUS), tc->base + MT6761_STATUS);
	ret = mt6761_thermal_protect(tc->base, &tc->cal, tc->critical_mc);
	if (!ret)
		tc->running = true;

	return ret;
}

static int mt6761_quiesce(struct mt6761_tc *tc, bool suspend)
{
	void __iomem *buf = tc->mixed + APMIXED_SYS_TS_CON0;
	u32 ctl, val;
	int ret;

	guard(mutex)(&tc->lock);
	if (!tc->started)
		return 0;

	ctl = readl(tc->base + TEMP_MSRCTL1);
	writel(ctl | MT6761_PAUSE, tc->base + TEMP_MSRCTL1);
	ret = readl_poll_timeout(tc->base + MT6761_AHB_STATUS, val, !(val >> 16), 5, 1000);
	if (ret && suspend) {
		writel(ctl, tc->base + TEMP_MSRCTL1);
		return ret;
	}

	/* A failed probe may still have a loopback transaction pending. */
	ret = reset_control_assert(tc->reset);
	if (ret) {
		writel(ctl, tc->base + TEMP_MSRCTL1);
		return ret;
	}

	tc->running = false;
	writel(BIT(MT6761_ADC_CHANNEL), tc->adc + AUXADC_CON1_CLR_V);
	writel(readl(buf) | MT6761_BUFFER_OFF, buf);
	readl(buf);
	clk_disable_unprepare(tc->clk);
	tc->started = false;
	return 0;
}

static void mt6761_stop(void *data)
{
	struct mt6761_tc *tc = data;

	if (mt6761_quiesce(tc, false))
		pr_err("mt6761-thermal: TC0 reset failed, keeping clock enabled\n");
}

static void mt6761_irq_stop(void *data)
{
	struct mt6761_tc *tc = data;

	if (tc->irq_enabled) {
		disable_irq(tc->irq);
		tc->irq_enabled = false;
	}
}

static void mt6761_shutdown(struct platform_device *pdev)
{
	struct mt6761_tc *tc = platform_get_drvdata(pdev);

	mt6761_irq_stop(tc);
	mt6761_stop(tc);
}

static int mt6761_suspend(struct device *dev)
{
	struct mt6761_tc *tc = dev_get_drvdata(dev);
	int ret;

	mt6761_irq_stop(tc);
	ret = mt6761_quiesce(tc, true);
	if (ret && tc->running) {
		enable_irq(tc->irq);
		tc->irq_enabled = true;
	}
	return ret;
}

static int mt6761_resume(struct device *dev)
{
	struct mt6761_tc *tc = dev_get_drvdata(dev);
	int ret = mt6761_start(tc);

	if (ret) {
		mt6761_stop(tc);
		dev_err(dev, "failed to restart TC0: %d\n", ret);
		return ret;
	}
	enable_irq(tc->irq);
	tc->irq_enabled = true;
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6761_pm, mt6761_suspend, mt6761_resume);

static int mt6761_shared(struct device *dev, const char *name, void __iomem **base,
			 u32 *phys, unsigned int required)
{
	struct device_node *np;
	struct resource res;
	int ret;

	np = of_parse_phandle(dev->of_node, name, 0);
	if (!np)
		return -EINVAL;
	ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (ret)
		return ret;
	if (upper_32_bits(res.end) || resource_size(&res) < required)
		return -ERANGE;
	*phys = res.start;
	*base = devm_ioremap(dev, res.start, resource_size(&res));
	return *base ? 0 : -ENOMEM;
}

static int mt6761_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iio_channel *channel;
	struct nvmem_cell *cell;
	struct mt6761_tc *tc;
	struct device *hwmon;
	struct resource *res;
	size_t len;
	u8 *buf;
	int ret;

	tc = devm_kzalloc(dev, sizeof(*tc), GFP_KERNEL);
	if (!tc)
		return -ENOMEM;
	platform_set_drvdata(pdev, tc);
	mutex_init(&tc->lock);
	tc->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(tc->base))
		return PTR_ERR(tc->base);
	if (upper_32_bits(res->end) || resource_size(res) < MT6761_PTP_SPARE2 + 4)
		return -ERANGE;
	tc->phys = res->start;

	/* IIO powers the ADC. Its DT link also orders suspend and resume. */
	channel = devm_iio_channel_get(dev, "thermal");
	if (IS_ERR(channel))
		return dev_err_probe(dev, PTR_ERR(channel), "missing AUXADC\n");
	if (channel->channel->channel != MT6761_ADC_CHANNEL)
		return -EINVAL;
	ret = mt6761_shared(dev, "io-channels", &tc->adc, &tc->adc_phys,
			    AUXADC_DATA(MT6761_ADC_CHANNEL) + 4);
	if (ret)
		return ret;
	ret = mt6761_shared(dev, "mediatek,apmixedsys", &tc->mixed, &tc->mixed_phys,
			    APMIXED_SYS_TS_CON1 + 4);
	if (ret)
		return ret;

	cell = devm_nvmem_cell_get(dev, "calibration");
	if (IS_ERR(cell))
		return dev_err_probe(dev, PTR_ERR(cell), "missing calibration\n");
	buf = nvmem_cell_read(cell, &len);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	if (len == 12)
		mt6761_calibrate(&tc->cal, get_unaligned_le32(buf), get_unaligned_le32(buf + 4));
	kfree(buf);
	if (len != 12)
		return -EINVAL;

	tc->irq = platform_get_irq(pdev, 0);
	if (tc->irq < 0)
		return tc->irq;
	tc->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(tc->reset))
		return dev_err_probe(dev, PTR_ERR(tc->reset), "TC0 reset\n");
	tc->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(tc->clk))
		return dev_err_probe(dev, PTR_ERR(tc->clk), "TC0 clock\n");
	ret = devm_add_action_or_reset(dev, mt6761_stop, tc);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, tc->irq, NULL, mt6761_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, dev_name(dev), tc);
	if (ret)
		return ret;
	tc->zone = devm_thermal_of_zone_register(dev, 0, tc, &mt6761_zone_ops);
	if (IS_ERR(tc->zone))
		return dev_err_probe(dev, PTR_ERR(tc->zone), "TC0 zone\n");
	ret = thermal_zone_get_crit_temp(tc->zone, &tc->critical_mc);
	if (ret)
		return ret;
	ret = mt6761_start(tc);
	if (ret)
		return dev_err_probe(dev, ret, "TC0 startup\n");
	enable_irq(tc->irq);
	tc->irq_enabled = true;
	ret = devm_add_action_or_reset(dev, mt6761_irq_stop, tc);
	if (ret)
		return ret;
	thermal_zone_device_update(tc->zone, THERMAL_EVENT_UNSPECIFIED);
	hwmon = devm_hwmon_device_register_with_info(dev, "mt6761", tc, &mt6761_chip, NULL);
	return PTR_ERR_OR_ZERO(hwmon);
}

static const struct of_device_id mt6761_match[] = {
	{ .compatible = "mediatek,mt6761-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6761_match);

static struct platform_driver mt6761_driver = {
	.probe = mt6761_probe,
	.shutdown = mt6761_shutdown,
	.driver = {
		.name = "mt6761-thermal",
		.of_match_table = mt6761_match,
		.pm = pm_sleep_ptr(&mt6761_pm),
	},
};
module_platform_driver(mt6761_driver);

MODULE_DESCRIPTION("MediaTek MT6761 thermal controller");
MODULE_LICENSE("GPL");
