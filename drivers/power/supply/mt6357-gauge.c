// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6357 battery measurements on the Qin F21 Pro.
 * Based on mt6357-gauge.c, mtk_battery.c and mtk_battery_table.h
 * by Wy Chuang <wy.chuang@mediatek.com>, Copyright (c) 2019 MediaTek Inc.
 */
#include <linux/devm-helpers.h>
#include <linux/iio/consumer.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>

#include "mt6357-capacity.h"
#include "mt6357-current.h"

#define FG_READ_PRE	BIT(0)
#define FG_CLEAR	BIT(3)
#define FG_LATCHED	BIT(15)

struct mt6357_gauge {
	struct regmap *map;
	struct mutex lock;
	struct mt6357_charge charge;
	struct delayed_work poll;
	struct power_supply *psy;
	int last_capacity;
	int last_status;
	int boot_capacity;
	int boot_soc;
	int resistance_uohm;
	struct iio_channel *isense;
	struct iio_channel *thermistor;
	struct iio_channel *vbif;
};

static int mt6357_temperature(struct mt6357_gauge *gauge, int *temp);
static int mt6357_gauge_capacity(struct mt6357_gauge *gauge, int *percent);

/* The F21 MT6371 uses the MT6370 charger driver, including its online check. */
static int mt6357_status(union power_supply_propval *val)
{
	struct power_supply *charger;
	int ret;

	charger = power_supply_get_by_name("mt6370-charger");
	if (!charger)
		return -ENODATA;
	ret = power_supply_get_property(charger, POWER_SUPPLY_PROP_STATUS, val);
	power_supply_put(charger);
	return ret;
}

/* F21 10 kOhm NTC table, -40 to 60 degrees Celsius in 5 degree steps. */
static const int mt6357_ntc_ohms[] = {
	195652, 148171, 113347, 87559, 68237, 53650, 42506,
	33892, 27219, 22021, 17926, 14674, 12081, 10000,
	8315, 6948, 5834, 4917, 4161, 3535, 3014,
};

static int mt6357_ntc_temp(int therm_mv, int vbif_mv, int ua, int *temp)
{
	const int *table = mt6357_ntc_ohms;
	int corrected, ohms, i;

	if (therm_mv <= 0 || therm_mv >= vbif_mv || vbif_mv >= 1800)
		return -ENODATA;

	/*
	 * Stock first truncates current to mA. Charging raises both measured
	 * voltages by the same amount, so their difference is unchanged.
	 * The F21 uses COM_FG_METER_RESISTANCE = 100 and COM_R_FG_VALUE = 0.
	 */
	corrected = therm_mv - (ua / 1000) * 100 / 10000;
	if (corrected <= 0)
		return -ENODATA;

	ohms = 16900 * corrected / (vbif_mv - therm_mv);
	if (ohms >= table[0]) {
		*temp = -400;
		return 0;
	}
	for (i = 1; i < ARRAY_SIZE(mt6357_ntc_ohms); i++) {
		int high = table[i - 1], low = table[i];
		int t = -400 + 50 * i;

		if (ohms < low)
			continue;
		/* Divide once to preserve truncation towards zero below 0 C. */
		*temp = ((ohms - low) * (t - 50) + (high - ohms) * t) /
			(high - low);
		return 0;
	}
	*temp = 600;
	return 0;
}

/* Release a snapshot even if the data read or a status poll failed. */
static int mt6357_release(struct regmap *map)
{
	unsigned int status;
	int ret, err;

	ret = regmap_set_bits(map, MT6357_FGADC_CON1, FG_CLEAR);
	err = regmap_clear_bits(map, MT6357_FGADC_CON1, FG_READ_PRE);
	ret = ret ?: err;
	err = regmap_read_poll_timeout(map, MT6357_FGADC_CON1, status,
				       !(status & FG_LATCHED), 50, 20000);
	ret = ret ?: err;
	err = regmap_clear_bits(map, MT6357_FGADC_CON1, FG_CLEAR);

	return ret ?: err;
}

static int mt6357_snapshot(struct regmap *map, bool counter, int *value)
{
	unsigned int status, raw, high = 0;
	int ret, release;

	ret = regmap_read(map, MT6357_FGADC_CON1, &status);
	if (ret)
		return ret;
	if (status & (FG_READ_PRE | FG_CLEAR | FG_LATCHED))
		return -EBUSY;

	ret = regmap_set_bits(map, MT6357_FGADC_CON1, FG_READ_PRE);
	if (!ret)
		ret = regmap_read_poll_timeout(map, MT6357_FGADC_CON1, status,
					       status & FG_LATCHED, 50, 20000);
	if (!ret)
		ret = regmap_read(map, counter ? MT6357_FGADC_CAR_CON0 :
				  MT6357_FGADC_CUR_CON0, &raw);
	if (!ret && counter)
		ret = regmap_read(map, MT6357_FGADC_CAR_CON1, &high);

	release = mt6357_release(map);
	/*
	 * A failed bus write may leave PRE or CLEAR asserted. Retry only
	 * our own release, never a busy latch observed on entry. Discard
	 * this sample even when the second release succeeds.
	 */
	if (release)
		mt6357_release(map);
	if (ret || release)
		return ret ?: release;

	*value = counter ? mt6357_counter_uah(raw, high) : mt6357_current_ua(raw);
	return 0;
}

static int mt6357_read_current(struct regmap *map, int *ua)
{
	return mt6357_snapshot(map, false, ua);
}

static int mt6357_gauge_get(struct power_supply *psy,
			    enum power_supply_property prop,
			    union power_supply_propval *val)
{
	struct mt6357_gauge *gauge = power_supply_get_drvdata(psy);
	int mv, ret;

	if (prop == POWER_SUPPLY_PROP_STATUS)
		return mt6357_status(val);

	guard(mutex)(&gauge->lock);
	switch (prop) {
	case POWER_SUPPLY_PROP_INTERNAL_RESISTANCE:
		if (gauge->resistance_uohm < 0)
			return gauge->resistance_uohm;
		val->intval = gauge->resistance_uohm;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		return mt6357_snapshot(gauge->map, true, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return mt6357_read_current(gauge->map, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = iio_read_channel_processed(gauge->isense, &mv);
		if (ret < 0)
			return ret;
		if (mv <= 0 || mv >= 5400)
			return -ENODATA;
		val->intval = mv * 1000;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		return mt6357_temperature(gauge, &val->intval);
	case POWER_SUPPLY_PROP_CAPACITY:
	case POWER_SUPPLY_PROP_CHARGE_NOW:
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		/* Refresh all three estimates under the same lock. CAR stays relative. */
		ret = mt6357_gauge_capacity(gauge, &val->intval);
		if (ret)
			return ret;
		if (prop == POWER_SUPPLY_PROP_CHARGE_NOW)
			val->intval = gauge->charge.remaining_uah;
		else if (prop == POWER_SUPPLY_PROP_CHARGE_FULL)
			val->intval = gauge->charge.full_uah;
		return 0;
	default:
		return -EINVAL;
	}
}

static int mt6357_temperature(struct mt6357_gauge *gauge, int *temp)
{
	int mv, ua, vbif_mv, ret;

	ret = iio_read_channel_processed(gauge->thermistor, &mv);
	if (ret < 0)
		return ret;
	ret = mt6357_read_current(gauge->map, &ua);
	if (ret)
		return ret;
	ret = iio_read_channel_processed(gauge->vbif, &vbif_mv);
	if (ret < 0)
		return ret;
	return mt6357_ntc_temp(mv, vbif_mv, ua, temp);
}

/* Only seed the counter once. Keep the original handoff visible in sysfs. */
static int mt6357_initial_percent(struct mt6357_gauge *gauge, int temp)
{
	int seed = gauge->boot_capacity;
	int lowest = 100;
	int mv, ua, ret, i;

	/* Keep a reported zero unless both retained fields are blank. */
	if (seed != -ENODATA && (seed != 0 || gauge->boot_soc != 0))
		return seed;

	/* A single transient during boot must not raise the estimate. */
	for (i = 0; i < 3; i++) {
		ret = iio_read_channel_processed(gauge->isense, &mv);
		if (ret < 0)
			return ret;
		ret = mt6357_read_current(gauge->map, &ua);
		if (ret)
			return ret;
		ret = mt6357_start_percent(temp, gauge->resistance_uohm / 1000, mv, ua);
		if (ret < 0)
			return ret;
		lowest = min(lowest, ret);
	}
	dev_info(regmap_get_device(gauge->map), "initial charge from profile: %d%%\n",
		 lowest);
	return lowest;
}

static int mt6357_gauge_capacity(struct mt6357_gauge *gauge, int *percent)
{
	union power_supply_propval status;
	int temp, counter, ret, seed;
	bool full;

	ret = mt6357_temperature(gauge, &temp);
	if (ret)
		return ret;
	ret = mt6357_snapshot(gauge->map, true, &counter);
	if (ret)
		return ret;
	full = !mt6357_status(&status) && status.intval == POWER_SUPPLY_STATUS_FULL;
	seed = gauge->boot_capacity;
	if (!full && !gauge->charge.full_uah)
		seed = mt6357_initial_percent(gauge, temp);
	ret = mt6357_capacity(&gauge->charge, seed, counter, temp,
			       gauge->resistance_uohm / 1000, full);
	if (ret < 0)
		return ret;
	*percent = ret;
	return 0;
}

/* Refresh CAR even if userspace is idle. Do not wake a suspended phone. */
static void mt6357_poll(struct work_struct *work)
{
	struct mt6357_gauge *gauge = container_of(to_delayed_work(work),
						 struct mt6357_gauge, poll);
	union power_supply_propval val;
	bool changed = false;

	if (!mt6357_status(&val) && val.intval != gauge->last_status) {
		gauge->last_status = val.intval;
		changed = true;
	}
	if (!power_supply_get_property(gauge->psy, POWER_SUPPLY_PROP_CAPACITY, &val) &&
	    val.intval != gauge->last_capacity) {
		gauge->last_capacity = val.intval;
		changed = true;
	}
	if (changed)
		power_supply_changed(gauge->psy);
	queue_delayed_work(system_freezable_wq, &gauge->poll, 30 * HZ);
}

static const enum power_supply_property mt6357_gauge_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_TEMP,
};

static const struct power_supply_desc mt6357_gauge_desc = {
	.name = "mt6357-gauge",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = mt6357_gauge_props,
	.num_properties = ARRAY_SIZE(mt6357_gauge_props),
	.get_property = mt6357_gauge_get,
};

/* Bootloader/4.19 handoff only. Never use a retained value as live capacity. */
static int mt6357_boot_capacity(struct regmap *map)
{
	unsigned int id, hour, month, percent;
	int ret;

	ret = regmap_read(map, MT6357_HWCID, &id);
	if (!ret)
		ret = regmap_read(map, MT6357_RTC_AL_HOU, &hour);
	if (!ret)
		ret = regmap_read(map, MT6357_RTC_AL_MTH, &month);
	if (ret)
		return ret;

	percent = (month >> 8) & 0x7f;
	if (!(month & BIT(15)) || percent > 100)
		return -ENODATA;

	/* The battery removal flag has opposite polarity on the 0x35 family. */
	if (!!(hour & BIT(13)) == ((id & 0xff00) == 0x3500))
		return -ENODATA;

	return percent;
}

static ssize_t boot_capacity_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct mt6357_gauge *gauge = dev_get_drvdata(dev);

	if (gauge->boot_capacity < 0)
		return gauge->boot_capacity;
	return sysfs_emit(buf, "%d\n", gauge->boot_capacity);
}
static DEVICE_ATTR_RO(boot_capacity);

/* LK records its last load-step measurement in mOhm as a native LE word. */
static int mt6357_boot_resistance(const void *data, int len)
{
	u32 mohm;

	if (!data || len != sizeof(mohm))
		return -ENODATA;
	mohm = get_unaligned_le32(data);
	if (!mohm || mohm > INT_MAX / 1000)
		return -ENODATA;
	return mohm * 1000;
}

/* The stock gauge saves internal SOC separately from the rounded RTC UI. */
static int mt6357_boot_soc(struct regmap *map)
{
	unsigned int info, soc;
	int ret;

	ret = regmap_read(map, MT6357_SYSTEM_INFO_CON0, &info);
	if (ret)
		return ret;
	soc = (info >> 9) & 0x7f;
	if (soc > 100)
		return -ENODATA;
	return soc;
}

static ssize_t boot_soc_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct mt6357_gauge *gauge = dev_get_drvdata(dev);

	if (gauge->boot_soc < 0)
		return gauge->boot_soc;
	return sysfs_emit(buf, "%d\n", gauge->boot_soc);
}
static DEVICE_ATTR_RO(boot_soc);

static struct attribute *mt6357_gauge_attrs[] = {
	&dev_attr_boot_capacity.attr,
	&dev_attr_boot_soc.attr,
	NULL
};
ATTRIBUTE_GROUPS(mt6357_gauge);

static int mt6357_gauge_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6397_chip *chip = dev_get_drvdata(dev->parent);
	struct power_supply_config cfg = {};
	struct mt6357_gauge *gauge;
	const void *imix;
	int len = 0, ret;

	if (!of_machine_is_compatible("qin,f21-pro") || !chip || !chip->regmap)
		return -ENODEV;

	gauge = devm_kzalloc(dev, sizeof(*gauge), GFP_KERNEL);
	if (!gauge)
		return -ENOMEM;
	gauge->map = chip->regmap;
	mutex_init(&gauge->lock);
	gauge->isense = devm_iio_channel_get(dev, "isense");
	if (IS_ERR(gauge->isense))
		return dev_err_probe(dev, PTR_ERR(gauge->isense), "ISENSE channel\n");
	gauge->thermistor = devm_iio_channel_get(dev, "thermistor");
	if (IS_ERR(gauge->thermistor))
		return dev_err_probe(dev, PTR_ERR(gauge->thermistor), "Thermistor channel\n");
	gauge->vbif = devm_iio_channel_get(dev, "vbif");
	if (IS_ERR(gauge->vbif))
		return dev_err_probe(dev, PTR_ERR(gauge->vbif), "VBIF channel\n");

	gauge->boot_capacity = mt6357_boot_capacity(gauge->map);
	gauge->boot_soc = gauge->boot_capacity < 0 ? gauge->boot_capacity :
			  mt6357_boot_soc(gauge->map);
	imix = of_get_property(of_chosen, "atag,imix_r", &len);
	gauge->resistance_uohm = mt6357_boot_resistance(imix, len);
	platform_set_drvdata(pdev, gauge);
	cfg.drv_data = gauge;
	gauge->psy = devm_power_supply_register(dev, &mt6357_gauge_desc, &cfg);
	if (IS_ERR(gauge->psy))
		return PTR_ERR(gauge->psy);

	gauge->last_status = -1;
	gauge->last_capacity = -1;
	ret = devm_delayed_work_autocancel(dev, &gauge->poll, mt6357_poll);
	if (ret)
		return ret;
	queue_delayed_work(system_freezable_wq, &gauge->poll, 0);
	return 0;
}

static struct platform_driver mt6357_gauge_driver = {
	.driver = {
		.name = "mt6357-gauge",
		.dev_groups = mt6357_gauge_groups,
	},
	.probe = mt6357_gauge_probe,
};
module_platform_driver(mt6357_gauge_driver);

MODULE_ALIAS("platform:mt6357-gauge");
MODULE_DESCRIPTION("Qin F21 Pro MT6357 battery measurements");
MODULE_LICENSE("GPL");
