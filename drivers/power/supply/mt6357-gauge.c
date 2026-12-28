// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6357 battery measurements on the Qin F21 Pro.
 * Based on mt6357-gauge.c, mtk_battery.c and mtk_battery_table.h
 * by Wy Chuang <wy.chuang@mediatek.com>, Copyright (c) 2019 MediaTek Inc.
 */
#include <linux/devm-helpers.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/timekeeping.h>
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
	s64 avg_stamp_ms;
	int avg_start_code;
	int avg_ua;
	bool avg_started;
	bool avg_valid;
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

static int mt6357_temperature(struct mt6357_gauge *gauge, int *temp,
			      int *counter, int *code);
static int mt6357_collect_capacity(struct mt6357_gauge *gauge, int *percent,
				   int *poll_status, bool retry);

/*
 * Like the F21 4.19 fg_update_sw_iavg() in mtk_battery_daemon.c, use
 * elapsed boot time and signed CAR, including time spent asleep. Reuse
 * accepted samples under gauge->lock. Never start a timer for this property.
 */
#define MT6357_AVG_MIN_MS	60000
#define MT6357_AVG_MAX_MS	90000

static void mt6357_update_average(struct mt6357_gauge *gauge, int code, s64 now_ms)
{
	s64 elapsed = now_ms - gauge->avg_stamp_ms;
	int limit = mt6357_current_ua(0x7fff);
	s64 delta, ua;

	/* The two wrap codes are ambiguous zeros in the 4.19 counter ABI. */
	if (code == INT_MIN) {
		gauge->avg_valid = false;
		gauge->avg_started = false;
		return;
	}

	if (gauge->avg_started && elapsed >= 0 && elapsed < MT6357_AVG_MIN_MS)
		return;

	gauge->avg_valid = false;
	if (gauge->avg_started && elapsed >= MT6357_AVG_MIN_MS &&
	    elapsed <= MT6357_AVG_MAX_MS) {
		/*
		 * One signed CAR step is 11176 nAh before the F21 95% trim.
		 * Multiply before dividing to avoid rounding both endpoints
		 * to the charge_counter ABI's 100 uAh units.
		 */
		delta = (s64)code - gauge->avg_start_code;
		ua = div_s64(delta * 11176 * 95 * 36, elapsed);
		/* Drop intervals spanning a counter discontinuity or wrap. */
		if (ua >= -limit && ua <= limit) {
			gauge->avg_ua = ua;
			gauge->avg_valid = true;
		}
	}
	gauge->avg_stamp_ms = now_ms;
	gauge->avg_start_code = code;
	gauge->avg_started = true;
}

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

/*
 * Capacity needs both the current for the thermistor and the two CAR
 * words. Read them under one PRE, releasing before the VBIF conversion.
 * Publish only after all requested registers and the release succeed.
 */
static int mt6357_snapshot(struct regmap *map, int *ua, int *counter,
			   int *signed_car)
{
	unsigned int status, raw = 0, low = 0, high = 0;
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
	if (!ret && ua)
		ret = regmap_read(map, MT6357_FGADC_CUR_CON0, &raw);
	if (!ret && counter)
		ret = regmap_read(map, MT6357_FGADC_CAR_CON0, &low);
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

	if (counter && signed_car) {
		int code = ((high & 0x7fff) << 5) | (low >> 11);

		if (high & BIT(15))
			code -= 0xfffff;
		*signed_car = code == 0xfffff || code == -0xfffff ? INT_MIN : code;
	}
	if (counter)
		*counter = mt6357_counter_uah(low, high);
	if (ua)
		*ua = mt6357_current_ua(raw);
	return 0;
}

static int mt6357_read_current(struct regmap *map, int *ua)
{
	return mt6357_snapshot(map, ua, NULL, NULL);
}

static int mt6357_gauge_get(struct power_supply *psy,
			    enum power_supply_property prop,
			    union power_supply_propval *val)
{
	struct mt6357_gauge *gauge = power_supply_get_drvdata(psy);
	int mv, ret;

	if (prop == POWER_SUPPLY_PROP_STATUS)
		return mt6357_status(val);

	/* Match the F21 stock driver's built-in battery type. */
	if (prop == POWER_SUPPLY_PROP_TECHNOLOGY) {
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	}

	guard(mutex)(&gauge->lock);
	switch (prop) {
	case POWER_SUPPLY_PROP_INTERNAL_RESISTANCE:
		if (gauge->resistance_uohm < 0)
			return gauge->resistance_uohm;
		val->intval = gauge->resistance_uohm;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		return mt6357_snapshot(gauge->map, NULL, &val->intval, NULL);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return mt6357_read_current(gauge->map, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		if (!gauge->avg_valid ||
		    ktime_to_ms(ktime_get_boottime()) - gauge->avg_stamp_ms > MT6357_AVG_MAX_MS)
			return -ENODATA;
		val->intval = gauge->avg_ua;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = iio_read_channel_processed(gauge->isense, &mv);
		if (ret < 0)
			return ret;
		if (mv <= 0 || mv >= 5400)
			return -ENODATA;
		val->intval = mv * 1000;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		return mt6357_temperature(gauge, &val->intval, NULL, NULL);
	case POWER_SUPPLY_PROP_CAPACITY:
	case POWER_SUPPLY_PROP_CHARGE_NOW:
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		/* Refresh all three estimates under the same lock. CAR stays relative. */
		ret = mt6357_collect_capacity(gauge, &val->intval,
					       NULL, prop == POWER_SUPPLY_PROP_CAPACITY);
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

static int mt6357_temperature(struct mt6357_gauge *gauge, int *temp,
			      int *counter, int *code)
{
	int mv, ua, vbif_mv, ret;

	ret = iio_read_channel_processed(gauge->thermistor, &mv);
	if (ret < 0)
		return ret;
	ret = mt6357_snapshot(gauge->map, &ua, counter, code);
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

	/*
	 * A failed RTC read is cached for the whole boot. Use the same
	 * profile as for an invalid handoff once live reads work again.
	 * Keep the original error in sysfs and preserve an explicit zero
	 * unless both retained fields are blank.
	 */
	if (seed == -EIO || seed == -ETIMEDOUT)
		seed = -ENODATA;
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

static int mt6357_gauge_capacity(struct mt6357_gauge *gauge, int *percent,
				 int *poll_status, bool *retry_profile)
{
	union power_supply_propval status;
	int temp, counter, code, ret, seed;
	bool full;

	ret = mt6357_temperature(gauge, &temp, &counter, &code);
	if (ret)
		return ret;
	ret = mt6357_status(&status);
	/* The charger may register during the first poll. */
	if (poll_status && ret)
		ret = mt6357_status(&status);
	if (poll_status && !ret)
		*poll_status = status.intval;
	full = !ret && status.intval == POWER_SUPPLY_STATUS_FULL;
	seed = gauge->boot_capacity;
	if (!full && !gauge->charge.full_uah) {
		seed = mt6357_initial_percent(gauge, temp);
		/* Only a fresh profile read can now return these errors. */
		if (retry_profile)
			*retry_profile = seed == -EIO || seed == -ETIMEDOUT;
	}
	ret = mt6357_capacity(&gauge->charge, seed, counter, temp,
			       gauge->resistance_uohm / 1000, full);
	if (ret < 0)
		return ret;
	mt6357_update_average(gauge, code, ktime_to_ms(ktime_get_boottime()));
	*percent = ret;
	return 0;
}

/* Caller holds gauge->lock. Keep the status local to this acquisition. */
static int mt6357_collect_capacity(struct mt6357_gauge *gauge, int *percent,
				   int *poll_status, bool retry)
{
	bool retry_profile = false;
	int ret;

	ret = mt6357_gauge_capacity(gauge, percent, poll_status,
				    retry ? &retry_profile : NULL);
	/*
	 * At startup Android has no cached level. A transient I/O
	 * failure can be reported as 0% even if the next read works.
	 * Try one fresh acquisition. Never retry a valid zero, a busy
	 * latch or invalid sensor data. Failed profile reads must keep
	 * returning -ENODATA so a missing level cannot abort a uevent.
	 */
	if (retry && (retry_profile || ret == -EIO || ret == -ETIMEDOUT)) {
		int next = mt6357_gauge_capacity(gauge, percent, poll_status, NULL);

		if (!retry_profile || !next)
			ret = next;
	}
	return ret;
}

/* Refresh CAR even if userspace is idle. Do not wake a suspended phone. */
static void mt6357_poll(struct work_struct *work)
{
	struct mt6357_gauge *gauge = container_of(to_delayed_work(work),
						 struct mt6357_gauge, poll);
	union power_supply_propval val;
	int status = -1, capacity, ret;
	bool changed = false;

	/* Use the same charger sample for the full reference and notification. */
	scoped_guard(mutex, &gauge->lock) {
		ret = mt6357_collect_capacity(gauge, &capacity, &status, true);
	}
	/* A failed temperature or CAR read must not suppress status changes. */
	if (ret && status < 0 && !mt6357_status(&val))
		status = val.intval;
	if (status >= 0 && status != gauge->last_status) {
		gauge->last_status = status;
		changed = true;
	}
	if (!ret && capacity != gauge->last_capacity) {
		gauge->last_capacity = capacity;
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
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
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
