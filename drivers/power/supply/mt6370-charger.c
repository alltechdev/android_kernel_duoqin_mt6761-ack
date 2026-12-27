// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2022 Richtek Technology Corp.
 *
 * Author: ChiaEn Wu <chiaen_wu@richtek.com>
 */

#include <linux/alarmtimer.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/linear_range.h>
#include <linux/mfd/mt6371.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/rtc.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/workqueue.h>

#include "mt6371-boost-seq.h"
#include "mt6371-charge-ranges.h"
#include "mt6371-init-seq.h"
#include "mt6371-temp-seq.h"

#define MT6370_REG_CHG_CTRL1		0x111
#define MT6370_REG_CHG_CTRL2		0x112
#define MT6370_REG_CHG_CTRL3		0x113
#define MT6370_REG_CHG_CTRL4		0x114
#define MT6370_REG_CHG_CTRL5		0x115
#define MT6370_REG_CHG_CTRL6		0x116
#define MT6370_REG_CHG_CTRL7		0x117
#define MT6370_REG_CHG_CTRL8		0x118
#define MT6370_REG_CHG_CTRL9		0x119
#define MT6370_REG_CHG_CTRL10		0x11A
#define MT6370_REG_DEVICE_TYPE		0x122
#define MT6370_REG_USB_STATUS1		0x127
#define MT6370_REG_CHG_STAT		0x14A
#define MT6370_REG_FLED_EN		0x17E
#define MT6370_REG_CHG_STAT1		0X1D0
#define MT6370_REG_OVPCTRL_STAT		0x1D8

#define MT6370_VOBST_MASK		GENMASK(7, 2)
#define MT6370_OTG_PIN_EN_MASK		BIT(1)
#define MT6370_OPA_MODE_MASK		BIT(0)
#define MT6370_OTG_OC_MASK		GENMASK(2, 0)

#define MT6370_MIVR_IBUS_TH_100_mA	100000
#define MT6370_ADC_CHAN_IBUS		5
#define MT6370_ADC_CHAN_MAX		9

enum mt6370_chg_reg_field {
	/* MT6370_REG_CHG_CTRL2 */
	F_IINLMTSEL, F_CFO_EN, F_CHG_EN,
	/* MT6370_REG_CHG_CTRL3 */
	F_IAICR, F_AICR_EN, F_ILIM_EN,
	/* MT6370_REG_CHG_CTRL4 */
	F_VOREG,
	/* MT6370_REG_CHG_CTRL6 */
	F_VMIVR,
	/* MT6370_REG_CHG_CTRL7 */
	F_ICHG,
	/* MT6370_REG_CHG_CTRL8 */
	F_IPREC,
	/* MT6370_REG_CHG_CTRL9 */
	F_IEOC,
	/* MT6370_REG_DEVICE_TYPE */
	F_USBCHGEN,
	/* MT6370_REG_USB_STATUS1 */
	F_USB_STAT, F_CHGDET,
	/* MT6370_REG_CHG_STAT */
	F_CHG_STAT, F_BOOST_STAT, F_VBAT_LVL,
	/* MT6370_REG_FLED_EN */
	F_FL_STROBE,
	/* MT6370_REG_CHG_STAT1 */
	F_CHG_MIVR_STAT,
	/* MT6370_REG_OVPCTRL_STAT */
	F_UVP_D_STAT,
	F_MAX
};

enum mt6370_irq {
	MT6370_IRQ_ATTACH_I = 0,
	MT6370_IRQ_UVP_D_EVT,
	MT6370_IRQ_MIVR,
	MT6370_IRQ_WDTMR,
	MT6370_IRQ_MAX
};

struct mt6371_initial_config {
	u32 ichg, aicr, mivr, cv, ieoc;
	u32 safety_hours, dc_watchdog_us, ir_microohms, ir_clamp_uv;
	u32 lbp_hysteresis, lbp_debounce;
	bool termination, disable_vlgc, fast_unknown_ta;
};

struct mt6371_temperature_poll {
	struct alarm alarm;
	struct work_struct work;
	struct wakeup_source *ws;
	spinlock_t lock;
	bool ready;	/* bc12_transition_lock */
	bool active, busy, suspended;	/* lock */
};

struct mt6370_priv {
	struct mt6371_charge_gate gate;
	struct mt6371_temperature_poll temp_poll;
	struct device *dev;
	struct iio_channel *iio_adcs;
	struct mutex attach_lock;
	struct mutex bc12_transition_lock;
	struct power_supply *psy;
	struct power_supply *bc12_source;
	struct power_supply_desc psy_desc;
	struct delayed_work bc12_retry;
	bool stopping;
	bool mt6371;
	struct mt6371_initial_config initial;
	struct mutex boost_lock;
	struct delayed_work boost_retry;
	bool boost_hidden_pending;
	bool boost_wake;
	bool boost_active;
	bool boost_recover;
	bool boost_stopping;
	unsigned int attach_generation;
	struct regmap *regmap;
	struct regmap_field *rmap_fields[F_MAX];
	struct regulator_dev *rdev;
	struct workqueue_struct *wq;
	struct work_struct bc12_work;
	struct delayed_work mivr_dwork;
	unsigned int irq_nums[MT6370_IRQ_MAX];
	int attach;
	int psy_usb_type;
	bool pwr_rdy;
};

enum mt6370_usb_status {
	MT6370_USB_STAT_NO_VBUS = 0,
	MT6370_USB_STAT_VBUS_FLOW_IS_UNDER_GOING,
	MT6370_USB_STAT_SDP,
	MT6370_USB_STAT_SDP_NSTD,
	MT6370_USB_STAT_DCP,
	MT6370_USB_STAT_CDP,
	MT6370_USB_STAT_MAX
};

/* Exact MT6371 stock ranges; 900mA-only workaround is for other vendor IDs. */
static const struct mt6371_charge_range mt6371_chg_ranges[F_MAX] = {
	[F_IAICR] = { 100000, 3250000, 50000, 64, 0 },
	[F_VOREG] = { 3900000, 4710000, 10000, 128, 0 },
	[F_VMIVR] = { 3900000, 13400000, 100000, 128, 0 },
	[F_ICHG] = { 100000, 5000000, 100000, 64, 500000 },
	[F_IPREC] = { 100000, 850000, 50000, 16, 0 },
	[F_IEOC] = { 100000, 850000, 50000, 16, 0 },
};

struct mt6370_chg_field {
	const char *name;
	const struct linear_range *range;
	struct reg_field field;
};

enum {
	MT6370_RANGE_F_IAICR = 0,
	MT6370_RANGE_F_VOREG,
	MT6370_RANGE_F_VMIVR,
	MT6370_RANGE_F_ICHG,
	MT6370_RANGE_F_IPREC,
	MT6370_RANGE_F_IEOC,
	MT6370_RANGE_F_MAX
};

static const struct linear_range mt6370_chg_ranges[MT6370_RANGE_F_MAX] = {
	LINEAR_RANGE_IDX(MT6370_RANGE_F_IAICR, 100000, 0x0, 0x3F, 50000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_VOREG, 3900000, 0x0, 0x51, 10000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_VMIVR, 3900000, 0x0, 0x5F, 100000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_ICHG, 900000, 0x08, 0x31, 100000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_IPREC, 100000, 0x0, 0x0F, 50000),
	LINEAR_RANGE_IDX(MT6370_RANGE_F_IEOC, 100000, 0x0, 0x0F, 50000),
};

#define MT6370_CHG_FIELD(_fd, _reg, _lsb, _msb)				\
[_fd] = {								\
	.name = #_fd,							\
	.range = NULL,							\
	.field = REG_FIELD(_reg, _lsb, _msb),				\
}

#define MT6370_CHG_FIELD_RANGE(_fd, _reg, _lsb, _msb)			\
[_fd] = {								\
	.name = #_fd,							\
	.range = &mt6370_chg_ranges[MT6370_RANGE_##_fd],		\
	.field = REG_FIELD(_reg, _lsb, _msb),				\
}

static const struct mt6370_chg_field mt6370_chg_fields[F_MAX] = {
	MT6370_CHG_FIELD(F_IINLMTSEL, MT6370_REG_CHG_CTRL2, 2, 3),
	MT6370_CHG_FIELD(F_CFO_EN, MT6370_REG_CHG_CTRL2, 1, 1),
	MT6370_CHG_FIELD(F_CHG_EN, MT6370_REG_CHG_CTRL2, 0, 0),
	MT6370_CHG_FIELD_RANGE(F_IAICR, MT6370_REG_CHG_CTRL3, 2, 7),
	MT6370_CHG_FIELD(F_AICR_EN, MT6370_REG_CHG_CTRL3, 1, 1),
	MT6370_CHG_FIELD(F_ILIM_EN, MT6370_REG_CHG_CTRL3, 0, 0),
	MT6370_CHG_FIELD_RANGE(F_VOREG, MT6370_REG_CHG_CTRL4, 1, 7),
	MT6370_CHG_FIELD_RANGE(F_VMIVR, MT6370_REG_CHG_CTRL6, 1, 7),
	MT6370_CHG_FIELD_RANGE(F_ICHG, MT6370_REG_CHG_CTRL7, 2, 7),
	MT6370_CHG_FIELD_RANGE(F_IPREC, MT6370_REG_CHG_CTRL8, 0, 3),
	MT6370_CHG_FIELD_RANGE(F_IEOC, MT6370_REG_CHG_CTRL9, 4, 7),
	MT6370_CHG_FIELD(F_USBCHGEN, MT6370_REG_DEVICE_TYPE, 7, 7),
	MT6370_CHG_FIELD(F_USB_STAT, MT6370_REG_USB_STATUS1, 4, 6),
	MT6370_CHG_FIELD(F_CHGDET, MT6370_REG_USB_STATUS1, 3, 3),
	MT6370_CHG_FIELD(F_CHG_STAT, MT6370_REG_CHG_STAT, 6, 7),
	MT6370_CHG_FIELD(F_BOOST_STAT, MT6370_REG_CHG_STAT, 3, 3),
	MT6370_CHG_FIELD(F_VBAT_LVL, MT6370_REG_CHG_STAT, 5, 5),
	MT6370_CHG_FIELD(F_FL_STROBE, MT6370_REG_FLED_EN, 2, 2),
	MT6370_CHG_FIELD(F_CHG_MIVR_STAT, MT6370_REG_CHG_STAT1, 6, 6),
	MT6370_CHG_FIELD(F_UVP_D_STAT, MT6370_REG_OVPCTRL_STAT, 4, 4),
};

/* Read the battery thermistor, not the temperature of the charger die. */
static int mt6371_battery_temp(int *temp)
{
	union power_supply_propval value;
	struct power_supply *battery;
	int ret;

	battery = power_supply_get_by_name("mt6357-gauge");
	if (!battery)
		return -ENODEV;
	ret = power_supply_get_property(battery, POWER_SUPPLY_PROP_TEMP, &value);
	power_supply_put(battery);
	if (ret)
		return ret;
	if (value.intval < -400 || value.intval > 600)
		return -ERANGE;
	*temp = value.intval;
	return 0;
}

static void mt6371_check_temperature(struct mt6370_priv *priv)
{
	struct mt6371_charge_gate *gate = &priv->gate;
	bool resuming, changed;
	int temp = 0, sample, ret;

	sample = mt6371_battery_temp(&temp);
	if (sample)
		dev_err_ratelimited(priv->dev, "Battery temperature unavailable: %d\n", sample);

	guard(mutex)(&priv->boost_lock);
	ret = mt6371_pmu_lock(priv->dev);
	if (ret)
		goto failed;

	resuming = gate->resume;
	ret = mt6371_apply_temperature(gate, priv->regmap,
					!sample && !priv->boost_active &&
					!priv->boost_recover, temp);
	changed = resuming != gate->resume;
	mt6371_pmu_unlock(priv->dev);
	if (changed)
		power_supply_changed(priv->psy);
	if (!ret)
		return;
failed:
	dev_err_ratelimited(priv->dev, "Charge temperature guard failed: %d\n", ret);
}

static inline int mt6370_chg_field_get(struct mt6370_priv *priv,
				       enum mt6370_chg_reg_field fd,
				       unsigned int *val)
{
	int ret;
	unsigned int reg_val;

	ret = regmap_field_read(priv->rmap_fields[fd], &reg_val);
	if (ret)
		return ret;

	if (priv->mt6371 && mt6371_chg_ranges[fd].selectors) {
		*val = mt6371_charge_decode(&mt6371_chg_ranges[fd], reg_val);
		return 0;
	}

	if (mt6370_chg_fields[fd].range)
		return linear_range_get_value(mt6370_chg_fields[fd].range,
					       reg_val, val);

	*val = reg_val;
	return 0;
}

static inline int mt6370_chg_field_set(struct mt6370_priv *priv,
				       enum mt6370_chg_reg_field fd,
				       unsigned int val)
{
	int ret;
	bool f;
	const struct linear_range *r;

	if (priv->mt6371 && mt6371_chg_ranges[fd].selectors) {
		val = mt6371_charge_encode(&mt6371_chg_ranges[fd], val);
	} else if (mt6370_chg_fields[fd].range) {
		r = mt6370_chg_fields[fd].range;

		if (fd == F_VMIVR) {
			ret = linear_range_get_selector_high(r, val, &val, &f);
			if (ret)
				val = r->max_sel;
		} else {
			linear_range_get_selector_within(r, val, &val);
		}
	}

	/* Keep the current-dependent ADC gain stable throughout its sample. */
	if (priv->mt6371 && (fd == F_IAICR || fd == F_ICHG)) {
		ret = mt6371_pmu_lock(priv->dev);
		if (ret)
			return ret;
		if (fd == F_ICHG && (priv->gate.resume || priv->gate.pending_stop ||
				     priv->gate.unknown_state))
			ret = -EBUSY;
		else
			ret = regmap_field_write(priv->rmap_fields[fd], val);
		mt6371_pmu_unlock(priv->dev);
		return ret;
	}
	return regmap_field_write(priv->rmap_fields[fd], val);
}

enum {
	MT6370_CHG_STAT_READY = 0,
	MT6370_CHG_STAT_CHARGE_IN_PROGRESS,
	MT6370_CHG_STAT_DONE,
	MT6370_CHG_STAT_FAULT,
	MT6370_CHG_STAT_MAX
};

enum {
	MT6370_ATTACH_STAT_DETACH = 0,
	MT6370_ATTACH_STAT_ATTACH_WAIT_FOR_BC12,
	MT6370_ATTACH_STAT_ATTACH_BC12_DONE,
	MT6370_ATTACH_STAT_ATTACH_MAX
};

static int mt6370_chg_otg_of_parse_cb(struct device_node *of,
				      const struct regulator_desc *rdesc,
				      struct regulator_config *rcfg)
{
	struct mt6370_priv *priv = rcfg->driver_data;

	rcfg->ena_gpiod = fwnode_gpiod_get_index(of_fwnode_handle(of),
						 "enable", 0, GPIOD_OUT_LOW |
						 GPIOD_FLAGS_BIT_NONEXCLUSIVE,
						 rdesc->name);
	if (IS_ERR(rcfg->ena_gpiod)) {
		int ret = PTR_ERR(rcfg->ena_gpiod);

		rcfg->ena_gpiod = NULL;
		return ret == -ENOENT ? 0 : ret;
	}

	return regmap_update_bits(priv->regmap, MT6370_REG_CHG_CTRL1,
				  MT6370_OTG_PIN_EN_MASK,
				  MT6370_OTG_PIN_EN_MASK);
}

/* The alarm, attach and resume paths share one hold until the last check. */
static void mt6371_temperature_queue(struct mt6371_temperature_poll *poll)
{
	lockdep_assert_held(&poll->lock);
	if (poll->suspended)
		pm_system_wakeup();
	if (!poll->busy) {
		poll->busy = true;
		__pm_stay_awake(poll->ws);
	}
	queue_work(system_freezable_wq, &poll->work);
}

static void mt6371_temperature_alarm(struct alarm *alarm, ktime_t now)
{
	struct mt6371_temperature_poll *poll = container_of(alarm,
					struct mt6371_temperature_poll, alarm);
	unsigned long flags;

	spin_lock_irqsave(&poll->lock, flags);
	if (poll->active) {
		alarm_start_relative(alarm, ktime_set(10, 0));
		mt6371_temperature_queue(poll);
	}
	spin_unlock_irqrestore(&poll->lock, flags);
}

static void mt6371_temperature_work(struct work_struct *work)
{
	struct mt6370_priv *priv = container_of(work, struct mt6370_priv, temp_poll.work);
	struct mt6371_temperature_poll *poll = &priv->temp_poll;
	unsigned long flags;
	bool active;

	spin_lock_irqsave(&poll->lock, flags);
	active = poll->active;
	spin_unlock_irqrestore(&poll->lock, flags);
	if (active)
		mt6371_check_temperature(priv);

	spin_lock_irqsave(&poll->lock, flags);
	if (!work_pending(work)) {
		poll->busy = false;
		__pm_relax(poll->ws);
	}
	spin_unlock_irqrestore(&poll->lock, flags);
}

/* Called with the transition lock, never the attach or PMU lock. */
static void mt6371_temperature_online(struct mt6370_priv *priv, bool online)
{
	struct mt6371_temperature_poll *poll = &priv->temp_poll;
	unsigned long flags;

	lockdep_assert_held(&priv->bc12_transition_lock);
	if (!poll->ready)
		return;

	spin_lock_irqsave(&poll->lock, flags);
	poll->active = online;
	if (online) {
		alarm_start_relative(&poll->alarm, ktime_set(10, 0));
		mt6371_temperature_queue(poll);
	}
	spin_unlock_irqrestore(&poll->lock, flags);
	if (online)
		return;

	/* No new requests once inactive. Drain both producers before release. */
	alarm_cancel(&poll->alarm);
	cancel_work_sync(&poll->work);
	spin_lock_irqsave(&poll->lock, flags);
	if (poll->busy) {
		poll->busy = false;
		__pm_relax(poll->ws);
	}
	spin_unlock_irqrestore(&poll->lock, flags);
}

static void mt6371_temperature_cleanup(void *data)
{
	struct mt6370_priv *priv = data;
	struct mt6371_temperature_poll *poll = &priv->temp_poll;

	mutex_lock(&priv->bc12_transition_lock);
	mt6371_temperature_online(priv, false);
	poll->ready = false;
	mutex_unlock(&priv->bc12_transition_lock);
	wakeup_source_unregister(poll->ws);
}

/* Install after registering the supply so teardown runs before its release. */
static int mt6371_temperature_init(struct mt6370_priv *priv)
{
	struct mt6371_temperature_poll *poll = &priv->temp_poll;

	if (!priv->mt6371)
		return 0;
	spin_lock_init(&poll->lock);
	INIT_WORK(&poll->work, mt6371_temperature_work);
	alarm_init(&poll->alarm, ALARM_BOOTTIME, mt6371_temperature_alarm);
	poll->ws = wakeup_source_register(priv->dev, "mt6371-temperature");
	if (IS_ENABLED(CONFIG_PM_SLEEP) && !poll->ws)
		return -ENOMEM;

	mutex_lock(&priv->bc12_transition_lock);
	poll->ready = true;
	/* Reconcile an ONLINE callback during supply registration. */
	if (priv->attach)
		mt6371_temperature_online(priv, true);
	mutex_unlock(&priv->bc12_transition_lock);
	return devm_add_action_or_reset(priv->dev, mt6371_temperature_cleanup, priv);
}

static int mt6371_temperature_suspend(struct device *dev)
{
	struct mt6370_priv *priv = dev_get_drvdata(dev);
	struct mt6371_temperature_poll *poll = &priv->temp_poll;
	struct rtc_device *rtc;
	unsigned long flags;
	bool wake;
	int ret = 0;

	if (!priv->mt6371)
		return 0;
	rtc = alarmtimer_get_rtcdev();
	wake = rtc && rtc->dev.parent && test_bit(RTC_FEATURE_ALARM, rtc->features) &&
	       device_may_wakeup(rtc->dev.parent);
	spin_lock_irqsave(&poll->lock, flags);
	if (poll->active && (poll->busy || !wake))
		ret = -EBUSY;
	else
		poll->suspended = true;
	spin_unlock_irqrestore(&poll->lock, flags);
	return ret;
}

static int mt6371_temperature_resume(struct device *dev)
{
	struct mt6370_priv *priv = dev_get_drvdata(dev);
	struct mt6371_temperature_poll *poll = &priv->temp_poll;
	unsigned long flags;

	if (!priv->mt6371)
		return 0;
	spin_lock_irqsave(&poll->lock, flags);
	poll->suspended = false;
	if (poll->active)
		mt6371_temperature_queue(poll);
	spin_unlock_irqrestore(&poll->lock, flags);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6371_temperature_pm, mt6371_temperature_suspend,
				mt6371_temperature_resume);

/* Fitted F21 bc12_sel1: MT6357 owns analog detection and the shared PHY. */
static void mt6371_chg_bc12_retry(struct work_struct *work)
{
	struct mt6370_priv *priv = container_of(to_delayed_work(work),
					       struct mt6370_priv, bc12_retry);

	mutex_lock(&priv->attach_lock);
	if (priv->attach && !priv->stopping)
		queue_work(priv->wq, &priv->bc12_work);
	mutex_unlock(&priv->attach_lock);
}

static void mt6371_chg_bc12_work(struct mt6370_priv *priv)
{
	union power_supply_propval online = { .intval = 1 }, type, usb_type;
	unsigned int generation;
	int ret;

	mutex_lock(&priv->attach_lock);
	if (!priv->attach || priv->stopping) {
		mutex_unlock(&priv->attach_lock);
		return;
	}
	generation = priv->attach_generation;
	mutex_unlock(&priv->attach_lock);

	ret = power_supply_set_property(priv->bc12_source, POWER_SUPPLY_PROP_ONLINE, &online);
	if (!ret)
		ret = power_supply_get_property(priv->bc12_source, POWER_SUPPLY_PROP_TYPE, &type);
	if (!ret)
		ret = power_supply_get_property(priv->bc12_source, POWER_SUPPLY_PROP_USB_TYPE, &usb_type);

	mutex_lock(&priv->attach_lock);
	if (generation != priv->attach_generation || !priv->attach || priv->stopping) {
		mutex_unlock(&priv->attach_lock);
		return;
	}
	if (ret) {
		priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		priv->psy_desc.type = POWER_SUPPLY_TYPE_UNKNOWN;
		/* Each attempt is bounded; attachment/removal owns the retry lifetime. */
		queue_delayed_work(priv->wq, &priv->bc12_retry, msecs_to_jiffies(1000));
		dev_err_ratelimited(priv->dev, "MT6357 BC1.2 detection pending: %d\n", ret);
	} else {
		priv->psy_usb_type = usb_type.intval;
		priv->psy_desc.type = type.intval;
	}
	mutex_unlock(&priv->attach_lock);
	power_supply_changed(priv->psy);
}

/* A source-role transition must wait for actual analog detector release. */
static int mt6371_chg_set_online(struct mt6370_priv *priv, bool online)
{
	union power_supply_propval value = { .intval = 0 };
	int ret;

	mutex_lock(&priv->bc12_transition_lock);
	mutex_lock(&priv->attach_lock);
	if (priv->stopping) {
		mutex_unlock(&priv->attach_lock);
		mutex_unlock(&priv->bc12_transition_lock);
		return -ESHUTDOWN;
	}
	/* ONLINE repeats describe the same attachment, not a forced re-detection. */
	if (online && priv->attach) {
		mutex_unlock(&priv->attach_lock);
		mutex_unlock(&priv->bc12_transition_lock);
		return 0;
	}
	priv->attach = online;
	priv->attach_generation++;
	priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	priv->psy_desc.type = POWER_SUPPLY_TYPE_UNKNOWN;
	mutex_unlock(&priv->attach_lock);
	mt6371_temperature_online(priv, online);
	/* Consumers must see UNKNOWN before this generation starts analog work. */
	power_supply_changed(priv->psy);
	if (online) {
		queue_work(priv->wq, &priv->bc12_work);
		mutex_unlock(&priv->bc12_transition_lock);
		return 0;
	}
	cancel_delayed_work_sync(&priv->bc12_retry);
	cancel_work_sync(&priv->bc12_work);
	ret = power_supply_set_property(priv->bc12_source, POWER_SUPPLY_PROP_ONLINE, &value);
	mutex_lock(&priv->attach_lock);
	priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	priv->psy_desc.type = POWER_SUPPLY_TYPE_UNKNOWN;
	mutex_unlock(&priv->attach_lock);
	power_supply_changed(priv->psy);
	mutex_unlock(&priv->bc12_transition_lock);
	return ret;
}

static void mt6370_chg_bc12_work_func(struct work_struct *work)
{
	struct mt6370_priv *priv = container_of(work, struct mt6370_priv,
						bc12_work);
	int ret;
	bool rpt_psy = false;
	unsigned int attach, usb_stat;

	if (priv->bc12_source) {
		mt6371_chg_bc12_work(priv);
		return;
	}

	mutex_lock(&priv->attach_lock);
	attach = priv->attach;

	switch (attach) {
	case MT6370_ATTACH_STAT_DETACH:
		usb_stat = 0;
		break;
	case MT6370_ATTACH_STAT_ATTACH_WAIT_FOR_BC12:
		ret = mt6370_chg_field_set(priv, F_USBCHGEN, attach);
		if (ret)
			dev_err(priv->dev, "Failed to enable USB CHG EN\n");
		goto bc12_work_func_out;
	case MT6370_ATTACH_STAT_ATTACH_BC12_DONE:
		ret = mt6370_chg_field_get(priv, F_USB_STAT, &usb_stat);
		if (ret) {
			dev_err(priv->dev, "Failed to get USB status\n");
			goto bc12_work_func_out;
		}
		break;
	default:
		dev_err(priv->dev, "Invalid attach state\n");
		goto bc12_work_func_out;
	}

	rpt_psy = true;

	switch (usb_stat) {
	case MT6370_USB_STAT_SDP:
	case MT6370_USB_STAT_SDP_NSTD:
		priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_SDP;
		break;
	case MT6370_USB_STAT_DCP:
		priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_DCP;
		break;
	case MT6370_USB_STAT_CDP:
		priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_CDP;
		break;
	case MT6370_USB_STAT_NO_VBUS:
	case MT6370_USB_STAT_VBUS_FLOW_IS_UNDER_GOING:
	default:
		priv->psy_usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		break;
	}

bc12_work_func_out:
	mutex_unlock(&priv->attach_lock);

	if (rpt_psy)
		power_supply_changed(priv->psy);
}

static int mt6370_chg_toggle_cfo(struct mt6370_priv *priv)
{
	int ret;
	unsigned int fl_strobe;

	/* check if flash led in strobe mode */
	ret = mt6370_chg_field_get(priv, F_FL_STROBE, &fl_strobe);
	if (ret) {
		dev_err(priv->dev, "Failed to get FL_STROBE_EN\n");
		return ret;
	}

	if (fl_strobe) {
		dev_err(priv->dev, "Flash led is still in strobe mode\n");
		return -EINVAL;
	}

	/* cfo off */
	ret = mt6370_chg_field_set(priv, F_CFO_EN, 0);
	if (ret) {
		dev_err(priv->dev, "Failed to disable CFO_EN\n");
		return ret;
	}

	/* cfo on */
	ret = mt6370_chg_field_set(priv, F_CFO_EN, 1);
	if (ret)
		dev_err(priv->dev, "Failed to enable CFO_EN\n");

	return ret;
}

static int mt6370_chg_read_adc_chan(struct mt6370_priv *priv, unsigned int chan,
				    int *val)
{
	int ret;

	if (chan >= MT6370_ADC_CHAN_MAX)
		return -EINVAL;

	/* IIO current is in mA; the MIVR decision below requires microamps. */
	if (chan == MT6370_ADC_CHAN_IBUS)
		ret = iio_read_channel_processed_scale(&priv->iio_adcs[chan], val, 1000);
	else
		ret = iio_read_channel_processed(&priv->iio_adcs[chan], val);
	if (ret)
		dev_err(priv->dev, "Failed to read ADC\n");

	return ret;
}

static void mt6370_chg_mivr_dwork_func(struct work_struct *work)
{
	struct mt6370_priv *priv = container_of(work, struct mt6370_priv,
						mivr_dwork.work);
	int ret;
	unsigned int mivr_stat, ibus;

	ret = mt6370_chg_field_get(priv, F_CHG_MIVR_STAT, &mivr_stat);
	if (ret) {
		dev_err(priv->dev, "Failed to get mivr state\n");
		goto mivr_handler_out;
	}

	if (!mivr_stat)
		goto mivr_handler_out;

	ret = mt6370_chg_read_adc_chan(priv, MT6370_ADC_CHAN_IBUS, &ibus);
	if (ret) {
		dev_err(priv->dev, "Failed to get ibus\n");
		goto mivr_handler_out;
	}

	if (ibus < MT6370_MIVR_IBUS_TH_100_mA) {
		ret = mt6370_chg_toggle_cfo(priv);
		if (ret)
			dev_err(priv->dev, "Failed to toggle cfo\n");
	}

mivr_handler_out:
	enable_irq(priv->irq_nums[MT6370_IRQ_MIVR]);
	pm_relax(priv->dev);
}

static void mt6370_chg_pwr_rdy_check(struct mt6370_priv *priv)
{
	int ret;
	unsigned int opposite_pwr_rdy, otg_en;
	union power_supply_propval val;

	if (priv->bc12_source)
		return;

	/* Check in OTG mode or not */
	ret = mt6370_chg_field_get(priv, F_BOOST_STAT, &otg_en);
	if (ret) {
		dev_err(priv->dev, "Failed to get OTG state\n");
		return;
	}

	if (otg_en)
		return;

	ret = mt6370_chg_field_get(priv, F_UVP_D_STAT, &opposite_pwr_rdy);
	if (ret) {
		dev_err(priv->dev, "Failed to get opposite power ready state\n");
		return;
	}

	val.intval = opposite_pwr_rdy ?
		     MT6370_ATTACH_STAT_DETACH :
		     MT6370_ATTACH_STAT_ATTACH_WAIT_FOR_BC12;

	ret = power_supply_set_property(priv->psy, POWER_SUPPLY_PROP_ONLINE,
					&val);
	if (ret)
		dev_err(priv->dev, "Failed to start attach/detach flow\n");
}

static int mt6370_chg_get_online(struct mt6370_priv *priv,
				 union power_supply_propval *val, unsigned int *generation)
{
	mutex_lock(&priv->attach_lock);
	val->intval = !!priv->attach;
	if (generation)
		*generation = priv->attach_generation;
	mutex_unlock(&priv->attach_lock);


	return 0;
}

static int mt6370_chg_get_status(struct mt6370_priv *priv,
				 union power_supply_propval *val)
{
	int ret;
	unsigned int chg_stat, generation;
	union power_supply_propval online;

	/* A consumer can query status before registration returns priv->psy. */
	ret = mt6370_chg_get_online(priv, &online, &generation);
	if (ret) {
		dev_err(priv->dev, "Failed to get online status\n");
		return ret;
	}

	if (!online.intval) {
		val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	ret = mt6370_chg_field_get(priv, F_CHG_STAT, &chg_stat);
	if (ret)
		return ret;

	if (priv->mt6371 && priv->bc12_source) {
		guard(mutex)(&priv->attach_lock);
		/*
		 * A detach may have completed during the register read.
		 * After a reconnect, reject DONE from the old generation
		 * as before, without overriding a new charging indication.
		 */
		if (!priv->attach || priv->stopping ||
		    (chg_stat == MT6370_CHG_STAT_DONE &&
		     generation != priv->attach_generation)) {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			return 0;
		}
	}

	switch (chg_stat) {
	case MT6370_CHG_STAT_READY:
	case MT6370_CHG_STAT_FAULT:
		val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return ret;
	case MT6370_CHG_STAT_CHARGE_IN_PROGRESS:
		val->intval = POWER_SUPPLY_STATUS_CHARGING;
		return ret;
	case MT6370_CHG_STAT_DONE:
		val->intval = POWER_SUPPLY_STATUS_FULL;
		return ret;
	default:
		val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
		return ret;
	}
}

static int mt6370_chg_get_charge_type(struct mt6370_priv *priv,
				      union power_supply_propval *val)
{
	int type, ret;
	unsigned int status;

	/* Sample the phase and battery voltage flag from the same CHG_STAT byte. */
	ret = regmap_read(priv->regmap, MT6370_REG_CHG_STAT, &status);
	if (ret)
		return ret;

	switch (FIELD_GET(GENMASK(7, 6), status)) {
	case MT6370_CHG_STAT_CHARGE_IN_PROGRESS:
		if (status & BIT(5))
			type = POWER_SUPPLY_CHARGE_TYPE_FAST;
		else
			type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case MT6370_CHG_STAT_READY:
	case MT6370_CHG_STAT_DONE:
	case MT6370_CHG_STAT_FAULT:
	default:
		type = POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	}

	val->intval = type;

	return 0;
}

static int mt6370_chg_set_online(struct mt6370_priv *priv,
				 const union power_supply_propval *val)
{
	bool pwr_rdy = !!val->intval;

	if (priv->bc12_source)
		return mt6371_chg_set_online(priv, pwr_rdy);

	mutex_lock(&priv->attach_lock);
	if (pwr_rdy == !!priv->attach) {
		dev_err(priv->dev, "pwr_rdy is same(%d)\n", pwr_rdy);
		mutex_unlock(&priv->attach_lock);
		return 0;
	}

	priv->attach = pwr_rdy;
	mutex_unlock(&priv->attach_lock);

	if (!queue_work(priv->wq, &priv->bc12_work))
		dev_err(priv->dev, "bc12 work has already queued\n");

	return 0;
}

static int mt6370_chg_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct mt6370_priv *priv = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		return mt6370_chg_get_online(priv, val, NULL);
	case POWER_SUPPLY_PROP_STATUS:
		return mt6370_chg_get_status(priv, val);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return mt6370_chg_get_charge_type(priv, val);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return mt6370_chg_field_get(priv, F_ICHG, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = linear_range_get_max_value(&mt6370_chg_ranges[MT6370_RANGE_F_ICHG]);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return mt6370_chg_field_get(priv, F_VOREG, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = linear_range_get_max_value(&mt6370_chg_ranges[MT6370_RANGE_F_VOREG]);
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return mt6370_chg_field_get(priv, F_IAICR, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		return mt6370_chg_field_get(priv, F_VMIVR, &val->intval);
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		return mt6370_chg_field_get(priv, F_IPREC, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return mt6370_chg_field_get(priv, F_IEOC, &val->intval);
	case POWER_SUPPLY_PROP_USB_TYPE:
		mutex_lock(&priv->attach_lock);
		val->intval = priv->bc12_source && !priv->attach ?
			POWER_SUPPLY_USB_TYPE_UNKNOWN : priv->psy_usb_type;
		mutex_unlock(&priv->attach_lock);
		return 0;
	default:
		return -EINVAL;
	}
}

static int mt6370_chg_set_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   const union power_supply_propval *val)
{
	struct mt6370_priv *priv = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		return mt6370_chg_set_online(priv, val);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return mt6370_chg_field_set(priv, F_ICHG, val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return mt6370_chg_field_set(priv, F_VOREG, val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return mt6370_chg_field_set(priv, F_IAICR, val->intval);
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		return mt6370_chg_field_set(priv, F_VMIVR, val->intval);
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		return mt6370_chg_field_set(priv, F_IPREC, val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return mt6370_chg_field_set(priv, F_IEOC, val->intval);
	default:
		return -EINVAL;
	}
}

static int mt6370_chg_property_is_writeable(struct power_supply *psy,
					    enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return 1;
	default:
		return 0;
	}
}

static enum power_supply_property mt6370_chg_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
	POWER_SUPPLY_PROP_PRECHARGE_CURRENT,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static const struct power_supply_desc mt6370_chg_psy_desc = {
	.name = "mt6370-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = mt6370_chg_properties,
	.num_properties = ARRAY_SIZE(mt6370_chg_properties),
	.get_property = mt6370_chg_get_property,
	.set_property = mt6370_chg_set_property,
	.property_is_writeable = mt6370_chg_property_is_writeable,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
};

/* boost_lock -> parent transaction -> shared hidden lease -> regmap. */
static int mt6371_boost_update_locked(struct mt6370_priv *priv, bool enable)
{
	int ret, close;
	bool off_safe = false;
	int parent_irq = to_i2c_client(priv->dev->parent)->irq;

	if (enable && priv->boost_stopping)
		return -ESHUTDOWN;
	/* regmap-irq drops the physical parent's wake error; check it directly. */
	if (enable && !priv->boost_wake) {
		if (parent_irq <= 0)
			return -ENXIO;
		ret = enable_irq_wake(parent_irq);
		if (ret)
			return ret;
		priv->boost_wake = true;
	}
	ret = mt6371_pmu_lock(priv->dev);
	if (ret)
		goto state;
	if (priv->boost_hidden_pending) {
		ret = mt6371_hidden_put(priv->dev);
		if (ret)
			goto emergency_off;
		priv->boost_hidden_pending = false;
	}
	ret = mt6371_hidden_get(priv->dev);
	if (ret)
		goto emergency_off;
	priv->boost_hidden_pending = true;
	ret = mt6371_boost_sequence(priv->regmap, enable, &off_safe);
	close = mt6371_hidden_put(priv->dev);
	if (!close)
		priv->boost_hidden_pending = false;
	else if (!ret)
		ret = close;
	mt6371_pmu_unlock(priv->dev);
	goto state;
emergency_off:
	/* OPA/watchdog are unprotected: attempt shutdown even if unlock failed. */
	mt6371_boost_recover(priv->regmap, &off_safe);
	mt6371_pmu_unlock(priv->dev);
state:
	if (!ret && !enable && priv->boost_wake) {
		ret = disable_irq_wake(parent_irq);
		if (!ret)
			priv->boost_wake = false;
	}
	priv->boost_recover = !!ret;
	priv->boost_active = ret ? !off_safe : enable;
	return ret;
}

static void mt6371_boost_retry(struct work_struct *work)
{
	struct mt6370_priv *priv = container_of(to_delayed_work(work),
					       struct mt6370_priv, boost_retry);
	unsigned int status;
	int ret = 0;

	mutex_lock(&priv->boost_lock);
	if (priv->boost_stopping)
		goto out;
	if (priv->boost_recover)
		ret = mt6371_boost_update_locked(priv, false);
	else if (priv->boost_active)
		ret = regmap_read(priv->regmap, MT6370_REG_CHG_STAT, &status);
	if (ret) {
		dev_err_ratelimited(priv->dev, "Boost/watchdog retry failed: %d\n", ret);
		mod_delayed_work(system_wq, &priv->boost_retry, msecs_to_jiffies(1000));
	}
out:
	mutex_unlock(&priv->boost_lock);
}

static int mt6371_boost_set(struct regulator_dev *rdev, bool enable)
{
	struct mt6370_priv *priv = rdev_get_drvdata(rdev);
	int ret;

	if (!priv->mt6371)
		return enable ? regulator_enable_regmap(rdev) : regulator_disable_regmap(rdev);
	mutex_lock(&priv->boost_lock);
	ret = mt6371_boost_update_locked(priv, enable);
	if (ret && priv->boost_recover && !priv->boost_stopping)
		mod_delayed_work(system_wq, &priv->boost_retry, msecs_to_jiffies(1000));
	mutex_unlock(&priv->boost_lock);
	return ret;
}

static int mt6371_boost_enable(struct regulator_dev *rdev)
{
	return mt6371_boost_set(rdev, true);
}

static int mt6371_boost_disable(struct regulator_dev *rdev)
{
	return mt6371_boost_set(rdev, false);
}

static void mt6371_boost_cleanup(void *data)
{
	struct mt6370_priv *priv = data;
	int ret;

	mutex_lock(&priv->boost_lock);
	priv->boost_stopping = true;
	mutex_unlock(&priv->boost_lock);
	cancel_delayed_work_sync(&priv->boost_retry);
	mutex_lock(&priv->boost_lock);
	if (priv->boost_active || priv->boost_recover ||
	    priv->boost_hidden_pending || priv->boost_wake) {
		ret = mt6371_boost_update_locked(priv, false);
		if (ret)
			dev_err(priv->dev, "Boost removal retains failed cleanup: %d\n", ret);
	}
	mutex_unlock(&priv->boost_lock);
}

static const struct regulator_ops mt6370_chg_otg_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.enable = mt6371_boost_enable,
	.disable = mt6371_boost_disable,
	.is_enabled = regulator_is_enabled_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_current_limit = regulator_set_current_limit_regmap,
	.get_current_limit = regulator_get_current_limit_regmap,
};

static const u32 mt6370_chg_otg_oc_ma[] = {
	500000, 700000, 1100000, 1300000, 1800000, 2100000, 2400000, 3000000,
};

static const struct regulator_desc mt6370_chg_otg_rdesc = {
	.of_match = "usb-otg-vbus-regulator",
	.of_parse_cb = mt6370_chg_otg_of_parse_cb,
	.name = "mt6370-usb-otg-vbus",
	.ops = &mt6370_chg_otg_ops,
	.owner = THIS_MODULE,
	.type = REGULATOR_VOLTAGE,
	.min_uV = 4425000,
	.uV_step = 25000,
	.n_voltages = 57,
	.vsel_reg = MT6370_REG_CHG_CTRL5,
	.vsel_mask = MT6370_VOBST_MASK,
	.enable_reg = MT6370_REG_CHG_CTRL1,
	.enable_mask = MT6370_OPA_MODE_MASK,
	.curr_table = mt6370_chg_otg_oc_ma,
	.n_current_limits = ARRAY_SIZE(mt6370_chg_otg_oc_ma),
	.csel_reg = MT6370_REG_CHG_CTRL10,
	.csel_mask = MT6370_OTG_OC_MASK,
};

static int mt6370_chg_init_rmap_fields(struct mt6370_priv *priv)
{
	int i;
	const struct mt6370_chg_field *fds = mt6370_chg_fields;

	for (i = 0; i < F_MAX; i++) {
		priv->rmap_fields[i] = devm_regmap_field_alloc(priv->dev,
							       priv->regmap,
							       fds[i].field);
		if (IS_ERR(priv->rmap_fields[i]))
			return dev_err_probe(priv->dev,
					PTR_ERR(priv->rmap_fields[i]),
					"Failed to allocate regmapfield[%s]\n",
					fds[i].name);
	}

	return 0;
}

/* PHY provider cold-clear precedes publication of this real detector supply. */
static int mt6371_chg_get_bc12_source(struct mt6370_priv *priv)
{
	if (!priv->mt6371)
		return 0;
	priv->bc12_source = devm_power_supply_get_by_reference(priv->dev,
							    "mediatek,bc12-source");
	if (IS_ERR(priv->bc12_source))
		return dev_err_probe(priv->dev, PTR_ERR(priv->bc12_source),
				     "MT6357 detector unavailable\n");
	if (!priv->bc12_source)
		return -EPROBE_DEFER;
	return 0;
}

static const u32 mt6371_direct_watchdog_us[] = {
	0, 125000, 250000, 500000, 1000000, 2000000, 4000000, 8000000,
};

static int mt6371_chg_initial_config(struct mt6370_priv *priv)
{
	static const struct {
		const char *property;
		size_t offset;
		u32 minimum, maximum;
	} parameters[] = {
#define MT6371_INITIAL(_name, _member, _min, _max) \
	{ "mediatek," _name, offsetof(struct mt6371_initial_config, _member), _min, _max }
		MT6371_INITIAL("charge-current-microamp", ichg, 500000, 5000000),
		MT6371_INITIAL("input-current-limit-microamp", aicr, 100000, 3250000),
		MT6371_INITIAL("input-voltage-limit-microvolt", mivr, 3900000, 13400000),
		MT6371_INITIAL("charge-voltage-microvolt", cv, 3900000, 4710000),
		MT6371_INITIAL("termination-current-microamp", ieoc, 100000, 850000),
		MT6371_INITIAL("safety-timer-hours", safety_hours, 4, 20),
		MT6371_INITIAL("direct-charge-watchdog-microsecond", dc_watchdog_us, 0, 8000000),
		MT6371_INITIAL("ir-compensation-micro-ohms", ir_microohms, 0, 175000),
		MT6371_INITIAL("ir-voltage-clamp-microvolt", ir_clamp_uv, 0, 224000),
		MT6371_INITIAL("boost-low-battery-hysteresis", lbp_hysteresis, 0, 1),
		MT6371_INITIAL("boost-low-battery-debounce", lbp_debounce, 0, 3),
#undef MT6371_INITIAL
	};
	u32 *value;
	unsigned int i;
	int ret;

	if (!priv->mt6371)
		return 0;
	/* No guessed defaults: validate every fitted board limit before writes. */
	for (i = 0; i < ARRAY_SIZE(parameters); i++) {
		value = (u32 *)((u8 *)&priv->initial + parameters[i].offset);
		ret = device_property_read_u32(priv->dev, parameters[i].property, value);
		if (ret)
			return dev_err_probe(priv->dev, ret, "Missing initial policy %s\n",
					     parameters[i].property);
		if (*value < parameters[i].minimum || *value > parameters[i].maximum)
			return dev_err_probe(priv->dev, -EINVAL, "Invalid initial policy %s\n",
					     parameters[i].property);
	}
	for (i = 0; i < ARRAY_SIZE(mt6371_direct_watchdog_us); i++)
		if (priv->initial.dc_watchdog_us == mt6371_direct_watchdog_us[i])
			break;
	if (i == ARRAY_SIZE(mt6371_direct_watchdog_us))
		return -EINVAL;
	priv->initial.termination = device_property_read_bool(priv->dev, "mediatek,termination-enable");
	priv->initial.disable_vlgc = device_property_read_bool(priv->dev, "mediatek,disable-vlgc");
	priv->initial.fast_unknown_ta = device_property_read_bool(priv->dev, "mediatek,fast-unknown-ta-detection");
	return 0;
}

static int mt6371_initial_update(void *context, unsigned int reg,
				  unsigned int mask, unsigned int value)
{
	struct mt6370_priv *priv = context;
	bool gain = reg == MT6370_REG_CHG_CTRL3 || reg == MT6370_REG_CHG_CTRL7;
	int ret;

	if (gain) {
		ret = mt6371_pmu_lock(priv->dev);
		if (ret)
			return ret;
	}
	ret = regmap_update_bits(priv->regmap, reg, mask, value);
	if (gain)
		mt6371_pmu_unlock(priv->dev);
	return ret;
}

static int mt6371_initial_read(void *context, unsigned int reg, unsigned int *value)
{
	struct mt6370_priv *priv = context;

	return regmap_read(priv->regmap, reg, value);
}

static void mt6371_initial_delay(void *context, unsigned int milliseconds)
{
	mdelay(milliseconds);
}

static int mt6371_initial_release(void *context)
{
	struct mt6370_priv *priv = context;
	union power_supply_propval value = { .intval = 0 };

	return power_supply_set_property(priv->bc12_source, POWER_SUPPLY_PROP_ONLINE, &value);
}

static int mt6371_chg_initialize(struct mt6370_priv *priv)
{
	static const struct mt6371_init_ops ops = {
		.update = mt6371_initial_update,
		.read = mt6371_initial_read,
		.delay_ms = mt6371_initial_delay,
		.release_bc12 = mt6371_initial_release,
	};
	static const struct mt6371_charge_range timer = { 4, 20, 2, 8, 0 };
	static const struct mt6371_charge_range ir_resistor = { 0, 175000, 25000, 8, 0 };
	static const struct mt6371_charge_range ir_clamp = { 0, 224000, 32000, 8, 0 };
	struct mt6371_initial_config *c = &priv->initial;
	struct mt6371_init_values values = {
		.ichg = mt6371_charge_encode(&mt6371_chg_ranges[F_ICHG], c->ichg),
		.aicr = mt6371_charge_encode(&mt6371_chg_ranges[F_IAICR], c->aicr),
		.mivr = mt6371_charge_encode(&mt6371_chg_ranges[F_VMIVR], c->mivr),
		.cv = mt6371_charge_encode(&mt6371_chg_ranges[F_VOREG], c->cv),
		.ieoc = mt6371_charge_encode(&mt6371_chg_ranges[F_IEOC], c->ieoc),
		.safety_timer = mt6371_charge_encode(&timer, c->safety_hours),
		.ir_resistor = mt6371_charge_encode(&ir_resistor, c->ir_microohms),
		.ir_clamp = mt6371_charge_encode(&ir_clamp, c->ir_clamp_uv),
		.lbp_hysteresis = c->lbp_hysteresis,
		.lbp_debounce = c->lbp_debounce,
		.termination = c->termination,
		.disable_vlgc = c->disable_vlgc,
		.fast_unknown_ta = c->fast_unknown_ta,
	};
	unsigned int i, cleanup;
	int ret;

	/* Reject a mismatched MFD family before the first policy write. */
	ret = mt6371_pmu_lock(priv->dev);
	if (ret)
		return ret;
	mt6371_pmu_unlock(priv->dev);

	for (i = 0; i < ARRAY_SIZE(mt6371_direct_watchdog_us); i++)
		if (c->dc_watchdog_us == mt6371_direct_watchdog_us[i])
			break;
	if (i == ARRAY_SIZE(mt6371_direct_watchdog_us))
		return -EINVAL;
	values.direct_watchdog = i;
	ret = mt6371_init_sequence(&values, &ops, priv, &cleanup);
	if (cleanup)
		dev_err(priv->dev, "Initial policy failed; stop-control cleanup failures %#x\n", cleanup);
	return ret;
}

static int mt6370_chg_init_setting(struct mt6370_priv *priv)
{
	int ret;

	if (priv->mt6371)
		return mt6371_chg_initialize(priv);

	/* Disable usb_chg_en */
	ret = mt6370_chg_field_set(priv, F_USBCHGEN, 0);
	if (ret) {
		dev_err(priv->dev, "Failed to disable usb_chg_en\n");
		return ret;
	}

	/* Disable input current limit */
	ret = mt6370_chg_field_set(priv, F_ILIM_EN, 0);
	if (ret) {
		dev_err(priv->dev, "Failed to disable input current limit\n");
		return ret;
	}

	/* ICHG/IEOC Workaround, ICHG can not be set less than 900mA */
	ret = mt6370_chg_field_set(priv, F_ICHG, 900000);
	if (ret) {
		dev_err(priv->dev, "Failed to set ICHG to 900mA");
		return ret;
	}

	/* Change input current limit selection to using IAICR results */
	ret = mt6370_chg_field_set(priv, F_IINLMTSEL, 2);
	if (ret) {
		dev_err(priv->dev, "Failed to set IINLMTSEL\n");
		return ret;
	}

	return 0;
}

#define MT6370_CHG_DT_PROP_DECL(_name, _type, _field)	\
{							\
	.name = "mediatek,chg-" #_name,			\
	.type = MT6370_PARSE_TYPE_##_type,		\
	.fd = _field,					\
}

static int mt6370_chg_init_otg_regulator(struct mt6370_priv *priv)
{
	struct regulator_config rcfg = {
		.dev = priv->dev,
		.regmap = priv->regmap,
		.driver_data = priv,
	};

	priv->rdev = devm_regulator_register(priv->dev, &mt6370_chg_otg_rdesc,
					     &rcfg);

	return PTR_ERR_OR_ZERO(priv->rdev);
}

static int mt6370_chg_init_psy(struct mt6370_priv *priv)
{
	struct power_supply_config cfg = {
		.drv_data = priv,
		.fwnode = dev_fwnode(priv->dev),
	};

	priv->psy_desc = mt6370_chg_psy_desc;
	priv->psy = devm_power_supply_register(priv->dev, &priv->psy_desc,
					       &cfg);

	return PTR_ERR_OR_ZERO(priv->psy);
}

static void mt6370_chg_destroy_wq(void *data)
{
	struct workqueue_struct *wq = data;

	destroy_workqueue(wq);
}

static irqreturn_t mt6370_attach_i_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;
	unsigned int otg_en;
	int ret;

	if (priv->bc12_source)
		return IRQ_HANDLED;

	/* Check in OTG mode or not */
	ret = mt6370_chg_field_get(priv, F_BOOST_STAT, &otg_en);
	if (ret) {
		dev_err(priv->dev, "Failed to get OTG state\n");
		return IRQ_NONE;
	}

	if (otg_en)
		return IRQ_HANDLED;

	mutex_lock(&priv->attach_lock);
	priv->attach = MT6370_ATTACH_STAT_ATTACH_BC12_DONE;
	mutex_unlock(&priv->attach_lock);

	if (!queue_work(priv->wq, &priv->bc12_work))
		dev_err(priv->dev, "bc12 work has already queued\n");

	return IRQ_HANDLED;
}

static irqreturn_t mt6370_uvp_d_evt_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;

	mt6370_chg_pwr_rdy_check(priv);

	return IRQ_HANDLED;
}

static irqreturn_t mt6370_mivr_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;

	pm_stay_awake(priv->dev);
	disable_irq_nosync(priv->irq_nums[MT6370_IRQ_MIVR]);
	schedule_delayed_work(&priv->mivr_dwork, msecs_to_jiffies(200));

	return IRQ_HANDLED;
}

static irqreturn_t mt6370_wdtmr_handler(int irq, void *data)
{
	struct mt6370_priv *priv = data;
	unsigned int status;
	int ret;

	mutex_lock(&priv->boost_lock);
	/* Stock kicks the watchdog with the real CHGSTAT I2C read. */
	ret = regmap_read(priv->regmap, MT6370_REG_CHG_STAT, &status);
	if (ret) {
		dev_err_ratelimited(priv->dev, "Watchdog IRQ service failed: %d\n", ret);
		if (!priv->boost_stopping && (priv->boost_active || priv->boost_recover))
			mod_delayed_work(system_wq, &priv->boost_retry, msecs_to_jiffies(1000));
	}
	mutex_unlock(&priv->boost_lock);
	return IRQ_HANDLED;
}

#define MT6370_CHG_IRQ(_name)						\
{									\
	.name = #_name,							\
	.handler = mt6370_##_name##_handler,				\
}

static int mt6370_chg_init_irq(struct mt6370_priv *priv)
{
	int i, ret;
	const struct {
		char *name;
		irq_handler_t handler;
	} mt6370_chg_irqs[] = {
		MT6370_CHG_IRQ(attach_i),
		MT6370_CHG_IRQ(uvp_d_evt),
		MT6370_CHG_IRQ(mivr),
		MT6370_CHG_IRQ(wdtmr),
	};

	for (i = 0; i < ARRAY_SIZE(mt6370_chg_irqs) - !priv->mt6371; i++) {
		ret = platform_get_irq_byname(to_platform_device(priv->dev),
					      mt6370_chg_irqs[i].name);
		if (ret < 0)
			return ret;

		priv->irq_nums[i] = ret;
		ret = devm_request_threaded_irq(priv->dev, ret, NULL,
						mt6370_chg_irqs[i].handler,
						IRQF_TRIGGER_FALLING,
						dev_name(priv->dev), priv);
		if (ret)
			return dev_err_probe(priv->dev, ret,
					     "Failed to request irq %s\n",
					     mt6370_chg_irqs[i].name);
	}

	return 0;
}

static int mt6370_chg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6370_priv *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = &pdev->dev;
	priv->mt6371 = device_is_compatible(dev, "mediatek,mt6371-charger");
	ret = devm_mutex_init(dev, &priv->boost_lock);
	if (ret)
		return ret;
	INIT_DELAYED_WORK(&priv->boost_retry, mt6371_boost_retry);

	priv->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!priv->regmap)
		return dev_err_probe(dev, -ENODEV, "Failed to get regmap\n");

	ret = mt6370_chg_init_rmap_fields(priv);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init regmap fields\n");

	platform_set_drvdata(pdev, priv);

	priv->iio_adcs = devm_iio_channel_get_all(priv->dev);
	if (IS_ERR(priv->iio_adcs))
		return dev_err_probe(dev, PTR_ERR(priv->iio_adcs),
				     "Failed to get iio adc\n");

	ret = devm_mutex_init(dev, &priv->attach_lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &priv->bc12_transition_lock);
	if (ret)
		return ret;

	priv->attach = MT6370_ATTACH_STAT_DETACH;

	priv->wq = create_singlethread_workqueue(dev_name(priv->dev));
	if (!priv->wq)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, mt6370_chg_destroy_wq, priv->wq);
	if (ret)
		return ret;

	ret = devm_work_autocancel(dev, &priv->bc12_work, mt6370_chg_bc12_work_func);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init bc12 work\n");

	ret = devm_delayed_work_autocancel(dev, &priv->mivr_dwork, mt6370_chg_mivr_dwork_func);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init mivr delayed work\n");

	ret = mt6371_chg_initial_config(priv);
	if (ret)
		return ret;

	/* Resolve the real PHY-backed detector before any charger setting writes. */
	ret = mt6371_chg_get_bc12_source(priv);
	if (ret)
		return ret;

	ret = mt6370_chg_init_setting(priv);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to init mt6370 charger setting\n");

	ret = devm_delayed_work_autocancel(dev, &priv->bc12_retry, mt6371_chg_bc12_retry);
	if (ret)
		return ret;
	ret = mt6370_chg_init_psy(priv);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init psy\n");

	ret = mt6371_temperature_init(priv);
	if (ret)
		return ret;
	ret = mt6370_chg_init_irq(priv);
	if (ret)
		return ret;

	/* Unregister the regulator, then clean boost, then release its IRQs. */
	ret = devm_add_action_or_reset(dev, mt6371_boost_cleanup, priv);
	if (ret)
		return ret;
	ret = mt6370_chg_init_otg_regulator(priv);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to init OTG regulator\n");

	mt6370_chg_pwr_rdy_check(priv);

	return 0;
}

static void mt6370_chg_remove(struct platform_device *pdev)
{
	struct mt6370_priv *priv = platform_get_drvdata(pdev);
	union power_supply_propval value = { .intval = 0 };
	int ret;

	mutex_lock(&priv->bc12_transition_lock);
	mutex_lock(&priv->attach_lock);
	priv->stopping = true;
	priv->attach = 0;
	priv->attach_generation++;
	mutex_unlock(&priv->attach_lock);
	if (priv->mt6371)
		mt6371_temperature_online(priv, false);
	cancel_delayed_work_sync(&priv->bc12_retry);
	cancel_work_sync(&priv->bc12_work);
	if (priv->bc12_source) {
		ret = power_supply_set_property(priv->bc12_source, POWER_SUPPLY_PROP_ONLINE, &value);
		if (ret)
			dev_err(priv->dev, "Detector release failed on remove: %d\n", ret);
	}
	mutex_unlock(&priv->bc12_transition_lock);
}

static const struct of_device_id mt6370_chg_of_match[] = {
	{ .compatible = "mediatek,mt6370-charger", },
	{ .compatible = "mediatek,mt6371-charger", },
	{}
};
MODULE_DEVICE_TABLE(of, mt6370_chg_of_match);

static struct platform_driver mt6370_chg_driver = {
	.probe = mt6370_chg_probe,
	.remove = mt6370_chg_remove,
	.driver = {
		.name = "mt6370-charger",
		.pm = pm_sleep_ptr(&mt6371_temperature_pm),
		.of_match_table = mt6370_chg_of_match,
	},
};
module_platform_driver(mt6370_chg_driver);

MODULE_AUTHOR("ChiaEn Wu <chiaen_wu@richtek.com>");
MODULE_DESCRIPTION("MediaTek MT6370 Charger Driver");
MODULE_LICENSE("GPL v2");
