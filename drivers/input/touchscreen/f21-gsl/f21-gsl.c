// SPDX-License-Identifier: GPL-2.0-only
/* GSL3680 on the Qin F21 Pro, native ACK resources. Copyright 2026 alltechdev. */
#include <crypto/hash.h>
#include <linux/delay.h>
#include <drm/drm_panel.h>
#include <linux/gpio/consumer.h>
#include <linux/irq.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>
#include <linux/timekeeping.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#include "f21-gsl-chip.h"
#include "f21-gsl-taps.h"
#include "f21-gsl-control.h"
#include "f21-gsl-debug.h"
#include "f21-gsl-proc.h"
#include "gsl_point_id.h"

#define F21_PROGRAM "stock-gsl3680.records-le.bin"
#define F21_CONFIG "stock-gsl3680.config-le.bin"
#define F21_PROGRAM_SHA "2378ff547c83be65ed4ecf88a57cf6c98fc35c9002759960347aa36c5a53f7c7"
#define F21_CONFIG_SHA "fe95968a7913186d5fef5e4062a8f22f8acf1024075e41ba3bc85f3de7c1e9ca"
#define F21_SCREEN_OFF BIT(0)
#define F21_SYSTEM_SLEEP BIT(1)
#define F21_REMOVING BIT(2)
#define F21_PROC_STOP BIT(4)
#define F21_PROC_RESUME_DELAY msecs_to_jiffies(1200)
#define F21_PROBING BIT(3)

/* The point algorithm has shared history. Retain single-owner semantics. */
static atomic_t algorithm_busy = ATOMIC_INIT(0);

struct f21_touch {
	struct device *dev;
	struct i2c_client *bus;
	struct drm_panel_follower display;
	struct regulator *supply;
	struct gpio_desc *reset;
	const struct firmware *program, *config;
	struct input_dev *input;
	struct input_dev *wake_key;
	struct f21_taps taps;
	bool listening, suspended, deferred;
	struct f21_gsl_chip chip;
	struct f21_gsl_history history;
	struct f21_control control;
	struct f21_gsl_proc *proc;
	/* Lock order: proc context -> lifecycle -> io. Lifecycle serializes
	 * panel/PM/proc producer transitions; IRQ/monitor take only io. Never
	 * synchronize IRQ/work or remove proc while holding the I/O mutex.
	 */
	struct mutex lifecycle;
	/* Protects controller transfers, algorithm state and mutable config. */
	struct mutex io;
	struct delayed_work monitor;
	unsigned int paused;
	int irq;
	unsigned int monitor_errors;
	bool ready;
	bool reset_held;
	bool debug_registered;
	u32 parameters[F21_GSL_ID_SIZE / sizeof(u32)];
};

static int f21_firmware(struct device *dev, const char *name, unsigned int size,
			const char *digest, const struct firmware **result)
{
	struct crypto_shash *tfm;
	struct shash_desc *desc;
	const struct firmware *fw;
	u8 expected[32], actual[32];
	int ret;

	ret = request_firmware(&fw, name, dev);
	if (ret)
		return ret;
	ret = -EINVAL;
	if (fw->size != size || hex2bin(expected, digest, sizeof(expected)))
		goto release;
	tfm = crypto_alloc_shash("sha256", 0, 0);
	if (IS_ERR(tfm)) {
		ret = PTR_ERR(tfm);
		goto release;
	}
	desc = kzalloc(sizeof(*desc) + crypto_shash_descsize(tfm), GFP_KERNEL);
	if (!desc) {
		ret = -ENOMEM;
	} else {
		desc->tfm = tfm;
		ret = crypto_shash_digest(desc, fw->data, fw->size, actual);
		kfree(desc);
	}
	crypto_free_shash(tfm);
	if (!ret && memcmp(expected, actual, sizeof(actual)))
		ret = -EBADMSG;
	if (!ret) {
		*result = fw;
		return 0;
	}
release:
	release_firmware(fw);
	return ret;
}

static int f21_read(void *ctx, u8 reg, u8 length, u8 *data)
{
	struct f21_touch *t = ctx;

	return i2c_smbus_read_i2c_block_data(t->bus, reg, length, data);
}

static int f21_write(void *ctx, u8 reg, u8 length, const u8 *data)
{
	struct f21_touch *t = ctx;

	return i2c_smbus_write_i2c_block_data(t->bus, reg, length, data);
}

static void f21_event(void *ctx, unsigned int type, unsigned int code, int value)
{
	struct f21_touch *t = ctx;

	input_event(t->input, type, code, value);
}

static int f21_reset(void *ctx, bool high)
{
	struct f21_touch *t = ctx;
	int error;

	/* Logical high asserts the active-low reset. */
	error = gpiod_set_value_cansleep(t->reset, !high);
	if (!error)
		t->reset_held = !high;
	return error;
}

static int f21_ids(void *ctx)
{
	struct f21_touch *t = ctx;

	/* Keep the established stock algorithm API spelling. Its mutable
	 * input is initialized once, so diagnostic id edits survive reset.
	 */
	gsl_DataInit(t->parameters);
	return 0;
}

static void f21_release_contacts(struct f21_touch *t)
{
	struct gsl_touch_info empty = { };

	f21_gsl_emit(&t->chip.io, &t->history, &empty);
	memset(&t->history, 0, sizeof(t->history));
}

static u64 f21_tap_now(void)
{
	return ktime_to_ms(ktime_get_boottime());
}

/* Only a successful pair is visible to Android. Never forward touch
 * coordinates or service the I2C adapter before its PM callback returns.
 * Called under io, either by the IRQ thread or on deferred resume.
 */
static void f21_listen(struct f21_touch *t)
{
	struct gsl_touch_info frame;
	enum f21_tap_action action;
	unsigned int count;
	u64 now = f21_tap_now();

	if (!device_may_wakeup(t->dev))
		return;
	if (t->suspended) {
		if (!t->deferred)
			pm_wakeup_event(t->dev, 250);
		t->deferred = true;
		return;
	}
	if (f21_gsl_read_frame(&t->chip.io, &frame))
		goto reject;

	count = (u8)frame.finger_num;
	gsl_alg_id_main(&frame);
	if (count > 1 || frame.finger_num > 1)
		goto reject;
	/* Wait for a calibrated sample before accepting a new contact. */
	if (count && !frame.finger_num)
		return;
	if (count && (frame.id[0] < 1 || frame.id[0] > F21_GSL_POINTS))
		goto reject;
	action = f21_taps_sample(&t->taps, now, count, frame.x[0], frame.y[0]);
	if (action == F21_TAP_HOLD) {
		/* One bounded hold for the two contacts and the release gap. */
		pm_wakeup_event(t->dev, 750);
	} else if (action == F21_TAP_WAKE) {
		pm_wakeup_event(t->dev, 1000);
		input_report_key(t->wake_key, KEY_WAKEUP, 1);
		input_sync(t->wake_key);
		input_report_key(t->wake_key, KEY_WAKEUP, 0);
		input_sync(t->wake_key);
	}
	return;
reject:
	/* Discard the sequence, including any remaining down samples. */
	f21_taps_sample(&t->taps, now, 2, 0, 0);
}

static irqreturn_t f21_interrupt(int irq, void *data)
{
	struct f21_touch *t = data;
	struct gsl_touch_info frame;
	int ret;

	/* Stock samples IRQ service time before monitor/proc busy checks. */
	tpd_debug_set_time();
	mutex_lock(&t->io);
	if (t->listening) {
		f21_listen(t);
		goto out;
	}
	if (!t->ready)
		goto out;
	ret = f21_gsl_read_frame(&t->chip.io, &frame);
	if (ret)
		goto failed;
	gsl_alg_id_main(&frame);
	ret = f21_gsl_apply_mask(&t->chip.io, gsl_mask_tiaoping());
	if (!ret) {
		f21_gsl_emit(&t->chip.io, &t->history, &frame);
		goto out;
	}
failed:
	dev_err_ratelimited(t->dev, "touch transfer failed (%d)\n", ret);
	f21_release_contacts(t);
out:
	mutex_unlock(&t->io);
	return IRQ_HANDLED;
}

static void f21_monitor(struct work_struct *work)
{
	struct f21_touch *t = container_of(to_delayed_work(work), struct f21_touch,
					  monitor);
	int ret;

	mutex_lock(&t->io);
	ret = t->ready ? f21_gsl_monitor(&t->chip) : 1;
	/* A transient transfer error can clear on the next sample. Repeated
	 * failures need the reset sequence even without a readable heartbeat.
	 */
	if (ret < 0 && ++t->monitor_errors >= 2) {
		dev_err_ratelimited(t->dev, "restarting after monitor I/O failures (%d)\n", ret);
		ret = 1;
	}
	if (ret >= 0)
		t->monitor_errors = 0;
	if (ret > 0) {
		t->ready = false;
		f21_release_contacts(t);
		ret = f21_gsl_load(&t->chip);
		if (!ret)
			ret = f21_gsl_check_memory(&t->chip);
		t->ready = !ret;
	}
	if (ret < 0)
		dev_err_ratelimited(t->dev, "controller monitor failed (%d)\n", ret);
	mutex_unlock(&t->io);
	schedule_delayed_work(&t->monitor, msecs_to_jiffies(ret < 0 ? 4000 : 400));
}

/* Stop both producers before reset. The thread and monitor take only io.
 * A panel wake must not restart the controller during system sleep.
 */
static int f21_pause(struct f21_touch *t, unsigned int reason, bool stop)
{
	unsigned int was;
	int ret = 0;

	mutex_lock(&t->lifecycle);
	was = t->paused;
	if (stop)
		t->paused |= reason;
	else
		t->paused &= ~reason;
	if (!was && t->paused) {
		disable_irq(t->irq);
		cancel_delayed_work_sync(&t->monitor);
		mutex_lock(&t->io);
		f21_release_contacts(t);
		if (t->paused == F21_SCREEN_OFF && t->ready && t->wake_key &&
		    device_may_wakeup(t->dev)) {
			ret = enable_irq_wake(t->irq);
			if (!ret) {
				f21_ids(t);
				f21_taps_arm(&t->taps, f21_tap_now());
				t->listening = true;
			} else {
				dev_warn_ratelimited(t->dev, "touch wake unavailable (%d)\n", ret);
			}
		}
		t->ready = false;
		if (!t->listening)
			ret = f21_reset(t, false);
		mutex_unlock(&t->io);
		if (t->listening)
			enable_irq(t->irq);
	} else if (t->listening) {
		if ((t->paused & ~F21_SYSTEM_SLEEP) == F21_SCREEN_OFF &&
		    device_may_wakeup(t->dev)) {
			mutex_lock(&t->io);
			t->suspended = !!(t->paused & F21_SYSTEM_SLEEP);
			if (!t->suspended && t->deferred) {
				t->deferred = false;
				f21_listen(t);
			}
			mutex_unlock(&t->io);
		} else {
			disable_irq(t->irq);
			ret = disable_irq_wake(t->irq);
			if (ret)
				dev_warn_ratelimited(t->dev, "touch wake disarm failed (%d)\n", ret);
			mutex_lock(&t->io);
			t->listening = false;
			t->suspended = false;
			t->deferred = false;
			/* Unblank uses the normal soft restart on the powered chip.
			 * An immediate hard reset pulse would be too short.
			 */
			if (t->paused)
				ret = f21_reset(t, false);
			mutex_unlock(&t->io);
		}
	} else if ((t->paused & ~F21_PROC_STOP) && !(was & ~F21_PROC_STOP)) {
		/* Diagnostic stop already disabled producers, but display/system
		 * sleep still requires the electrical reset-low policy.
		 */
		mutex_lock(&t->io);
		ret = f21_reset(t, false);
		mutex_unlock(&t->io);
	}
	if (was && !t->paused) {
		mutex_lock(&t->io);
		ret = f21_gsl_boot(&t->chip, true);
		t->monitor_errors = 0;
		t->ready = !ret;
		mutex_unlock(&t->io);
		schedule_delayed_work(&t->monitor, msecs_to_jiffies(ret ? 400 : 1200));
		enable_irq(t->irq);
	}
	mutex_unlock(&t->lifecycle);
	if (ret)
		dev_err(t->dev, "touch power transition failed (%d)\n", ret);
	return ret;
}

#include "f21-gsl-proc-device.h"

static int f21_panel_enabled(struct drm_panel_follower *display)
{
	struct f21_touch *t = container_of(display, struct f21_touch, display);

	return f21_pause(t, F21_SCREEN_OFF, false);
}

static int f21_panel_disabling(struct drm_panel_follower *display)
{
	struct f21_touch *t = container_of(display, struct f21_touch, display);

	return f21_pause(t, F21_SCREEN_OFF, true);
}

static const struct drm_panel_follower_funcs f21_display_ops = {
	.panel_enabled = f21_panel_enabled,
	.panel_disabling = f21_panel_disabling,
};

static int __maybe_unused f21_suspend(struct device *dev)
{
	struct f21_touch *t = dev_get_drvdata(dev);
	int ret = f21_pause(t, F21_SYSTEM_SLEEP, true);

	if (ret)
		f21_pause(t, F21_SYSTEM_SLEEP, false);
	return ret;
}

static int __maybe_unused f21_resume(struct device *dev)
{
	return f21_pause(dev_get_drvdata(dev), F21_SYSTEM_SLEEP, false);
}

static DEFINE_SIMPLE_DEV_PM_OPS(f21_pm, f21_suspend, f21_resume);

static int f21_startup(struct f21_touch *t)
{
	int ret;

	msleep(100);
	ret = f21_reset(t, true);
	if (ret)
		return ret;
	msleep(100);
	/* The IRQ line is already an input. Preserve both stock waits. */
	msleep(100);
	msleep(100);
	return f21_gsl_boot(&t->chip, false);
}

static int f21_register_input(struct f21_touch *t)
{
	/* Preserve the stock /devices/virtual/input hierarchy. */
	struct input_dev *input = input_allocate_device();
	int ret;

	if (!input)
		return -ENOMEM;
	input->name = "mtk-tpd";
	__set_bit(INPUT_PROP_DIRECT, input->propbit);
	input_set_capability(input, EV_KEY, BTN_TOUCH);
	input_set_capability(input, EV_KEY, BTN_TOOL_FINGER);
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, 480, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, 640, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 100, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, 100, 0, 0);
	input_set_abs_params(input, ABS_MT_TRACKING_ID, 0, 11, 0, 0);
	ret = input_register_device(input);
	if (ret)
		input_free_device(input);
	else
		t->input = input;
	return ret;
}

/* Keep the original mtk-tpd classes and a working touchscreen even if
 * optional wake input registration fails.
 */
static int f21_register_wake(struct f21_touch *t)
{
	struct input_dev *key = devm_input_allocate_device(t->dev);
	int ret;

	if (!key)
		return -ENOMEM;
	key->name = "F21 double tap";
	/* Keep InputReader from grouping this wake key with mtk-kpd. */
	key->phys = "f21-double-tap/input0";
	key->id.bustype = BUS_HOST;
	input_set_capability(key, EV_KEY, KEY_WAKEUP);
	ret = input_register_device(key);
	if (ret)
		return ret;
	mutex_lock(&t->lifecycle);
	t->wake_key = key;
	mutex_unlock(&t->lifecycle);
	/* Expose power/wakeup, initially disabled. The Power HAL opts in. */
	device_set_wakeup_capable(t->dev, true);
	return 0;
}

static void f21_free(struct f21_touch *t)
{
	/* All callers are outside lifecycle/I/O locks. */
	f21_gsl_proc_unregister(t->proc);
	t->proc = NULL;
	if (t->debug_registered) {
		tpd_log_exit();
		t->debug_registered = false;
	}
	if (t->input)
		input_unregister_device(t->input);
	release_firmware(t->config);
	release_firmware(t->program);
	atomic_set(&algorithm_busy, 0);
}

/* Probe and panel notifications may overlap. Register the follower
 * before powering the controller. F21_PROBING defers activation until
 * hardware startup, input setup and IRQ registration all succeed.
 */
static int f21_finish_probe(struct f21_touch *t)
{
	int ret = 0;

	mutex_lock(&t->lifecycle);
	t->paused &= ~F21_PROBING;
	if (t->paused) {
		ret = f21_reset(t, false);
	} else {
		t->ready = true;
		schedule_delayed_work(&t->monitor, msecs_to_jiffies(4000));
		enable_irq(t->irq);
	}
	mutex_unlock(&t->lifecycle);
	return ret;
}

static int f21_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct f21_touch *t;
	int ret;

	if (!of_machine_is_compatible("qin,f21-pro") || client->addr != F21_GSL_ADDR ||
	    !of_device_is_compatible(dev->of_node, "qin,f21-pro-gsl3680"))
		return -ENODEV;
	if (client->irq <= 0 || irq_get_trigger_type(client->irq) != IRQ_TYPE_EDGE_RISING)
		return dev_err_probe(dev, -EINVAL, "expected rising-edge touch IRQ\n");
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_I2C_BLOCK))
		return -EOPNOTSUPP;
	t = devm_kzalloc(dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	if (atomic_cmpxchg(&algorithm_busy, 0, 1))
		return -EBUSY;

	i2c_set_clientdata(client, t);
	t->dev = dev;
	mutex_init(&t->io);
	mutex_init(&t->lifecycle);
	INIT_DELAYED_WORK(&t->monitor, f21_monitor);
	t->bus = client;
	t->irq = client->irq;
	t->display.funcs = &f21_display_ops;
	t->paused = F21_SCREEN_OFF | F21_PROBING;
	t->chip.io = (struct f21_gsl_io) { t, f21_read, f21_write, f21_event };
	t->chip.delay = msleep;
	t->chip.reset = f21_reset;
	t->chip.init_id = f21_ids;

	ret = f21_firmware(dev, F21_PROGRAM, F21_GSL_FW_SIZE, F21_PROGRAM_SHA, &t->program);
	if (ret)
		goto free;
	ret = f21_firmware(dev, F21_CONFIG, F21_GSL_ID_SIZE, F21_CONFIG_SHA, &t->config);
	if (ret)
		goto free;
	memcpy(t->parameters, t->config->data, F21_GSL_ID_SIZE);
	t->chip.firmware = t->program->data;
	ret = f21_gsl_validate_layout(t->chip.firmware, t->program->size);
	if (ret)
		goto free;
	t->supply = devm_regulator_get(dev, "vtouch");
	if (IS_ERR(t->supply)) {
		ret = PTR_ERR(t->supply);
		goto free;
	}
	ret = drm_panel_add_follower(dev, &t->display);
	if (ret)
		goto free;
	t->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(t->reset)) {
		ret = PTR_ERR(t->reset);
		goto unregister_display;
	}
	if (!gpiod_is_active_low(t->reset)) {
		ret = -EINVAL;
		goto unregister_display;
	}
	ret = regulator_set_voltage(t->supply, 2800000, 2800000);
	if (ret)
		goto unregister_display;
	msleep(100);
	ret = regulator_enable(t->supply);
	if (ret)
		goto unregister_display;
	ret = f21_startup(t);
	if (ret)
		goto power_off;
	ret = f21_register_input(t);
	if (ret)
		goto power_off;
	ret = request_threaded_irq(t->irq, NULL, f21_interrupt,
				   IRQF_ONESHOT | IRQF_NO_AUTOEN | IRQF_TRIGGER_RISING,
				   "TOUCH_PANEL-eint", t);
	if (ret)
		goto power_off;
	ret = f21_finish_probe(t);
	if (ret)
		goto stop;
	ret = f21_control_register(&t->control);
	if (ret)
		goto stop;
	ret = f21_proc_register_touch(t);
	if (ret)
		goto unregister_control;
	ret = tpd_log_init();
	if (ret)
		goto unregister_proc;
	t->debug_registered = true;
	ret = f21_register_wake(t);
	if (ret)
		dev_warn(dev, "touch wake registration failed (%d)\n", ret);
	f21_touch_bound(true);
	dev_info(dev, "GSL3680 at 0x40, algorithm %08x, page read errors %u\n",
		 gsl_version_id(), t->chip.page_read_errors);
	return 0;

unregister_proc:
	f21_gsl_proc_unregister(t->proc);
	t->proc = NULL;
unregister_control:
	misc_deregister(&t->control.misc);
stop:
	f21_pause(t, F21_REMOVING, true);
	free_irq(t->irq, t);
power_off:
	f21_reset(t, false);
	regulator_disable(t->supply);
unregister_display:
	drm_panel_remove_follower(&t->display);
free:
	f21_free(t);
	return dev_err_probe(dev, ret, "GSL3680 probe failed\n");
}

static void f21_remove(struct i2c_client *client)
{
	struct f21_touch *t = i2c_get_clientdata(client);

	f21_gsl_proc_unregister(t->proc);
	t->proc = NULL;
	f21_touch_bound(false);
	misc_deregister(&t->control.misc);
	f21_pause(t, F21_REMOVING, true);
	device_init_wakeup(t->dev, false);
	drm_panel_remove_follower(&t->display);
	free_irq(t->irq, t);
	regulator_disable(t->supply);
	f21_free(t);
}

static const struct of_device_id f21_match[] = {
	{ .compatible = "qin,f21-pro-gsl3680" },
	{ }
};
MODULE_DEVICE_TABLE(of, f21_match);

static const struct i2c_device_id f21_ids_table[] = {
	{ "gsl3680", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, f21_ids_table);

static struct i2c_driver f21_driver = {
	.driver = {
		.name = "gsl3680",
		.of_match_table = f21_match,
		.pm = pm_sleep_ptr(&f21_pm),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = f21_probe,
	.remove = f21_remove,
	.id_table = f21_ids_table,
};
module_i2c_driver(f21_driver);

MODULE_FIRMWARE(F21_PROGRAM);
MODULE_FIRMWARE(F21_CONFIG);
MODULE_DESCRIPTION("Qin F21 Pro GSL3680 touchscreen");
MODULE_LICENSE("GPL");
