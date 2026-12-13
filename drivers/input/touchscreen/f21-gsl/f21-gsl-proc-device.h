/* SPDX-License-Identifier: GPL-2.0-only */
/* Serialized GSL diagnostics. Copyright 2026 alltechdev. */
#ifndef F21_GSL_PROC_DEVICE_H
#define F21_GSL_PROC_DEVICE_H

/* Entered with proc->lock held. Success leaves lifecycle and I/O locked. */
static int f21_proc_lock(struct f21_touch *t, bool hardware)
{
	mutex_lock(&t->lifecycle);
	if (t->paused & F21_REMOVING) {
		mutex_unlock(&t->lifecycle);
		return -ENODEV;
	}
	if ((t->paused & ~F21_PROC_STOP) || (hardware && t->reset_held)) {
		mutex_unlock(&t->lifecycle);
		return -EBUSY;
	}
	mutex_lock(&t->io);
	return 0;
}

static void f21_proc_unlock(struct f21_touch *t)
{
	mutex_unlock(&t->io);
	mutex_unlock(&t->lifecycle);
}

static u32 f21_proc_version(void *context)
{
	return gsl_version_id();
}

static int f21_proc_read(void *context, u32 page, u8 reg, u32 *value)
{
	struct f21_touch *t = context;
	u8 bytes[] = { page, page >> 8, page >> 16, page >> 24 };
	int error = f21_proc_lock(t, true);

	if (error)
		return error;
	error = f21_gsl_write(&t->chip, 0xf0, sizeof(bytes), bytes, 0);
	if (!error && reg < 0x80)
		error = f21_gsl_read_word(&t->chip, reg, value);
	if (!error)
		error = f21_gsl_read_word(&t->chip, reg, value);
	f21_proc_unlock(t);
	return error;
}

static int f21_proc_write(void *context, u8 reg, u32 value)
{
	struct f21_touch *t = context;
	u8 bytes[] = { value, value >> 8, value >> 16, value >> 24 };
	int error = f21_proc_lock(t, true);

	if (error)
		return error;
	error = f21_gsl_write(&t->chip, reg, sizeof(bytes), bytes, 0);
	f21_proc_unlock(t);
	return error;
}

static int f21_proc_configure(void *context, u16 index, u32 value)
{
	struct f21_touch *t = context;
	int error;

	if (index >= ARRAY_SIZE(t->parameters))
		return -EINVAL;
	error = f21_proc_lock(t, false);
	if (error)
		return error;
	t->parameters[index] = value;
	f21_proc_unlock(t);
	return 0;
}

static int f21_proc_set_stopped(void *context, bool stopped)
{
	struct f21_touch *t = context;
	int error = 0, reset_error;

	mutex_lock(&t->lifecycle);
	if (t->paused & F21_REMOVING) {
		error = -ENODEV;
		goto unlock;
	}
	if ((t->paused & ~F21_PROC_STOP) || (stopped && t->reset_held)) {
		error = -EBUSY;
		goto unlock;
	}
	if (!t->paused) {
		t->paused |= F21_PROC_STOP;
		/* Neither producer takes lifecycle: never wait while holding I/O. */
		disable_irq(t->irq);
		cancel_delayed_work_sync(&t->monitor);
	}
	mutex_lock(&t->io);
	t->ready = false;
	f21_release_contacts(t);
	if (!stopped && t->reset_held) {
		/* A screen/sleep cycle during proc-stop left reset asserted. */
		error = f21_gsl_boot(&t->chip, true);
	} else {
		if (!stopped)
			t->chip.delay(20);
		error = f21_gsl_soft_reset(&t->chip);
		if (!error && !stopped)
			error = f21_gsl_start(&t->chip);
	}
	if (error) {
		/* Keep both producers stopped after incomplete controller commands. */
		reset_error = f21_reset(t, false);
		if (reset_error)
			dev_err(t->dev, "diagnostic reset containment failed (%d)\n", reset_error);
	} else if (!stopped) {
		t->paused &= ~F21_PROC_STOP;
		t->ready = true;
		t->monitor_errors = 0;
	}
	mutex_unlock(&t->io);
	if (!error && !stopped) {
		schedule_delayed_work(&t->monitor, F21_PROC_RESUME_DELAY);
		enable_irq(t->irq);
	}
unlock:
	mutex_unlock(&t->lifecycle);
	return error;
}

static int f21_proc_register_touch(struct f21_touch *t)
{
	const struct f21_gsl_proc_actions actions = {
		.context = t,
		.version = f21_proc_version,
		.read = f21_proc_read,
		.write = f21_proc_write,
		.configure = f21_proc_configure,
		.set_stopped = f21_proc_set_stopped,
	};
	struct f21_gsl_proc *proc = f21_gsl_proc_register(&actions);

	if (IS_ERR(proc))
		return PTR_ERR(proc);
	t->proc = proc;
	return 0;
}

#endif
