/* SPDX-License-Identifier: GPL-2.0-only */
/* GSL normal diagnostic ABI. Copyright 2026 alltechdev. */
#ifndef F21_GSL_PROC_H
#define F21_GSL_PROC_H

#include <linux/capability.h>
#include <linux/ctype.h>
#include <linux/kernel.h>
#include <linux/kref.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

struct f21_gsl_proc_actions {
	void *context;
	u32 (*version)(void *context);
	int (*read)(void *context, u32 page, u8 reg, u32 *value);
	int (*write)(void *context, u8 reg, u32 value);
	int (*configure)(void *context, u16 index, u32 value);
	int (*set_stopped)(void *context, bool stopped);
};

enum f21_gsl_proc_selection {
	F21_GSL_PROC_NONE,
	F21_GSL_PROC_VERSION,
	F21_GSL_PROC_REGISTER,
	F21_GSL_PROC_CONFIG,
};

struct f21_gsl_proc {
	struct kref references;
	/* Serializes shared selectors and callback lifetime; outermost lock. */
	struct mutex lock;
	struct proc_dir_entry *entry;
	struct f21_gsl_proc_actions actions;
	enum f21_gsl_proc_selection selection;
	u32 page;
	u8 reg;
	bool detached:1;
};

static void f21_gsl_proc_destroy(struct kref *reference)
{
	struct f21_gsl_proc *proc = container_of(reference, struct f21_gsl_proc,
					       references);

	kfree(proc);
}

static int f21_gsl_proc_show(struct seq_file *seq, void *unused)
{
	struct f21_gsl_proc *proc = seq->private;
	u32 value;
	int error = 0;

	mutex_lock(&proc->lock);
	if (proc->detached) {
		error = -ENODEV;
		goto unlock;
	}
	switch (proc->selection) {
	case F21_GSL_PROC_VERSION:
		seq_printf(seq, "version:%x\n", proc->actions.version(proc->actions.context));
		break;
	case F21_GSL_PROC_REGISTER:
		if (!capable(CAP_SYS_RAWIO)) {
			error = -EPERM;
			break;
		}
		error = proc->actions.read(proc->actions.context, proc->page,
					   proc->reg, &value);
		if (!error)
			seq_printf(seq, "offset : {0x%02x,0x%08x};\n", proc->reg, value);
		break;
	case F21_GSL_PROC_NONE:
	case F21_GSL_PROC_CONFIG:
		/* Stock's configuration-read selector has no output. */
		break;
	}
unlock:
	mutex_unlock(&proc->lock);
	return error;
}

static int f21_gsl_proc_open(struct inode *inode, struct file *file)
{
	struct f21_gsl_proc *proc = pde_data(inode);
	int error;

	mutex_lock(&proc->lock);
	if (proc->detached) {
		error = -ENODEV;
	} else {
		kref_get(&proc->references);
		error = single_open(file, f21_gsl_proc_show, proc);
		if (error)
			kref_put(&proc->references, f21_gsl_proc_destroy);
	}
	mutex_unlock(&proc->lock);
	return error;
}

static int f21_gsl_proc_release(struct inode *inode, struct file *file)
{
	struct seq_file *seq = file->private_data;
	struct f21_gsl_proc *proc = seq->private;
	int error = single_release(inode, file);

	kref_put(&proc->references, f21_gsl_proc_destroy);
	return error;
}

static int f21_gsl_proc_hex(const char *text, u32 *value)
{
	unsigned int i;

	if (strlen(text) != 8)
		return -EINVAL;
	for (i = 0; i < 8; i++)
		if (!isxdigit(text[i]))
			return -EINVAL;
	return kstrtou32(text, 16, value);
}

static ssize_t f21_gsl_proc_write(struct file *file, const char __user *buffer,
				  size_t count, loff_t *position)
{
	struct seq_file *seq = file->private_data;
	struct f21_gsl_proc *proc = seq->private;
	char input[64], *cursor = input, *token, *fields[4];
	u32 first = 0, second = 0;
	unsigned int words = 0, argument = 1;
	bool configuration_read = false;
	int error = 0;

	if (!count)
		return 0;
	if (count >= sizeof(input))
		return -E2BIG;
	if (copy_from_user(input, buffer, count))
		return -EFAULT;
	if (memchr(input, '\0', count))
		return -EINVAL;
	input[count] = '\0';
	while ((token = strsep(&cursor, " \t\r\n"))) {
		if (!*token)
			continue;
		if (words == ARRAY_SIZE(fields))
			return -EINVAL;
		fields[words++] = token;
	}
	if (!words || strlen(fields[0]) != 2)
		return -EINVAL;
	if (!strcmp(fields[0], "re") && words == 4 && !strcmp(fields[1], "i")) {
		configuration_read = true;
		argument = 2;
	} else if (words != 1 && words != 3) {
		return -EINVAL;
	}
	if (words > 1) {
		error = f21_gsl_proc_hex(fields[argument], &first);
		if (!error)
			error = f21_gsl_proc_hex(fields[argument + 1], &second);
		if (error)
			return error;
	}
	if (strcmp(fields[0], "vs") && !capable(CAP_SYS_RAWIO))
		return -EPERM;

	mutex_lock(&proc->lock);
	if (proc->detached) {
		error = -ENODEV;
	} else if (!strcmp(fields[0], "vs")) {
		proc->selection = F21_GSL_PROC_VERSION;
	} else if (!strcmp(fields[0], "re")) {
		if (words == 1 || second > U8_MAX) {
			error = -EINVAL;
		} else {
			proc->page = first;
			proc->reg = second;
			proc->selection = configuration_read ? F21_GSL_PROC_CONFIG :
							       F21_GSL_PROC_REGISTER;
		}
	} else if (!strcmp(fields[0], "wr")) {
		if (words != 3 || first > U8_MAX)
			error = -EINVAL;
		else
			error = proc->actions.write(proc->actions.context, first, second);
	} else if (!strcmp(fields[0], "id")) {
		if (words != 3 || first >= 512)
			error = -EINVAL;
		else
			error = proc->actions.configure(proc->actions.context, first, second);
	} else if (!strcmp(fields[0], "st") || !strcmp(fields[0], "en")) {
		error = proc->actions.set_stopped(proc->actions.context,
						!strcmp(fields[0], "st"));
	} else {
		error = -EINVAL;
	}
	mutex_unlock(&proc->lock);
	if (error)
		return error;
	return count;
}

static const struct proc_ops f21_gsl_proc_operations = {
	.proc_open = f21_gsl_proc_open,
	.proc_read = seq_read,
	.proc_write = f21_gsl_proc_write,
	.proc_release = f21_gsl_proc_release,
};

static struct f21_gsl_proc *f21_gsl_proc_register(const struct f21_gsl_proc_actions *actions)
{
	struct f21_gsl_proc *proc = kzalloc(sizeof(*proc), GFP_KERNEL);

	if (!proc)
		return ERR_PTR(-ENOMEM);
	mutex_init(&proc->lock);
	kref_init(&proc->references);
	proc->actions = *actions;
	/* Raw controller/config writes are privileged, unlike stock's 0666. */
	proc->entry = proc_create_data("gsl_config", 0600, NULL,
				       &f21_gsl_proc_operations, proc);
	if (!proc->entry) {
		kref_put(&proc->references, f21_gsl_proc_destroy);
		return ERR_PTR(-ENOMEM);
	}
	return proc;
}

static void f21_gsl_proc_unregister(struct f21_gsl_proc *proc)
{
	if (!proc)
		return;
	/* Caller holds no lifecycle/I/O lock. Block new hardware callbacks,
	 * then let procfs drain active users and force release openers. The
	 * owner reference stays alive across that rundown; close owns its ref.
	 */
	mutex_lock(&proc->lock);
	proc->detached = true;
	proc->actions.context = NULL;
	mutex_unlock(&proc->lock);
	proc_remove(proc->entry);
	kref_put(&proc->references, f21_gsl_proc_destroy);
}

#endif
