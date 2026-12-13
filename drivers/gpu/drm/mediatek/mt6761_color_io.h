/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 color transaction/lifetime helpers. Copyright 2026 alltechdev. */
#ifndef MT6761_COLOR_IO_H
#define MT6761_COLOR_IO_H

#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox/mtk-cmdq-mailbox.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_runtime.h>
#include <linux/soc/mediatek/mtk-cmdq.h>

struct mt6761_color_update_head;

struct mt6761_color_io {
	struct device *dev;
	struct clk *clk;
	void __iomem *regs;
	struct cmdq_client_reg cmdq;
	struct kref refs;
	/* Owns PM/clock votes, register programs, pending update and generation. */
	struct mutex lock;
	struct mt6761_color_update_head *pending;
	void (*release)(struct mt6761_color_io *io);
	u64 generation;
	unsigned int users;
	int irq;
	bool irq_enabled;
	bool cmdq_valid;
	bool running;
	bool dying;
};

struct mt6761_color_update_head {
	struct mt6761_color_io *io;
	u64 generation;
	bool appended;
	bool cpu_applied;
};

struct mt6761_color_command {
	u32 offset;
	u32 value;
	u32 mask;
};

/* The512-word table is streamed; no6KiB command array lives on kernel stack. */
struct mt6761_color_program {
	struct mt6761_color_command head[8];
	struct mt6761_color_command tail[4];
	const u32 *lut;
	unsigned int head_count;
	unsigned int tail_count;
	unsigned int lut_count;
	u32 lut_offset;
	bool invalid;
};

static void mt6761_color_head(struct mt6761_color_program *p, u32 offset,
			      u32 value, u32 mask)
{
	if (p->head_count == ARRAY_SIZE(p->head)) {
		p->invalid = true;
		return;
	}
	p->head[p->head_count++] = (struct mt6761_color_command) { offset, value, mask };
}

static void mt6761_color_tail(struct mt6761_color_program *p, u32 offset,
			      u32 value, u32 mask)
{
	if (p->tail_count == ARRAY_SIZE(p->tail)) {
		p->invalid = true;
		return;
	}
	p->tail[p->tail_count++] = (struct mt6761_color_command) { offset, value, mask };
}

static struct mt6761_color_command
mt6761_color_command_at(const struct mt6761_color_program *p, unsigned int i)
{
	if (i < p->head_count)
		return p->head[i];
	i -= p->head_count;
	if (i < p->lut_count)
		return (struct mt6761_color_command) { p->lut_offset + i * 4, p->lut[i], ~0U };
	return p->tail[i - p->lut_count];
}

/* Caller holds io.lock and exclusively owns an unsubmitted packet. */
static int mt6761_color_program_locked(struct mt6761_color_io *io,
				       const struct mt6761_color_program *p,
				       struct cmdq_pkt *packet, bool frame_sensitive)
{
	unsigned int i, count = p->head_count + p->tail_count + p->lut_count;
	size_t bytes = 0;
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	size_t checkpoint = 0;
#endif

	lockdep_assert_held(&io->lock);
	if (io->dying)
		return -ENODEV;
	if (!io->users)
		return -EHOSTDOWN;
	if (p->invalid || p->head_count > ARRAY_SIZE(p->head) ||
	    p->tail_count > ARRAY_SIZE(p->tail) || p->lut_count > 512 ||
	    (p->lut_count && !p->lut))
		return -EINVAL;
	if (frame_sensitive && io->running && !packet)
		return -EOPNOTSUPP;
	if (packet && (!IS_REACHABLE(CONFIG_MTK_CMDQ) || !io->cmdq_valid))
		return -EOPNOTSUPP;
	for (i = 0; i < count; i++) {
		struct mt6761_color_command c = mt6761_color_command_at(p, i);

		if (c.offset > 0xffc || c.offset % 4)
			return -ERANGE;
		if (packet && (c.offset + 4 > io->cmdq.size || io->cmdq.offset % 4 ||
			       io->cmdq.offset > 0xffff - c.offset))
			return -ERANGE;
		bytes += CMDQ_INST_SIZE * (c.mask == ~0U ? 1 : 2);
	}
	if (packet) {
		if (!packet->va_base || packet->cmd_buf_size > packet->buf_size ||
		    packet->cmd_buf_size % CMDQ_INST_SIZE ||
		    bytes > packet->buf_size - packet->cmd_buf_size)
			return -ENOSPC;
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
		checkpoint = packet->cmd_buf_size;
#endif
	}
	for (i = 0; i < count; i++) {
		struct mt6761_color_command c = mt6761_color_command_at(p, i);

		if (packet) {
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
			int error = cmdq_pkt_write_mask(packet, io->cmdq.subsys,
						   io->cmdq.offset + c.offset, c.value, c.mask);

			if (error) {
				packet->cmd_buf_size = checkpoint;
				return error;
			}
#else
			return -EOPNOTSUPP;
#endif
		} else {
			u32 value = c.value;

			if (c.mask != ~0U)
				value = (readl(io->regs + c.offset) & ~c.mask) | (c.value & c.mask);
			writel(value, io->regs + c.offset);
		}
	}
	return 0;
}

static void mt6761_color_release(struct kref *ref)
{
	struct mt6761_color_io *io = container_of(ref, struct mt6761_color_io, refs);
	struct device *dev = io->dev;

	io->release(io);
	put_device(dev);
}

static void mt6761_color_init(struct mt6761_color_io *io, struct device *dev,
			      struct clk *clk, void __iomem *regs,
			      void (*release)(struct mt6761_color_io *io))
{
	io->dev = get_device(dev);
	io->clk = clk;
	io->regs = regs;
	io->irq = -1;
	io->release = release;
	kref_init(&io->refs);
	mutex_init(&io->lock);
}

static int mt6761_color_get_locked(struct mt6761_color_io *io)
{
	lockdep_assert_held(&io->lock);
	if (io->dying || !try_module_get(THIS_MODULE))
		return -ENODEV;
	kref_get(&io->refs);
	return 0;
}

static void mt6761_color_put(struct mt6761_color_io *io)
{
	kref_put(&io->refs, mt6761_color_release);
	module_put(THIS_MODULE);
}

static int mt6761_color_begin_locked(struct mt6761_color_io *io,
				     struct mt6761_color_update_head *update)
{
	int error;

	if (io->pending)
		return -EBUSY;
	error = mt6761_color_get_locked(io);
	if (error)
		return error;
	update->io = io;
	update->generation = io->generation;
	io->pending = update;
	return 0;
}

static int mt6761_color_append_locked(struct mt6761_color_update_head *update,
				      const struct mt6761_color_program *p,
				      struct cmdq_pkt *packet)
{
	struct mt6761_color_io *io = update->io;
	int error;

	if (update->appended)
		return -EALREADY;
	if (io->pending != update || update->generation != io->generation)
		return -ESTALE;
	error = mt6761_color_program_locked(io, p, packet, true);
	if (!error) {
		update->appended = true;
		update->cpu_applied = !packet;
	}
	return error;
}

/* Consume a prepared handle. CPU completion cannot claim an unapplied write. */
static int mt6761_color_finish_locked(struct mt6761_color_update_head *update,
				      bool applied, bool *publish)
{
	struct mt6761_color_io *io = update->io;
	int error = 0;

	*publish = false;
	if (io->pending != update)
		return -ESTALE;
	if (io->dying) {
		error = -ENODEV;
	} else if (update->generation != io->generation) {
		error = -ESTALE;
	} else if (applied && !update->appended) {
		error = -EINVAL;
	} else {
		*publish = applied || update->cpu_applied;
		if (update->cpu_applied && !applied)
			error = -EALREADY;
	}
	io->pending = NULL;
	if (*publish)
		io->generation++;
	return error;
}

static int mt6761_color_clock_enable(struct mt6761_color_io *io)
{
	int error = 0;

	mutex_lock(&io->lock);
	if (io->dying) {
		error = -ENODEV;
		goto unlock;
	}
	if (io->users) {
		io->users++;
		goto unlock;
	}
	error = pm_runtime_resume_and_get(io->dev);
	if (error < 0)
		goto unlock;
	error = clk_prepare_enable(io->clk);
	if (error) {
		pm_runtime_put(io->dev);
		goto unlock;
	}
	writel(0, io->regs + 8);
	writel(0, io->regs + 12);
	writel(0, io->regs);
	io->running = false;
	io->users = 1;
	if (io->irq >= 0) {
		enable_irq(io->irq);
		io->irq_enabled = true;
	}
unlock:
	mutex_unlock(&io->lock);
	return error;
}

static int mt6761_color_clock_disable(struct mt6761_color_io *io)
{
	int error = 0;

	mutex_lock(&io->lock);
	if (!io->users) {
		error = -EINVAL;
		goto unlock;
	}
	if (io->users > 1) {
		io->users--;
		goto unlock;
	}
	if (io->pending && io->pending->appended) {
		error = -EBUSY;
		goto unlock;
	}
	if (io->irq_enabled) {
		disable_irq(io->irq);
		io->irq_enabled = false;
	}
	writel(0, io->regs + 8);
	writel(0, io->regs + 12);
	writel(0, io->regs);
	io->running = false;
	io->users = 0;
	clk_disable_unprepare(io->clk);
	pm_runtime_put(io->dev);
unlock:
	mutex_unlock(&io->lock);
	return error;
}

/* Parent must drain/discard all packet work before provider removal. */
static void mt6761_color_cleanup(struct mt6761_color_io *io)
{
	mutex_lock(&io->lock);
	WRITE_ONCE(io->dying, true);
	WARN_ON(io->pending && io->pending->appended);
	if (io->irq_enabled) {
		disable_irq(io->irq);
		io->irq_enabled = false;
	}
	if (io->users) {
		writel(0, io->regs + 8);
		writel(0, io->regs + 12);
		writel(0, io->regs);
		io->users = 0;
		io->running = false;
		clk_disable_unprepare(io->clk);
		pm_runtime_put(io->dev);
	}
	mutex_unlock(&io->lock);
}

/* Release owner only after all component-specific locks have been dropped. */
static void mt6761_color_owner_put(struct mt6761_color_io *io)
{
	kref_put(&io->refs, mt6761_color_release);
}

#endif
