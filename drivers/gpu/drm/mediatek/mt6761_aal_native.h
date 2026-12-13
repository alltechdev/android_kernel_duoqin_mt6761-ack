/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 adaptation of MediaTek aal30/ddp_aal.c, Copyright 2019 MediaTek Inc. */
#ifndef MT6761_AAL_NATIVE_H
#define MT6761_AAL_NATIVE_H
#define F21_AAL_CONFIG BIT(0)
#define F21_AAL_INIT BIT(1)
#define F21_AAL_PARAM BIT(2)
#define F21_AAL_PARTIAL BIT(3)

static int mt6761_aal_emit(struct mtk_disp_aal *a, const struct mt6761_aal_write *w,
			  unsigned int count, struct cmdq_pkt *packet)
{
	size_t checkpoint = 0, instructions = 0;
	u32 last = 0;
	unsigned int i;
	int ret = 0;

	if (!a->users)
		return -EHOSTDOWN;
	if (a->faulted)
		return -EIO;
	if (!count || count > 26 || (a->pending_packet && a->pending_packet != packet))
		return -EBUSY;
	for (i = 0; i < count; i++) {
		instructions += w[i].mask == U32_MAX ? 1 : 2;
		last = max(last, w[i].offset);
	}
	if (packet) {
		if (!IS_REACHABLE(CONFIG_MTK_CMDQ) || !a->cmdq_valid)
			return -EOPNOTSUPP;
		if (!packet->va_base || packet->cmd_buf_size > packet->buf_size ||
		    packet->cmd_buf_size % CMDQ_INST_SIZE ||
		    instructions * CMDQ_INST_SIZE > packet->buf_size - packet->cmd_buf_size ||
		    a->cmdq_reg.size < last + 4 || a->cmdq_reg.offset % 4 ||
		    a->cmdq_reg.offset > 0xffff - last)
			return -ENOSPC;
		checkpoint = packet->cmd_buf_size;
	}
	for (i = 0; i < count; i++) {
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
		if (packet) {
			if (w[i].mask == U32_MAX)
				ret = cmdq_pkt_write(packet, a->cmdq_reg.subsys,
					a->cmdq_reg.offset + w[i].offset, w[i].value);
			else
				ret = cmdq_pkt_write_mask(packet, a->cmdq_reg.subsys,
					a->cmdq_reg.offset + w[i].offset, w[i].value, w[i].mask);
		} else
#endif
		if (w[i].mask == U32_MAX)
			writel(w[i].value, a->regs + w[i].offset);
		else
			writel((readl(a->regs + w[i].offset) & ~w[i].mask) |
				(w[i].value & w[i].mask), a->regs + w[i].offset);
		if (ret) {
			if (packet)
				packet->cmd_buf_size = checkpoint;
			return ret;
		}
	}
	return 0;
}

/* IRQ lock serializes INTEN/flags with the hard handler and process requests. */
static void mt6761_aal_interrupt_locked(struct mtk_disp_aal *a, bool enabled)
{
	if (!a->users)
		return;
	if (enabled && !READ_ONCE(a->force_relay))
		writel(2, a->regs + 8);
	else if (!enabled && READ_ONCE(a->dirty_retrieved))
		writel(0, a->regs + 8);
}

static void mt6761_aal_mark_dirty(struct mtk_disp_aal *a)
{
	unsigned long flags;

	spin_lock_irqsave(&a->irq_lock, flags);
	WRITE_ONCE(a->dirty_retrieved, false);
	a->event_requested = true;
	mt6761_aal_interrupt_locked(a, true);
	spin_unlock_irqrestore(&a->irq_lock, flags);
}

int mtk_aal_bind_ops_f21(struct device *dev, const struct mt6761_aal_ops *ops)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	unsigned long flags;
	int ret = 0;

	if (!a->data->mt6761 || !ops || !ops->color_hist || !ops->pwm_max ||
	    !ops->pwm_apply || !ops->legacy_backlight || !ops->refresh)
		return -EINVAL;
	mutex_lock(&a->lock);
	if (READ_ONCE(a->dying)) { ret = -ENODEV; goto out; }
	if (a->ops_bound) { ret = -EBUSY; goto out; }
	spin_lock_irqsave(&a->irq_lock, flags);
	a->ops = *ops;
	WRITE_ONCE(a->ops_bound, true);
	spin_unlock_irqrestore(&a->irq_lock, flags);
	if (a->users && !a->irq_enabled) {
		a->irq_enabled = true;
		enable_irq(a->irq);
	}
out:
	mutex_unlock(&a->lock);
	return ret;
}

void mtk_aal_unbind_ops_f21(struct device *dev)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	unsigned long flags;

	mutex_lock(&a->lock);
	if (a->irq_enabled) {
		disable_irq(a->irq);
		a->irq_enabled = false;
	}
	spin_lock_irqsave(&a->irq_lock, flags);
	spin_lock(&a->hist_lock);
	WRITE_ONCE(a->ops_bound, false);
	WRITE_ONCE(a->hist_available, false);
	a->hist_generation++;
	if (a->listener)
		a->listener->notify(a->listener->context, false);
	spin_unlock(&a->hist_lock);
	memset(&a->ops, 0, sizeof(a->ops));
	spin_unlock_irqrestore(&a->irq_lock, flags);
	mutex_unlock(&a->lock);
	wake_up_interruptible(&a->hist_wq);
}

static int mt6761_aal_clk_enable(struct mtk_disp_aal *a)
{
	unsigned int i;
	int ret = 0;

	mutex_lock(&a->lock);
	if (READ_ONCE(a->dying)) { ret = -ENODEV; goto out; }
	if (a->faulted && a->users) { ret = -EIO; goto out; }
	if (a->users) {
		if (a->users == UINT_MAX) { ret = -EOVERFLOW; goto out; }
		WRITE_ONCE(a->users, a->users + 1);
		goto out;
	}
	if (!try_module_get(THIS_MODULE)) { ret = -ENODEV; goto out; }
	ret = pm_runtime_resume_and_get(a->dev);
	if (ret < 0)
		goto put_module;
	ret = clk_prepare_enable(a->clk);
	if (ret) { pm_runtime_put(a->dev); goto put_module; }
	WRITE_ONCE(a->users, 1);
	writel(0, a->regs + 8);
	writel(readl(a->regs + 0xc) & ~3U, a->regs + 0xc);
	if (a->backup_valid)
		for (i = 0; i < a->backup_count; i++)
			writel(a->backup[i].value, a->regs + a->backup[i].offset);
	a->configured = false;
	a->running = false;
	a->faulted = false;
	if (a->ops_bound) {
		a->irq_enabled = true;
		enable_irq(a->irq);
	}
	goto out;
put_module:
	module_put(THIS_MODULE);
out:
	mutex_unlock(&a->lock);
	return ret;
}

int mtk_aal_clk_disable_f21(struct device *dev)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	unsigned int i, count = 0;
	int ret = 0;

	mutex_lock(&a->lock);
	if (!a->users) { ret = -EINVAL; goto out; }
	if (a->users > 1) { WRITE_ONCE(a->users, a->users - 1); goto out; }
	if (a->pending_packet || a->running || readl(a->regs) & 1) {
		ret = -EBUSY;
		goto out;
	}
	if (a->irq_enabled) {
		disable_irq(a->irq);
		a->irq_enabled = false;
	}
	writel(0, a->regs + 8);
	writel(readl(a->regs + 0xc) & ~3U, a->regs + 0xc);
	/* Preserve the fitted mapping+13 DRE registers. Retain the actually
	 * programmed init table too, so genpd loss cannot discard that request.
	 */
	a->backup[count++] = (struct mt6761_aal_write){ 0x3b0, U32_MAX,
		readl(a->regs + 0x3b0) };
	for (i = 0; i < 11; i++)
		a->backup[count++] = (struct mt6761_aal_write){ 0x358 + i * 4, U32_MAX,
			readl(a->regs + 0x358 + i * 4) };
	a->backup[count++] = (struct mt6761_aal_write){ 0x44c, U32_MAX,
		readl(a->regs + 0x44c) };
	a->backup[count++] = (struct mt6761_aal_write){ 0x450, U32_MAX,
		readl(a->regs + 0x450) };
	if (a->init_valid)
		for (i = 0; i < 11; i++)
			a->backup[count++] = (struct mt6761_aal_write){ 0x40c + i * 4, U32_MAX,
				readl(a->regs + 0x40c + i * 4) };
	a->backup_count = count;
	a->backup_valid = true;
	WRITE_ONCE(a->users, 0);
	a->configured = false;
	clk_disable_unprepare(a->clk);
	pm_runtime_put(dev);
	module_put(THIS_MODULE);
out:
	mutex_unlock(&a->lock);
	return ret;
}

int mtk_aal_config_f21(struct device *dev, const struct mt6761_aal_config *c,
			struct cmdq_pkt *packet)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	struct mt6761_aal_write w[4];
	unsigned int n = 0;
	int ret;

	if (!c || !c->width || !c->height || c->width > 8191 || c->height > 8191)
		return -EINVAL;
	w[n++] = (struct mt6761_aal_write){ 0x30, U32_MAX, c->width << 16 | c->height };
	w[n++] = (struct mt6761_aal_write){ 0x20, 1, c->force_relay ? 1 : 0 };
	/* This exact fitted init mask also clears relay under force_relay. */
	w[n++] = (struct mt6761_aal_write){ 0x20, 7, c->force_relay ? 0 : 6 };
	w[n++] = (struct mt6761_aal_write){ 0, 1, 1 };
	mutex_lock(&a->lock);
	ret = mt6761_aal_emit(a, w, n, packet);
	if (!ret) {
		if (packet) {
			a->pending_config = *c;
			a->pending_flags |= F21_AAL_CONFIG;
			a->pending_packet = packet;
		} else {
			a->config = *c;
			WRITE_ONCE(a->force_relay, c->force_relay);
			a->configured = a->running = true;
		}
	}
	mutex_unlock(&a->lock);
	return ret;
}

int mtk_aal_bypass_f21(struct device *dev, bool bypass, struct cmdq_pkt *packet)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	const struct mt6761_aal_write w = { 0x20, 1, bypass ? 1 : 0 };
	int ret;

	mutex_lock(&a->lock);
	ret = mt6761_aal_emit(a, &w, 1, packet);
	if (!ret && packet)
		a->pending_packet = packet;
	mutex_unlock(&a->lock);
	return ret;
}

int mtk_aal_partial_update_f21(struct device *dev, u32 width, u32 height,
			     struct cmdq_pkt *packet)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	const struct mt6761_aal_write w = { 0x30, U32_MAX, width << 16 | height };
	int ret;

	if (!width || !height || width > 8191 || height > 8191)
		return -EINVAL;
	mutex_lock(&a->lock);
	ret = mt6761_aal_emit(a, &w, 1, packet);
	if (!ret) {
		if (packet) {
			if (!(a->pending_flags & F21_AAL_CONFIG))
				a->pending_config = a->config;
			a->pending_config.width = width;
			a->pending_config.height = height;
			a->pending_flags |= F21_AAL_PARTIAL;
			a->pending_packet = packet;
		} else {
			a->config.width = width;
			a->config.height = height;
		}
	}
	mutex_unlock(&a->lock);
	return ret;
}

int mtk_aal_start_f21(struct device *dev)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&a->lock);
	if (!a->users) { ret = -EHOSTDOWN; goto out; }
	if (a->pending_packet) { ret = -EINPROGRESS; goto out; }
	if (!a->configured || a->faulted) { ret = -EIO; goto out; }
	writel(readl(a->regs) | 1, a->regs);
	a->running = true;
out:
	mutex_unlock(&a->lock);
	return ret;
}

int mtk_aal_stop_f21(struct device *dev)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&a->lock);
	if (!a->users) { ret = -EHOSTDOWN; goto out; }
	if (a->pending_packet) { ret = -EINPROGRESS; goto out; }
	writel(0, a->regs + 8);
	writel(readl(a->regs) & ~1U, a->regs);
	a->running = false;
out:
	mutex_unlock(&a->lock);
	return ret;
}

int mtk_aal_dirty_f21(struct device *dev)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&a->lock);
	ret = a->ops_bound ? 0 : -ENODEV;
	if (!ret)
		mt6761_aal_mark_dirty(a);
	mutex_unlock(&a->lock);
	return ret;
}

int mtk_aal_eventctl_f21(struct device *dev, bool enable)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	unsigned long flags;
	int ret = 0;

	mutex_lock(&a->lock);
	if (!a->ops_bound) { ret = -ENODEV; goto out; }
	spin_lock_irqsave(&a->irq_lock, flags);
	enable |= a->force_irq;
	a->event_requested = enable;
	mt6761_aal_interrupt_locked(a, enable);
	spin_unlock_irqrestore(&a->irq_lock, flags);
	if (enable)
		ret = a->ops.refresh(a->ops.context, MT6761_AAL_DELAYED_TRIGGER_33MS);
out:
	mutex_unlock(&a->lock);
	return ret;
}

int mtk_aal_init_regs_f21(struct device *dev, const struct mt6761_aal_init_regs *regs,
			   struct cmdq_pkt *packet)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	struct mt6761_aal_write w[12];
	int ret;

	if (!regs || (regs->dre_map_bypass != 0 && regs->dre_map_bypass != 1))
		return -EINVAL;
	mt6761_aal_init_program(regs, w);
	mutex_lock(&a->lock);
	ret = mt6761_aal_emit(a, w, ARRAY_SIZE(w), packet);
	if (!ret) {
		if (packet) {
			a->pending_init = *regs;
			a->pending_flags |= F21_AAL_INIT;
			a->pending_packet = packet;
		} else {
			a->init = *regs;
			WRITE_ONCE(a->init_valid, true);
		}
	}
	mutex_unlock(&a->lock);
	return ret;
}

int mtk_aal_set_param_f21(struct device *dev, const struct mt6761_aal_param *param,
			   struct cmdq_pkt *packet)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	struct mt6761_aal_write w[13];
	struct mt6761_aal_param p;
	size_t checkpoint = packet ? packet->cmd_buf_size : 0;
	s32 level;
	int ret, legacy, refresh;

	if (!param)
		return -EINVAL;
	p = *param;
	if (!p.FinalBacklight)
		p.cabc_fltgain_force = 0;
	mt6761_aal_dre_program(&p, w);
	mutex_lock(&a->lock);
	if (!a->ops_bound) { ret = -ENODEV; goto out; }
	ret = mt6761_aal_emit(a, w, ARRAY_SIZE(w), packet);
	if (ret)
		goto out;
	level = a->last_notified == 0 ? 0 : p.FinalBacklight;
	ret = a->ops.pwm_apply(a->ops.context, level, packet);
	/* The fitted source always invokes the legacy BLS-PWM route afterward. */
	legacy = a->ops.legacy_backlight(a->ops.context, level);
	refresh = a->ops.refresh(a->ops.context, p.refreshLatency == 33 ?
		MT6761_AAL_DELAYED_TRIGGER_33MS : MT6761_AAL_TRIGGER);
	if (!ret)
		ret = legacy ? legacy : refresh;
	if (ret) {
		if (packet)
			packet->cmd_buf_size = checkpoint;
		goto out;
	}
	if (packet) {
		a->pending_param = p;
		a->pending_flags |= F21_AAL_PARAM;
		a->pending_packet = packet;
	} else {
		a->param = p;
		WRITE_ONCE(a->allow_partial, p.allowPartial);
	}
out:
	mutex_unlock(&a->lock);
	return ret;
}

int mtk_aal_packet_complete_f21(struct device *dev, struct cmdq_pkt *packet, int status)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&a->lock);
	if (!packet || packet != a->pending_packet) { ret = -ENOENT; goto out; }
	a->pending_packet = NULL;
	if (status) {
		writel(0, a->regs + 8);
		writel(readl(a->regs) & ~1U, a->regs);
		a->running = a->configured = false;
		a->faulted = true;
		ret = status < 0 ? status : -EIO;
		goto clear;
	}
	if (a->pending_flags & F21_AAL_CONFIG) {
		a->config = a->pending_config;
		WRITE_ONCE(a->force_relay, a->config.force_relay);
		a->configured = a->running = true;
	}
	if (a->pending_flags & F21_AAL_PARTIAL) {
		a->config.width = a->pending_config.width;
		a->config.height = a->pending_config.height;
	}
	if (a->pending_flags & F21_AAL_INIT) {
		a->init = a->pending_init;
		WRITE_ONCE(a->init_valid, true);
	}
	if (a->pending_flags & F21_AAL_PARAM) {
		a->param = a->pending_param;
		WRITE_ONCE(a->allow_partial, a->param.allowPartial);
	}
clear:
	a->pending_flags = 0;
out:
	mutex_unlock(&a->lock);
	return ret;
}

int mtk_aal_notify_backlight_f21(struct device *dev, s32 level)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	unsigned long flags;
	s32 maximum;
	int ret, next;

	mutex_lock(&a->lock);
	if (!a->ops_bound) { ret = -ENODEV; goto out; }
	ret = a->ops.pwm_max(a->ops.context, &maximum);
	if (ret)
		goto out;
	if (level > maximum)
		level = maximum;
	a->last_notified = level;
	if (!level || !a->init_valid || a->force_relay)
		ret = a->ops.legacy_backlight(a->ops.context, level);
	spin_lock_irqsave(&a->hist_lock, flags);
	a->hist.backlight = level;
	if (!level)
		a->hist.serviceFlags |= MT6761_AAL_FORCE_UPDATE;
	a->hist_generation++;
	spin_unlock_irqrestore(&a->hist_lock, flags);
	if (a->init_valid) {
		spin_lock_irqsave(&a->irq_lock, flags);
		a->force_irq = true;
		mt6761_aal_interrupt_locked(a, true);
		spin_unlock_irqrestore(&a->irq_lock, flags);
		next = a->ops.refresh(a->ops.context, MT6761_AAL_TRIGGER);
		if (!ret)
			ret = next;
	}
out:
	mutex_unlock(&a->lock);
	return ret;
}

int mtk_aal_request_partial_f21(struct device *dev, s32 partial)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	unsigned long flags;

	/* Stock updates only the metadata; this operation does not refresh. */
	spin_lock_irqsave(&a->hist_lock, flags);
	a->hist.requestPartial = partial;
	a->hist_generation++;
	spin_unlock_irqrestore(&a->hist_lock, flags);
	return 0;
}

int mtk_aal_allow_partial_f21(struct device *dev)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);

	return READ_ONCE(a->allow_partial);
}

int mtk_aal_set_panel_f21(struct device *dev, u32 panel_type)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&a->hist_lock, flags);
	a->panel_type = panel_type;
	a->hist_generation++;
	spin_unlock_irqrestore(&a->hist_lock, flags);
	return 0;
}

static int mt6761_aal_command(struct mtk_disp_aal *a, unsigned int kind, s32 value)
{
	unsigned long flags;
	u32 command;
	int ret;

	mutex_lock(&a->lock);
	if (!a->ops_bound) { ret = -ENODEV; goto out; }
	spin_lock_irqsave(&a->hist_lock, flags);
	a->command_id[kind] = (a->command_id[kind] + 1) % 64;
	command = a->command_id[kind] << 16 | (u32)value;
	a->command[kind] = command;
	a->hist_generation++;
	spin_unlock_irqrestore(&a->hist_lock, flags);
	spin_lock_irqsave(&a->irq_lock, flags);
	mt6761_aal_interrupt_locked(a, true);
	spin_unlock_irqrestore(&a->irq_lock, flags);
	ret = a->ops.refresh(a->ops.context, MT6761_AAL_TRIGGER);
out:
	mutex_unlock(&a->lock);
	return ret;
}

int mtk_aal_set_ess_level_f21(struct device *dev, s32 level)
{
	return mt6761_aal_command(dev_get_drvdata(dev), 0, level);
}
int mtk_aal_set_ess_enable_f21(struct device *dev, s32 enable)
{
	return mt6761_aal_command(dev_get_drvdata(dev), 1, enable);
}
int mtk_aal_set_dre_enable_f21(struct device *dev, s32 enable)
{
	return mt6761_aal_command(dev_get_drvdata(dev), 2, enable);
}

int mtk_aal_listen_f21(struct device *dev, const struct mt6761_aal_listener *listener)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	unsigned long flags;
	int ret = 0;

	if (!a || !a->data || !a->data->mt6761)
		return -ENODEV;
	if (!listener || !listener->notify)
		return -EINVAL;
	spin_lock_irqsave(&a->hist_lock, flags);
	if (READ_ONCE(a->dying))
		ret = -ENODEV;
	else if (a->listener)
		ret = -EBUSY;
	else
		a->listener = listener;
	spin_unlock_irqrestore(&a->hist_lock, flags);
	return ret;
}

/* Synchronize with any IRQ or power transition still using the owner. */
void mtk_aal_unlisten_f21(struct device *dev, const struct mt6761_aal_listener *listener)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&a->hist_lock, flags);
	if (a->listener == listener)
		a->listener = NULL;
	spin_unlock_irqrestore(&a->hist_lock, flags);
}

int mtk_aal_hist_try_f21(struct device *dev, struct mt6761_aal_hist *hist, u64 *generation)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&a->hist_lock, flags);
	if (!READ_ONCE(a->ops_bound) || READ_ONCE(a->dying)) {
		spin_unlock_irqrestore(&a->hist_lock, flags);
		return -ENODEV;
	}
	if (!a->hist_available) {
		spin_unlock_irqrestore(&a->hist_lock, flags);
		return -EAGAIN;
	}
	*hist = a->hist;
	*generation = a->hist_generation;
	/* Original copy snapshots first, then stages command metadata for the
	 * next returned histogram. Preserve that one-snapshot ABI ordering.
	 */
	a->hist.panel_type = a->panel_type;
	a->hist.essStrengthIndex = a->command[0];
	a->hist.ess_enable = a->command[1];
	a->hist.dre_enable = a->command[2];
	spin_unlock_irqrestore(&a->hist_lock, flags);
	return 0;
}

void mtk_aal_hist_ack_f21(struct device *dev, u64 generation)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	unsigned long flags;

	/* Serialize the generation check and forced-IRQ clear with notifications.
	 * No caller holds hist_lock while waiting for irq_lock.
	 */
	spin_lock_irqsave(&a->irq_lock, flags);
	spin_lock(&a->hist_lock);
	if (a->hist_generation == generation) {
		a->hist.serviceFlags = 0;
		WRITE_ONCE(a->hist_available, false);
		a->force_irq = false;
	}
	spin_unlock(&a->hist_lock);
	spin_unlock_irqrestore(&a->irq_lock, flags);
}

long mtk_aal_ioctl_f21(struct device *dev, unsigned int command, void __user *argument,
			struct cmdq_pkt *packet)
{
	struct mtk_disp_aal *a = dev_get_drvdata(dev);
	struct mt6761_aal_init_regs init;
	struct mt6761_aal_param param;
	struct mt6761_aal_hist hist;
	u64 generation;
	s32 value;
	int ret;

	if (!a->data->mt6761 || READ_ONCE(a->dying))
		return -ENODEV;
	switch (command) {
	case MT6761_AAL_EVENTCTL:
		if (copy_from_user(&value, argument, sizeof(value)))
			return -EFAULT;
		return mtk_aal_eventctl_f21(dev, !!value);
	case MT6761_AAL_INIT_REG:
		if (copy_from_user(&init, argument, sizeof(init)))
			return -EFAULT;
		return mtk_aal_init_regs_f21(dev, &init, packet);
	case MT6761_AAL_SET_PARAM:
		if (copy_from_user(&param, argument, sizeof(param)))
			return -EFAULT;
		return mtk_aal_set_param_f21(dev, &param, packet);
	case MT6761_AAL_GET_HIST:
		ret = wait_event_interruptible(a->hist_wq, READ_ONCE(a->hist_available) ||
					       !READ_ONCE(a->ops_bound) || READ_ONCE(a->dying));
		if (ret)
			return ret;
		ret = mtk_aal_hist_try_f21(dev, &hist, &generation);
		if (ret)
			return ret;
		if (copy_to_user(argument, &hist, sizeof(hist)))
			return -EFAULT;
		/* Failed copies retain the complete sample for a genuine retry. */
		mtk_aal_hist_ack_f21(dev, generation);
		return 0;
	case MT6761_AAL_SMART_BACKLIGHT:
		if (copy_from_user(&value, argument, sizeof(value)))
			return -EFAULT;
		return mtk_aal_set_ess_level_f21(dev, value);
	default:
		return -ENOTTY;
	}
}

static irqreturn_t mt6761_aal_irq(int irq, void *data)
{
	struct mtk_disp_aal *a = data;
	unsigned long flags;
	u32 status, color, maximum[MT6761_AAL_HIST_BINS];
	unsigned int i;
	bool success = false;
	int ret;

	if (!READ_ONCE(a->users))
		return IRQ_NONE;
	status = readl(a->regs + 0xc);
	if (!(status & 2))
		return IRQ_NONE;
	writel(status & ~3U, a->regs + 0xc);
	WRITE_ONCE(a->dirty_retrieved, true);
	if (!READ_ONCE(a->force_relay) && spin_trylock_irqsave(&a->hist_lock, flags)) {
		/* Parent holds COLOR accessibility and device lifetime across IRQ. */
		for (i = 0; i < MT6761_AAL_HIST_BINS; i++)
			maximum[i] = readl(a->regs + 0x224 + i * 4);
		ret = a->ops_bound ? a->ops.color_hist(a->ops.context, &color) : -ENODEV;
		if (!ret) {
			memcpy(a->hist.maxHist, maximum, sizeof(maximum));
			a->hist.colorHist = color;
			a->hist_generation++;
			WRITE_ONCE(a->hist_available, true);
			if (a->listener)
				a->listener->notify(a->listener->context, true);
			success = true;
		}
		spin_unlock_irqrestore(&a->hist_lock, flags);
	}
	if (success)
		wake_up_interruptible(&a->hist_wq);
	if (!READ_ONCE(a->init_valid) || READ_ONCE(a->force_relay)) {
		spin_lock_irqsave(&a->irq_lock, flags);
		mt6761_aal_interrupt_locked(a, false);
		spin_unlock_irqrestore(&a->irq_lock, flags);
	}
	return IRQ_HANDLED;
}
#endif
