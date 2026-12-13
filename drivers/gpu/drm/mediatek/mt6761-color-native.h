/* SPDX-License-Identifier: GPL-2.0-only */
/* Native MT6761 lifecycle; IRQ registration is disabled in selected stock BSP. */
static int mt6761_color_enable(struct mtk_disp_color *c)
{
	unsigned long flags;
	int ret = 0;
	mutex_lock(&c->lock);
	if (c->users) {
		if (c->users == UINT_MAX) ret = -EOVERFLOW;
		else c->users++;
		goto out;
	}
	if (!try_module_get(THIS_MODULE)) { ret = -ENODEV; goto out; }
	ret = pm_runtime_resume_and_get(c->dev);
	if (ret < 0) goto module;
	ret = clk_prepare_enable(c->clk);
	if (ret) goto pm;
	c->users = 1;
	/* Handoff is observed only after power ownership. No probe MMIO/reset. */
	c->running = !!(readl(c->regs + 0xc00) & 1);
	spin_lock_irqsave(&c->irq_lock, flags);
	c->irq_access = true;
	spin_unlock_irqrestore(&c->irq_lock, flags);
	goto out;
pm:
	pm_runtime_put(c->dev);
module:
	module_put(THIS_MODULE);
out:
	mutex_unlock(&c->lock);
	return ret;
}

int mt6761_color_clk_disable(struct device *dev)
{
	struct mtk_disp_color *c = dev_get_drvdata(dev);
	unsigned long flags;
	int ret = 0;
	if (!c->data->mt6761) return -EINVAL;
	mutex_lock(&c->lock);
	if (!c->users) { ret = -EINVAL; goto out; }
	if (c->users > 1) { c->users--; goto out; }
	if (c->pending_packet || c->running || c->faulted ||
	    (readl(c->regs + 0xc00) & 1)) { ret = -EBUSY; goto out; }
	/* Close the IRQ reader gate and wait for its short MMIO section before
	 * dropping clocks. CCF/PM calls happen outside the IRQ spinlock.
	 */
	spin_lock_irqsave(&c->irq_lock, flags);
	c->irq_access = false;
	spin_unlock_irqrestore(&c->irq_lock, flags);
	c->users = 0;
	c->configured = false;
	clk_disable_unprepare(c->clk);
	pm_runtime_put(dev);
	module_put(THIS_MODULE);
out:
	mutex_unlock(&c->lock);
	return ret;
}

static int mt6761_color_emit(struct mtk_disp_color *c,
		const struct mt6761_color_program *p, struct cmdq_pkt *packet)
{
	size_t instructions = 0, checkpoint = 0;
	u32 last = 0;
	unsigned int i;
	int ret = 0;
	for (i = 0; i < p->count; i++) {
		instructions += p->writes[i].mask == U32_MAX ? 1 : 2;
		last = max(last, p->writes[i].offset);
	}
	if (packet) {
		if (!IS_REACHABLE(CONFIG_MTK_CMDQ) || !c->cmdq_valid)
			return -EOPNOTSUPP;
		if (!packet->va_base || packet->cmd_buf_size > packet->buf_size ||
		    packet->cmd_buf_size % CMDQ_INST_SIZE ||
		    instructions * CMDQ_INST_SIZE > packet->buf_size - packet->cmd_buf_size ||
		    c->cmdq_reg.size < last + 4 || c->cmdq_reg.offset % 4 ||
		    c->cmdq_reg.offset > 0xffff - last)
			return -ENOSPC;
		checkpoint = packet->cmd_buf_size;
	}
	for (i = 0; i < p->count; i++) {
		const struct mt6761_color_write *w = &p->writes[i];
		if (packet) {
			if (w->mask == U32_MAX)
				ret = cmdq_pkt_write(packet, c->cmdq_reg.subsys,
					c->cmdq_reg.offset + w->offset, w->value);
			else
				ret = cmdq_pkt_write_mask(packet, c->cmdq_reg.subsys,
					c->cmdq_reg.offset + w->offset, w->value, w->mask);
		} else {
			writel((readl(c->regs + w->offset) & ~w->mask) | w->value,
				c->regs + w->offset);
		}
		if (ret) {
			packet->cmd_buf_size = checkpoint;
			return ret;
		}
	}
	return 0;
}

struct mt6761_color_change {
	u32 width, height, tuning_window;
	const struct DISP_PQ_PARAM *param;
	const struct DISPLAY_PQ_T *table;
	const struct DISPLAY_COLOR_REG *cached;
	const struct DISP_PQ_WIN_PARAM *window;
	bool bypass, change_tuning_window;
};

static int mt6761_color_apply(struct device *dev, enum mt6761_color_operation op,
		const struct mt6761_color_change *change, struct cmdq_pkt *packet)
{
	struct mtk_disp_color *c = dev_get_drvdata(dev);
	struct mt6761_color_state *s = NULL;
	struct mt6761_color_program *p = NULL;
	int ret = 0;
	if (!c->data->mt6761) return -EINVAL;
	mutex_lock(&c->lock);
	if (!c->users) { ret = -EHOSTDOWN; goto out; }
	if (c->faulted) { ret = -EIO; goto out; }
	if (c->pending_packet || (!packet && c->running)) { ret = -EBUSY; goto out; }
	if (op != MT6761_COLOR_SIZE && !c->configured) { ret = -EINVAL; goto out; }
	if (op == MT6761_COLOR_START && c->running) { ret = -EBUSY; goto out; }
	s = kmemdup(c->state, sizeof(*s), GFP_KERNEL);
	p = kmalloc(sizeof(*p), GFP_KERNEL);
	if (!s || !p) { ret = -ENOMEM; goto out; }
	if (change) {
		switch (op) {
		case MT6761_COLOR_SIZE:
			s->width = change->width; s->height = change->height;
			break;
		case MT6761_COLOR_PQ:
			if (change->param) s->param[0] = *change->param;
			if (change->table) s->table = *change->table;
			if (!change->change_tuning_window) {
				s->cached_valid = !!change->cached;
				if (change->cached) s->cached = *change->cached;
			} else {
				s->color_window = change->tuning_window;
			}
			break;
		case MT6761_COLOR_RELAY:
		case MT6761_COLOR_PQ_BYPASS:
			s->bypass[0] = change->bypass;
			break;
		case MT6761_COLOR_WINDOW:
			if (!change->window) { ret = -EINVAL; goto out; }
			s->split = *change->window;
			break;
		default:
			ret = -EINVAL; goto out;
		}
	}
	ret = mt6761_color_build(s, p, op);
	if (ret) goto out;
	ret = mt6761_color_emit(c, p, packet);
	if (ret) goto out;
	if (packet) {
		c->pending_packet = packet;
		c->pending_state = s;
		c->pending_op = op;
		s = NULL;
	} else {
		*c->state = *s;
		if (op == MT6761_COLOR_SIZE) c->configured = true;
		if (op == MT6761_COLOR_START || op == MT6761_COLOR_PQ ||
		    op == MT6761_COLOR_RELAY) c->running = true;
	}
out:
	kfree(s);
	kfree(p);
	mutex_unlock(&c->lock);
	return ret;
}

int mt6761_color_config(struct device *dev, u32 w, u32 h, struct cmdq_pkt *packet)
{
	const struct mt6761_color_change change = { .width = w, .height = h };
	return mt6761_color_apply(dev, MT6761_COLOR_SIZE, &change, packet);
}
int mt6761_color_start(struct device *dev, struct cmdq_pkt *packet)
{
	return mt6761_color_apply(dev, MT6761_COLOR_START, NULL, packet);
}
int mt6761_color_pq(struct device *dev, const struct DISP_PQ_PARAM *param,
	const struct DISPLAY_PQ_T *table, const struct DISPLAY_COLOR_REG *cached,
	struct cmdq_pkt *packet)
{
	const struct mt6761_color_change change = { .param = param, .table = table, .cached = cached };
	return mt6761_color_apply(dev, MT6761_COLOR_PQ, &change, packet);
}
int mt6761_color_window(struct device *dev, const struct DISP_PQ_WIN_PARAM *window,
	struct cmdq_pkt *packet)
{
	const struct mt6761_color_change change = { .window = window };
	return mt6761_color_apply(dev, MT6761_COLOR_WINDOW, &change, packet);
}
int mt6761_color_relay(struct device *dev, bool bypass, bool pq_only, struct cmdq_pkt *packet)
{
	const struct mt6761_color_change change = { .bypass = bypass };
	return mt6761_color_apply(dev, pq_only ? MT6761_COLOR_PQ_BYPASS : MT6761_COLOR_RELAY,
		&change, packet);
}
int mt6761_color_tuning_window(struct device *dev, u32 window, struct cmdq_pkt *packet)
{
	const struct mt6761_color_change change = { .tuning_window = window, .change_tuning_window = true };
	return mt6761_color_apply(dev, MT6761_COLOR_PQ, &change, packet);
}

int mt6761_color_packet_complete(struct device *dev, struct cmdq_pkt *packet, int status)
{
	struct mtk_disp_color *c = dev_get_drvdata(dev);
	int ret = 0;
	if (!c->data->mt6761 || !packet) return -EINVAL;
	mutex_lock(&c->lock);
	if (packet != c->pending_packet) { ret = -ENOENT; goto out; }
	/* Caller guarantees packet executed or was halted and fenced first. */
	c->pending_packet = NULL;
	if (status) {
		c->faulted = true;
		c->configured = false;
		c->running |= !!(readl(c->regs + 0xc00) & 1);
		ret = status < 0 ? status : -EIO;
	} else if (c->pending_state) {
		*c->state = *c->pending_state;
		if (c->pending_op == MT6761_COLOR_SIZE) c->configured = true;
		if (c->pending_op == MT6761_COLOR_START || c->pending_op == MT6761_COLOR_PQ ||
		    c->pending_op == MT6761_COLOR_RELAY) c->running = true;
	}
	kfree(c->pending_state);
	c->pending_state = NULL;
out:
	mutex_unlock(&c->lock);
	return ret;
}

int mt6761_color_stop(struct device *dev, bool upstream_drained)
{
	struct mtk_disp_color *c = dev_get_drvdata(dev);
	u32 start;
	int ret = 0;
	if (!c->data->mt6761) return -EINVAL;
	mutex_lock(&c->lock);
	if (!c->users) { ret = -EHOSTDOWN; goto out; }
	if (!upstream_drained || c->pending_packet) { ret = -EBUSY; goto out; }
	/* START bit0 is the documented start field. No claim of an internal idle
	 * indicator: the caller has already drained upstream. Preserve relay bit1.
	 */
	start = readl(c->regs + 0xc00);
	writel(start & ~1U, c->regs + 0xc00);
	if (readl(c->regs + 0xc00) & 1) { c->faulted = true; ret = -EIO; goto out; }
	writel(readl(c->regs + 0xc04) & ~7U, c->regs + 0xc04);
	c->running = false;
	c->faulted = false;
out:
	mutex_unlock(&c->lock);
	return ret;
}
int mt6761_color_status(struct device *dev, u32 *status)
{
	struct mtk_disp_color *c = dev_get_drvdata(dev);
	int ret = 0;
	if (!c->data->mt6761 || !status) return -EINVAL;
	mutex_lock(&c->lock);
	if (!c->users) ret = -EHOSTDOWN;
	else *status = readl(c->regs + 0xc08);
	mutex_unlock(&c->lock);
	return ret;
}


int mt6761_color_get_pq(struct device *dev, struct DISP_PQ_PARAM *param,
 struct DISPLAY_PQ_T *table, struct DISPLAY_COLOR_REG *cached, bool *cached_valid)
{
 struct mtk_disp_color *c = dev_get_drvdata(dev);
 int ret = 0;
 if (!c->data->mt6761 || (!param && !table && !cached && !cached_valid)) return -EINVAL;
 mutex_lock(&c->lock);
 if (c->pending_packet) { ret = -EINPROGRESS; goto out; }
 if (param) *param = c->state->param[0];
 if (table) *table = c->state->table;
 if (cached) *cached = c->state->cached;
 if (cached_valid) *cached_valid = c->state->cached_valid;
out:
 mutex_unlock(&c->lock);
 return ret;
}
int mt6761_color_get_window(struct device *dev, struct DISP_PQ_WIN_PARAM *window, u32 *tuning_window)
{
 struct mtk_disp_color *c = dev_get_drvdata(dev);
 int ret = 0;
 if (!c->data->mt6761 || (!window && !tuning_window)) return -EINVAL;
 mutex_lock(&c->lock);
 if (c->pending_packet) ret = -EINPROGRESS;
 else {
  if (window) *window = c->state->split;
  if (tuning_window) *tuning_window = c->state->color_window;
 }
 mutex_unlock(&c->lock);
 return ret;
}


int mt6761_color_window_result(struct device *dev, u32 *result)
{
 struct mtk_disp_color *c = dev_get_drvdata(dev);
 int ret = 0;
 if (!c->data->mt6761 || !result) return -EINVAL;
 mutex_lock(&c->lock);
 if (!c->users) ret = -EHOSTDOWN;
 else *result = readl(c->regs + 0x74c);
 mutex_unlock(&c->lock);
 return ret;
}
int mt6761_color_capture(struct device *dev, struct cmdq_pkt *packet,
 bool after_stream_eof)
{
 struct mtk_disp_color *c = dev_get_drvdata(dev);
 size_t checkpoint;
 int ret = 0;
 if (!c->data->mt6761 || !packet || !after_stream_eof) return -EINVAL;
 mutex_lock(&c->lock);
 if (!c->users) { ret = -EHOSTDOWN; goto out; }
 if (c->faulted) { ret = -EIO; goto out; }
 if (c->pending_packet && c->pending_packet != packet) { ret = -EBUSY; goto out; }
 if (!IS_REACHABLE(CONFIG_MTK_CMDQ) || !c->cmdq_valid) { ret = -EOPNOTSUPP; goto out; }
 if (c->cmdq_reg.subsys > 31 || c->cmdq_reg.offset % 4 ||
     c->cmdq_reg.size < 0x750 || c->cmdq_reg.offset > 0xffff - 0x74c) {
  ret = -ERANGE; goto out;
 }
 if (!packet->va_base || packet->cmd_buf_size > packet->buf_size ||
     packet->cmd_buf_size % CMDQ_INST_SIZE ||
     packet->buf_size - packet->cmd_buf_size < CMDQ_INST_SIZE) {
  ret = -ENOSPC; goto out;
 }
 checkpoint = packet->cmd_buf_size;
 /* Offset bit1 stays clear: direct subsystem READ_S, exactly like stock.
  * Do not substitute the newer absolute-address/SPR form (low bit1 set).
  */
 ret = cmdq_pkt_read_s(packet, c->cmdq_reg.subsys, c->cmdq_reg.offset + 0x74c, 0x24);
 if (ret) packet->cmd_buf_size = checkpoint;
 else c->pending_packet = packet;
out:
 mutex_unlock(&c->lock);
 return ret;
}


int mt6761_color_stage(struct device *dev, const struct mt6761_color_settings *settings)
{
 struct mtk_disp_color *c = dev_get_drvdata(dev);
 struct mt6761_color_state *s = NULL;
 struct mt6761_color_program *p = NULL;
 int ret = 0;
 if (!c->data->mt6761 || !settings) return -EINVAL;
 mutex_lock(&c->lock);
 if (c->users || c->pending_packet || c->running || c->faulted) { ret = -EBUSY; goto out; }
 s = kmemdup(c->state, sizeof(*s), GFP_KERNEL);
 p = kmalloc(sizeof(*p), GFP_KERNEL);
 if (!s || !p) { ret = -ENOMEM; goto out; }
 if (settings->param) s->param[0] = *settings->param;
 if (settings->table) s->table = *settings->table;
 if (settings->replace_cached) {
  s->cached_valid = !!settings->cached;
  if (settings->cached) s->cached = *settings->cached;
 }
 if (settings->split) s->split = *settings->split;
 if (settings->replace_tuning_window) s->color_window = settings->tuning_window;
 if (settings->replace_bypass) s->bypass[0] = settings->bypass;
 ret = mt6761_color_param_valid(&s->param[0]);
 if (!ret) ret = mt6761_color_fields_valid(s);
 if (!ret) ret = mt6761_color_build(s, p, MT6761_COLOR_WINDOW);
 if (!ret) *c->state = *s;
 /* Generated validation program is deliberately not submitted to hardware. */
out:
 kfree(s);
 kfree(p);
 mutex_unlock(&c->lock);
 return ret;
}


int mtk_color_hist_read_irq_f21(struct device *dev, u32 *result)
{
 struct mtk_disp_color *c = dev_get_drvdata(dev);
 unsigned long flags;
 int ret = 0;
 if (!c->data->mt6761 || !result) return -EINVAL;
 spin_lock_irqsave(&c->irq_lock, flags);
 if (!c->irq_access) ret = -EHOSTDOWN;
 else *result = readl(c->regs + 0x74c);
 spin_unlock_irqrestore(&c->irq_lock, flags);
 return ret;
}
