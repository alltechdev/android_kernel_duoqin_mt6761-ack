/* SPDX-License-Identifier: GPL-2.0-only */
/* MT6761 adaptation of MediaTek ddp_rdma_ex.c (c) 2019 MediaTek Inc. */
#ifndef MT6761_RDMA_NATIVE_H
#define MT6761_RDMA_NATIVE_H

#define F21_RDMA_WRITES (11 + MT6761_RDMA_GOLDEN_REGS)
#define F21_RDMA_BUSY BIT(12)
#define F21_RDMA_RESET BIT(4)
#define F21_RDMA_RESET_STATE GENMASK(10, 8)
#define F21_RDMA_RESET_IDLE BIT(8)
#define F21_RDMA_IRQ_MASK GENMASK(6, 0)

struct mt6761_rdma_write { u32 offset, mask, value; };

static int mt6761_rdma_format(u32 format, u32 *value, u32 *bytes, bool *yuv)
{
	*yuv = false;
	switch (format) {
	case DRM_FORMAT_RGB565: *value = 0; *bytes = 2; break;
	case DRM_FORMAT_BGR565: *value = BIT(8); *bytes = 2; break;
	case DRM_FORMAT_RGB888: *value = 1 << 4; *bytes = 3; break;
	case DRM_FORMAT_BGR888: *value = 1 << 4 | BIT(8); *bytes = 3; break;
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888: *value = 2 << 4; *bytes = 4; break;
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888: *value = 2 << 4 | BIT(8); *bytes = 4; break;
	case DRM_FORMAT_RGBX8888:
	case DRM_FORMAT_RGBA8888: *value = 3 << 4; *bytes = 4; break;
	case DRM_FORMAT_BGRX8888:
	case DRM_FORMAT_BGRA8888: *value = 3 << 4 | BIT(8); *bytes = 4; break;
	case DRM_FORMAT_UYVY: *value = 4 << 4; *bytes = 2; *yuv = true; break;
	case DRM_FORMAT_VYUY: *value = 4 << 4 | BIT(8); *bytes = 2; *yuv = true; break;
	case DRM_FORMAT_YUYV: *value = 5 << 4; *bytes = 2; *yuv = true; break;
	case DRM_FORMAT_YVYU: *value = 5 << 4 | BIT(8); *bytes = 2; *yuv = true; break;
	default: return -EINVAL;
	}
	return 0;
}

static int mt6761_rdma_prepare(const struct mt6761_rdma_config *c,
			      struct mt6761_rdma_write *out)
{
	struct mt6761_rdma_pair golden[MT6761_RDMA_GOLDEN_REGS];
	u32 format, bytes, matrix = 0;
	bool yuv;
	u64 end;
	unsigned int i;
	int ret;

	if (!c || !out || !c->width || !c->height || c->width > 4095 ||
	    c->height > 4095 || c->left > 4095 || c->right > 4095 ||
	    c->top > 4095 || c->bottom > 4095 ||
	    c->left + c->width + c->right > 4095 ||
	    c->top + c->height + c->bottom > 4095 ||
	    c->golden.rdma_width != c->width || c->golden.rdma_height != c->height ||
	    c->yuv_range > 2)
		return -EINVAL;
	/* An opaque secure handle is not a normal DMA address. */
	if (c->secure)
		return -EOPNOTSUPP;
	ret = mt6761_rdma_format(c->format, &format, &bytes, &yuv);
	if (ret)
		return ret;
	if (!c->memory) {
		if (c->format != DRM_FORMAT_RGB888 || c->address || c->pitch ||
		    c->left || c->right || c->top || c->bottom)
			return -EINVAL;
		format = 0;
	} else {
		if (!c->pitch || c->pitch > 65535 || c->width * bytes > c->pitch ||
		    (yuv && (c->width & 1)))
			return -EINVAL;
		end = c->address + (u64)(c->height - 1) * c->pitch + c->width * bytes - 1;
		if (c->address > U32_MAX || end > U32_MAX)
			return -EOVERFLOW;
	}
	if (yuv)
		matrix = c->yuv_range == 0 ? 4 : c->yuv_range == 1 ? 6 : 7;
	ret = mt6761_rdma_golden(&c->golden, golden);
	if (ret)
		return ret;
	out[0] = (struct mt6761_rdma_write){ 0x14, BIT(17), yuv ? BIT(17) : 0 };
	out[1] = (struct mt6761_rdma_write){ 0x14, GENMASK(23, 20), matrix << 20 };
	out[2] = (struct mt6761_rdma_write){ 0x10, BIT(1), c->memory ? BIT(1) : 0 };
	out[3] = (struct mt6761_rdma_write){ 0x24, GENMASK(7, 4), format & GENMASK(7, 4) };
	out[4] = (struct mt6761_rdma_write){ 0x24, BIT(8), format & BIT(8) };
	out[5] = (struct mt6761_rdma_write){ 0xf00, U32_MAX, c->address };
	out[6] = (struct mt6761_rdma_write){ 0x2c, U32_MAX, c->pitch };
	out[7] = (struct mt6761_rdma_write){ 0x14, GENMASK(12, 0), c->width };
	out[8] = (struct mt6761_rdma_write){ 0x18, GENMASK(19, 0), c->height };
	out[9] = (struct mt6761_rdma_write){ 0xa0, U32_MAX, c->left | c->right << 16 };
	out[10] = (struct mt6761_rdma_write){ 0xa4, U32_MAX, c->top | c->bottom << 16 };
	for (i = 0; i < MT6761_RDMA_GOLDEN_REGS; i++)
		out[11 + i] = (struct mt6761_rdma_write){ golden[i].offset, U32_MAX,
			golden[i].value };
	return 0;
}

int mtk_rdma_check_f21(const struct mt6761_rdma_config *config)
{
	struct mt6761_rdma_write writes[F21_RDMA_WRITES];

	return mt6761_rdma_prepare(config, writes);
}

/* Caller owns the device mutex and a real clock/PM vote. */
static int mt6761_rdma_reset_locked(struct mtk_disp_rdma *r)
{
	u32 val;
	int ret, second;

	writel(readl(r->regs + 0x10) | F21_RDMA_RESET, r->regs + 0x10);
	ret = readl_poll_timeout(r->regs + 0x10, val,
		(val & F21_RDMA_RESET_STATE) != F21_RDMA_RESET_IDLE, 10, 100010);
	/* Stock deasserts even after stage1 timeout. Preserve the first error. */
	writel(readl(r->regs + 0x10) & ~F21_RDMA_RESET, r->regs + 0x10);
	second = readl_poll_timeout(r->regs + 0x10, val,
		(val & F21_RDMA_RESET_STATE) == F21_RDMA_RESET_IDLE, 10, 100010);
	if (ret || second)
		return ret ? ret : second;
	return readl_poll_timeout(r->regs + 0x10, val, !(val & F21_RDMA_BUSY), 10, 100010);
}

static int mt6761_rdma_stop_locked(struct mtk_disp_rdma *r)
{
	u32 val;
	int ret;

	writel(readl(r->regs + 0x10) & ~BIT(0), r->regs + 0x10);
	writel(0, r->regs);
	writel(0, r->regs + 4);
	ret = readl_poll_timeout(r->regs + 0x10, val, !(val & F21_RDMA_BUSY), 10, 100010);
	if (ret) {
		r->faulted = true;
		return ret;
	}
	r->running = false;
	return 0;
}

static int mt6761_rdma_clk_enable(struct mtk_disp_rdma *r)
{
	int ret;

	mutex_lock(&r->lock);
	if (r->faulted) {
		ret = -EIO;
		goto out;
	}
	if (r->users) {
		if (r->users == UINT_MAX) {
			ret = -EOVERFLOW;
			goto out;
		}
		r->users++;
		ret = 0;
		goto out;
	}
	if (!try_module_get(THIS_MODULE)) {
		ret = -ENODEV;
		goto out;
	}
	ret = pm_runtime_resume_and_get(r->dev);
	if (ret < 0)
		goto put_module;
	ret = clk_prepare_enable(r->clk);
	if (ret) {
		pm_runtime_put(r->dev);
		goto put_module;
	}
	/* No IRQ/controller access happened in cold probe. */
	r->users = 1;
	writel(0, r->regs);
	writel(0, r->regs + 4);
	ret = mt6761_rdma_stop_locked(r);
	if (!ret)
		ret = mt6761_rdma_reset_locked(r);
	if (ret) {
		if (readl(r->regs + 0x10) & (F21_RDMA_BUSY | BIT(0))) {
			/* Retain genuine ownership for explicit reset/stop recovery. */
			r->faulted = true;
			goto out;
		}
		r->users = 0;
		clk_disable_unprepare(r->clk);
		pm_runtime_put(r->dev);
		goto put_module;
	}
	r->configured = false;
	r->running = false;
	r->irq_enabled = true;
	enable_irq(r->irq);
	goto out;
put_module:
	module_put(THIS_MODULE);
out:
	mutex_unlock(&r->lock);
	return ret;
}

int mtk_rdma_clk_disable_f21(struct device *dev)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);
	int ret = 0;

	if (!r->data->mt6761)
		return -ENODEV;
	mutex_lock(&r->lock);
	if (!r->users) {
		ret = -EINVAL;
		goto out;
	}
	if (r->users > 1) {
		r->users--;
		goto out;
	}
	if (r->pending_packet || r->running ||
	    readl(r->regs + 0x10) & (F21_RDMA_BUSY | BIT(0))) {
		ret = -EBUSY;
		goto out;
	}
	if (r->irq_enabled) {
		disable_irq(r->irq);
		r->irq_enabled = false;
	}
	writel(0, r->regs);
	writel(0, r->regs + 4);
	r->users = 0;
	r->configured = false;
	r->faulted = false;
	clk_disable_unprepare(r->clk);
	pm_runtime_put(dev);
	module_put(THIS_MODULE);
out:
	mutex_unlock(&r->lock);
	return ret;
}

/* Only append to a caller-owned, unsubmitted packet; execution is separate. */
static int mt6761_rdma_check_packet(struct mtk_disp_rdma *r, struct cmdq_pkt *packet,
				  size_t instructions, u32 last_register)
{
	if (!IS_REACHABLE(CONFIG_MTK_CMDQ) || !r->cmdq_valid)
		return -EOPNOTSUPP;
	if (!packet->va_base || packet->cmd_buf_size > packet->buf_size ||
	    packet->cmd_buf_size % CMDQ_INST_SIZE ||
	    instructions * CMDQ_INST_SIZE > packet->buf_size - packet->cmd_buf_size ||
	    r->cmdq_reg.size < last_register + 4 || r->cmdq_reg.offset % 4 ||
	    r->cmdq_reg.offset > 0xffff - last_register)
		return -ENOSPC;
	return 0;
}

static int mt6761_rdma_emit_locked(struct mtk_disp_rdma *r,
				 const struct mt6761_rdma_write *writes, unsigned int count,
				 struct cmdq_pkt *packet)
{
	size_t checkpoint = 0, instructions = 0;
	u32 last_register = 0;
	unsigned int i;
	int ret = 0;

	if (!count || count > F21_RDMA_WRITES)
		return -EINVAL;
	for (i = 0; i < count; i++) {
		instructions += writes[i].mask == U32_MAX ? 1 : 2;
		last_register = max(last_register, writes[i].offset);
	}
	if (packet) {
		ret = mt6761_rdma_check_packet(r, packet, instructions, last_register);
		if (ret)
			return ret;
		checkpoint = packet->cmd_buf_size;
	}
	for (i = 0; i < count; i++) {
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
		if (packet) {
			if (writes[i].mask == U32_MAX)
				ret = cmdq_pkt_write(packet, r->cmdq_reg.subsys,
					r->cmdq_reg.offset + writes[i].offset, writes[i].value);
			else
				ret = cmdq_pkt_write_mask(packet, r->cmdq_reg.subsys,
					r->cmdq_reg.offset + writes[i].offset,
					writes[i].value, writes[i].mask);
		} else
#endif
		if (writes[i].mask == U32_MAX)
			writel(writes[i].value, r->regs + writes[i].offset);
		else
			writel((readl(r->regs + writes[i].offset) & ~writes[i].mask) |
				(writes[i].value & writes[i].mask), r->regs + writes[i].offset);
		if (ret) {
			if (packet)
				packet->cmd_buf_size = checkpoint;
			return ret;
		}
	}
	return 0;
}

int mtk_rdma_config_f21(struct device *dev, const struct mt6761_rdma_config *config,
			struct cmdq_pkt *packet)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);
	struct mt6761_rdma_write writes[F21_RDMA_WRITES];
	int ret = mt6761_rdma_prepare(config, writes);

	if (ret)
		return ret;
	if (!r->data->mt6761)
		return -ENODEV;
	mutex_lock(&r->lock);
	if (!r->users) { ret = -EHOSTDOWN; goto out; }
	if (r->faulted) { ret = -EIO; goto out; }
	if (r->pending_packet || (!packet && r->running)) { ret = -EBUSY; goto out; }
	ret = mt6761_rdma_emit_locked(r, writes, ARRAY_SIZE(writes), packet);
	if (ret)
		goto out;
	if (packet) {
		r->pending_config = *config;
		r->pending_kind = 1;
		r->pending_packet = packet;
	} else {
		r->current_config = *config;
		r->configured = true;
	}
out:
	mutex_unlock(&r->lock);
	return ret;
}

static int mt6761_rdma_control(struct device *dev, const struct mt6761_rdma_write *writes,
			      unsigned int count, struct cmdq_pkt *packet)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);
	int ret;

	if (!r->data->mt6761)
		return -ENODEV;
	mutex_lock(&r->lock);
	if (!r->users) { ret = -EHOSTDOWN; goto out; }
	if (r->faulted) { ret = -EIO; goto out; }
	if (r->pending_packet) { ret = -EBUSY; goto out; }
	ret = mt6761_rdma_emit_locked(r, writes, count, packet);
	if (!ret && packet) {
		r->pending_kind = 2;
		r->pending_packet = packet;
	}
out:
	mutex_unlock(&r->lock);
	return ret;
}

int mtk_rdma_target_line_f21(struct device *dev, u32 line, struct cmdq_pkt *packet)
{
	const struct mt6761_rdma_write write = { 0x1c, U32_MAX, line };

	if (line > GENMASK(19, 0))
		return -ERANGE;
	return mt6761_rdma_control(dev, &write, 1, packet);
}

int mtk_rdma_matrix_set_f21(struct device *dev, const struct mt6761_rdma_matrix *matrix,
			   struct cmdq_pkt *packet)
{
	struct mt6761_rdma_write writes[15];
	unsigned int i;

	if (!matrix)
		return -EINVAL;
	for (i = 0; i < 9; i++)
		writes[i] = (struct mt6761_rdma_write){ 0x54 + 4 * i, U32_MAX,
			matrix->coefficient[i] };
	for (i = 0; i < 3; i++) {
		writes[9 + i] = (struct mt6761_rdma_write){ 0x78 + 4 * i, U32_MAX,
			matrix->pre[i] };
		writes[12 + i] = (struct mt6761_rdma_write){ 0x84 + 4 * i, U32_MAX,
			matrix->post[i] };
	}
	return mt6761_rdma_control(dev, writes, ARRAY_SIZE(writes), packet);
}

int mtk_rdma_matrix_enable_f21(struct device *dev, bool enable, struct cmdq_pkt *packet)
{
	const struct mt6761_rdma_write write = {
		0x14, BIT(16) | BIT(17), enable ? BIT(16) | BIT(17) : 0,
	};

	return mt6761_rdma_control(dev, &write, 1, packet);
}

/* Caller schedules this after stream EOF and holds the pipeline/packet vote.
 * Stock resets here because underflow may otherwise hold DVFS request forever.
 */
int mtk_rdma_reset_cmdq_f21(struct device *dev, struct cmdq_pkt *packet)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);
	size_t checkpoint;
	int ret;

	if (!r->data->mt6761 || !packet)
		return -EINVAL;
	mutex_lock(&r->lock);
	if (!r->users) { ret = -EHOSTDOWN; goto out; }
	if (r->pending_packet) { ret = -EBUSY; goto out; }
	ret = mt6761_rdma_check_packet(r, packet, 6, 0x10);
	if (ret)
		goto out;
	checkpoint = packet->cmd_buf_size;
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	ret = cmdq_pkt_write_mask(packet, r->cmdq_reg.subsys,
				 r->cmdq_reg.offset + 0x10, BIT(4), BIT(4));
	if (!ret)
		ret = cmdq_pkt_write_mask(packet, r->cmdq_reg.subsys,
				 r->cmdq_reg.offset + 0x10, 0, BIT(4));
	if (!ret)
		ret = cmdq_pkt_poll_mask(packet, r->cmdq_reg.subsys,
				 r->cmdq_reg.offset + 0x10, BIT(8), GENMASK(10, 8));
#endif
	if (ret) {
		packet->cmd_buf_size = checkpoint;
		goto out;
	}
	r->pending_kind = 3;
	r->pending_packet = packet;
out:
	mutex_unlock(&r->lock);
	return ret;
}

int mtk_rdma_packet_complete_f21(struct device *dev, struct cmdq_pkt *packet,
			       int execution_status)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);
	unsigned int kind;
	int ret = 0;

	if (!r->data->mt6761 || !packet)
		return -EINVAL;
	mutex_lock(&r->lock);
	if (packet != r->pending_packet) { ret = -ENOENT; goto out; }
	kind = r->pending_kind;
	r->pending_packet = NULL;
	r->pending_kind = 0;
	if (execution_status) {
		/* Caller drained/halted CMDQ. A partial hardware program is unknown. */
		mt6761_rdma_stop_locked(r);
		r->configured = false;
		r->faulted = true;
		ret = execution_status < 0 ? execution_status : -EIO;
		goto out;
	}
	if (kind == 1) {
		r->current_config = r->pending_config;
		r->configured = true;
	}
	if (kind == 3) {
		r->faulted = false;
		if (!r->irq_enabled) {
			r->irq_enabled = true;
			enable_irq(r->irq);
		}
	}
out:
	mutex_unlock(&r->lock);
	return ret;
}

int mtk_rdma_start_f21(struct device *dev)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);
	int ret = 0;

	if (!r->data->mt6761)
		return -ENODEV;
	mutex_lock(&r->lock);
	if (!r->users) { ret = -EHOSTDOWN; goto out; }
	if (r->pending_packet) { ret = -EINPROGRESS; goto out; }
	if (r->faulted || !r->configured) { ret = -EIO; goto out; }
	writel(0x1e, r->regs);
	writel(readl(r->regs + 0x10) | BIT(0), r->regs + 0x10);
	r->running = true;
out:
	mutex_unlock(&r->lock);
	return ret;
}

int mtk_rdma_stop_f21(struct device *dev)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);
	int ret;

	if (!r->data->mt6761)
		return -ENODEV;
	mutex_lock(&r->lock);
	if (!r->users)
		ret = -EHOSTDOWN;
	else if (r->pending_packet)
		ret = -EINPROGRESS;
	else
		ret = mt6761_rdma_stop_locked(r);
	mutex_unlock(&r->lock);
	return ret;
}

int mtk_rdma_reset_f21(struct device *dev)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);
	int ret;

	if (!r->data->mt6761)
		return -ENODEV;
	mutex_lock(&r->lock);
	if (!r->users) { ret = -EHOSTDOWN; goto out; }
	if (r->pending_packet) { ret = -EINPROGRESS; goto out; }
	writel(readl(r->regs + 0x10) & ~BIT(0), r->regs + 0x10);
	writel(0, r->regs);
	writel(0, r->regs + 4);
	ret = mt6761_rdma_reset_locked(r);
	r->faulted = !!ret;
	r->configured = false;
	r->running = !!(readl(r->regs + 0x10) & F21_RDMA_BUSY);
	if (!ret && !r->irq_enabled) {
		r->irq_enabled = true;
		enable_irq(r->irq);
	}
out:
	mutex_unlock(&r->lock);
	return ret;
}

void mtk_rdma_register_irq_cb_f21(struct device *dev,
				void (*callback)(u32 status, void *data), void *data)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);
	unsigned long flags;

	if (WARN_ON(!r->data->mt6761))
		return;
	spin_lock_irqsave(&r->callback_lock, flags);
	r->irq_callback_data = data;
	r->irq_callback = callback;
	spin_unlock_irqrestore(&r->callback_lock, flags);
}

void mtk_rdma_unregister_irq_cb_f21(struct device *dev)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);
	unsigned long flags;

	if (WARN_ON(!r->data->mt6761))
		return;
	spin_lock_irqsave(&r->callback_lock, flags);
	r->irq_callback = NULL;
	r->irq_callback_data = NULL;
	spin_unlock_irqrestore(&r->callback_lock, flags);
	synchronize_irq(r->irq);
}

int mtk_rdma_irq_counts_f21(struct device *dev, u32 counts[7])
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);
	unsigned int i;

	if (!r->data->mt6761 || !counts)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(r->irq_events); i++)
		counts[i] = atomic_read(&r->irq_events[i]);
	return 0;
}

/*
 * Arm only after DSI start. A partial frame or simultaneous flags
 * cannot establish a fresh start followed by a clean frame end.
 * States are idle (0), waiting for start (1), waiting for end (2)
 * and complete (3). A failed frame requires a fresh start.
 */
void mtk_rdma_wait_frame_f21(struct device *dev)
{
	struct mtk_disp_rdma *r = dev_get_drvdata(dev);
	long ready;

	atomic_set(&r->first_frame, 1);
	ready = wait_event_timeout(r->frame_wait, atomic_read(&r->first_frame) == 3,
				   msecs_to_jiffies(60));
	atomic_set(&r->first_frame, 0);
	if (!ready)
		dev_warn(dev, "F21 frame timeout\n");
}

static irqreturn_t mt6761_rdma_irq(struct mtk_disp_rdma *r)
{
	void (*callback)(void *);
	void (*irq_callback)(u32 status, void *data);
	void *data, *irq_data;
	unsigned long flags;
	unsigned int bit;
	u32 status;

	if (!READ_ONCE(r->users))
		return IRQ_NONE;
	status = readl(r->regs + 4) & F21_RDMA_IRQ_MASK;
	if (!status)
		return IRQ_NONE;
	/* Stock uses write-zero-to-clear captured flags, preserving arrivals. */
	writel(~status, r->regs + 4);
	for (bit = 0; bit < ARRAY_SIZE(r->irq_events); bit++)
		if (status & BIT(bit))
			atomic_inc(&r->irq_events[bit]);
	if (unlikely(atomic_read(&r->first_frame))) {
		if (status & (RDMA_FIFO_UNDERFLOW_INT | RDMA_EOF_ABNORMAL_INT)) {
			atomic_cmpxchg(&r->first_frame, 2, 1);
		} else if (status & RDMA_FRAME_START_INT) {
			atomic_cmpxchg(&r->first_frame, 1, 2);
		} else if ((status & RDMA_FRAME_END_INT) &&
			   atomic_cmpxchg(&r->first_frame, 2, 3) == 2) {
			wake_up(&r->frame_wait);
		}
	}
	if (status & RDMA_FIFO_UNDERFLOW_INT) {
		atomic_inc(&r->underflows);
		dev_err_ratelimited(r->dev, "RDMA FIFO underflow, status=%#x\n", status);
	}
	if (status & RDMA_EOF_ABNORMAL_INT) {
		atomic_inc(&r->abnormal);
		dev_err_ratelimited(r->dev, "RDMA abnormal EOF, status=%#x\n", status);
	}
	spin_lock_irqsave(&r->callback_lock, flags);
	callback = r->vblank_enabled && (status & RDMA_FRAME_END_INT) ? r->vblank_cb : NULL;
	data = r->vblank_cb_data;
	irq_callback = r->irq_callback;
	irq_data = r->irq_callback_data;
	spin_unlock_irqrestore(&r->callback_lock, flags);
	if (irq_callback)
		irq_callback(status, irq_data);
	if (callback)
		callback(data);
	return IRQ_HANDLED;
}
#endif
