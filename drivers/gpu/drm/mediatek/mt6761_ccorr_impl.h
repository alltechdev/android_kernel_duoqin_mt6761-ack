/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6761 native CCORR implementation, Copyright 2026 alltechdev.
 * Hardware contracts from MediaTek ddp_gamma.c, Copyright (c) 2019 MediaTek Inc.
 */
#ifndef MT6761_CCORR_IMPL_H
#define MT6761_CCORR_IMPL_H

struct mt6761_ccorr_cache {
	u16 pq[2][9];
	s64 matrix[9];
	s32 gain[3];
	u8 active;
	bool relay;
};

struct mt6761_ccorr_state {
	struct mt6761_color_io io;
	struct mt6761_ccorr_cache cache;
	/* IRQ/wait producer state; IRQ never takes io.lock or refresh_lock. */
	spinlock_t event_lock;
	wait_queue_head_t event_wait;
	u64 sequence;
	u32 backlight;
	bool event_pending;
	bool initialized;
	bool irq_requested;
	/* Excludes late refresh initiation while provider removal drains callbacks. */
	struct mutex refresh_lock;
	struct blocking_notifier_head refresh;
};

struct mtk_ccorr_mt6761_update {
	struct mt6761_color_update_head head;
	struct mt6761_ccorr_cache next;
	bool relay_only;
};

static struct mt6761_ccorr_state *mt6761_ccorr_get(struct device *dev)
{
	struct mtk_disp_ccorr *priv;
	struct mt6761_ccorr_state *s = NULL;

	if (!dev || !of_device_is_compatible(dev->of_node, "mediatek,mt6761-disp-ccorr"))
		return NULL;
	rcu_read_lock();
	priv = rcu_dereference_raw(dev->driver_data);
	if (priv)
		s = rcu_dereference(priv->f21);
	if (s && !kref_get_unless_zero(&s->io.refs))
		s = NULL;
	rcu_read_unlock();
	if (s && !try_module_get(THIS_MODULE)) {
		kref_put(&s->io.refs, mt6761_color_release);
		return NULL;
	}
	return s;
}

static bool mt6761_ccorr_matrix_identity(const s64 matrix[9])
{
	unsigned int i;

	for (i = 0; i < 9; i++)
		if (matrix[i] != (i % 4 ? 0 : 1024))
			return false;
	return true;
}

static int mt6761_ccorr_program(const struct mt6761_ccorr_cache *cache,
				struct mt6761_color_program *p)
{
	u16 coeff[9];
	unsigned int i;
	int error;

	if (cache->active == 0) {
		error = mt6761_ccorr_compose_wide(cache->pq[0], cache->matrix, cache->gain, coeff);
		if (error)
			return error;
	} else {
		memcpy(coeff, cache->pq[1], sizeof(coeff));
	}
	mt6761_color_head(p, 0, 1, ~0U);
	mt6761_color_head(p, 0x20, 2 | cache->relay |
			   (!mt6761_ccorr_matrix_identity(cache->matrix) << 2), 7);
	for (i = 0; i < 4; i++)
		mt6761_color_head(p, 0x80 + i * 4, (u32)coeff[i * 2] << 16 | coeff[i * 2 + 1], ~0U);
	mt6761_color_head(p, 0x90, (u32)coeff[8] << 16, ~0U);
	return 0;
}

int mtk_ccorr_mt6761_check(const struct drm_crtc_state *state)
{
	if (!state)
		return -EINVAL;
	if (state->ctm && (state->ctm->length != sizeof(struct drm_color_ctm) || !state->ctm->data))
		return -EINVAL;
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_check);

int mtk_ccorr_mt6761_check_android(const s32 matrix[16])
{
	s32 converted[9];

	if (!matrix)
		return -EINVAL;
	return mt6761_ccorr_android_matrix(matrix, converted);
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_check_android);

/* On success returns with io.lock held and a temporary provider reference. */
static int mt6761_ccorr_prepare_begin(struct device *dev,
				      struct mt6761_ccorr_state **state,
				      struct mtk_ccorr_mt6761_update **update)
{
	struct mt6761_ccorr_state *s = mt6761_ccorr_get(dev);
	struct mtk_ccorr_mt6761_update *u;
	int error;

	if (!s)
		return -ENODEV;
	mutex_lock(&s->io.lock);
	if (s->io.dying || s->io.pending) {
		error = s->io.dying ? -ENODEV : -EBUSY;
		goto unlock;
	}
	u = kzalloc(sizeof(*u), GFP_KERNEL);
	if (!u) {
		error = -ENOMEM;
		goto unlock;
	}
	error = mt6761_color_begin_locked(&s->io, &u->head);
	if (error) {
		kfree(u);
		goto unlock;
	}
	u->next = s->cache;
	*state = s;
	*update = u;
	return 0;
unlock:
	mutex_unlock(&s->io.lock);
	mt6761_color_put(&s->io);
	return error;
}

static void mt6761_ccorr_prepare_end(struct mt6761_ccorr_state *s)
{
	mutex_unlock(&s->io.lock);
	mt6761_color_put(&s->io);
}

int mtk_ccorr_mt6761_prepare(struct device *dev, const struct drm_crtc_state *state,
			     struct mtk_ccorr_mt6761_update **update)
{
	struct mt6761_ccorr_state *s;
	const struct drm_color_ctm *ctm;
	unsigned int i;
	int error;

	if (!update)
		return -EINVAL;
	*update = NULL;
	error = mtk_ccorr_mt6761_check(state);
	if (error)
		return error;
	error = mt6761_ccorr_prepare_begin(dev, &s, update);
	if (error)
		return error;
	ctm = state->ctm ? state->ctm->data : NULL;
	for (i = 0; i < 9; i++)
		(*update)->next.matrix[i] = ctm ? mt6761_ccorr_drm_wide(ctm->matrix[i]) :
			(i % 4 ? 0 : 1024);
	(*update)->next.active = 0;
	mt6761_ccorr_prepare_end(s);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_prepare);

int mtk_ccorr_mt6761_prepare_pq(struct device *dev, const struct mtk_ccorr_mt6761_coef *coef,
				struct mtk_ccorr_mt6761_update **update)
{
	struct mt6761_ccorr_state *s;
	unsigned int i;
	int error;

	if (!update)
		return -EINVAL;
	*update = NULL;
	if (!coef || coef->hw_id > 1)
		return -EINVAL;
	for (i = 0; i < 9; i++)
		if (coef->coef[i] > 0xfff)
			return -ERANGE;
	error = mt6761_ccorr_prepare_begin(dev, &s, update);
	if (error)
		return error;
	for (i = 0; i < 9; i++)
		(*update)->next.pq[coef->hw_id][i] = coef->coef[i];
	(*update)->next.active = coef->hw_id;
	mt6761_ccorr_prepare_end(s);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_prepare_pq);

int mtk_ccorr_mt6761_prepare_android(struct device *dev, const s32 matrix[16], s32 hint,
				     struct mtk_ccorr_mt6761_update **update)
{
	struct mt6761_ccorr_state *s;
	s32 converted[9];
	unsigned int i;
	int error;

	if (!update)
		return -EINVAL;
	*update = NULL;
	if (!matrix)
		return -EINVAL;
	error = mt6761_ccorr_android_matrix(matrix, converted);
	if (error)
		return error;
	error = mt6761_ccorr_prepare_begin(dev, &s, update);
	if (error)
		return error;
	for (i = 0; i < 9; i++)
		(*update)->next.matrix[i] = converted[i];
	(*update)->next.active = 0;
	/* Original accepts hint but does not use it to alter the matrix. */
	mt6761_ccorr_prepare_end(s);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_prepare_android);

int mtk_ccorr_mt6761_prepare_gain(struct device *dev, const s32 gain[3],
				  struct mtk_ccorr_mt6761_update **update)
{
	struct mt6761_ccorr_state *s;
	int error;

	if (!update)
		return -EINVAL;
	*update = NULL;
	if (!gain)
		return -EINVAL;
	error = mt6761_ccorr_prepare_begin(dev, &s, update);
	if (error)
		return error;
	memcpy((*update)->next.gain, gain, sizeof((*update)->next.gain));
	(*update)->next.active = 0;
	mt6761_ccorr_prepare_end(s);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_prepare_gain);

int mtk_ccorr_mt6761_prepare_relay(struct device *dev, bool relay,
				   struct mtk_ccorr_mt6761_update **update)
{
	struct mt6761_ccorr_state *s;
	int error;

	if (!update)
		return -EINVAL;
	*update = NULL;
	error = mt6761_ccorr_prepare_begin(dev, &s, update);
	if (error)
		return error;
	(*update)->next.relay = relay;
	(*update)->relay_only = true;
	mt6761_ccorr_prepare_end(s);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_prepare_relay);

int mtk_ccorr_mt6761_append(struct mtk_ccorr_mt6761_update *update, struct cmdq_pkt *packet)
{
	struct mt6761_color_program p = {};
	struct mt6761_color_io *io;
	int error;

	if (!update)
		return -EINVAL;
	io = update->head.io;
	mutex_lock(&io->lock);
	if (update->relay_only) {
		mt6761_color_head(&p, 0x20, update->next.relay, 1);
		error = 0;
	} else {
		error = mt6761_ccorr_program(&update->next, &p);
	}
	if (!error)
		error = mt6761_color_append_locked(&update->head, &p, packet);
	mutex_unlock(&io->lock);
	return error;
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_append);

int mtk_ccorr_mt6761_complete(struct mtk_ccorr_mt6761_update *update, bool applied)
{
	struct mt6761_ccorr_state *s;
	struct mt6761_color_io *io;
	bool publish;
	int error;

	if (!update)
		return -EINVAL;
	io = update->head.io;
	s = container_of(io, struct mt6761_ccorr_state, io);
	mutex_lock(&io->lock);
	error = mt6761_color_finish_locked(&update->head, applied, &publish);
	if (publish)
		s->cache = update->next;
	mutex_unlock(&io->lock);
	kfree(update);
	mt6761_color_put(io);
	return error;
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_complete);

static int mt6761_ccorr_size(struct device *dev, u32 w, u32 h,
			     struct cmdq_pkt *packet, bool enable)
{
	struct mt6761_ccorr_state *s;
	struct mt6761_color_program p = {};
	int error;

	if (!w || !h || w > 8191 || h > 8191)
		return -EINVAL;
	s = mt6761_ccorr_get(dev);
	if (!s)
		return -ENODEV;
	mt6761_color_head(&p, 0x30, w << 16 | h, ~0U);
	if (enable)
		mt6761_color_head(&p, 0, 1, ~0U);
	mutex_lock(&s->io.lock);
	error = mt6761_color_program_locked(&s->io, &p, packet, true);
	mutex_unlock(&s->io.lock);
	mt6761_color_put(&s->io);
	return error;
}

int mtk_ccorr_mt6761_config(struct device *dev, u32 width, u32 height, struct cmdq_pkt *packet)
{
	return mt6761_ccorr_size(dev, width, height, packet, true);
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_config);

int mtk_ccorr_mt6761_partial(struct device *dev, u32 width, u32 height, struct cmdq_pkt *packet)
{
	return mt6761_ccorr_size(dev, width, height, packet, false);
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_partial);

int mtk_ccorr_mt6761_clock_disable(struct device *dev)
{
	struct mt6761_ccorr_state *s = mt6761_ccorr_get(dev);
	int error;

	if (!s)
		return -ENODEV;
	error = mt6761_color_clock_disable(&s->io);
	mt6761_color_put(&s->io);
	return error;
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_clock_disable);

static int mt6761_ccorr_clock_enable(struct device *dev)
{
	struct mt6761_ccorr_state *s = mt6761_ccorr_get(dev);
	int error;

	if (!s)
		return -ENODEV;
	error = mt6761_color_clock_enable(&s->io);
	mt6761_color_put(&s->io);
	return error;
}

static int mt6761_ccorr_start_stop(struct device *dev, bool start)
{
	struct mt6761_ccorr_state *s = mt6761_ccorr_get(dev);
	struct mt6761_color_program p = {};
	struct mt6761_ccorr_cache cache;
	int error = 0;

	if (!s)
		return -ENODEV;
	mutex_lock(&s->io.lock);
	if (s->io.pending && s->io.pending->appended) {
		error = -EBUSY;
		goto unlock;
	}
	if (start && s->io.running)
		goto unlock;
	cache = s->cache;
	if (start) {
		/* The original start path selects logical profile0. */
		cache.active = 0;
		error = mt6761_ccorr_program(&cache, &p);
		if (error)
			goto unlock;
		mt6761_color_tail(&p, 8, s->irq_requested ? 2 : 0, ~0U);
	} else {
		mt6761_color_head(&p, 8, 0, ~0U);
		mt6761_color_head(&p, 0, 0, ~0U);
		mt6761_color_head(&p, 12, 0, ~0U);
	}
	error = mt6761_color_program_locked(&s->io, &p, NULL, false);
	if (!error) {
		s->io.running = start;
		if (start && s->cache.active != cache.active) {
			s->cache.active = cache.active;
			s->io.generation++;
		}
	}
unlock:
	mutex_unlock(&s->io.lock);
	mt6761_color_put(&s->io);
	return error;
}

static irqreturn_t mt6761_ccorr_irq(int irq, void *data)
{
	struct mt6761_ccorr_state *s = data;
	u32 status = readl(s->io.regs + 12);
	unsigned long flags;

	if (!(status & 2))
		return IRQ_NONE;
	writel(status & ~3U, s->io.regs + 12);
	spin_lock_irqsave(&s->event_lock, flags);
	if (!READ_ONCE(s->io.dying)) {
		WRITE_ONCE(s->event_pending, true);
		s->sequence++;
	}
	spin_unlock_irqrestore(&s->event_lock, flags);
	wake_up_interruptible(&s->event_wait);
	return IRQ_HANDLED;
}

struct mtk_ccorr_mt6761_events *mtk_ccorr_mt6761_events_get(struct device *dev)
{
	struct mt6761_ccorr_state *s = mt6761_ccorr_get(dev);

	if (!s)
		return ERR_PTR(-ENODEV);
	mutex_lock(&s->io.lock);
	if (s->io.dying) {
		mutex_unlock(&s->io.lock);
		mt6761_color_put(&s->io);
		return ERR_PTR(-ENODEV);
	}
	mutex_unlock(&s->io.lock);
	return (struct mtk_ccorr_mt6761_events *)s;
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_events_get);

void mtk_ccorr_mt6761_events_put(struct mtk_ccorr_mt6761_events *events)
{
	struct mt6761_ccorr_state *s = (struct mt6761_ccorr_state *)events;

	if (!IS_ERR_OR_NULL(s))
		mt6761_color_put(&s->io);
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_events_put);

int mtk_ccorr_mt6761_wait(struct mtk_ccorr_mt6761_events *events, u32 timeout_ms,
			  struct mtk_ccorr_mt6761_event *event)
{
	struct mt6761_ccorr_state *s = (struct mt6761_ccorr_state *)events;
	unsigned long flags;
	unsigned long deadline, now;
	long remaining;
	int error = 0;

	if (IS_ERR_OR_NULL(s) || !event || !timeout_ms || timeout_ms > 60000)
		return -EINVAL;
	remaining = max_t(long, 1, msecs_to_jiffies(timeout_ms));
	deadline = jiffies + remaining;
	spin_lock_irqsave(&s->event_lock, flags);
	s->initialized = true;
	spin_unlock_irqrestore(&s->event_lock, flags);
	for (;;) {
		if (READ_ONCE(s->io.dying))
			return -ENODEV;
		now = jiffies;
		if (time_after_eq(now, deadline))
			return -ETIMEDOUT;
		remaining = deadline - now;
		remaining = wait_event_interruptible_timeout(s->event_wait,
							     READ_ONCE(s->event_pending) ||
							     READ_ONCE(s->io.dying),
							     remaining);
		if (remaining < 0)
			return remaining;
		if (!remaining)
			return -ETIMEDOUT;
		spin_lock_irqsave(&s->event_lock, flags);
		if (READ_ONCE(s->io.dying)) {
			error = -ENODEV;
		} else if (s->event_pending) {
			WRITE_ONCE(s->event_pending, false);
			memset(event, 0, sizeof(*event));
			event->sequence = s->sequence;
			event->backlight = s->backlight;
		} else {
			spin_unlock_irqrestore(&s->event_lock, flags);
			continue;
		}
		spin_unlock_irqrestore(&s->event_lock, flags);
		return error;
	}
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_wait);

static int mt6761_ccorr_refresh_state(struct mt6761_ccorr_state *s)
{
	int error;

	mutex_lock(&s->refresh_lock);
	if (READ_ONCE(s->io.dying))
		error = -ENODEV;
	else
		error = notifier_to_errno(blocking_notifier_call_chain(&s->refresh, 0, NULL));
	mutex_unlock(&s->refresh_lock);
	return error;
}

int mtk_ccorr_mt6761_request_refresh(struct device *dev)
{
	struct mt6761_ccorr_state *s = mt6761_ccorr_get(dev);
	int error;

	if (!s)
		return -ENODEV;
	error = mt6761_ccorr_refresh_state(s);
	mt6761_color_put(&s->io);
	return error;
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_request_refresh);

int mtk_ccorr_mt6761_event_ctl(struct device *dev, bool enabled)
{
	struct mt6761_ccorr_state *s = mt6761_ccorr_get(dev);
	int error = 0;

	if (!s)
		return -ENODEV;
	mutex_lock(&s->io.lock);
	if (s->io.dying) {
		error = -ENODEV;
	} else {
		s->irq_requested = enabled;
		if (s->io.users)
			writel(enabled ? 2 : 0, s->io.regs + 8);
	}
	mutex_unlock(&s->io.lock);
	if (!error && enabled)
		error = mt6761_ccorr_refresh_state(s);
	mt6761_color_put(&s->io);
	return error;
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_event_ctl);

int mtk_ccorr_mt6761_backlight_notify(struct device *dev, u32 level1023)
{
	struct mt6761_ccorr_state *s;
	unsigned long flags;
	bool refresh = false;
	int error = 0;

	if (level1023 > 1023)
		return -ERANGE;
	s = mt6761_ccorr_get(dev);
	if (!s)
		return -ENODEV;
	mutex_lock(&s->io.lock);
	if (s->io.dying) {
		error = -ENODEV;
		goto unlock;
	}
	spin_lock_irqsave(&s->event_lock, flags);
	refresh = s->initialized && (!s->backlight || !level1023);
	s->backlight = level1023;
	spin_unlock_irqrestore(&s->event_lock, flags);
	if (refresh) {
		s->irq_requested = true;
		if (s->io.users)
			writel(2, s->io.regs + 8);
	}
unlock:
	mutex_unlock(&s->io.lock);
	if (!error && refresh)
		error = mt6761_ccorr_refresh_state(s);
	mt6761_color_put(&s->io);
	return error;
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_backlight_notify);

static int mt6761_ccorr_refresh_registration(struct device *dev,
					     struct notifier_block *notifier, bool add)
{
	struct mt6761_ccorr_state *s = mt6761_ccorr_get(dev);
	int error;

	if (!s)
		return -ENODEV;
	if (!notifier) {
		mt6761_color_put(&s->io);
		return -EINVAL;
	}
	mutex_lock(&s->refresh_lock);
	if (READ_ONCE(s->io.dying))
		error = -ENODEV;
	else if (add)
		error = blocking_notifier_chain_register(&s->refresh, notifier);
	else
		error = blocking_notifier_chain_unregister(&s->refresh, notifier);
	mutex_unlock(&s->refresh_lock);
	mt6761_color_put(&s->io);
	return error;
}

int mtk_ccorr_mt6761_register_refresh(struct device *dev, struct notifier_block *notifier)
{
	return mt6761_ccorr_refresh_registration(dev, notifier, true);
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_register_refresh);

int mtk_ccorr_mt6761_unregister_refresh(struct device *dev, struct notifier_block *notifier)
{
	return mt6761_ccorr_refresh_registration(dev, notifier, false);
}
EXPORT_SYMBOL_GPL(mtk_ccorr_mt6761_unregister_refresh);

static void mt6761_ccorr_release(struct mt6761_color_io *io)
{
	struct mt6761_ccorr_state *s = container_of(io, struct mt6761_ccorr_state, io);

	kfree(s);
}

static struct mt6761_ccorr_state *mt6761_ccorr_create(struct device *dev,
						      struct clk *clk, void __iomem *regs)
{
	struct mt6761_ccorr_state *s;
	unsigned int i;

	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return NULL;
	mt6761_color_init(&s->io, dev, clk, regs, mt6761_ccorr_release);
	spin_lock_init(&s->event_lock);
	init_waitqueue_head(&s->event_wait);
	mutex_init(&s->refresh_lock);
	BLOCKING_INIT_NOTIFIER_HEAD(&s->refresh);
	for (i = 0; i < 9; i++) {
		s->cache.pq[0][i] = i % 4 ? 0 : 1024;
		s->cache.pq[1][i] = s->cache.pq[0][i];
		s->cache.matrix[i] = s->cache.pq[0][i];
	}
	for (i = 0; i < 3; i++)
		s->cache.gain[i] = 1024;
	return s;
}

static void mt6761_ccorr_remove_state(struct mt6761_ccorr_state *s)
{
	mutex_lock(&s->refresh_lock);
	mt6761_color_cleanup(&s->io);
	wake_up_interruptible_all(&s->event_wait);
	/* No new refresh can enter after dying; drain/unlink listener storage. */
	down_write(&s->refresh.rwsem);
	RCU_INIT_POINTER(s->refresh.head, NULL);
	up_write(&s->refresh.rwsem);
	mutex_unlock(&s->refresh_lock);
	mt6761_color_owner_put(&s->io);
}

#endif
