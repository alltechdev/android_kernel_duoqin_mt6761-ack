/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6761 native GAMMA implementation, Copyright 2026 alltechdev.
 * Hardware contracts from MediaTek ddp_gamma.c, Copyright (c) 2019 MediaTek Inc.
 */
#ifndef MT6761_GAMMA_IMPL_H
#define MT6761_GAMMA_IMPL_H

struct mt6761_gamma_cache {
	u32 vendor[2][512];
	u32 drm[512];
	bool supplied[3];
	u8 active;
	bool relay;
};

struct mt6761_gamma_state {
	struct mt6761_color_io io;
	struct mt6761_gamma_cache cache;
};

struct mtk_gamma_mt6761_update {
	struct mt6761_color_update_head head;
	struct mt6761_gamma_cache next;
	bool relay_only;
};

static struct mt6761_gamma_state *mt6761_gamma_get(struct device *dev)
{
	struct mtk_disp_gamma *priv;
	struct mt6761_gamma_state *s = NULL;

	if (!dev || !of_device_is_compatible(dev->of_node, "mediatek,mt6761-disp-gamma"))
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

static void mt6761_gamma_identity(u32 words[512])
{
	unsigned int i;

	for (i = 0; i < 512; i++) {
		u32 value = DIV_ROUND_CLOSEST(i * 1023, 511);

		words[i] = value << 20 | value << 10 | value;
	}
}

/*
 * Keep the pixel path in relay while the selected table is a software
 * placeholder. Stock only engages the LUT after receiving a table. Keep
 * the existing upload and packet layout for every bank, even on reset.
 */
static bool mt6761_gamma_relay(const struct mt6761_gamma_cache *cache)
{
	return cache->relay || !cache->supplied[cache->active];
}

static void mt6761_gamma_program(const struct mt6761_gamma_cache *cache,
				 struct mt6761_color_program *p)
{
	const u32 *words = cache->active == 2 ? cache->drm : cache->vendor[cache->active];

	mt6761_color_head(p, 0, 1, 1);
	p->lut = words;
	p->lut_count = 512;
	p->lut_offset = 0x700;
	mt6761_color_tail(p, 0x20, mt6761_gamma_descending(words) ? 4 : 0, 4);
	mt6761_color_tail(p, 0x20, 2 | mt6761_gamma_relay(cache), 3);
}

int mtk_gamma_mt6761_check(const struct drm_crtc_state *state)
{
	if (!state)
		return -EINVAL;
	if (state->gamma_lut && (!state->gamma_lut->data ||
				 state->gamma_lut->length != sizeof(struct drm_color_lut) * 512))
		return -EINVAL;
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_gamma_mt6761_check);

/* Returns with io.lock held; caller completes preparation before publication. */
static int mt6761_gamma_prepare_begin(struct device *dev,
				      struct mt6761_gamma_state **state,
				      struct mtk_gamma_mt6761_update **update)
{
	struct mt6761_gamma_state *s = mt6761_gamma_get(dev);
	struct mtk_gamma_mt6761_update *u;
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

static void mt6761_gamma_prepare_end(struct mt6761_gamma_state *s)
{
	mutex_unlock(&s->io.lock);
	mt6761_color_put(&s->io);
}

int mtk_gamma_mt6761_prepare(struct device *dev, const struct drm_crtc_state *state,
			     struct mtk_gamma_mt6761_update **update)
{
	struct mt6761_gamma_state *s;
	const struct drm_color_lut *lut;
	unsigned int i;
	int error;

	if (!update)
		return -EINVAL;
	*update = NULL;
	error = mtk_gamma_mt6761_check(state);
	if (error)
		return error;
	error = mt6761_gamma_prepare_begin(dev, &s, update);
	if (error)
		return error;
	if (!state->gamma_lut) {
		mt6761_gamma_identity((*update)->next.drm);
	} else {
		lut = state->gamma_lut->data;
		for (i = 0; i < 512; i++)
			(*update)->next.drm[i] = drm_color_lut_extract(lut[i].red, 10) << 20 |
				drm_color_lut_extract(lut[i].green, 10) << 10 |
				drm_color_lut_extract(lut[i].blue, 10);
	}
	(*update)->next.supplied[2] = !!state->gamma_lut;
	(*update)->next.active = 2;
	mt6761_gamma_prepare_end(s);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_gamma_mt6761_prepare);

int mtk_gamma_mt6761_prepare_vendor(struct device *dev, const struct mtk_gamma_mt6761_lut *lut,
				    struct mtk_gamma_mt6761_update **update)
{
	struct mt6761_gamma_state *s;
	int error;

	if (!update)
		return -EINVAL;
	*update = NULL;
	if (!lut || lut->hw_id > 1)
		return -EINVAL;
	error = mt6761_gamma_prepare_begin(dev, &s, update);
	if (error)
		return error;
	/* Preserve every supplied32-bit word exactly like the vendor operation. */
	memcpy((*update)->next.vendor[lut->hw_id], lut->words, sizeof(lut->words));
	(*update)->next.supplied[lut->hw_id] = true;
	(*update)->next.active = lut->hw_id;
	mt6761_gamma_prepare_end(s);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_gamma_mt6761_prepare_vendor);

int mtk_gamma_mt6761_prepare_relay(struct device *dev, bool relay,
				   struct mtk_gamma_mt6761_update **update)
{
	struct mt6761_gamma_state *s;
	int error;

	if (!update)
		return -EINVAL;
	*update = NULL;
	error = mt6761_gamma_prepare_begin(dev, &s, update);
	if (error)
		return error;
	(*update)->next.relay = relay;
	(*update)->relay_only = true;
	mt6761_gamma_prepare_end(s);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_gamma_mt6761_prepare_relay);

int mtk_gamma_mt6761_append(struct mtk_gamma_mt6761_update *update, struct cmdq_pkt *packet)
{
	struct mt6761_color_program p = {};
	struct mt6761_color_io *io;
	int error;

	if (!update)
		return -EINVAL;
	io = update->head.io;
	mutex_lock(&io->lock);
	if (update->relay_only)
		mt6761_color_head(&p, 0x20, mt6761_gamma_relay(&update->next), 1);
	else
		mt6761_gamma_program(&update->next, &p);
	error = mt6761_color_append_locked(&update->head, &p, packet);
	mutex_unlock(&io->lock);
	return error;
}
EXPORT_SYMBOL_GPL(mtk_gamma_mt6761_append);

int mtk_gamma_mt6761_complete(struct mtk_gamma_mt6761_update *update, bool applied)
{
	struct mt6761_gamma_state *s;
	struct mt6761_color_io *io;
	bool publish;
	int error;

	if (!update)
		return -EINVAL;
	io = update->head.io;
	s = container_of(io, struct mt6761_gamma_state, io);
	mutex_lock(&io->lock);
	error = mt6761_color_finish_locked(&update->head, applied, &publish);
	if (publish)
		s->cache = update->next;
	mutex_unlock(&io->lock);
	kfree(update);
	mt6761_color_put(io);
	return error;
}
EXPORT_SYMBOL_GPL(mtk_gamma_mt6761_complete);

static int mt6761_gamma_size(struct device *dev, u32 w, u32 h,
			     struct cmdq_pkt *packet, bool enable)
{
	struct mt6761_gamma_state *s;
	struct mt6761_color_program p = {};
	int error;

	if (!w || !h || w > 8191 || h > 8191)
		return -EINVAL;
	s = mt6761_gamma_get(dev);
	if (!s)
		return -ENODEV;
	mt6761_color_head(&p, 0x30, w << 16 | h, ~0U);
	if (enable) {
		/* Original GAMMA_ROUND_CORNER explicitly disables its mask mode. */
		mt6761_color_head(&p, 0x34, 0, ~0U);
		mt6761_color_head(&p, 0, 1, 1);
	}
	mutex_lock(&s->io.lock);
	error = mt6761_color_program_locked(&s->io, &p, packet, true);
	mutex_unlock(&s->io.lock);
	mt6761_color_put(&s->io);
	return error;
}

int mtk_gamma_mt6761_config(struct device *dev, u32 width, u32 height, struct cmdq_pkt *packet)
{
	return mt6761_gamma_size(dev, width, height, packet, true);
}
EXPORT_SYMBOL_GPL(mtk_gamma_mt6761_config);

int mtk_gamma_mt6761_partial(struct device *dev, u32 width, u32 height, struct cmdq_pkt *packet)
{
	return mt6761_gamma_size(dev, width, height, packet, false);
}
EXPORT_SYMBOL_GPL(mtk_gamma_mt6761_partial);

int mtk_gamma_mt6761_clock_disable(struct device *dev)
{
	struct mt6761_gamma_state *s = mt6761_gamma_get(dev);
	int error;

	if (!s)
		return -ENODEV;
	error = mt6761_color_clock_disable(&s->io);
	mt6761_color_put(&s->io);
	return error;
}
EXPORT_SYMBOL_GPL(mtk_gamma_mt6761_clock_disable);

static int mt6761_gamma_clock_enable(struct device *dev)
{
	struct mt6761_gamma_state *s = mt6761_gamma_get(dev);
	int error;

	if (!s)
		return -ENODEV;
	error = mt6761_color_clock_enable(&s->io);
	mt6761_color_put(&s->io);
	return error;
}

static int mt6761_gamma_start_stop(struct device *dev, bool start)
{
	struct mt6761_gamma_state *s = mt6761_gamma_get(dev);
	struct mt6761_color_program p = {};
	u8 active;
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
	active = s->cache.active;
	if (start) {
		/* Preserve DRM ownership; original vendor start always selects0. */
		if (active != 2)
			s->cache.active = 0;
		mt6761_gamma_program(&s->cache, &p);
		s->cache.active = active;
	} else {
		mt6761_color_head(&p, 8, 0, ~0U);
		mt6761_color_head(&p, 0, 0, ~0U);
		mt6761_color_head(&p, 12, 0, ~0U);
	}
	error = mt6761_color_program_locked(&s->io, &p, NULL, false);
	if (!error) {
		s->io.running = start;
		if (start && active == 1) {
			s->cache.active = 0;
			s->io.generation++;
		}
	}
unlock:
	mutex_unlock(&s->io.lock);
	mt6761_color_put(&s->io);
	return error;
}

static void mt6761_gamma_release(struct mt6761_color_io *io)
{
	struct mt6761_gamma_state *s = container_of(io, struct mt6761_gamma_state, io);

	kfree(s);
}

static struct mt6761_gamma_state *mt6761_gamma_create(struct device *dev,
						      struct clk *clk, void __iomem *regs)
{
	struct mt6761_gamma_state *s;

	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return NULL;
	mt6761_color_init(&s->io, dev, clk, regs, mt6761_gamma_release);
	mt6761_gamma_identity(s->cache.vendor[0]);
	memcpy(s->cache.vendor[1], s->cache.vendor[0], sizeof(s->cache.vendor[0]));
	memcpy(s->cache.drm, s->cache.vendor[0], sizeof(s->cache.drm));
	return s;
}

static void mt6761_gamma_remove_state(struct mt6761_gamma_state *s)
{
	mt6761_color_cleanup(&s->io);
	mt6761_color_owner_put(&s->io);
}

#endif
