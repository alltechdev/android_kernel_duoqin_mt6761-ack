/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6761 native OVL implementation, Copyright 2026 alltechdev.
 * Hardware contracts derived from MediaTek ddp_ovl.c, Copyright (c) 2019 MediaTek Inc.
 * Included once after the complete native OVL context definition.
 */
#ifndef MT6761_OVL_IMPL_H
#define MT6761_OVL_IMPL_H

#define MT6761_OVL_ERROR_IRQ 0x21e0
#define MT6761_OVL_START_IRQ 0x61e0
#define MT6761_OVL_LC_ENABLE BIT(4)
#define MT6761_OVL_EXT_CON 0x324
#define MT6761_OVL_SECURE 0xfc0

struct mt6761_ovl_command {
	u32 offset;
	u32 value;
	u32 mask;
};

struct mt6761_ovl_program {
	struct mt6761_ovl_command commands[64];
	unsigned int count;
	bool overflow;
};

static unsigned int mtk_ovl_fmt_convert(struct mtk_disp_ovl *ovl,
					struct mtk_plane_state *state);

static void mt6761_ovl_add(struct mt6761_ovl_program *p, u32 offset, u32 value, u32 mask)
{
	if (WARN_ON(p->count >= ARRAY_SIZE(p->commands))) {
		p->overflow = true;
		return;
	}
	p->commands[p->count++] = (struct mt6761_ovl_command) { offset, value, mask };
}

/* Caller holds the lifecycle mutex and owns a packet not submitted to GCE. */
static int mt6761_ovl_submit(struct mtk_disp_ovl *ovl,
			     const struct mt6761_ovl_program *p, struct cmdq_pkt *packet)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	size_t checkpoint = 0;
#endif
	size_t bytes = 0;
	unsigned int i;

	if (p->overflow)
		return -E2BIG;
	if (!ovl->users)
		return -EHOSTDOWN;
	if (packet) {
		if (!IS_REACHABLE(CONFIG_MTK_CMDQ) || !ovl->cmdq_valid)
			return -EOPNOTSUPP;
		for (i = 0; i < p->count; i++) {
			const struct mt6761_ovl_command *c = &p->commands[i];

			if (c->offset % 4 || c->offset + 4 > ovl->cmdq_reg.size ||
			    ovl->cmdq_reg.offset % 4 || ovl->cmdq_reg.offset > 0xffff - c->offset)
				return -ERANGE;
			bytes += CMDQ_INST_SIZE * (c->mask == ~0U ? 1 : 2);
		}
		if (!packet->va_base || packet->cmd_buf_size > packet->buf_size ||
		    packet->cmd_buf_size % CMDQ_INST_SIZE ||
		    bytes > packet->buf_size - packet->cmd_buf_size)
			return -ENOSPC;
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
		checkpoint = packet->cmd_buf_size;
#endif
	}
	for (i = 0; i < p->count; i++) {
		const struct mt6761_ovl_command *c = &p->commands[i];

		if (packet) {
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
			int error = cmdq_pkt_write_mask(packet, ovl->cmdq_reg.subsys,
						   ovl->cmdq_reg.offset + c->offset,
						   c->value, c->mask);
			if (error) {
				packet->cmd_buf_size = checkpoint;
				return error;
			}
#else
			return -EOPNOTSUPP;
#endif
		} else {
			u32 value = c->value;

			if (c->mask != ~0U)
				value = (readl(ovl->regs + c->offset) & ~c->mask) |
					(c->value & c->mask);
			writel(value, ovl->regs + c->offset);
		}
	}
	return 0;
}

static int mt6761_ovl_apply(struct mtk_disp_ovl *ovl,
			    const struct mt6761_ovl_program *p, struct cmdq_pkt *packet)
{
	int error;

	mutex_lock(&ovl->lock);
	error = mt6761_ovl_submit(ovl, p, packet);
	mutex_unlock(&ovl->lock);
	return error;
}

static void mt6761_ovl_add_golden(struct mtk_disp_ovl *ovl,
				  struct mt6761_ovl_program *p, bool realtime)
{
	unsigned int i, physical = ovl->data->layer_nr == 3 ? 4 : 2;
	u32 greq = realtime ? 7 : 1, packed = 0;

	for (i = 0; i < physical; i++)
		mt6761_ovl_add(p, 0xc8 + i * 0x20, realtime ? 0x3ff03ff : 0xe003ff, ~0U);
	for (i = 0; i < physical; i++)
		mt6761_ovl_add(p, 0xd0 + i * 0x20, 192 << 16, ~0U);
	for (i = 0; i < physical; i++)
		mt6761_ovl_add(p, 0x1e0 + i * 4, realtime ? 0x203f007f : 0x200f000f, ~0U);
	for (i = 0; i < physical; i++)
		packed |= greq << (4 * i);
	mt6761_ovl_add(p, 0x1f8, 0xf1ff0000 | packed, ~0U);
	/* The original2-layer driver also writes the third urgent field. */
	if (physical == 2)
		packed |= greq << 8;
	mt6761_ovl_add(p, 0x1fc, packed, ~0U);
	mt6761_ovl_add(p, 0x20c, realtime ? 0x8040 : 0xa040, ~0U);
	for (i = 0; i < physical; i++)
		mt6761_ovl_add(p, 0x210 + i * 4, realtime ? 0 : 0x18000, ~0U);
	for (i = 0; i < physical; i++)
		mt6761_ovl_add(p, 0x220 + i * 4, realtime ? 0x80000000 : 0x80090000, ~0U);
	mt6761_ovl_add(p, 0x2a0, 0, ~0U);
	mt6761_ovl_add(p, 0x2a4, 0, ~0U);
	mt6761_ovl_add(p, DISP_REG_OVL_EN, realtime ? 0 : BIT(18), BIT(18));
	mt6761_ovl_add(p, DISP_REG_OVL_EN, realtime ? 0 : BIT(19), BIT(19));
}

int mtk_ovl_mt6761_golden_config(struct device *dev, bool realtime,
				 struct cmdq_pkt *packet)
{
	struct mtk_disp_ovl *ovl = dev_get_drvdata(dev);
	struct mt6761_ovl_program p = {};

	if (!ovl->data->mt6761)
		return -EOPNOTSUPP;
	mt6761_ovl_add_golden(ovl, &p, realtime);
	return mt6761_ovl_apply(ovl, &p, packet);
}

static int mt6761_ovl_geometry(struct mtk_plane_state *state,
			       struct mt6761_ovl_window *window)
{
	struct mtk_plane_pending_state *s = &state->pending;
	const struct drm_format_info *format = drm_format_info(s->format);
	struct mt6761_ovl_geometry geometry;

	if (!format || format->num_planes != 1 || s->modifier != DRM_FORMAT_MOD_LINEAR)
		return -EINVAL;
	geometry = (struct mt6761_ovl_geometry) {
		.addr = s->addr, .pitch = s->pitch, .width = s->width, .height = s->height,
		.x = s->x, .y = s->y, .source_x = state->base.src.x1 >> 16,
		.cpp = format->cpp[0], .rotation = s->rotation, .yuv = format->is_yuv,
	};
	return mt6761_ovl_check_geometry(&geometry, window);
}

static int mt6761_ovl_yuv_matrix(const struct drm_plane_state *state)
{
	if (state->color_encoding == DRM_COLOR_YCBCR_BT601)
		return state->color_range == DRM_COLOR_YCBCR_FULL_RANGE ? 4 : 6;
	if (state->color_encoding == DRM_COLOR_YCBCR_BT709 &&
	    state->color_range == DRM_COLOR_YCBCR_LIMITED_RANGE)
		return 7;
	return -EINVAL;
}

static int mt6761_ovl_pack_layer(struct mtk_disp_ovl *ovl, unsigned int phy, int ext,
				 struct mtk_plane_state *state, struct mt6761_ovl_program *p)
{
	struct mtk_plane_pending_state *s = &state->pending;
	const struct drm_format_info *format = drm_format_info(s->format);
	struct mt6761_ovl_window window;
	u32 con, pitch, offset, clear, address;
	unsigned int i;
	int error;

	for (i = 0; i < ARRAY_SIZE(mt6761_formats); i++)
		if (mt6761_formats[i] == s->format)
			break;
	if (i == ARRAY_SIZE(mt6761_formats))
		return -EINVAL;
	error = mt6761_ovl_geometry(state, &window);
	if (error)
		return error;
	con = mtk_ovl_fmt_convert(ovl, state) | window.flips | OVL_CON_AEN |
		mt6761_ovl_alpha_to_u8(state->base.alpha);
	if (format->is_yuv) {
		int matrix = mt6761_ovl_yuv_matrix(&state->base);

		if (matrix < 0)
			return matrix;
		con = (con & ~GENMASK(19, 16)) | matrix << 16;
	}
	if (!state->base.fb || !state->base.fb->obj[0] ||
	    state->base.fb->format->format != s->format ||
	    state->base.fb->modifier != DRM_FORMAT_MOD_LINEAR ||
	    (state->base.src_x | state->base.src_y |
	     state->base.src_w | state->base.src_h) & 0xffff)
		return -EINVAL;
	{
		const struct drm_gem_object *object = state->base.fb->obj[0];
		const struct mtk_gem_obj *gem = to_mtk_gem_obj(state->base.fb->obj[0]);

		/* Include aligned YUV padding and every reflected row in BO bounds. */
		if (window.start < gem->dma_addr || window.end < gem->dma_addr ||
		    (u64)window.end - gem->dma_addr >= object->size)
			return -ERANGE;
	}

	pitch = s->pitch;
	if (state->base.pixel_blend_mode == DRM_MODE_BLEND_PIXEL_NONE || !format->has_alpha)
		pitch |= OVL_CONST_BLEND;
	offset = ext < 0 ? phy * 0x20 : 0x300 + (u32)ext * 0x20;
	clear = ext < 0 ? 0x25c + phy * 4 : 0x390 + (u32)ext * 4;
	address = ext < 0 ? 0xf40 + phy * 0x20 : 0xfb0 + (u32)ext * 4;
	mt6761_ovl_add(p, 0x3c + offset, s->y << 16 | s->x, ~0U);
	mt6761_ovl_add(p, 0x4c + offset, window.clip, ~0U);
	mt6761_ovl_add(p, 0xc0 + phy * 0x20, 1, ~0U);
	mt6761_ovl_add(p, 0x30 + offset, con, ~0U);
	mt6761_ovl_add(p, clear, 0xff000000, ~0U);
	mt6761_ovl_add(p, 0x38 + offset, s->height << 16 | window.width, ~0U);
	mt6761_ovl_add(p, address, window.addr, ~0U);
	mt6761_ovl_add(p, MT6761_OVL_SECURE, 0, ~0U);
	mt6761_ovl_add(p, 0x34 + offset, 0, ~0U);
	mt6761_ovl_add(p, 0x44 + offset, pitch, ~0U);
	return 0;
}

int mtk_ovl_mt6761_layer_config(struct device *dev, unsigned int idx,
				struct mtk_plane_state *state, struct cmdq_pkt *packet)
{
	struct mtk_disp_ovl *ovl = dev_get_drvdata(dev);
	struct mt6761_ovl_program p = {};
	int error;

	if (!ovl->data->mt6761 || idx >= ovl->data->layer_nr)
		return -EINVAL;
	if (!state->pending.enable) {
		mt6761_ovl_add(&p, DISP_REG_OVL_SRC_CON, 0, BIT(idx));
		mt6761_ovl_add(&p, DISP_REG_OVL_RDMA_CTRL(idx), 0, ~0U);
	} else {
		error = mt6761_ovl_pack_layer(ovl, idx, -1, state, &p);
		if (error)
			return error;
		mt6761_ovl_add(&p, DISP_REG_OVL_SRC_CON, BIT(idx), BIT(idx));
	}
	return mt6761_ovl_apply(ovl, &p, packet);
}

int mtk_ovl_mt6761_ext_config(struct device *dev, unsigned int ext, unsigned int phy,
			      struct mtk_plane_state *state, struct cmdq_pkt *packet)
{
	struct mtk_disp_ovl *ovl = dev_get_drvdata(dev);
	struct mt6761_ovl_program p = {};
	u32 mask, value;
	int error;

	/* Extended slot2 on OVL0 belongs to the reserved corner consumer. */
	if (!ovl->data->mt6761 || phy >= ovl->data->layer_nr || ext >= 3 ||
	    (ovl->data->layer_nr == 3 && ext == 2))
		return -EINVAL;
	mask = BIT(ext) | 0xf << (16 + 4 * ext);
	value = 0;
	if (state->pending.enable) {
		error = mt6761_ovl_pack_layer(ovl, phy, ext, state, &p);
		if (error)
			return error;
		value = BIT(ext) | phy << (16 + 4 * ext);
	}
	mt6761_ovl_add(&p, MT6761_OVL_EXT_CON, value, mask);
	return mt6761_ovl_apply(ovl, &p, packet);
}

int mtk_ovl_mt6761_config_lc(struct device *dev, bool enabled, unsigned int x,
			     unsigned int y, unsigned int w, unsigned int h,
			    struct cmdq_pkt *packet)
{
	struct mtk_disp_ovl *ovl = dev_get_drvdata(dev);
	struct mt6761_ovl_program p = {};

	if (!ovl->data->mt6761)
		return -EOPNOTSUPP;
	if (enabled && (!w || !h || w > 4095 || h > 4095 ||
			x > 4095 || y > 4095 || x + w > 4095 || y + h > 4095))
		return -EINVAL;
	mt6761_ovl_add(&p, DISP_REG_OVL_DATAPATH_CON, 0, OVL_BGCLR_SEL_IN);
	if (enabled) {
		mt6761_ovl_add(&p, 0x280, 2 << 28, GENMASK(29, 28));
		mt6761_ovl_add(&p, 0x290, 0, GENMASK(2, 0));
		mt6761_ovl_add(&p, 0x280, 0, OVL_CON_AEN);
		mt6761_ovl_add(&p, 0x288, h << 16 | w, ~0U);
		mt6761_ovl_add(&p, 0x28c, y << 16 | x, ~0U);
	} else {
		mt6761_ovl_add(&p, 0x280, 0, GENMASK(29, 28));
	}
	mt6761_ovl_add(&p, DISP_REG_OVL_SRC_CON,
		       enabled ? MT6761_OVL_LC_ENABLE : 0, MT6761_OVL_LC_ENABLE);
	return mt6761_ovl_apply(ovl, &p, packet);
}

static int mt6761_ovl_clock_enable(struct mtk_disp_ovl *ovl)
{
	u32 status;
	int error;

	mutex_lock(&ovl->lock);
	if (ovl->users) {
		ovl->users++;
		error = 0;
		goto unlock;
	}
	error = pm_runtime_resume_and_get(ovl->dev);
	if (error < 0)
		goto unlock;
	error = clk_prepare_enable(ovl->clk);
	if (error)
		goto put_pm;
	writel(0, ovl->regs + DISP_REG_OVL_INTEN);
	writel(1, ovl->regs + DISP_REG_OVL_RST);
	writel(0, ovl->regs + DISP_REG_OVL_RST);
	/* Unlike the old source loop, reread status on every bounded poll. */
	error = readl_poll_timeout(ovl->regs + 0x240, status, status & 3, 10, 20000);
	if (error) {
		clk_disable_unprepare(ovl->clk);
		goto put_pm;
	}
	writel(0, ovl->regs + DISP_REG_OVL_INTSTA);
	ovl->users = 1;
	enable_irq(ovl->irq);
	ovl->irq_enabled = true;
	goto unlock;
put_pm:
	pm_runtime_put(ovl->dev);
unlock:
	mutex_unlock(&ovl->lock);
	return error;
}

static void mt6761_ovl_clock_disable(struct mtk_disp_ovl *ovl)
{
	unsigned long flags;

	mutex_lock(&ovl->lock);
	if (WARN_ON(!ovl->users) || --ovl->users)
		goto unlock;
	/* Close vblank MMIO before draining the IRQ with clocks still on. */
	spin_lock_irqsave(&ovl->irq_lock, flags);
	ovl->running = false;
	spin_unlock_irqrestore(&ovl->irq_lock, flags);
	if (ovl->irq_enabled) {
		disable_irq(ovl->irq);
		ovl->irq_enabled = false;
	}
	writel(0, ovl->regs + DISP_REG_OVL_INTEN);
	writel(0, ovl->regs + DISP_REG_OVL_EN);
	writel(0, ovl->regs + DISP_REG_OVL_INTSTA);
	clk_disable_unprepare(ovl->clk);
	pm_runtime_put(ovl->dev);
unlock:
	mutex_unlock(&ovl->lock);
}

static int mt6761_ovl_start_stop(struct mtk_disp_ovl *ovl, bool start)
{
	struct mt6761_ovl_program p = {};
	unsigned long flags;
	int error;

	mutex_lock(&ovl->lock);
	/* This short CPU-only program owns INTEN alongside DRM vblank. */
	spin_lock_irqsave(&ovl->irq_lock, flags);
	if (start) {
		mt6761_ovl_add(&p, DISP_REG_OVL_EN, 1, 1);
		mt6761_ovl_add(&p, DISP_REG_OVL_EN, BIT(10), BIT(10));
		mt6761_ovl_add(&p, DISP_REG_OVL_INTEN,
			       MT6761_OVL_START_IRQ |
			      (ovl->vblank_enabled ? OVL_FME_CPL_INT : 0), ~0U);
		mt6761_ovl_add(&p, DISP_REG_OVL_DATAPATH_CON, 1, 1);
		mt6761_ovl_add(&p, DISP_REG_OVL_DATAPATH_CON, 0, BIT(3));
		mt6761_ovl_add(&p, DISP_REG_OVL_DATAPATH_CON, BIT(24), BIT(24));
		mt6761_ovl_add(&p, DISP_REG_OVL_DATAPATH_CON, BIT(26), BIT(26));
	} else {
		mt6761_ovl_add(&p, DISP_REG_OVL_INTEN, 0, ~0U);
		mt6761_ovl_add(&p, DISP_REG_OVL_EN, 0, 1);
		mt6761_ovl_add(&p, DISP_REG_OVL_INTSTA, 0, ~0U);
	}
	error = mt6761_ovl_submit(ovl, &p, NULL);
	if (!error)
		ovl->running = start;
	spin_unlock_irqrestore(&ovl->irq_lock, flags);
	mutex_unlock(&ovl->lock);
	return error;
}

static void mt6761_ovl_vblank(struct mtk_disp_ovl *ovl, bool enabled)
{
	unsigned long flags;

	/* DRM holds vbl_lock. Cache requests until start publishes running. */
	spin_lock_irqsave(&ovl->irq_lock, flags);
	ovl->vblank_enabled = enabled;
	if (ovl->running) {
		u32 value = readl(ovl->regs + DISP_REG_OVL_INTEN);

		value = (value & ~OVL_FME_CPL_INT) | (enabled ? OVL_FME_CPL_INT : 0);
		writel(value, ovl->regs + DISP_REG_OVL_INTEN);
	}
	spin_unlock_irqrestore(&ovl->irq_lock, flags);
}

int mtk_ovl_mt6761_config(struct device *dev, unsigned int w, unsigned int h,
			  unsigned int bpc, bool realtime,
			  struct cmdq_pkt *packet)
{
	struct mtk_disp_ovl *ovl = dev_get_drvdata(dev);
	struct mt6761_ovl_program p = {};

	if (!ovl->data->mt6761 || bpc != 8)
		return -EOPNOTSUPP;
	if (!w || !h || w > 4095 || h > 4095)
		return -EINVAL;
	mt6761_ovl_add(&p, DISP_REG_OVL_ROI_SIZE, h << 16 | w, ~0U);
	mt6761_ovl_add(&p, DISP_REG_OVL_ROI_BGCLR, 0xff000000, ~0U);
	mt6761_ovl_add(&p, 0x288, w, GENMASK(12, 0));
	mt6761_ovl_add(&p, 0x288, h << 16, GENMASK(28, 16));
	mt6761_ovl_add_golden(ovl, &p, realtime);
	return mt6761_ovl_apply(ovl, &p, packet);
}

static int mt6761_ovl_layer_switch(struct mtk_disp_ovl *ovl, unsigned int idx,
				   bool enabled, struct cmdq_pkt *packet)
{
	struct mt6761_ovl_program p = {};

	if (idx >= ovl->data->layer_nr)
		return -EINVAL;
	mt6761_ovl_add(&p, DISP_REG_OVL_SRC_CON, enabled ? BIT(idx) : 0, BIT(idx));
	mt6761_ovl_add(&p, DISP_REG_OVL_RDMA_CTRL(idx), enabled, ~0U);
	return mt6761_ovl_apply(ovl, &p, packet);
}

int mtk_ovl_mt6761_config_dim(struct device *dev, unsigned int idx,
			      const struct mtk_ovl_mt6761_dim *dim,
			     struct cmdq_pkt *packet)
{
	struct mtk_disp_ovl *ovl = dev_get_drvdata(dev);
	struct mt6761_ovl_program p = {};
	u32 offset = idx * 0x20;

	if (!ovl->data->mt6761 || idx >= ovl->data->layer_nr)
		return -EINVAL;
	if (!dim->enabled)
		return mt6761_ovl_layer_switch(ovl, idx, false, packet);
	if (!dim->width || !dim->height || dim->width > 4095 || dim->height > 4095 ||
	    dim->x > 4095 || dim->y > 4095 || dim->x + dim->width > 4095 ||
	    dim->y + dim->height > 4095)
		return -EINVAL;
	/* Stock RESERVED source forces packed RGB888 and never reads memory. */
	mt6761_ovl_add(&p, 0x3c + offset, dim->y << 16 | dim->x, ~0U);
	mt6761_ovl_add(&p, 0x4c + offset, 0, ~0U);
	mt6761_ovl_add(&p, 0xc0 + offset, 1, ~0U);
	mt6761_ovl_add(&p, 0x30 + offset, 0x11001100 | mt6761_ovl_alpha_to_u8(dim->alpha), ~0U);
	mt6761_ovl_add(&p, 0x25c + idx * 4, 0xff000000 | (dim->color & 0xffffff), ~0U);
	mt6761_ovl_add(&p, 0x38 + offset, dim->height << 16 | dim->width, ~0U);
	mt6761_ovl_add(&p, 0xf40 + offset, 0, ~0U);
	mt6761_ovl_add(&p, MT6761_OVL_SECURE, 0, ~0U);
	mt6761_ovl_add(&p, 0x34 + offset, 0, ~0U);
	mt6761_ovl_add(&p, 0x44 + offset, 0, ~0U);
	mt6761_ovl_add(&p, DISP_REG_OVL_SRC_CON, BIT(idx), BIT(idx));
	return mt6761_ovl_apply(ovl, &p, packet);
}

int mtk_ovl_mt6761_config_corner(struct device *dev,
				 const struct mtk_ovl_mt6761_corner *corner,
				struct cmdq_pkt *packet)
{
	struct mtk_disp_ovl *ovl = dev_get_drvdata(dev);
	struct mt6761_ovl_program p = {};
	unsigned int i;

	if (!ovl->data->mt6761 || ovl->data->layer_nr != 3)
		return -EOPNOTSUPP;
	if (corner->enabled) {
		for (i = 0; i < 2; i++) {
			struct mt6761_ovl_geometry g = {
				.addr = i ? corner->bottom_addr : corner->top_addr,
				.pitch = corner->pitch, .width = corner->width,
				.height = i ? corner->bottom_height : corner->top_height,
				.y = i ? corner->bottom_y : corner->top_y, .cpp = 2,
			};
			struct mt6761_ovl_window window;
			u32 offset = i ? 0x340 : 0x60;
			int error = mt6761_ovl_check_geometry(&g, &window);

			if (error)
				return error;
			mt6761_ovl_add(&p, 0x3c + offset, g.y << 16, ~0U);
			mt6761_ovl_add(&p, 0x4c + offset, 0, ~0U);
			mt6761_ovl_add(&p, 0x120, 1, ~0U);
			mt6761_ovl_add(&p, 0x30 + offset, BIT(23) | (4 << 12) | 0x1ff, ~0U);
			mt6761_ovl_add(&p, i ? 0x398 : 0x268, 0xff000000, ~0U);
			mt6761_ovl_add(&p, 0x38 + offset, g.height << 16 | g.width, ~0U);
			mt6761_ovl_add(&p, i ? 0xfb8 : 0xfa0, window.addr, ~0U);
			mt6761_ovl_add(&p, MT6761_OVL_SECURE, 0, ~0U);
			mt6761_ovl_add(&p, 0x34 + offset, 0, ~0U);
			mt6761_ovl_add(&p, 0x44 + offset, corner->pitch | 0x80840000, ~0U);
		}
	}
	mt6761_ovl_add(&p, DISP_REG_OVL_SRC_CON, corner->enabled ? BIT(3) : 0, BIT(3));
	mt6761_ovl_add(&p, MT6761_OVL_EXT_CON,
		       corner->enabled ? BIT(2) | (3 << 24) : 0, BIT(2) | GENMASK(27, 24));
	if (!corner->enabled)
		mt6761_ovl_add(&p, 0x120, 0, ~0U);
	return mt6761_ovl_apply(ovl, &p, packet);
}

#endif
