// SPDX-License-Identifier: GPL-2.0-only
/*
 * Native MT6761 AAL backlight adapter, Copyright 2026 alltechdev.
 * Adapted from MediaTek display PWM policy, Copyright 2015 MediaTek Inc.
 * Legacy LED policy, Copyright (C) 2018 MediaTek Inc.
 * Include in pwm-mtk-disp.c after its private helpers; not a second controller.
 */
#include <linux/soc/mediatek/mtk-cmdq.h>
#include "mt6761-aal-backlight.h"
#include "../f21-pwm-backlight-policy.h"

struct mt6761_aal_bl {
	struct pwm_device *pwm;
	struct mtk_disp_pwm *mdp;
	mt6761_aal_bl_refresh_fn refresh;
	void *context;
	s32 requested, pending_request, enable_cache;
	u32 maximum, pending_width;
	bool has_request, cache_valid, leased, faulted, force_reprogram, cpu_enabled;
	bool lk_divider;
	struct cmdq_pkt *pending;
};

static s32 mt6761_aal_bl_clamp(s32 level)
{
	return level < 0 ? 0 : level > 1023 ? 1023 : level;
}

static int mt6761_aal_bl_ready(struct mt6761_aal_bl *bl)
{
	if (bl->mdp->aal_owner != bl)
		return -ENODEV;
	if (!bl->leased)
		return -EHOSTDOWN;
	if (bl->faulted)
		return -EIO;
	return 0;
}

/* PWM's special subsystem99 requires absolute WRITE_S, never normal subsys99.
 * SPR0 is scratch and is assigned before every use, matching fitted BSP support.
 */
static int mt6761_aal_bl_append(struct cmdq_pkt *pkt, u32 offset, u32 value, u32 mask)
{
#if IS_REACHABLE(CONFIG_MTK_CMDQ)
	u32 address = 0x1100e000 + offset;
	int ret = cmdq_pkt_assign(pkt, CMDQ_THR_SPR_IDX0, CMDQ_ADDR_HIGH(address));

	if (ret)
		return ret;
	if (mask == U32_MAX)
		return cmdq_pkt_write_s_value(pkt, CMDQ_THR_SPR_IDX0,
			CMDQ_ADDR_LOW(address), value);
	return cmdq_pkt_write_s_mask_value(pkt, CMDQ_THR_SPR_IDX0,
		CMDQ_ADDR_LOW(address), value, mask);
#else
	return -EOPNOTSUPP;
#endif
}

static void mt6761_aal_bl_output(struct mt6761_aal_bl *bl, bool enabled)
{
	/* The fitted stock EN software cache starts unknown(-1), independently
	 * of EN hardware readback. Configuration does not reset that cache.
	 */
	if (bl->enable_cache != enabled) {
		mtk_disp_pwm_update_bits(bl->mdp, 0, 1, enabled ? 1 : 0);
		bl->enable_cache = enabled;
	}
}

static void mt6761_aal_bl_off(struct mt6761_aal_bl *bl)
{
	struct mtk_disp_pwm *mdp = bl->mdp;

	mtk_disp_pwm_update_bits(mdp, 0x1c, PWM_HIGH_WIDTH_MASK, BIT(16));
	if (bl->enable_cache != 0 || readl(mdp->base) & 1)
		mtk_disp_pwm_update_bits(mdp, 0, 1, 0);
	bl->enable_cache = 0;
	writel(1, mdp->base + 0x0c);
	writel(0, mdp->base + 0x0c);
	mdp->enabled = bl->cpu_enabled = false;
}

static int mt6761_aal_bl_apply_locked(struct mt6761_aal_bl *bl, s32 level,
	struct cmdq_pkt *pkt, bool legacy)
{
	struct mtk_disp_pwm *mdp = bl->mdp;
	size_t checkpoint = pkt ? pkt->cmd_buf_size : 0;
	bool old_enabled, consume_force;
	u32 width;
	s32 old_enable_cache;
	int ret = mt6761_aal_bl_ready(bl);

	if (ret)
		return ret;
	/* The shared requested cache compares logical input, before mapping. */
	if (bl->cache_valid && bl->requested == level && !bl->force_reprogram)
		return 0;
	/* Stock OR short-circuits: a changed request does not consume force. */
	consume_force = bl->requested == level;
	if (bl->pending && bl->pending != pkt &&
	    !(legacy && !pkt && level == mt6761_aal_bl_clamp(bl->pending_request)))
		return -EBUSY;
	ret = f21_pwm_backlight_map(level, bl->maximum, &width);
	if (ret)
		return ret;
	if (pkt) {
		if (!IS_REACHABLE(CONFIG_MTK_CMDQ))
			return -EOPNOTSUPP;
		/* assign+mask+write_s, then assign+write_s for each commit. */
		if (!pkt->va_base || checkpoint > pkt->buf_size ||
		    checkpoint % CMDQ_INST_SIZE ||
		    7 * CMDQ_INST_SIZE > pkt->buf_size - checkpoint)
			return -ENOSPC;
	}
	old_enabled = !!(readl(mdp->base) & 1);
	old_enable_cache = bl->enable_cache;
	if (pkt)
		ret = mt6761_aal_bl_append(pkt, 0x1c, (width ? width : 1) << 16,
			PWM_HIGH_WIDTH_MASK);
	else
		mtk_disp_pwm_update_bits(mdp, 0x1c, PWM_HIGH_WIDTH_MASK,
			(width ? width : 1) << 16);
	if (ret)
		goto rollback;
	/* Actual fitted stock path changes EN by CPU even when duty is queued. */
	mt6761_aal_bl_output(bl, width != 0);
	if (pkt) {
		ret = mt6761_aal_bl_append(pkt, 0x0c, 1, U32_MAX);
		if (!ret)
			ret = mt6761_aal_bl_append(pkt, 0x0c, 0, U32_MAX);
		if (ret)
			goto rollback;
	}
	/* Keep LK's output intact through bind. Change the divider with the
	 * first accepted duty update, before CPU commit or CMDQ submission.
	 */
	if (bl->lk_divider) {
		mtk_disp_pwm_update_bits(mdp, 0x18, PWM_CLKDIV_MASK, 3 << 16);
		bl->lk_divider = false;
	}
	if (!pkt) {
		writel(1, mdp->base + 0x0c);
		writel(0, mdp->base + 0x0c);
	}
	mdp->enabled = bl->cpu_enabled = width != 0;
	bl->requested = level;
	bl->cache_valid = bl->has_request = true;
	if (consume_force)
		bl->force_reprogram = false;
	if (pkt) {
		bl->pending = pkt;
		bl->pending_request = level;
		bl->pending_width = width ? width : 1;
	}
	return 0;
rollback:
	if (pkt) {
		pkt->cmd_buf_size = checkpoint;
		if (!!(readl(mdp->base) & 1) != old_enabled)
			mtk_disp_pwm_update_bits(mdp, 0, 1, old_enabled ? 1 : 0);
		bl->enable_cache = old_enable_cache;
	}
	return ret;
}

struct mt6761_aal_bl *mt6761_aal_bl_create(struct pwm_device *pwm,
	mt6761_aal_bl_refresh_fn refresh, void *context)
{
	struct mt6761_aal_bl *bl;
	struct mtk_disp_pwm *mdp;
	struct pwm_state state;
	int ret;

	if (!pwm || !refresh || pwm->hwpwm || pwm->chip->ops != &mtk_disp_pwm_ops)
		return ERR_PTR(-EINVAL);
	if (pwm_is_enabled(pwm))
		return ERR_PTR(-EBUSY);
	mdp = to_mtk_disp_pwm(pwm->chip);
	if (!mdp->data->mt6761)
		return ERR_PTR(-ENODEV);
	ret = pwm_get_state_hw(pwm, &state);
	if (ret)
		return ERR_PTR(ret);
	if (state.enabled)
		return ERR_PTR(-EBUSY);
	bl = kzalloc(sizeof(*bl), GFP_KERNEL);
	if (!bl)
		return ERR_PTR(-ENOMEM);
	bl->pwm = pwm;
	bl->mdp = mdp;
	bl->refresh = refresh;
	bl->context = context;
	bl->requested = bl->enable_cache = -1;
	bl->maximum = 1023;
	mutex_lock(&mdp->lock);
	if (mdp->aal_owner || mdp->shutting_down || mdp->suspended) {
		mutex_unlock(&mdp->lock);
		kfree(bl);
		return ERR_PTR(-EBUSY);
	}
	mdp->aal_owner = bl;
	mutex_unlock(&mdp->lock);
	return bl;
}
EXPORT_SYMBOL_GPL(mt6761_aal_bl_create);

int mt6761_aal_bl_destroy(struct mt6761_aal_bl *bl)
{
	struct mtk_disp_pwm *mdp = bl->mdp;
	int ret = 0;

	mutex_lock(&mdp->lock);
	if (bl->leased || bl->pending)
		ret = -EBUSY;
	else if (mdp->aal_owner != bl)
		ret = -ENODEV;
	else
		mdp->aal_owner = NULL;
	mutex_unlock(&mdp->lock);
	if (!ret)
		kfree(bl);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6761_aal_bl_destroy);

int mt6761_aal_bl_acquire(struct mt6761_aal_bl *bl)
{
	struct mtk_disp_pwm *mdp = bl->mdp;
	int ret = 0;

	mutex_lock(&mdp->lock);
	if (mdp->aal_owner != bl) {
		ret = -ENODEV;
		goto out;
	}
	if (bl->leased) {
		ret = -EBUSY;
		goto out;
	}
	if (mdp->suspended || mdp->shutting_down) {
		ret = -EHOSTDOWN;
		goto out;
	}
	if (mdp->clocks_owned) {
		ret = -EBUSY;
		goto out;
	}
	ret = clk_prepare_enable(mdp->clk_main);
	if (ret)
		goto out;
	ret = clk_prepare_enable(mdp->clk_mm);
	if (ret) {
		clk_disable_unprepare(mdp->clk_main);
		goto out;
	}
	mdp->clocks_owned = mdp->aal_leased = bl->leased = true;
	mtk_disp_pwm_update_bits(mdp, 0x18, PWM_CLKDIV_MASK, 3 << 16);
	mtk_disp_pwm_update_bits(mdp, 0x1c, 0x3ff, 1023);
	bl->cache_valid = bl->faulted = false;
	bl->force_reprogram = true;
out:
	mutex_unlock(&mdp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6761_aal_bl_acquire);

int mt6761_aal_bl_release(struct mt6761_aal_bl *bl)
{
	struct mtk_disp_pwm *mdp = bl->mdp;
	int ret = 0;

	mutex_lock(&mdp->lock);
	if (!bl->leased) {
		ret = -EHOSTDOWN;
		goto out;
	}
	if (bl->pending) {
		ret = -EBUSY;
		goto out;
	}
	mt6761_aal_bl_off(bl);
	bl->cache_valid = false;
	mdp->clocks_owned = mdp->aal_leased = bl->leased = false;
	clk_disable_unprepare(mdp->clk_mm);
	clk_disable_unprepare(mdp->clk_main);
out:
	mutex_unlock(&mdp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6761_aal_bl_release);

int mt6761_aal_bl_apply(struct mt6761_aal_bl *bl, s32 level, struct cmdq_pkt *pkt)
{
	int ret;

	mutex_lock(&bl->mdp->lock);
	ret = mt6761_aal_bl_apply_locked(bl, level, pkt, false);
	mutex_unlock(&bl->mdp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6761_aal_bl_apply);

int mt6761_aal_bl_legacy(struct mt6761_aal_bl *bl, s32 level)
{
	int ret;

	level = mt6761_aal_bl_clamp(level);
	mutex_lock(&bl->mdp->lock);
	ret = mt6761_aal_bl_apply_locked(bl, level, NULL, true);
	mutex_unlock(&bl->mdp->lock);
	if (!ret)
		ret = bl->refresh(bl->context, 16, level ? 10 : 8);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6761_aal_bl_legacy);

int mt6761_aal_bl_get_max(struct mt6761_aal_bl *bl, s32 *maximum)
{
	if (!maximum)
		return -EINVAL;
	mutex_lock(&bl->mdp->lock);
	*maximum = bl->maximum;
	mutex_unlock(&bl->mdp->lock);
	return 0;
}
EXPORT_SYMBOL_GPL(mt6761_aal_bl_get_max);

int mt6761_aal_bl_set_max(struct mt6761_aal_bl *bl, u32 maximum)
{
	s32 level;
	int ret;

	if (maximum > 1023)
		return -EINVAL;
	mutex_lock(&bl->mdp->lock);
	ret = mt6761_aal_bl_ready(bl);
	if (!ret && bl->pending)
		ret = -EBUSY;
	if (!ret) {
		bl->maximum = maximum;
		bl->cache_valid = false;
		bl->force_reprogram = true;
		ret = mt6761_aal_bl_apply_locked(bl, bl->requested, NULL, false);
	}
	level = bl->requested;
	mutex_unlock(&bl->mdp->lock);
	if (!ret)
		ret = bl->refresh(bl->context, 16, level ? 10 : 8);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6761_aal_bl_set_max);

int mt6761_aal_bl_limit8(struct mt6761_aal_bl *bl, s32 maximum, int enable)
{
	/* CONFIG_MTK_AAL_SUPPORT's real setMaxbrightness ignores enable. */
	if (maximum < 0 || maximum > 255)
		return -EINVAL;
	return mt6761_aal_bl_set_max(bl, (1023U * maximum + 127) / 255);
}
EXPORT_SYMBOL_GPL(mt6761_aal_bl_limit8);

int mt6761_aal_bl_restore(struct mt6761_aal_bl *bl)
{
	int ret;

	mutex_lock(&bl->mdp->lock);
	ret = bl->has_request ? mt6761_aal_bl_apply_locked(bl, bl->requested, NULL, false) : -ENOENT;
	mutex_unlock(&bl->mdp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6761_aal_bl_restore);

int mt6761_aal_bl_complete(struct mt6761_aal_bl *bl, struct cmdq_pkt *pkt, int status)
{
	struct mtk_disp_pwm *mdp = bl->mdp;
	int ret = 0;

	mutex_lock(&mdp->lock);
	if (!pkt || bl->pending != pkt) {
		ret = -ENOENT;
		goto out;
	}
	/* The caller has drained/halted execution before these MMIO accesses. */
	bl->pending = NULL;
	if (!status &&
	    (FIELD_GET(PWM_HIGH_WIDTH_MASK, readl(mdp->base + 0x1c)) != bl->pending_width ||
	     !!(readl(mdp->base) & 1) != bl->cpu_enabled ||
	     readl(mdp->base + 0x0c)))
		status = -EIO;
	if (status) {
		mt6761_aal_bl_off(bl);
		bl->cache_valid = false;
		bl->faulted = bl->force_reprogram = true;
		ret = status < 0 ? status : -EIO;
	}
out:
	mutex_unlock(&mdp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6761_aal_bl_complete);

int mt6761_aal_bl_get_state(struct mt6761_aal_bl *bl, struct mt6761_aal_bl_state *state)
{
	if (!state)
		return -EINVAL;
	mutex_lock(&bl->mdp->lock);
	*state = (struct mt6761_aal_bl_state) {
		.requested = bl->requested, .maximum = bl->maximum,
		.enable_cache = bl->enable_cache,
		.has_request = bl->has_request, .cache_valid = bl->cache_valid,
		.force_reprogram = bl->force_reprogram, .requested_enabled = bl->cpu_enabled,
		.leased = bl->leased, .pending = !!bl->pending, .faulted = bl->faulted,
		.hardware_valid = bl->leased,
	};
	if (bl->leased) {
		state->raw_width = FIELD_GET(PWM_HIGH_WIDTH_MASK, readl(bl->mdp->base + 0x1c));
		state->enabled = !!(readl(bl->mdp->base) & 1);
	}
	mutex_unlock(&bl->mdp->lock);
	return 0;
}
EXPORT_SYMBOL_GPL(mt6761_aal_bl_get_state);
