/* SPDX-License-Identifier: GPL-2.0-only */
/* Include after the native AAL adapter in the MediaTek display PWM driver. */
#include "mt6761-pwm-handoff.h"

struct mt6761_aal_bl *mt6761_pwm_adopt(struct pwm_device *pwm,
				       mt6761_aal_bl_refresh_fn refresh, void *context)
{
	struct pwm_state cached, live = {};
	struct mt6761_aal_bl *bl;
	struct mtk_disp_pwm *mdp;
	u32 con0, con1, width, divider;
	u64 rate;
	int ret;

	if (!pwm || !refresh || pwm->hwpwm || pwm->chip->ops != &mtk_disp_pwm_ops)
		return ERR_PTR(-EINVAL);
	mdp = to_mtk_disp_pwm(pwm->chip);
	if (!mdp->data->mt6761)
		return ERR_PTR(-ENODEV);
	pwm_get_state(pwm, &cached);
	if (!cached.enabled || cached.polarity != PWM_POLARITY_NORMAL)
		return ERR_PTR(-EINVAL);

	bl = kzalloc(sizeof(*bl), GFP_KERNEL);
	if (!bl)
		return ERR_PTR(-ENOMEM);

	mutex_lock(&mdp->lock);
	ret = -EBUSY;
	if (mdp->aal_owner || mdp->aal_leased || mdp->shutting_down || mdp->suspended)
		goto fail;
	/* Request-time get_state must have pinned the original clock pair. */
	if (!mdp->clocks_owned || !mdp->enabled)
		goto fail;
	ret = mtk_disp_pwm_get_state_locked(pwm->chip, pwm, &live);
	if (ret)
		goto fail;
	ret = -EAGAIN;
	if (!live.enabled || live.period != cached.period ||
	    live.duty_cycle != cached.duty_cycle || live.polarity != cached.polarity)
		goto fail;

	con0 = readl(mdp->base + mdp->data->con0);
	con1 = readl(mdp->base + mdp->data->con1);
	divider = FIELD_GET(PWM_CLKDIV_MASK, con0);
	width = FIELD_GET(PWM_HIGH_WIDTH_MASK, con1);
	if (readl(mdp->base + mdp->data->commit) || !(readl(mdp->base) & 1))
		goto fail;
	rate = clk_get_rate(mdp->clk_main);
	/* LK leaves divider 0, while Android uses 3. Check the inherited
	 * waveform against its own divider before handing it to AAL.
	 */
	if ((divider != 0 && divider != 3) || !rate ||
	    live.duty_cycle != DIV64_U64_ROUND_UP((divider + 1ULL) * width * NSEC_PER_SEC, rate) ||
	    live.period != DIV64_U64_ROUND_UP((divider + 1ULL) * 1024 * NSEC_PER_SEC, rate))
		goto fail;
	ret = -EOPNOTSUPP;
	if ((con1 & 0x3ff) != 1023 || !width || width > 1023)
		goto fail;

	/* Clipping makes raw width ambiguous. Seed only the enable cache.
	 * The first real request must still program the requested level.
	 */
	bl->pwm = pwm;
	bl->mdp = mdp;
	bl->refresh = refresh;
	bl->context = context;
	bl->maximum = 1023;
	bl->requested = -1;
	bl->enable_cache = 1;
	bl->cpu_enabled = true;
	bl->lk_divider = divider == 0;
	bl->force_reprogram = true;
	bl->leased = true;
	mdp->aal_owner = bl;
	mdp->aal_leased = true;
	mutex_unlock(&mdp->lock);
	return bl;

fail:
	mutex_unlock(&mdp->lock);
	kfree(bl);
	return ERR_PTR(ret);
}
EXPORT_SYMBOL_GPL(mt6761_pwm_adopt);

int mt6761_pwm_handoff_return(struct mt6761_aal_bl *bl)
{
	struct mtk_disp_pwm *mdp = bl->mdp;
	int ret = 0;

	mutex_lock(&mdp->lock);
	if (mdp->aal_owner != bl || !bl->leased || !mdp->aal_leased ||
	    !mdp->clocks_owned || !pwm_is_enabled(bl->pwm)) {
		ret = -EINVAL;
	} else if (bl->pending) {
		ret = -EBUSY;
	} else {
		mdp->aal_owner = NULL;
		mdp->aal_leased = false;
	}
	mutex_unlock(&mdp->lock);
	if (!ret)
		kfree(bl);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6761_pwm_handoff_return);
