// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek display pulse-width-modulation controller driver.
 * Copyright (c) 2015 MediaTek Inc.
 * Author: YH Huang <yh.huang@mediatek.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/slab.h>

#define DISP_PWM_EN		0x00

#define PWM_CLKDIV_SHIFT	16
#define PWM_CLKDIV_MAX		0x3ff
#define PWM_CLKDIV_MASK		(PWM_CLKDIV_MAX << PWM_CLKDIV_SHIFT)

#define PWM_PERIOD_BIT_WIDTH	12
#define PWM_PERIOD_MASK		((1 << PWM_PERIOD_BIT_WIDTH) - 1)

#define PWM_HIGH_WIDTH_SHIFT	16
#define PWM_HIGH_WIDTH_MASK	(0x1fff << PWM_HIGH_WIDTH_SHIFT)

struct mtk_pwm_data {
	u32 enable_mask;
	unsigned int con0;
	u32 con0_sel;
	unsigned int con1;

	bool has_commit;
	bool mt6761;
	unsigned int commit;
	unsigned int commit_mask;

	unsigned int bls_debug;
	u32 bls_debug_mask;
};

struct mt6761_aal_bl;
struct mtk_disp_pwm {
	struct mt6761_aal_bl *aal_owner;
	bool aal_leased;
	const struct mtk_pwm_data *data;
	struct clk *clk_main;
	struct clk *clk_mm;
	void __iomem *base;
	bool enabled;
	bool clocks_owned;
	struct mutex lock;
	bool suspended;
	bool resume_failed;
	bool shutting_down;
	bool shutdown_done;
	struct pwm_state resume_state;
	u32 resume_con0;
	u32 resume_con1;
	u32 resume_debug;
};

static inline struct mtk_disp_pwm *to_mtk_disp_pwm(struct pwm_chip *chip)
{
	return pwmchip_get_drvdata(chip);
}

static void mtk_disp_pwm_update_bits(struct mtk_disp_pwm *mdp, u32 offset,
				     u32 mask, u32 data)
{
	void __iomem *address = mdp->base + offset;
	u32 value;

	value = readl(address);
	value &= ~mask;
	value |= data;
	writel(value, address);
}

static void mtk_disp_pwm_output(struct mtk_disp_pwm *mdp, bool enabled)
{
	u32 value = enabled ? mdp->data->enable_mask : 0;

	if (mdp->data->mt6761 &&
	    (readl(mdp->base + DISP_PWM_EN) & mdp->data->enable_mask) == value)
		return;
	mtk_disp_pwm_update_bits(mdp, DISP_PWM_EN, mdp->data->enable_mask, value);
}

static int mtk_disp_pwm_apply_locked(struct pwm_chip *chip, struct pwm_device *pwm,
			      const struct pwm_state *state)
{
	struct mtk_disp_pwm *mdp = to_mtk_disp_pwm(chip);
	u32 clk_div, period, high_width, value;
	u64 div, rate, ticks;
	int err;

	if (state->polarity != PWM_POLARITY_NORMAL)
		return -EINVAL;

	if (!mdp->clocks_owned) {
		err = clk_prepare_enable(mdp->clk_main);
		if (err)
			return err;
		err = clk_prepare_enable(mdp->clk_mm);
		if (err) {
			clk_disable_unprepare(mdp->clk_main);
			return err;
		}
		mdp->clocks_owned = true;
	}

	if (!state->enabled || (mdp->data->mt6761 && !state->duty_cycle)) {
		if (mdp->data->mt6761)
			mtk_disp_pwm_update_bits(mdp, mdp->data->con1,
				PWM_HIGH_WIDTH_MASK, BIT(PWM_HIGH_WIDTH_SHIFT));
		mtk_disp_pwm_output(mdp, false);
		if (mdp->data->has_commit) {
			mtk_disp_pwm_update_bits(mdp, mdp->data->commit, mdp->data->commit_mask,
					mdp->data->mt6761 ? 1 : mdp->data->commit_mask);
			mtk_disp_pwm_update_bits(mdp, mdp->data->commit, mdp->data->commit_mask, 0);
		}
		clk_disable_unprepare(mdp->clk_mm);
		clk_disable_unprepare(mdp->clk_main);
		mdp->clocks_owned = false;
		mdp->enabled = false;
		return 0;
	}

	/*
	 * Find period, high_width and clk_div to suit duty_ns and period_ns.
	 * Calculate proper div value to keep period value in the bound.
	 *
	 * period_ns = 10^9 * (clk_div + 1) * (period + 1) / PWM_CLK_RATE
	 * duty_ns = 10^9 * (clk_div + 1) * high_width / PWM_CLK_RATE
	 *
	 * period = (PWM_CLK_RATE * period_ns) / (10^9 * (clk_div + 1)) - 1
	 * high_width = (PWM_CLK_RATE * duty_ns) / (10^9 * (clk_div + 1))
	 */
	rate = clk_get_rate(mdp->clk_main);
	if (!rate || state->duty_cycle > state->period)
		goto invalid;
	ticks = mul_u64_u64_div_u64(state->period, rate, NSEC_PER_SEC);
	if (ticks > ((u64)PWM_CLKDIV_MAX + 1) << PWM_PERIOD_BIT_WIDTH)
		goto invalid;
	clk_div = ticks >> PWM_PERIOD_BIT_WIDTH;
	if (mdp->data->mt6761) {
		/* The fitted legacy path uses divider3 and exactly 1024 ticks. */
		clk_div = 3;
		if (ticks != 4096)
			goto invalid;
	} else if (clk_div > PWM_CLKDIV_MAX) {
		clk_div = PWM_CLKDIV_MAX;
	}

	div = NSEC_PER_SEC * (clk_div + 1);
	period = mul_u64_u64_div_u64(state->period, rate, div);
	if (period > 0)
		period--;

	high_width = mul_u64_u64_div_u64(state->duty_cycle, rate, div);
	value = period | (high_width << PWM_HIGH_WIDTH_SHIFT);

	if (mdp->data->bls_debug && !mdp->data->has_commit) {
		/*
		 * For MT2701, disable double buffer before writing register
		 * and select manual mode and use PWM_PERIOD/PWM_HIGH_WIDTH.
		 */
		mtk_disp_pwm_update_bits(mdp, mdp->data->bls_debug,
					 mdp->data->bls_debug_mask,
					 mdp->data->bls_debug_mask);
		mtk_disp_pwm_update_bits(mdp, mdp->data->con0,
					 mdp->data->con0_sel,
					 mdp->data->con0_sel);
	}

	if (!mdp->data->mt6761 || FIELD_GET(PWM_CLKDIV_MASK, readl(mdp->base + mdp->data->con0)) != clk_div)
		mtk_disp_pwm_update_bits(mdp, mdp->data->con0,
				 PWM_CLKDIV_MASK, clk_div << PWM_CLKDIV_SHIFT);
	mtk_disp_pwm_update_bits(mdp, mdp->data->con1,
				 (mdp->data->mt6761 ? 0x3ff : PWM_PERIOD_MASK) | PWM_HIGH_WIDTH_MASK,
				 value);

	if (mdp->data->mt6761)
		mtk_disp_pwm_output(mdp, true);

	if (mdp->data->has_commit) {
		mtk_disp_pwm_update_bits(mdp, mdp->data->commit,
					 mdp->data->commit_mask,
					 mdp->data->mt6761 ? 1 : mdp->data->commit_mask);
		mtk_disp_pwm_update_bits(mdp, mdp->data->commit,
					 mdp->data->commit_mask,
					 0x0);
	}

	if (!mdp->data->mt6761)
		mtk_disp_pwm_output(mdp, true);
	mdp->enabled = true;

	return 0;
invalid:
	if (!mdp->enabled && mdp->clocks_owned) {
		clk_disable_unprepare(mdp->clk_mm);
		clk_disable_unprepare(mdp->clk_main);
		mdp->clocks_owned = false;
	}
	return -EINVAL;
}

static int mtk_disp_pwm_get_state_locked(struct pwm_chip *chip,
				  struct pwm_device *pwm,
				  struct pwm_state *state)
{
	struct mtk_disp_pwm *mdp = to_mtk_disp_pwm(chip);
	u64 rate, period, high_width;
	u32 clk_div, pwm_en, con0, con1;
	int err;

	err = clk_prepare_enable(mdp->clk_main);
	if (err < 0) {
		dev_err(pwmchip_parent(chip), "Can't enable mdp->clk_main: %pe\n", ERR_PTR(err));
		return err;
	}

	err = clk_prepare_enable(mdp->clk_mm);
	if (err < 0) {
		dev_err(pwmchip_parent(chip), "Can't enable mdp->clk_mm: %pe\n", ERR_PTR(err));
		clk_disable_unprepare(mdp->clk_main);
		return err;
	}

	/*
	 * Apply DISP_PWM_DEBUG settings to choose whether to enable or disable
	 * registers double buffer and manual commit to working register before
	 * performing any read/write operation
	 */
	if (mdp->data->bls_debug && !mdp->data->mt6761)
		mtk_disp_pwm_update_bits(mdp, mdp->data->bls_debug,
					 mdp->data->bls_debug_mask,
					 mdp->data->bls_debug_mask);

	rate = clk_get_rate(mdp->clk_main);
	con0 = readl(mdp->base + mdp->data->con0);
	con1 = readl(mdp->base + mdp->data->con1);
	pwm_en = readl(mdp->base + DISP_PWM_EN);
	state->enabled = !!(pwm_en & mdp->data->enable_mask);
	clk_div = FIELD_GET(PWM_CLKDIV_MASK, con0);
	period = FIELD_GET(PWM_PERIOD_MASK, con1);
	if (mdp->data->mt6761)
		period &= 0x3ff;
	period++;
	/*
	 * period has 12 bits, clk_div 11 and NSEC_PER_SEC has 30,
	 * so period * (clk_div + 1) * NSEC_PER_SEC doesn't overflow.
	 */
	if (!rate) {
		clk_disable_unprepare(mdp->clk_mm);
		clk_disable_unprepare(mdp->clk_main);
		return -EINVAL;
	}
	state->period = DIV64_U64_ROUND_UP(period * (clk_div + 1) * NSEC_PER_SEC, rate);
	high_width = FIELD_GET(PWM_HIGH_WIDTH_MASK, con1);
	state->duty_cycle = DIV64_U64_ROUND_UP(high_width * (clk_div + 1) * NSEC_PER_SEC,
					       rate);
	state->polarity = PWM_POLARITY_NORMAL;
	if (mdp->clocks_owned || !state->enabled) {
		clk_disable_unprepare(mdp->clk_mm);
		clk_disable_unprepare(mdp->clk_main);
	} else {
		/* Keep the temporary references for an inherited active output. */
		mdp->clocks_owned = true;
	}
	mdp->enabled = state->enabled;

	return 0;
}

static int mtk_disp_pwm_restore_locked(struct pwm_chip *chip,
				       struct pwm_device *pwm,
				       const struct pwm_state *state);

/* PWM-core callbacks are serialized by the core. The additional mutex also
 * excludes system-PM and shutdown while register clocks are unavailable.
 */
static int mtk_disp_pwm_apply(struct pwm_chip *chip, struct pwm_device *pwm,
			      const struct pwm_state *state)
{
	struct mtk_disp_pwm *mdp = to_mtk_disp_pwm(chip);
	int ret;

	mutex_lock(&mdp->lock);
	if (mdp->aal_owner)
		ret = -EBUSY;
	else if (mdp->shutting_down)
		ret = -ESHUTDOWN;
	else if (mdp->suspended && mdp->resume_failed) {
		/* System resume already ran. Retry provider restoration with the
		 * consumer's new request while preserving an errored old request.
		 */
		ret = mtk_disp_pwm_restore_locked(chip, pwm, state);
		if (!ret) {
			mdp->suspended = false;
			mdp->resume_failed = false;
		}
	} else if (mdp->suspended)
		ret = -EHOSTDOWN;
	else
		ret = mtk_disp_pwm_apply_locked(chip, pwm, state);
	mutex_unlock(&mdp->lock);
	return ret;
}

static int mtk_disp_pwm_get_state(struct pwm_chip *chip, struct pwm_device *pwm,
				  struct pwm_state *state)
{
	struct mtk_disp_pwm *mdp = to_mtk_disp_pwm(chip);
	int ret;

	mutex_lock(&mdp->lock);
	if (mdp->shutting_down)
		ret = -ESHUTDOWN;
	else if (mdp->suspended)
		ret = -EHOSTDOWN;
	else
		ret = mtk_disp_pwm_get_state_locked(chip, pwm, state);
	mutex_unlock(&mdp->lock);
	return ret;
}

static int mtk_disp_pwm_suspend_chip(struct pwm_chip *chip)
{
	struct mtk_disp_pwm *mdp = to_mtk_disp_pwm(chip);
	struct pwm_state off = { .polarity = PWM_POLARITY_NORMAL };
	bool acquired = false;
	int ret = 0;

	mutex_lock(&mdp->lock);
	if (mdp->aal_leased) { ret = -EBUSY; goto out; }
	if (mdp->shutting_down) {
		ret = mdp->shutdown_done ? 0 : -ESHUTDOWN;
		goto out;
	}
	if (mdp->suspended) {
		mdp->resume_failed = false;
		goto out;
	}
	if (!mdp->clocks_owned) {
		ret = clk_prepare_enable(mdp->clk_main);
		if (ret)
			goto out;
		ret = clk_prepare_enable(mdp->clk_mm);
		if (ret) {
			clk_disable_unprepare(mdp->clk_main);
			goto out;
		}
		mdp->clocks_owned = true;
		acquired = true;
	}
	ret = mtk_disp_pwm_get_state_locked(chip, NULL, &mdp->resume_state);
	if (ret) {
		if (acquired) {
			clk_disable_unprepare(mdp->clk_mm);
			clk_disable_unprepare(mdp->clk_main);
			mdp->clocks_owned = false;
		}
		goto out;
	}
	mdp->resume_con0 = readl(mdp->base + mdp->data->con0);
	mdp->resume_con1 = readl(mdp->base + mdp->data->con1);
	if (mdp->data->bls_debug)
		mdp->resume_debug = readl(mdp->base + mdp->data->bls_debug);
	ret = mtk_disp_pwm_apply_locked(chip, NULL, &off);
	if (!ret)
		mdp->suspended = true;
out:
	mutex_unlock(&mdp->lock);
	return ret;
}

static int mtk_disp_pwm_restore_locked(struct pwm_chip *chip,
				       struct pwm_device *pwm,
				       const struct pwm_state *state)
{
	struct mtk_disp_pwm *mdp = to_mtk_disp_pwm(chip);
	int ret;

	ret = clk_prepare_enable(mdp->clk_main);
	if (ret)
		return ret;
	ret = clk_prepare_enable(mdp->clk_mm);
	if (ret) {
		clk_disable_unprepare(mdp->clk_main);
		return ret;
	}
	mdp->clocks_owned = true;
	/* Output stays off while restoring configuration lost with its domain. */
	mtk_disp_pwm_output(mdp, false);
	writel(mdp->resume_con0, mdp->base + mdp->data->con0);
	writel(mdp->resume_con1, mdp->base + mdp->data->con1);
	if (mdp->data->bls_debug)
		writel(mdp->resume_debug, mdp->base + mdp->data->bls_debug);
	ret = mtk_disp_pwm_apply_locked(chip, pwm, state);
	if (ret && mdp->clocks_owned) {
		clk_disable_unprepare(mdp->clk_mm);
		clk_disable_unprepare(mdp->clk_main);
		mdp->clocks_owned = false;
	}
	return ret;
}

static int mtk_disp_pwm_resume_chip(struct pwm_chip *chip)
{
	struct mtk_disp_pwm *mdp = to_mtk_disp_pwm(chip);
	int ret = 0;

	mutex_lock(&mdp->lock);
	if (mdp->shutting_down) {
		ret = -ESHUTDOWN;
		goto out;
	}
	if (!mdp->suspended)
		goto out;
	ret = mtk_disp_pwm_restore_locked(chip, NULL, &mdp->resume_state);
	mdp->resume_failed = !!ret;
	if (!ret)
		mdp->suspended = false;
out:
	mutex_unlock(&mdp->lock);
	return ret;
}

static int mtk_disp_pwm_shutdown_chip(struct pwm_chip *chip)
{
	struct mtk_disp_pwm *mdp = to_mtk_disp_pwm(chip);
	struct pwm_state off = { .polarity = PWM_POLARITY_NORMAL };
	int ret = 0;

	mutex_lock(&mdp->lock);
	if (mdp->aal_leased) {
		mutex_unlock(&mdp->lock);
		return -EBUSY;
	}
	if (!mdp->suspended && !mdp->shutdown_done)
		ret = mtk_disp_pwm_apply_locked(chip, NULL, &off);
	mdp->resume_state.enabled = false;
	mdp->shutting_down = true;
	mdp->shutdown_done = !ret;
	mutex_unlock(&mdp->lock);
	return ret;
}

static const struct pwm_ops mtk_disp_pwm_ops = {
	.apply = mtk_disp_pwm_apply,
	.get_state = mtk_disp_pwm_get_state,
};

#include "mt6761-aal-backlight/mt6761-aal-backlight.c"

static void mtk_disp_pwm_release(void *data)
{
	struct pwm_chip *chip = data;

	/* Devres removes the PWM chip before this action runs. */
	if (mtk_disp_pwm_shutdown_chip(chip))
		dev_err(pwmchip_parent(chip), "Failed to disable PWM during release\n");
}

static int mtk_disp_pwm_suspend(struct device *dev)
{
	return mtk_disp_pwm_suspend_chip(dev_get_drvdata(dev));
}

static int mtk_disp_pwm_resume(struct device *dev)
{
	return mtk_disp_pwm_resume_chip(dev_get_drvdata(dev));
}

static DEFINE_SIMPLE_DEV_PM_OPS(mtk_disp_pwm_pm_ops,
				mtk_disp_pwm_suspend, mtk_disp_pwm_resume);

static void mtk_disp_pwm_shutdown(struct platform_device *pdev)
{
	if (mtk_disp_pwm_shutdown_chip(platform_get_drvdata(pdev)))
		dev_err(&pdev->dev, "Failed to disable PWM during shutdown\n");
}

static int mtk_disp_pwm_probe(struct platform_device *pdev)
{
	struct pwm_chip *chip;
	struct mtk_disp_pwm *mdp;
	int ret;

	chip = devm_pwmchip_alloc(&pdev->dev, 1, sizeof(*mdp));
	if (IS_ERR(chip))
		return PTR_ERR(chip);
	mdp = to_mtk_disp_pwm(chip);
	mutex_init(&mdp->lock);
	platform_set_drvdata(pdev, chip);

	mdp->data = of_device_get_match_data(&pdev->dev);

	mdp->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mdp->base))
		return PTR_ERR(mdp->base);

	mdp->clk_main = devm_clk_get(&pdev->dev, "main");
	if (IS_ERR(mdp->clk_main))
		return dev_err_probe(&pdev->dev, PTR_ERR(mdp->clk_main),
				     "Failed to get main clock\n");

	mdp->clk_mm = devm_clk_get(&pdev->dev, "mm");
	if (IS_ERR(mdp->clk_mm))
		return dev_err_probe(&pdev->dev, PTR_ERR(mdp->clk_mm),
				     "Failed to get mm clock\n");

	chip->ops = &mtk_disp_pwm_ops;
	ret = devm_add_action_or_reset(&pdev->dev, mtk_disp_pwm_release, chip);
	if (ret)
		return ret;

	ret = devm_pwmchip_add(&pdev->dev, chip);
	if (ret < 0)
		return dev_err_probe(&pdev->dev, ret, "pwmchip_add() failed\n");

	return 0;
}

static const struct mtk_pwm_data mt2701_pwm_data = {
	.enable_mask = BIT(16),
	.con0 = 0xa8,
	.con0_sel = 0x2,
	.con1 = 0xac,
	.has_commit = false,
	.bls_debug = 0xb0,
	.bls_debug_mask = 0x3,
};

static const struct mtk_pwm_data mt8173_pwm_data = {
	.enable_mask = BIT(0),
	.con0 = 0x10,
	.con0_sel = 0x0,
	.con1 = 0x14,
	.has_commit = true,
	.commit = 0x8,
	.commit_mask = 0x1,
};

static const struct mtk_pwm_data mt6761_pwm_data = {
	.enable_mask = BIT(0),
	.con0 = 0x18,
	.con1 = 0x1c,
	.has_commit = true,
	.mt6761 = true,
	.commit = 0x0c,
	.commit_mask = 0xffffffff,
};

static const struct mtk_pwm_data mt8183_pwm_data = {
	.enable_mask = BIT(0),
	.con0 = 0x18,
	.con0_sel = 0x0,
	.con1 = 0x1c,
	.has_commit = false,
	.bls_debug = 0x80,
	.bls_debug_mask = 0x3,
};

static const struct of_device_id mtk_disp_pwm_of_match[] = {
	{ .compatible = "mediatek,mt2701-disp-pwm", .data = &mt2701_pwm_data},
	{ .compatible = "mediatek,mt6595-disp-pwm", .data = &mt8173_pwm_data},
	{ .compatible = "mediatek,mt8173-disp-pwm", .data = &mt8173_pwm_data},
	{ .compatible = "mediatek,mt6761-disp-pwm", .data = &mt6761_pwm_data},
	{ .compatible = "mediatek,mt8183-disp-pwm", .data = &mt8183_pwm_data},
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_disp_pwm_of_match);

static struct platform_driver mtk_disp_pwm_driver = {
	.driver = {
		.name = "mediatek-disp-pwm",
		.of_match_table = mtk_disp_pwm_of_match,
		.pm = pm_sleep_ptr(&mtk_disp_pwm_pm_ops),
	},
	.probe = mtk_disp_pwm_probe,
	.shutdown = mtk_disp_pwm_shutdown,
};
module_platform_driver(mtk_disp_pwm_driver);

MODULE_AUTHOR("YH Huang <yh.huang@mediatek.com>");
MODULE_DESCRIPTION("MediaTek SoC display PWM driver");
MODULE_LICENSE("GPL v2");

#include "mt6761-aal-backlight/mt6761-pwm-handoff-native.h"
