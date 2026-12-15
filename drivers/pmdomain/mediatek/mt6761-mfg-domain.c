// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 GPU domains. Power ordering and topology follow MediaTek's
 * clk-mt6761-pg.c, Copyright (c) 2019 MediaTek Inc., Owen Chen.
 */
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_clk.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>

#include "mt6761-cam-domain.h"
#include "mt6761-mfg-domain.h"
#include "mt6761-mfg-seq.h"

static const struct mt6761_gpu_desc {
	unsigned int id;
	const char *name;
	const struct mt6761_mfg_domain *hw;
} gpu_domains[] = {
	{ 7, "mt6761-mfg-async", &mt6761_mfg_async },
	{ 4, "mt6761-mfg", &mt6761_mfg },
	{ 6, "mt6761-mfg-core0", &mt6761_mfg_core0 },
};

struct mt6761_gpu_pd {
	struct generic_pm_domain pd;
	struct mt6761_gpu *gpu;
	const struct mt6761_mfg_domain *hw;
	struct generic_pm_domain *parent;
	bool uncertain;
};

struct mt6761_gpu {
	struct device *dev;
	struct mutex lock;
	struct regmap *spm;
	struct regmap *infra;
	struct clk *clk;
	bool clocked;
	bool hw_apm;
	struct mt6761_gpu_pd domains[ARRAY_SIZE(gpu_domains)];
};

static int mt6761_gpu_clock(struct mt6761_gpu *gpu)
{
	int ret;

	if (gpu->clocked)
		return 0;
	ret = clk_prepare_enable(gpu->clk);
	if (!ret)
		gpu->clocked = true;
	return ret;
}

static void mt6761_gpu_unclock(struct mt6761_gpu *gpu)
{
	if (gpu->clocked) {
		clk_disable_unprepare(gpu->clk);
		gpu->clocked = false;
	}
}

static int mt6761_gpu_switch(struct generic_pm_domain *pd, bool on)
{
	struct mt6761_gpu_pd *domain = container_of(pd, struct mt6761_gpu_pd, pd);
	struct mt6761_gpu *gpu = domain->gpu;
	int ret, repair;

	guard(mutex)(&gpu->lock);
	if (on && domain->parent && domain[-1].uncertain)
		return -EUCLEAN;

	/* genpd may drop the parent vote after a failed child power-on. */
	if (!on && domain != &gpu->domains[ARRAY_SIZE(gpu_domains) - 1] &&
	    domain[1].uncertain)
		return -EBUSY;

	if (!domain->parent && on) {
		ret = mt6761_gpu_clock(gpu);
		if (ret)
			return ret;
	}

	ret = mt6761_mfg_transition(gpu->spm, gpu->infra, domain->hw, on);
	if (ret) {
		repair = mt6761_mfg_transition(gpu->spm, gpu->infra, domain->hw, !on);
		domain->uncertain = !!repair;
		if (repair) {
			dev_err(gpu->dev, "%s transition failed (%d), rollback failed (%d)\n",
				pd->name, ret, repair);
			return ret;
		}
	} else {
		domain->uncertain = false;
	}

	if (!domain->parent && (ret ? on : !on))
		mt6761_gpu_unclock(gpu);
	return ret;
}

static int mt6761_gpu_on(struct generic_pm_domain *pd)
{
	return mt6761_gpu_switch(pd, true);
}

static int mt6761_gpu_off(struct generic_pm_domain *pd)
{
	return mt6761_gpu_switch(pd, false);
}

static int mt6761_gpu_validate_on(struct mt6761_gpu *gpu,
				    const struct mt6761_mfg_domain *hw)
{
	unsigned int val;
	int ret;

	ret = regmap_read(gpu->spm, hw->control, &val);
	if (ret)
		return ret;
	if ((val & (hw->sram ? 0x111f : 0x1f)) != 0x0d)
		return -EUCLEAN;

	if (hw->protect) {
		ret = regmap_read(gpu->infra, 0x228, &val);
		if (ret)
			return ret;
		if (val & (MT6761_MFG_PROT1 | MT6761_MFG_PROT2))
			return -EUCLEAN;
	}
	return 0;
}

/*
 * genpd_runtime_suspend() may succeed after genpd_power_off() has failed
 * or been skipped. The caller holds the runtime reference while checking
 * for MMIO access, and keeps the voltage vote until both domains are off.
 */
int mt6761_mfg_check_state(struct device *mfg, bool on)
{
	struct mt6761_gpu_pd *domain;
	struct generic_pm_domain *pd;
	struct mt6761_gpu *gpu;
	unsigned int i;
	int ret;

	if (!mfg || IS_ERR_OR_NULL(mfg->pm_domain))
		return -ENODEV;
	pd = pd_to_genpd(mfg->pm_domain);
	if (pd->power_on != mt6761_gpu_on)
		return -EINVAL;
	domain = container_of(pd, struct mt6761_gpu_pd, pd);
	gpu = domain->gpu;
	if (!gpu->hw_apm || domain->hw != &mt6761_mfg)
		return -EINVAL;

	guard(mutex)(&gpu->lock);
	if (gpu->clocked != on)
		return -EUCLEAN;
	for (i = 0; i < ARRAY_SIZE(gpu_domains); i++) {
		const struct mt6761_mfg_domain *hw = gpu_domains[i].hw;

		if (on && hw == &mt6761_mfg_core0)
			continue;
		if (gpu->domains[i].uncertain)
			return -EUCLEAN;
		ret = mt6761_spm_state(gpu->spm, hw->status);
		if (ret < 0)
			return ret;
		if (ret != on)
			return -EUCLEAN;
		if (on) {
			ret = mt6761_gpu_validate_on(gpu, hw);
			if (ret)
				return ret;
		}
	}
	return 0;
}
EXPORT_SYMBOL_GPL(mt6761_mfg_check_state);

static void mt6761_gpu_remove(void *data)
{
	struct mt6761_gpu_pd *domain = data;

	if (domain->parent)
		WARN_ON(pm_genpd_remove_subdomain(domain->parent, &domain->pd));
	WARN_ON(pm_genpd_remove(&domain->pd));
}

static void mt6761_gpu_put_clock(void *data)
{
	struct mt6761_gpu *gpu = data;

	mt6761_gpu_unclock(gpu);
	clk_put(gpu->clk);
}

static int mt6761_gpu_parse_domains(struct mt6761_gpu *gpu)
{
	unsigned int id, seen = 0;
	int ret;

	for_each_available_child_of_node_scoped(gpu->dev->of_node, child) {
		int len;

		ret = of_property_read_u32(child, "reg", &id);
		if (ret)
			return ret;
		if (of_find_property(child, "mediatek,hw-apm", &len)) {
			if (id != 6 || len)
				return -EINVAL;
			gpu->hw_apm = true;
		}
		if (id <= 1 || id == 3 || id == MT6761_CAM_ID)
			continue;
		if (id != 7 && id != 4 && id != 6)
			return -EOPNOTSUPP;
		if (seen & BIT(id))
			return -EINVAL;
		seen |= BIT(id);
		if (of_clk_get_parent_count(child) != (id == 7))
			return -EINVAL;
		if (id == 7) {
			gpu->clk = of_clk_get_by_name(child, "mfg");
			if (IS_ERR(gpu->clk))
				return PTR_ERR(gpu->clk);
			ret = devm_add_action_or_reset(gpu->dev, mt6761_gpu_put_clock, gpu);
			if (ret)
				return ret;
		}
	}
	return seen == (BIT(7) | BIT(4) | BIT(6)) ? 0 : -EINVAL;
}

int mt6761_mfg_register(struct device *dev, struct regmap *spm, struct regmap *infra,
			struct generic_pm_domain **domains)
{
	struct mt6761_gpu *gpu;
	struct generic_pm_domain *parent = NULL;
	bool parent_on = true;
	unsigned int i;
	int ret, state;

	gpu = devm_kzalloc(dev, sizeof(*gpu), GFP_KERNEL);
	if (!gpu)
		return -ENOMEM;
	mutex_init(&gpu->lock);
	gpu->dev = dev;
	gpu->spm = spm;
	gpu->infra = infra;
	ret = mt6761_gpu_parse_domains(gpu);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(gpu_domains); i++) {
		struct mt6761_gpu_pd *domain = &gpu->domains[i];
		const struct mt6761_gpu_desc *desc = &gpu_domains[i];

		if (gpu->hw_apm && desc->hw == &mt6761_mfg_core0) {
			/*
			 * APM can change CORE0 while MFG is live. Never expose it
			 * to genpd or interpret its transient control register.
			 * With MFG off the core must also be off.
			 */
			if (!parent_on) {
				state = mt6761_spm_state(spm, desc->hw->status);
				if (state)
					return state < 0 ? state : -EUCLEAN;
			}
			continue;
		}

		domain->gpu = gpu;
		domain->hw = desc->hw;
		state = mt6761_spm_state(spm, desc->hw->status);
		if (state < 0)
			return state;
		if (state) {
			if (!parent_on)
				return -EUCLEAN;
			ret = mt6761_gpu_validate_on(gpu, desc->hw);
			if (ret)
				return ret;
			if (!parent) {
				ret = mt6761_gpu_clock(gpu);
				if (ret)
					return ret;
			}
		}

		/* The APM consumer must observe a real off before releasing VCORE. */
		if (gpu->hw_apm)
			domain->pd.flags = GENPD_FLAG_NO_STAY_ON;
		domain->pd.name = desc->name;
		domain->pd.power_on = mt6761_gpu_on;
		domain->pd.power_off = mt6761_gpu_off;
		ret = pm_genpd_init(&domain->pd, NULL, !state);
		if (ret)
			return ret;
		if (parent) {
			ret = pm_genpd_add_subdomain(parent, &domain->pd);
			if (ret) {
				pm_genpd_remove(&domain->pd);
				return ret;
			}
			domain->parent = parent;
		}
		ret = devm_add_action_or_reset(dev, mt6761_gpu_remove, domain);
		if (ret)
			return ret;
		domains[desc->id] = &domain->pd;
		parent = &domain->pd;
		parent_on = state;
	}
	return 0;
}
