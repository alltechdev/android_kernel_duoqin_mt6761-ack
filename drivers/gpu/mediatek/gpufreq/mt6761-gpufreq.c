// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 Clark clock and power control. Operating points and sequencing
 * follow MediaTek gpufreq/mt6761/mtk_gpufreq_core.c, Copyright 2019 MediaTek.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/thermal.h>

#include "../../../pmdomain/mediatek/mt6761-mfg-domain.h"
#include "include/mtk_gpufreq.h"

/* Stock index zero is fastest. VCORE performance states are gear + 1. */
struct mfg_point {
	unsigned int khz;
	unsigned int state;
};

static const struct mfg_point mt6761_opps[] = {
	{ 660000, 4 }, { 500000, 3 }, { 390000, 1 },
};

static const struct mfg_point mt6761d_opps[] = {
	{ 550000, 4 }, { 500000, 3 }, { 390000, 1 },
};

struct mt6761_gpu {
	struct delayed_work limit_retry;
	struct device *dev;
	struct device *mfg;
	struct device *vcore;
	struct clk *mux;
	struct clk *safe;
	struct clk *main;
	struct clk *pll;
	const struct mfg_point *points;
	unsigned int index;
	unsigned int limit;
	unsigned int vote;
	bool powered;
	bool mux_enabled;
};

static DEFINE_MUTEX(limit_lock);
static DEFINE_MUTEX(gpu_lock);
static struct mt6761_gpu *controller;
static gpufreq_power_limit_notify notify_limit;

static int set_vote(struct mt6761_gpu *gpu, unsigned int state)
{
	int ret;

	if (state == gpu->vote)
		return 0;
	ret = dev_pm_genpd_set_performance_state(gpu->vcore, state);
	if (!ret)
		gpu->vote = state;
	return ret;
}

/* Keep the mux on the reference clock while reprogramming MFGPLL. */
static int program_rate(struct mt6761_gpu *gpu, unsigned int index)
{
	unsigned long target = gpu->points[index].khz * 1000UL;
	unsigned long actual;
	int ret;

	ret = clk_set_parent(gpu->mux, gpu->safe);
	if (ret)
		return ret;
	ret = clk_set_rate(gpu->pll, target);
	if (ret)
		return ret;
	udelay(20);
	actual = clk_get_rate(gpu->pll);
	/* One fractional step at 26 MHz / 4 with a 14-bit fraction. */
	if (actual > target + 400 || actual + 400 < target)
		return -ERANGE;
	return clk_set_parent(gpu->mux, gpu->main);
}

static int change_point(struct mt6761_gpu *gpu, unsigned int index)
{
	unsigned int old = gpu->index;
	unsigned int state = gpu->points[index].state;
	int ret, restore;

	if (!gpu->powered) {
		if (gpu->mux_enabled)
			return -EBUSY;
		if (gpu->vote) {
			ret = set_vote(gpu, state);
			if (ret)
				return ret;
		}
		gpu->index = index;
		return 0;
	}
	if (state > gpu->vote) {
		ret = set_vote(gpu, state);
		if (ret)
			return ret;
	}
	if (index != old || !clk_is_match(clk_get_parent(gpu->mux), gpu->main)) {
		ret = program_rate(gpu, index);
		if (ret) {
			restore = program_rate(gpu, old);
			if (restore)
				dev_err(gpu->dev, "MFG clock restore failed: %d\n", restore);
			return ret;
		}
		gpu->index = index;
	}
	/* Retain the higher vote if a downward request fails. */
	return set_vote(gpu, state);
}

unsigned int mt_gpufreq_target(unsigned int idx)
{
	int ret = -EINVAL;

	mutex_lock(&gpu_lock);
	if (controller && idx < ARRAY_SIZE(mt6761_opps))
		ret = change_point(controller, max(idx, controller->limit));
	mutex_unlock(&gpu_lock);
	return ret ? UINT_MAX : 0;
}

unsigned int mt_gpufreq_voltage_enable_set(unsigned int enable)
{
	struct mt6761_gpu *gpu;
	int ret = -EINVAL;

	mutex_lock(&gpu_lock);
	gpu = controller;
	if (gpu && enable == BUCK_ON)
		ret = set_vote(gpu, max(gpu->vote, gpu->points[gpu->index].state));
	else if (gpu && enable == BUCK_OFF && !gpu->powered && !gpu->mux_enabled) {
		ret = mt6761_mfg_check_state(gpu->mfg, false);
		if (!ret)
			ret = set_vote(gpu, 0);
	}
	if (ret && gpu)
		dev_err_ratelimited(gpu->dev, "GPU voltage request %u failed: %d (vote %u, power %d, mux %d)\n",
				    enable, ret, gpu->vote, gpu->powered, gpu->mux_enabled);
	mutex_unlock(&gpu_lock);
	return ret ? UINT_MAX : 0;
}

/* Hardware APM owns CORE0. MFG's genpd parent supplies MFG_ASYNC. */
int mt_gpufreq_enable_MTCMOS(bool hw_apm)
{
	struct mt6761_gpu *gpu;
	int ret = -ENODEV;

	if (!hw_apm)
		return -EOPNOTSUPP;
	mutex_lock(&gpu_lock);
	gpu = controller;
	if (!gpu || !gpu->vote)
		goto out;
	if (gpu->powered) {
		ret = mt6761_mfg_check_state(gpu->mfg, true);
		goto out;
	}
	/* A thermal update can race the previous RGX power-down. */
	gpu->index = max(gpu->index, gpu->limit);
	ret = clk_set_parent(gpu->mux, gpu->safe);
	if (ret)
		goto out;
	if (!gpu->mux_enabled) {
		ret = clk_prepare_enable(gpu->mux);
		if (ret)
			goto out;
		gpu->mux_enabled = true;
	}
	ret = program_rate(gpu, gpu->index);
	if (!ret)
		ret = pm_runtime_resume_and_get(gpu->mfg);
	if (!ret) {
		ret = mt6761_mfg_check_state(gpu->mfg, true);
		if (ret)
			pm_runtime_put_sync_suspend(gpu->mfg);
	}
	if (ret < 0) {
		if (!mt6761_mfg_check_state(gpu->mfg, false) &&
		    !clk_set_parent(gpu->mux, gpu->safe)) {
			clk_disable_unprepare(gpu->mux);
			gpu->mux_enabled = false;
		}
		goto out;
	}
	gpu->powered = true;
out:
	mutex_unlock(&gpu_lock);
	return ret;
}

int mt_gpufreq_disable_MTCMOS(bool hw_apm)
{
	struct mt6761_gpu *gpu;
	int ret = -ENODEV;

	if (!hw_apm)
		return -EOPNOTSUPP;
	mutex_lock(&gpu_lock);
	gpu = controller;
	if (!gpu)
		goto out;
	if (gpu->powered) {
		ret = pm_runtime_put_sync_suspend(gpu->mfg);
		if (ret < 0) {
			dev_err_ratelimited(gpu->dev, "MFG runtime suspend failed: %d\n", ret);
			pm_runtime_get_noresume(gpu->mfg);
			goto out;
		}
		gpu->powered = false;
	}
	/* Runtime suspend can succeed despite genpd power-off failure. */
	ret = mt6761_mfg_check_state(gpu->mfg, false);
	if (ret) {
		dev_err_ratelimited(gpu->dev, "MFG off-state check failed: %d\n", ret);
		goto out;
	}
	if (gpu->mux_enabled) {
		ret = clk_set_parent(gpu->mux, gpu->safe);
		if (ret)
			dev_err_ratelimited(gpu->dev, "MFG safe clock switch failed: %d\n", ret);
		else {
			clk_disable_unprepare(gpu->mux);
			gpu->mux_enabled = false;
		}
	}
out:
	mutex_unlock(&gpu_lock);
	return ret;
}

unsigned int mt_gpufreq_get_dvfs_table_num(void)
{
	return smp_load_acquire(&controller) ? ARRAY_SIZE(mt6761_opps) : 0;
}

unsigned int mt_gpufreq_get_cur_freq_index(void)
{
	struct mt6761_gpu *gpu = smp_load_acquire(&controller);

	return gpu ? READ_ONCE(gpu->index) : 0;
}

unsigned int mt_gpufreq_get_freq_by_idx(unsigned int idx)
{
	struct mt6761_gpu *gpu = smp_load_acquire(&controller);

	return gpu && idx < ARRAY_SIZE(mt6761_opps) ? gpu->points[idx].khz : 0;
}

unsigned int mt_gpufreq_get_cur_freq(void)
{
	return mt_gpufreq_get_freq_by_idx(mt_gpufreq_get_cur_freq_index());
}

unsigned int mt_gpufreq_get_thermal_limit_index(void)
{
	struct mt6761_gpu *gpu = smp_load_acquire(&controller);

	return gpu ? READ_ONCE(gpu->limit) : 0;
}

int mt_gpufreq_get_cur_ceiling_idx(void)
{
	return mt_gpufreq_get_thermal_limit_index();
}

void mt_gpufreq_power_limit_notify_registerCB(gpufreq_power_limit_notify cb)
{
	mutex_lock(&limit_lock);
	notify_limit = cb;
	mutex_unlock(&limit_lock);
}

static int cooling_max(struct thermal_cooling_device *cdev, unsigned long *state)
{
	*state = ARRAY_SIZE(mt6761_opps) - 1;
	return 0;
}

static int cooling_get(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct mt6761_gpu *gpu = cdev->devdata;

	*state = READ_ONCE(gpu->limit);
	return 0;
}

/* Serialize retry and callback removal, but never hold gpu_lock across GED.
 * GED takes the RGX power lock before entering mt_gpufreq_target().
 */
static int apply_limit(struct mt6761_gpu *gpu, unsigned int state)
{
	int ret = 0;

	lockdep_assert_held(&limit_lock);
	mutex_lock(&gpu_lock);
	WRITE_ONCE(gpu->limit, state);
	if (!gpu->powered && gpu->index < state)
		ret = change_point(gpu, state);
	mutex_unlock(&gpu_lock);

	if (notify_limit)
		notify_limit(state);

	/* The thermal core marks an update complete even on error. Retry if
	 * RGX was starting up, unavailable or unable to commit the ceiling.
	 */
	if (READ_ONCE(gpu->index) < state) {
		schedule_delayed_work(&gpu->limit_retry, msecs_to_jiffies(100));
		return ret ?: -EAGAIN;
	}
	return 0;
}

static void retry_limit(struct work_struct *work)
{
	struct mt6761_gpu *gpu = container_of(to_delayed_work(work),
					     struct mt6761_gpu, limit_retry);

	mutex_lock(&limit_lock);
	if (READ_ONCE(gpu->index) < gpu->limit)
		apply_limit(gpu, gpu->limit);
	mutex_unlock(&limit_lock);
}

static int cooling_set(struct thermal_cooling_device *cdev, unsigned long state)
{
	int ret;

	if (state >= ARRAY_SIZE(mt6761_opps))
		return -EINVAL;
	mutex_lock(&limit_lock);
	ret = apply_limit(cdev->devdata, state);
	mutex_unlock(&limit_lock);
	return ret;
}

static const struct thermal_cooling_device_ops cooling_ops = {
	.get_max_state = cooling_max,
	.get_cur_state = cooling_get,
	.set_cur_state = cooling_set,
};

static void detach_domain(void *data)
{
	dev_pm_domain_detach(data, true);
}

static void release_vcore(void *data)
{
	pm_runtime_put_sync(data);
}

static int attach_domain(struct device *dev, const char *name, struct device **pd)
{
	*pd = dev_pm_domain_attach_by_name(dev, name);
	if (IS_ERR_OR_NULL(*pd))
		return dev_err_probe(dev, *pd ? PTR_ERR(*pd) : -ENODEV,
				     "Missing %s power domain\n", name);
	return devm_add_action_or_reset(dev, detach_domain, *pd);
}

static int mt6761_gpufreq_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct thermal_cooling_device *cooling;
	struct mt6761_gpu *gpu;
	u32 segment;
	int ret;

	gpu = devm_kzalloc(dev, sizeof(*gpu), GFP_KERNEL);
	if (!gpu)
		return -ENOMEM;
	gpu->dev = dev;
	ret = nvmem_cell_read_u32(dev, "segment", &segment);
	if (ret)
		return dev_err_probe(dev, ret, "Missing GPU speed bin\n");
	switch (segment) {
	case 0x10:
	case 0x11:
	case 0x90:
	case 0x91:
		gpu->points = mt6761d_opps;
		break;
	default:
		gpu->points = mt6761_opps;
	}

	gpu->mux = devm_clk_get(dev, "mux");
	if (IS_ERR(gpu->mux))
		return PTR_ERR(gpu->mux);
	gpu->safe = devm_clk_get(dev, "safe");
	if (IS_ERR(gpu->safe))
		return PTR_ERR(gpu->safe);
	gpu->main = devm_clk_get(dev, "main");
	if (IS_ERR(gpu->main))
		return PTR_ERR(gpu->main);
	gpu->pll = devm_clk_get(dev, "pll");
	if (IS_ERR(gpu->pll))
		return PTR_ERR(gpu->pll);

	ret = attach_domain(dev, "vcore", &gpu->vcore);
	if (ret)
		return ret;
	ret = attach_domain(dev, "mfg", &gpu->mfg);
	if (ret)
		return ret;
	/* Suspended virtual devices cache performance requests until resume.
	 * Keep VCORE active at zero minimum while idle so votes are synchronous.
	 */
	ret = pm_runtime_resume_and_get(gpu->vcore);
	if (ret < 0)
		return ret;
	ret = devm_add_action_or_reset(dev, release_vcore, gpu->vcore);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &gpu->limit_retry, retry_limit);
	if (ret)
		return ret;
	cooling = devm_thermal_of_cooling_device_register(dev, dev->of_node,
							 "mt6761-gpu", gpu, &cooling_ops);
	if (IS_ERR(cooling))
		return PTR_ERR(cooling);

	/* The legacy DDK has a single global GPU and no hot-unplug protocol. */
	mutex_lock(&gpu_lock);
	if (controller)
		ret = -EBUSY;
	else
		smp_store_release(&controller, gpu);
	mutex_unlock(&gpu_lock);
	return ret;
}

static const struct of_device_id mt6761_gpufreq_match[] = {
	{ .compatible = "mediatek,mt6761-gpufreq" },
	{}
};

static struct platform_driver mt6761_gpufreq_driver = {
	.probe = mt6761_gpufreq_probe,
	.driver = {
		.name = "mt6761-gpufreq",
		.of_match_table = mt6761_gpufreq_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6761_gpufreq_driver);
