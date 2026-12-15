// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 camera power domain. Sequence and clock order derived from
 * clk-mt6761-pg.c, Copyright (c) 2019 MediaTek Inc., Owen Chen.
 */
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/iopoll.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_clk.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>

#include "mt6761-cam-domain.h"
#include "mt6761-cam-seq.h"

struct mt6761_cam {
	struct generic_pm_domain pd;
	struct generic_pm_domain *parent;
	struct regmap *spm;
	struct regmap *infra;
	struct regmap *smi;
	struct mutex lock;
	struct clk_bulk_data gates[4];
	bool clocks_on;
	bool busy;
	bool fault;
};

static struct mt6761_cam *to_cam(struct generic_pm_domain *pd)
{
	return container_of(pd, struct mt6761_cam, pd);
}

bool mt6761_cam_busy(struct generic_pm_domain *pd)
{
	return pd && READ_ONCE(to_cam(pd)->busy);
}

bool mt6761_cam_ready_for_clients(struct generic_pm_domain *pd)
{
	/* The transition itself rechecks the supplier under cam->lock. */
	return pd && READ_ONCE(to_cam(pd)->smi) && !READ_ONCE(to_cam(pd)->fault);
}

static void mt6761_cam_detach(void *data)
{
	struct mt6761_cam *cam = data;

	guard(mutex)(&cam->lock);
	WRITE_ONCE(cam->smi, NULL);
}

/*
 * SMI common is itself an MM client. Its probe supplies the only regmap,
 * after the MM provider has been published. MM keeps all three SMI common
 * clocks on until its last child powers off. Never re-enter parent runtime
 * PM from the child callback.
 */
int mt6761_cam_attach(struct generic_pm_domain *pd, struct device *supplier,
		      struct regmap *smi)
{
	struct mt6761_cam *cam = to_cam(pd);
	int ret;

	guard(mutex)(&cam->lock);
	if (cam->smi)
		return -EBUSY;
	ret = devm_add_action(supplier, mt6761_cam_detach, cam);
	if (!ret)
		WRITE_ONCE(cam->smi, smi);
	return ret;
}

static int mt6761_cam_power(struct mt6761_cam *cam, bool on)
{
	return mt6761_spm_power(cam->spm, MT6761_CAM_PWR_CON, MT6761_CAM_STATUS, on);
}

static int mt6761_cam_clocked(struct mt6761_cam *cam)
{
	int ret;

	ret = mt6761_cam_power(cam, true);
	if (ret || cam->clocks_on)
		return ret;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(cam->gates), cam->gates);
	if (!ret)
		cam->clocks_on = true;
	return ret;
}

static int mt6761_cam_start(struct mt6761_cam *cam)
{
	int ret = mt6761_cam_clocked(cam);

	if (ret)
		return ret;
	return mt6761_cam_release(cam->spm, cam->infra, cam->smi);
}

static int mt6761_cam_stop(struct mt6761_cam *cam)
{
	int ret;

	if (!cam->clocks_on) {
		ret = mt6761_cam_clocked(cam);
		if (ret)
			return ret;
	}
	ret = mt6761_cam_isolate(cam->spm, cam->infra, cam->smi);
	if (ret)
		return ret;
	clk_bulk_disable_unprepare(ARRAY_SIZE(cam->gates), cam->gates);
	cam->clocks_on = false;
	ret = mt6761_cam_power(cam, false);
	if (!ret)
		WRITE_ONCE(cam->busy, false);
	return ret;
}

static int mt6761_cam_on(struct generic_pm_domain *pd)
{
	struct mt6761_cam *cam = to_cam(pd);
	int ret, rollback;

	guard(mutex)(&cam->lock);
	if (!cam->smi)
		return -ENODEV;
	/* genpd can drop its parent reference even when rollback fails. */
	WRITE_ONCE(cam->busy, true);
	ret = mt6761_cam_start(cam);
	if (!ret)
		WRITE_ONCE(cam->fault, false);
	if (ret) {
		rollback = mt6761_cam_stop(cam);
		WRITE_ONCE(cam->fault, !!rollback);
		if (rollback)
			dev_err(&pd->dev, "CAM start %d, rollback %d\n", ret, rollback);
	}
	return ret;
}

static int mt6761_cam_off(struct generic_pm_domain *pd)
{
	struct mt6761_cam *cam = to_cam(pd);
	int ret, rollback;

	guard(mutex)(&cam->lock);
	if (!cam->smi)
		return -EBUSY;
	ret = mt6761_cam_stop(cam);
	if (!ret)
		WRITE_ONCE(cam->fault, false);
	if (ret) {
		rollback = mt6761_cam_start(cam);
		WRITE_ONCE(cam->fault, !!rollback);
		if (rollback)
			dev_err(&pd->dev, "CAM stop %d, rollback %d\n", ret, rollback);
	}
	return ret;
}

static void mt6761_cam_remove(void *data)
{
	struct mt6761_cam *cam = data;

	/* Only the provider probe unwind reaches here on this fixed SoC. */
	WARN_ON(pm_genpd_remove_subdomain(cam->parent, &cam->pd));
	WARN_ON(pm_genpd_remove(&cam->pd));
}

static void mt6761_cam_put(void *data)
{
	clk_put(data);
}

int mt6761_cam_register(struct device *dev, struct device_node *node,
			 struct regmap *spm, struct regmap *infra,
			 struct generic_pm_domain *parent,
			 struct generic_pm_domain **domain)
{
	static const char * const names[] = { "cam-0", "cam-1", "cam-2", "cam-3" };
	struct mt6761_cam *cam;
	struct clk *clk;
	unsigned int i;
	int ret, state;

	if (of_clk_get_parent_count(node) != ARRAY_SIZE(names))
		return -EINVAL;
	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	mutex_init(&cam->lock);
	cam->parent = parent;
	cam->spm = spm;
	cam->infra = infra;
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		clk = of_clk_get_by_name(node, names[i]);
		if (IS_ERR(clk))
			return PTR_ERR(clk);
		ret = devm_add_action_or_reset(dev, mt6761_cam_put, clk);
		if (ret)
			return ret;
		cam->gates[i].id = names[i];
		cam->gates[i].clk = clk;
	}
	state = mt6761_spm_state(spm, MT6761_CAM_STATUS);
	if (state < 0)
		return state;
	cam->busy = state;
	cam->pd.name = "mt6761-cam";
	cam->pd.power_on = mt6761_cam_on;
	cam->pd.power_off = mt6761_cam_off;
	ret = pm_genpd_init(&cam->pd, NULL, !state);
	if (ret)
		return ret;
	ret = pm_genpd_add_subdomain(parent, &cam->pd);
	if (ret) {
		pm_genpd_remove(&cam->pd);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, mt6761_cam_remove, cam);
	if (!ret)
		*domain = &cam->pd;
	return ret;
}
