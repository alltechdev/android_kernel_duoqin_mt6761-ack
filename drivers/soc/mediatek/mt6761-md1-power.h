/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2016-2019 MediaTek Inc.
 * F21 Pro Linux 4.19, drivers/misc/mediatek/eccci/{mt6761/md_sys1_platform.c,
 * fsm/ccci_fsm.c,hif/ccci_hif{,_ccif}.c,hif/ccci_cldma_plat.c} and
 * drivers/soc/mediatek/mtk-dvfsrc.c at 032680ae0e12609682d8338738559392d79cbb1b.
 * Flight mode from drivers/misc/mediatek/clkbuf/src/mtk-clkbuf-{hw,pmic}.c
 * at 29ebe2d6462f6f65bc9ad164f12dbf07c3cd1c6a.
 */
#ifndef MT6761_MD1_POWER_H
#define MT6761_MD1_POWER_H

#ifdef __KERNEL__
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include "mt6761-md1-resources.h"
#include "mt6761-md1-shmem.h"
#endif

/*
 * One sleepable owner serializes all transitions. start_hif arms the queues
 * and IRQs and must support stop_hif even on partial failure. stop_hif
 * synchronizes IRQ/work and stops DMA, keeping mapped storage pinned.
 */
struct mt6761_md1_power_ops {
	int (*start_hif)(void *data);
	int (*stop_hif)(void *data);
	int (*power_budget)(void *data, bool on);
};

struct mt6761_md1_power {
	struct mt6761_md1_resources *res;
	struct mt6761_md1_shmem *shmem;
	struct device *vcore;
	struct device *md1;
	struct regmap *spm;
	const struct mt6761_md1_power_ops *ops;
	void *data;
	enum {
		MD1_POWER_IDLE,
		MD1_POWER_STARTING,
		MD1_POWER_ARMED,
		MD1_POWER_BOOTING,
		MD1_POWER_RUNNING,
		MD1_POWER_STUCK,
	} state;
	bool vcore_on;
	bool vote;
	bool ccif;
	bool cldma;
	bool hif;
	bool flight_mode;
	bool domain;
	bool budget;
	int unwind_error;
};

static inline void mt6761_md1_detach(void *domain)
{
	dev_pm_domain_detach(domain, false);
}

static inline int mt6761_md1_attach_domain(struct device *dev, const char *name,
					   struct device **domain)
{
	*domain = dev_pm_domain_attach_by_name(dev, name);
	if (IS_ERR_OR_NULL(*domain))
		return *domain ? PTR_ERR(*domain) : -ENODEV;
	/*
	 * The modem keeps running while Linux sleeps, and only runtime PM votes
	 * of this driver switch it. Otherwise genpd turns the domain off in the
	 * noirq phase of every system sleep, under live firmware.
	 */
	dev_pm_syscore_device(*domain, true);
	return devm_add_action_or_reset(dev, mt6761_md1_detach, *domain);
}

/* The two named genpds avoid automatic single-domain activation at probe. */
static inline int mt6761_md1_power_attach(struct mt6761_md1_power *p,
					  struct mt6761_md1_resources *r,
					  struct mt6761_md1_shmem *sm)
{
	int ret;

	if (!r->dev || p->res || sm->state != MD1_SM_MAPPED)
		return -EINVAL;
	p->spm = syscon_regmap_lookup_by_phandle(r->dev->of_node, "mediatek,spm");
	if (IS_ERR(p->spm))
		return PTR_ERR(p->spm);
	ret = mt6761_md1_attach_domain(r->dev, "vcore", &p->vcore);
	if (ret)
		return ret;
	ret = mt6761_md1_attach_domain(r->dev, "md1", &p->md1);
	if (ret)
		return ret;
	p->res = r;
	p->shmem = sm;
	p->flight_mode = true;
	return 0;
}

/* genpd runtime suspend may return success even if domain power-off failed. */
static inline int mt6761_md1_check_domain(struct mt6761_md1_power *p, bool on)
{
	unsigned int a, b;
	int ret;

	ret = regmap_read(p->spm, 0x180, &a);
	if (!ret)
		ret = regmap_read(p->spm, 0x184, &b);
	if (ret)
		return ret;
	return (a & 1) == on && (b & 1) == on ? 0 : -EIO;
}

static inline int mt6761_md1_reset_hif(struct mt6761_md1_resources *r, u32 nc)
{
	struct regmap *infra = r->access.infra;
	u32 off, last = MT6761_CCIF_LAST_REG;
	int ret;

	ret = regmap_write(infra, 0x150, BIT(8));
	if (!ret)
		ret = regmap_write(infra, 0x154, BIT(8));
	if (ret)
		return ret;
	/* Reset clears channel state. SRAM needs explicit 32-bit accesses. */
	for (off = MT6761_CCIF_SRAM_REG; off <= last; off += 4) {
		ret = regmap_write(r->ccif.ap, off, 0);
		if (!ret)
			ret = regmap_write(r->md_ccif, off, 0);
		if (ret)
			return ret;
	}
	/* Last 12 bytes identify the 10 KiB MDSS debug region at NC + 2 KiB. */
	ret = regmap_write(r->ccif.ap, last - 8, 0x7274626e);
	if (!ret)
		ret = regmap_write(r->ccif.ap, last - 4, nc + 2048);
	if (!ret)
		ret = regmap_write(r->ccif.ap, last, 10240);
	if (!ret)
		r->ccif.tx_fault = false;
	return ret;
}

static inline int mt6761_md1_reset_cldma(struct regmap *infra)
{
	int ret;

	/* Reset aliases are write-only. Never echo unrelated reset bits. */
	ret = regmap_write(infra, 0x140, BIT(6));
	if (!ret)
		ret = regmap_write(infra, 0x144, BIT(6));
	if (!ret)
		ret = regmap_write(infra, 0x150, BIT(2));
	if (!ret)
		ret = regmap_write(infra, 0x154, BIT(2));
	if (!ret)
		ret = regmap_update_bits(infra, 0xc00, BIT(1), BIT(1));
	return ret;
}

static inline int mt6761_md1_drop_vote(struct mt6761_md1_power *p)
{
	int ret;

	if (p->vote) {
		ret = dev_pm_genpd_set_performance_state(p->vcore, 0);
		if (ret)
			return ret;
		p->vote = false;
	}
	if (p->vcore_on) {
		p->vcore_on = false;
		ret = pm_runtime_put_sync_suspend(p->vcore);
		if (ret < 0)
			return ret;
	}
	return 0;
}

/* Refuse further transitions on a failed stop. Do not tear down a live bus. */
static inline int mt6761_md1_power_down(struct mt6761_md1_power *p)
{
	struct mt6761_md1_resources *r = p->res;
	int ret;

	if (p->state == MD1_POWER_IDLE)
		return 0;
	if (p->state == MD1_POWER_STUCK)
		return -EIO;
	p->state = MD1_POWER_STUCK;
	if (p->hif) {
		ret = p->ops->stop_hif(p->data);
		if (ret || r->cldma.state != CLDMA_STOPPED)
			return ret ?: -EBUSY;
		p->hif = false;
	}
	if (p->domain) {
		p->domain = false;
		ret = pm_runtime_put_sync_suspend(p->md1);
		if (ret < 0)
			return ret;
	}
	ret = mt6761_md1_check_domain(p, false);
	if (ret)
		return ret;
	if (r->access.state != MD1_OFF) {
		ret = mt6761_md1_source_off(&r->access);
		if (ret)
			return ret;
		/* MT6357 tracks flight mode in software. Only MT6359 selects HW BBLPM. */
		p->flight_mode = true;
		ret = mt6761_md1_gate(&r->access);
		if (ret)
			return ret;
	}
	if (p->budget) {
		ret = p->ops->power_budget(p->data, false);
		if (ret)
			return ret;
		p->budget = false;
	}
	if (p->cldma) {
		clk_bulk_disable_unprepare(1, r->clocks);
		p->cldma = false;
	}
	if (p->ccif) {
		ret = regmap_write(r->access.infra, 0x22c, 0);
		if (ret)
			return ret;
		clk_bulk_disable_unprepare(ARRAY_SIZE(r->clocks) - 1, r->clocks + 1);
		p->ccif = false;
	}
	ret = mt6761_md1_drop_vote(p);
	if (ret)
		return ret;
	p->shmem->pending = false;
	p->shmem->state = MD1_SM_MAPPED;
	p->state = MD1_POWER_IDLE;
	return 0;
}

static inline int mt6761_md1_power_up(struct mt6761_md1_power *p,
				      const struct mt6761_md1_power_ops *ops, void *data)
{
	struct mt6761_md1_resources *r = p->res;
	int ret;

	if (!r || !ops || !ops->start_hif || !ops->stop_hif || !ops->power_budget)
		return -EINVAL;
	if (p->state != MD1_POWER_IDLE || r->access.state != MD1_OFF ||
	    r->cldma.state != CLDMA_STOPPED || p->shmem->state != MD1_SM_MAPPED)
		return -EBUSY;
	ret = mt6761_md1_check_domain(p, false);
	if (ret)
		return ret;
	p->ops = ops;
	p->data = data;
	p->state = MD1_POWER_STARTING;
	p->unwind_error = 0;
	ret = pm_runtime_resume_and_get(p->vcore);
	if (ret < 0)
		goto unwind;
	p->vcore_on = true;
	/* BSP VCORE_OPP_0 requests gear 3, genpd state 4. */
	ret = dev_pm_genpd_set_performance_state(p->vcore, 4);
	if (ret)
		goto unwind;
	p->vote = true;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(r->clocks) - 1, r->clocks + 1);
	if (ret)
		goto unwind;
	p->ccif = true;
	ret = regmap_write(r->access.infra, 0x22c, 1);
	if (ret)
		goto unwind;
	ret = mt6761_md1_shmem_prepare(p->shmem);
	if (ret)
		goto unwind;
	ret = mt6761_md1_reset_hif(r, p->shmem->bank.view.nc_base);
	if (ret)
		goto unwind;
	ret = clk_bulk_prepare_enable(1, r->clocks);
	if (ret)
		goto unwind;
	p->cldma = true;
	ret = mt6761_md1_reset_cldma(r->access.infra);
	if (ret)
		goto unwind;
	p->hif = true;
	ret = ops->start_hif(data);
	if (ret)
		goto unwind;
	if (r->cldma.state != CLDMA_RUNNING) {
		ret = -EIO;
		goto unwind;
	}
	ret = mt6761_md1_prepare(&r->access, r->vmodem);
	if (ret)
		goto unwind;
	p->flight_mode = false;
	ret = pm_runtime_resume_and_get(p->md1);
	if (ret < 0)
		goto unwind;
	p->domain = true;
	ret = mt6761_md1_check_domain(p, true);
	if (ret)
		goto unwind;
	ret = ops->power_budget(data, true);
	if (ret)
		goto unwind;
	p->budget = true;
	ret = mt6761_md1_pre_access(&r->access);
	if (ret)
		goto unwind;
	p->state = MD1_POWER_ARMED;
	return 0;

unwind:
	p->unwind_error = mt6761_md1_power_down(p);
	return ret;
}

/* Caller confirms IRQ readiness after establishing all handlers and workers. */
static inline int mt6761_md1_power_release(struct mt6761_md1_power *p, bool irqs_ready)
{
	int ret;

	if (p->state != MD1_POWER_ARMED || !irqs_ready || !p->hif || p->flight_mode ||
	    p->res->ccif.tx_fault || p->res->cldma.state != CLDMA_RUNNING ||
	    p->shmem->state != MD1_SM_WAIT_HS1)
		return -EINVAL;
	ret = mt6761_md1_check_domain(p, true);
	if (!ret)
		ret = mt6761_md1_release(&p->res->access);
	if (ret) {
		p->unwind_error = mt6761_md1_power_down(p);
		return ret;
	}
	p->state = MD1_POWER_BOOTING;
	return 0;
}

static inline int mt6761_md1_power_ready(struct mt6761_md1_power *p)
{
	int ret;

	if (p->state != MD1_POWER_BOOTING || p->shmem->state != MD1_SM_READY)
		return -EINVAL;
	ret = mt6761_md1_drop_vote(p);
	if (!ret)
		p->state = MD1_POWER_RUNNING;
	return ret;
}
#endif
