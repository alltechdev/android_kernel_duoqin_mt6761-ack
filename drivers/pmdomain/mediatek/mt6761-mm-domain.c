// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 MM genpd port of MediaTek clk-mt6761-pg.c.
 * Copyright (c) 2019 MediaTek Inc.
 * Native adaptation Copyright (c) 2026 alltechdev.
 */
#include <dt-bindings/clock/mt6761-clk.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_clk.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>
#include <soc/mediatek/mt6761-smi.h>

#include "mt6761-mm-seq.h"
#include "mt6761-cam-domain.h"
#include "mt6761-mfg-domain.h"
#include "mt6761-radio-domain.h"

#define MT6761_MM_ID 3
#define MT6761_DOMAIN_COUNT 10
#define MT6761_MM_SUBCLOCKS 4

enum mt6761_mm_hw_state {
	MT6761_MM_UNKNOWN,
	MT6761_MM_ON,
	MT6761_MM_OFF,
};

struct mt6761_mm_domain {
	struct device *dev;
	struct regmap *spm;
	struct regmap *infra;
	struct clk_bulk_data basic;
	struct clk_bulk_data sub[MT6761_MM_SUBCLOCKS];
	bool basic_on;
	bool sub_on;
	bool provider_registered;
	bool observed_off;
	bool lk_bypass;
	enum mt6761_mm_hw_state state;
	struct mutex lock;
	struct generic_pm_domain genpd;
	struct generic_pm_domain *domains[MT6761_DOMAIN_COUNT];
	struct genpd_onecell_data data;
};

/*
 * LK owns physical OVL0 reads until the first native modeset. The MM
 * provider is a singleton on F21 and cannot be unbound at runtime.
 */
static bool lk_live;
static struct clk_bulk_data lk_clocks[10];
static int lk_count;

bool mt6761_lk_active(void)
{
	return READ_ONCE(lk_live);
}
EXPORT_SYMBOL_GPL(mt6761_lk_active);

void mt6761_lk_release(void)
{
	if (!mt6761_lk_active())
		return;
	WRITE_ONCE(lk_live, false);
	clk_bulk_disable_unprepare(lk_count, lk_clocks);
	clk_bulk_put(lk_count, lk_clocks);
	lk_count = 0;
}
EXPORT_SYMBOL_GPL(mt6761_lk_release);

static int mt6761_lk_vote(struct device_node *node, int index)
{
	struct of_phandle_args spec = { .np = node, .args_count = 1, .args = { index } };
	struct clk *clk;

	if (!node || lk_count >= ARRAY_SIZE(lk_clocks))
		return -EINVAL;
	clk = of_clk_get_from_provider(&spec);
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	lk_clocks[lk_count++].clk = clk;
	return 0;
}

static int mt6761_lk_pin(void)
{
	static const int ids[] = {
		CLK_MM_DISP_OVL0, CLK_MM_DISP_OVL0_2L, CLK_MM_DISP_RDMA0,
		CLK_MM_DSI0, CLK_MM_DIG_DSI, CLK_MM_F26M_HRTWT,
	};
	struct device_node *node;
	struct clk *clk;
	int ret = 0, i;

	node = of_find_compatible_node(NULL, NULL, "mediatek,mt6761-mmsys");
	for (i = 0; i < ARRAY_SIZE(ids) && !ret; i++)
		ret = mt6761_lk_vote(node, ids[i]);
	of_node_put(node);
	if (ret)
		goto fail;
	node = of_find_compatible_node(NULL, NULL, "mediatek,mt6761-mipi-tx");
	clk = node ? of_clk_get(node, 0) : ERR_PTR(-ENODEV);
	of_node_put(node);
	if (IS_ERR(clk)) {
		ret = PTR_ERR(clk);
		goto fail;
	}
	lk_clocks[lk_count++].clk = clk;
	node = of_find_compatible_node(NULL, NULL, "mediatek,mt6761-disp-pwm");
	for (i = 0; i < 2; i++) {
		clk = node ? of_clk_get(node, i) : ERR_PTR(-ENODEV);
		if (IS_ERR(clk)) {
			ret = PTR_ERR(clk);
			break;
		}
		lk_clocks[lk_count++].clk = clk;
	}
	of_node_put(node);
	if (!ret)
		ret = clk_bulk_prepare_enable(lk_count, lk_clocks);
	if (!ret) {
		WRITE_ONCE(lk_live, true);
		return 0;
	}
fail:
	clk_bulk_put(lk_count, lk_clocks);
	lk_count = 0;
	return ret;
}

static void mt6761_lk_cleanup(void *unused)
{
	mt6761_lk_release();
}

/*
 * Only retain the F21 bootloader pipeline when the reserved buffers,
 * live layers, DSI configuration and physical fetches all match.
 * The caller has verified MM power, bus protection and SMI clocks.
 */
static bool mt6761_lk_valid(void)
{
	struct device_node *fb;
	u64 region[2];
	void __iomem *base;
	u32 y, next, gates;
	int i;
	bool ok;

	if (!of_machine_is_compatible("qin,f21-pro"))
		return false;
	fb = of_find_node_by_path("/reserved-memory/mblock-11-framebuffer");
	if (!fb)
		return false;
	ok = of_property_read_bool(fb, "no-map") &&
	     of_device_is_compatible(fb, "mediatek,framebuffer") &&
	     of_property_count_u64_elems(fb, "reg") == 2 &&
	     !of_property_read_u64_array(fb, "reg", region, 2) &&
	     region[0] == 0x7faa0000 && region[1] == 0x420000;
	of_node_put(fb);
	if (!ok)
		return false;
	base = ioremap(0x14000000, 0x15000);
	if (!base)
		return false;
	gates = readl(base + 0x100);
	ok = gates == 0xcf85fa7f &&
	     readl(base + 0xb02c) == 3 && !readl(base + 0xc02c) &&
	     readl(base + 0xb020) == 0x028001e0 &&
	     readl(base + 0xd010) == 0x101 &&
	     readl(base + 0x14000) == 1 && readl(base + 0x14014) == 1 &&
	     readl(base + 0x14018) == 0xc && readl(base + 0x1401c) == 0x2c0305a0;
	if (!ok)
		goto out;
	/*
	 * Only OVL0 is fetching. All MDP, WDMA and fake-engine gates
	 * are off in the exact gate signature above. Their dormant port
	 * configuration is not a property of the active scanout.
	 */
	for (i = 0; ok && i < 4; i++)
		ok = !(readl(base + 0x3380 + 4 * i) & BIT(0));
	for (i = 0; ok && i < 2; i++)
		ok = readl(base + 0xb030 + i * 32) == 0x21ff &&
		     readl(base + 0xb038 + i * 32) == 0x028001e0 &&
		     readl(base + 0xb044 + i * 32) == 1920 &&
		     readl(base + 0xbf40 + i * 32) == region[0] + i * 1920 * 640;
	if (ok) {
		y = readl(base + 0xd0fc);
		usleep_range(1100, 1300);
		next = readl(base + 0xd0fc);
		ok = next != y;
	}
out:
	iounmap(base);
	return ok;
}

static int mt6761_mm_basic_on(struct mt6761_mm_domain *mm)
{
	int ret;

	if (mm->basic_on)
		return 0;
	ret = clk_bulk_prepare_enable(1, &mm->basic);
	if (!ret)
		mm->basic_on = true;
	return ret;
}

static int mt6761_mm_sub_on(struct mt6761_mm_domain *mm)
{
	int ret;

	if (mm->sub_on)
		return 0;
	ret = clk_bulk_prepare_enable(MT6761_MM_SUBCLOCKS, mm->sub);
	if (!ret)
		mm->sub_on = true;
	return ret;
}

static void mt6761_mm_sub_off(struct mt6761_mm_domain *mm)
{
	if (mm->sub_on) {
		clk_bulk_disable_unprepare(MT6761_MM_SUBCLOCKS, mm->sub);
		mm->sub_on = false;
	}
}

static void mt6761_mm_basic_off(struct mt6761_mm_domain *mm)
{
	if (mm->basic_on) {
		clk_bulk_disable_unprepare(1, &mm->basic);
		mm->basic_on = false;
	}
}

/* Caller holds the domain lock and a basic MM clock vote. */
static int mt6761_mm_hw_on(struct mt6761_mm_domain *mm)
{
	int ret;

	mm->state = MT6761_MM_UNKNOWN;
	ret = mt6761_mm_power_sequence(mm->spm, true);
	if (ret)
		return ret;
	ret = mt6761_mm_sub_on(mm);
	if (ret)
		return ret;
	ret = mt6761_mm_release(mm->spm, mm->infra);
	if (!ret)
		mm->state = MT6761_MM_ON;
	return ret;
}

static int mt6761_mm_hw_off(struct mt6761_mm_domain *mm, bool repair)
{
	int ret;

	mm->state = MT6761_MM_UNKNOWN;
	if (repair) {
		/* Recover a powered, clocked block before asking for SRAM ACK.
		 * Protection remains asserted until the OFF transaction finishes.
		 */
		ret = mt6761_mm_power_sequence(mm->spm, true);
		if (ret)
			return ret;
		ret = mt6761_mm_sub_on(mm);
		if (ret)
			return ret;
	}
	ret = mt6761_mm_isolate(mm->spm, mm->infra);
	if (ret)
		return ret;
	mt6761_mm_sub_off(mm);
	ret = mt6761_mm_power_sequence(mm->spm, false);
	if (ret)
		return ret;
	mm->observed_off = true;
	mm->state = MT6761_MM_OFF;
	mt6761_mm_basic_off(mm);
	return 0;
}

static int mt6761_mm_power_on(struct generic_pm_domain *genpd)
{
	struct mt6761_mm_domain *mm = container_of(genpd, struct mt6761_mm_domain, genpd);
	int ret, cleanup;

	mutex_lock(&mm->lock);
	ret = mt6761_mm_basic_on(mm);
	if (ret)
		goto out;
	ret = mt6761_mm_hw_on(mm);
	if (ret) {
		cleanup = mt6761_mm_hw_off(mm, true);
		if (cleanup)
			dev_err(mm->dev, "MM power-on rollback failed: %d (original %d)\n",
				cleanup, ret);
	}
out:
	mutex_unlock(&mm->lock);
	return ret;
}

static int mt6761_mm_power_off(struct generic_pm_domain *genpd)
{
	struct mt6761_mm_domain *mm = container_of(genpd, struct mt6761_mm_domain, genpd);
	int ret, state, cleanup;

	if (mt6761_lk_active() || mt6761_cam_busy(mm->domains[MT6761_CAM_ID]))
		return -EBUSY;
	mutex_lock(&mm->lock);
	ret = mt6761_mm_basic_on(mm);
	if (ret)
		goto out;
	state = mt6761_mm_state(mm->spm);
	if (state < 0 && state != -EAGAIN) {
		ret = state;
		goto out;
	}
	if (state != 1 || mm->state != MT6761_MM_ON) {
		ret = mt6761_mm_hw_on(mm);
		if (ret)
			goto recover;
	} else {
		ret = mt6761_mm_sub_on(mm);
		if (ret)
			goto out;
	}
	ret = mt6761_mm_hw_off(mm, false);
	if (!ret)
		goto out;
recover:
	/* A rejected genpd OFF leaves software ON. Restore that real state;
	 * if repair fails, keep tracked votes for a later retry, never gate an
	 * uncertain powered block merely to balance a reference counter.
	 */
	cleanup = mt6761_mm_hw_on(mm);
	if (cleanup)
		dev_err(mm->dev, "MM power-off recovery failed: %d (original %d)\n",
			cleanup, ret);
out:
	mutex_unlock(&mm->lock);
	return ret;
}

static struct generic_pm_domain *mt6761_mm_xlate(
		const struct of_phandle_args *spec, void *data)
{
	struct genpd_onecell_data *domains = data;

	if (spec->args_count != 1 || spec->args[0] >= MT6761_DOMAIN_COUNT)
		return ERR_PTR(-EINVAL);
	if (!domains->domains[spec->args[0]])
		return ERR_PTR(-EOPNOTSUPP);
	if (spec->args[0] == MT6761_CAM_ID &&
	    !mt6761_cam_ready_for_clients(domains->domains[MT6761_CAM_ID]))
		return ERR_PTR(-EPROBE_DEFER);
	return domains->domains[spec->args[0]];
}

static void mt6761_mm_put_clock(void *data)
{
	clk_put(data);
}

static void mt6761_mm_drop_votes(void *data)
{
	struct mt6761_mm_domain *mm = data;

	mt6761_mm_sub_off(mm);
	mt6761_mm_basic_off(mm);
}

static void mt6761_mm_remove_domain(void *data)
{
	struct mt6761_mm_domain *mm = data;
	int ret = pm_genpd_remove(&mm->genpd);

	if (ret)
		dev_err(mm->dev, "MM genpd cleanup failed: %d\n", ret);
}

static void mt6761_mm_remove_provider(void *data)
{
	struct mt6761_mm_domain *mm = data;

	if (mm->provider_registered)
		of_genpd_del_provider(mm->dev->of_node);
}

static int mt6761_mm_get_clocks(struct mt6761_mm_domain *mm, struct device_node *node)
{
	static const char * const names[] = { "mm", "mm-0", "mm-1", "mm-2", "mm-3" };
	struct clk_bulk_data *clock;
	struct clk *clk;
	const char *name;
	int i, ret;

	if (of_clk_get_parent_count(node) != ARRAY_SIZE(names) ||
	    of_property_count_strings(node, "clock-names") != ARRAY_SIZE(names))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		ret = of_property_read_string_index(node, "clock-names", i, &name);
		if (ret || strcmp(name, names[i]))
			return -EINVAL;
		clk = of_clk_get_by_name(node, names[i]);
		if (IS_ERR(clk))
			return PTR_ERR(clk);
		ret = devm_add_action_or_reset(mm->dev, mt6761_mm_put_clock, clk);
		if (ret)
			return ret;
		clock = i ? &mm->sub[i - 1] : &mm->basic;
		clock->id = names[i];
		clock->clk = clk;
	}
	return 0;
}

static int mt6761_mm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *child;
	struct mt6761_mm_domain *mm;
	unsigned int id, value, count;
	int state, ret;

	mm = devm_kzalloc(dev, sizeof(*mm), GFP_KERNEL);
	if (!mm)
		return -ENOMEM;
	mm->dev = dev;
	mutex_init(&mm->lock);
	if (!dev->parent || !dev->parent->of_node)
		return -ENODEV;
	mm->spm = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(mm->spm))
		return dev_err_probe(dev, PTR_ERR(mm->spm), "SPM syscon unavailable\n");
	count = of_count_phandle_with_args(dev->of_node, "access-controllers", NULL);
	if (count != 1)
		return -EINVAL;
	mm->infra = syscon_regmap_lookup_by_phandle(dev->of_node, "access-controllers");
	if (IS_ERR(mm->infra))
		return dev_err_probe(dev, PTR_ERR(mm->infra), "INFRACFG_AO unavailable\n");
	count = of_get_available_child_count(dev->of_node);
	if (!count || count > 7)
		return -EOPNOTSUPP;
	child = NULL;
	while ((child = of_get_next_available_child(dev->of_node, child))) {
		ret = of_property_read_u32(child, "reg", &id);
		if (ret || id == MT6761_MM_ID)
			break;
	}
	if (!child)
		return -EOPNOTSUPP;
	if (!ret)
		ret = mt6761_mm_get_clocks(mm, child);
	of_node_put(child);
	if (ret)
		return dev_err_probe(dev, ret, "Invalid MM domain/clock description\n");
	ret = devm_add_action_or_reset(dev, mt6761_mm_drop_votes, mm);
	if (ret)
		return ret;
	state = mt6761_mm_state(mm->spm);
	if (state < 0)
		return dev_err_probe(dev, state, "SPM state is unreadable or transitioning\n");
	if (state) {
		/* Adopt a coherent live domain without resetting it at probe. */
		ret = regmap_read(mm->spm, MT6761_MM_PWR_CON, &value);
		if (ret)
			return ret;
		if ((value & 0x111f) != 0x0d)
			return dev_err_probe(dev, -EUCLEAN, "Inherited MM control is inconsistent\n");
		ret = regmap_read(mm->infra, 0x258, &value);
		if (ret)
			return ret;
		if (value & MT6761_MM_PROT1_MASK)
			return -EUCLEAN;
		ret = regmap_read(mm->infra, 0x228, &value);
		if (ret)
			return ret;
		if (value & MT6761_MM_PROT2_MASK)
			return -EUCLEAN;
		ret = mt6761_mm_basic_on(mm);
		if (ret)
			return ret;
		ret = mt6761_mm_sub_on(mm);
		if (ret)
			return ret;
		if (mt6761_lk_valid() && !mt6761_lk_pin()) {
			ret = devm_add_action_or_reset(dev, mt6761_lk_cleanup, NULL);
			if (ret)
				return ret;
			mm->lk_bypass = true;
		}
	}
	mm->observed_off = !state;
	mm->state = state ? MT6761_MM_ON : MT6761_MM_OFF;
	/*
	 * Unless the bootloader is using physical addresses, M4U needs
	 * a power-off before replacing the translation table. Waiting
	 * for every consumer to bind before allowing the first power-off
	 * would make the handoff circular. Keep the runtime PM vote checks,
	 * bus protection and both power acknowledgements in force.
	 */
	mm->genpd.flags = GENPD_FLAG_NO_STAY_ON;
	mm->genpd.name = "mt6761-mm";
	mm->genpd.power_on = mt6761_mm_power_on;
	mm->genpd.power_off = mt6761_mm_power_off;
	ret = pm_genpd_init(&mm->genpd, NULL, !state);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, mt6761_mm_remove_domain, mm);
	if (ret)
		return ret;
	mm->domains[MT6761_MM_ID] = &mm->genpd;
	for_each_available_child_of_node_scoped(dev->of_node, radio) {
		ret = of_property_read_u32(radio, "reg", &id);
		if (ret)
			return ret;
		if (id == MT6761_CAM_ID) {
			if (mm->domains[id])
				return -EINVAL;
			ret = mt6761_cam_register(dev, radio, mm->spm, mm->infra,
						  &mm->genpd, &mm->domains[id]);
			if (ret)
				return dev_err_probe(dev, ret, "CAM domain registration failed\n");
			count--;
			continue;
		}
		if (id > 1)
			continue;
		ret = mt6761_radio_register(dev, mm->spm, mm->infra,
					     mm->domains, id);
		if (ret)
			return dev_err_probe(dev, ret, "Radio domain %u failed\n", id);
		count--;
	}
	if (count != 1 && count != 4)
		return -EINVAL;
	if (count == 4) {
		ret = mt6761_mfg_register(dev, mm->spm, mm->infra, mm->domains);
		if (ret)
			return dev_err_probe(dev, ret, "GPU domain registration failed\n");
	}
	mm->data.domains = mm->domains;
	mm->data.num_domains = MT6761_DOMAIN_COUNT;
	mm->data.xlate = mt6761_mm_xlate;
	/* Reserve cleanup before publication. No fallible allocation may follow
	 * provider publication, when another consumer can already attach.
	 */
	ret = devm_add_action_or_reset(dev, mt6761_mm_remove_provider, mm);
	if (ret)
		return ret;
	ret = of_genpd_add_provider_onecell(dev->of_node, &mm->data);
	if (ret)
		return ret;
	mm->provider_registered = true;
	platform_set_drvdata(pdev, mm);
	return 0;
}

/* The built-in SMI common supplier is itself attached to the MM domain. */
int mt6761_mm_attach_smi(struct device *dev, struct regmap *smi)
{
	struct generic_pm_domain *pd;
	struct mt6761_mm_domain *mm;

	if (IS_ERR_OR_NULL(dev->pm_domain) || !smi ||
	    !of_device_is_compatible(dev->of_node, "mediatek,mt6761-smi-common"))
		return -EINVAL;
	pd = pd_to_genpd(dev->pm_domain);
	if (pd->power_on != mt6761_mm_power_on)
		return -EINVAL;
	mm = container_of(pd, struct mt6761_mm_domain, genpd);
	if (!mm->domains[MT6761_CAM_ID])
		return 0;
	if (!device_link_add(dev, mm->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		return -EINVAL;
	return mt6761_cam_attach(mm->domains[MT6761_CAM_ID], dev, smi);
}
EXPORT_SYMBOL_GPL(mt6761_mm_attach_smi);

static const struct of_device_id mt6761_mm_match[] = {
	{ .compatible = "mediatek,mt6761-power-controller" },
	{ }
};

/*
 * The component master holds the bound LARB while testing its attached
 * domain. A power-off observed by this provider ends any bootloader DMA.
 * A later Linux power-on does not restart the bootloader display engine.
 */
bool mt6761_mm_dma_ready(struct device *larb)
{
	struct generic_pm_domain *pd;
	struct mt6761_mm_domain *mm;
	bool ready;

	if (!larb || IS_ERR_OR_NULL(larb->pm_domain) ||
	    !of_device_is_compatible(larb->of_node, "mediatek,mt6761-smi-larb"))
		return false;

	pd = pd_to_genpd(larb->pm_domain);
	if (pd->power_on != mt6761_mm_power_on)
		return false;

	mm = container_of(pd, struct mt6761_mm_domain, genpd);
	mutex_lock(&mm->lock);
	ready = (mm->observed_off || mm->lk_bypass) && mm->state != MT6761_MM_UNKNOWN;
	mutex_unlock(&mm->lock);
	return ready;
}
EXPORT_SYMBOL_GPL(mt6761_mm_dma_ready);

static struct platform_driver mt6761_mm_driver = {
	.probe = mt6761_mm_probe,
	.driver = {
		.name = "mt6761-power-controller",
		.suppress_bind_attrs = true,
		.of_match_table = mt6761_mm_match,
	},
};

/* Claim boot clocks after device initcalls and before unused clock cleanup. */
static int __init mt6761_mm_register(void)
{
	return platform_driver_register(&mt6761_mm_driver);
}
device_initcall_sync(mt6761_mm_register);
