// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2019 MediaTek Inc.
 * F21 4.19 reference 032680ae0e12609682d8338738559392d79cbb1b,
 * drivers/misc/mediatek/connectivity/wmt/common_main/platform/
 * {mt6761.c,include/mt6761.h,mtk_wcn_consys_hw.c}, core/wmt_ic_soc.c,
 * drivers/misc/mediatek/{emi/submodule/mpu_v1.c,
 * base/power/clkbuf_v1/mt6761/mtk_clkbuf_hw.c}, include/memory/mediatek/emi.h.
 */
#ifdef __KERNEL__
#include <linux/arm-smccc.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/limits.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/syscon.h>
#include <linux/of_platform.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#endif

#include "mt6761-consys-power.h"

#define CONN_MPU_REGION	25
#define CONN_EMI_SMC	MTK_SIP_SMC_CMD(0x50b)
#define CONN_DRAM_BASE	0x40000000U
#define CONN_RESET	BIT(12)
#define CONN_RESET_KEY	0x88000000U
#define CONN_OWNER	BIT(4)
#define CONN_PINS	BIT(5)
#define CONN_VCN28_MODE	BIT(6)
#define CONN_DOMAIN	BIT(7)
#define CONN_CHECK_OFF	BIT(8)
#define CONN_RELEASED	BIT(9)
#define CONN_GPS_LNA	BIT(14)
#define CONN_VOLTAGE(i)	BIT(10 + (i))

#ifdef __KERNEL__
static void consys_detach(void *data)
{
	dev_pm_domain_detach(data, true);
}

static void consys_destroy_child(void *data)
{
	of_platform_device_destroy(data, NULL);
}

/* These LK states belong to the CONSYS parent. An incomplete GPS
 * mapping must not prevent Wi-Fi or Bluetooth from starting.
 */
static void consys_gps_pins(struct mt6761_consys_power *p)
{
	struct device *dev = p->res.dev;
	struct pinctrl *pins = devm_pinctrl_get(dev);
	struct pinctrl_state *init, *high;

	if (IS_ERR(pins))
		return;
	init = pinctrl_lookup_state(pins, "gps_lna_state_init");
	high = pinctrl_lookup_state(pins, "gps_lna_state_oh");
	if (IS_ERR(init) || IS_ERR(high))
		return;
	p->gps_pins = pins;
	p->gps_init = init;
	p->gps_high = high;
}

static int consys_attach(struct mt6761_consys_power *p)
{
	struct device *dev = p->res.dev;
	struct platform_device *child;
	struct device_node *node;
	struct resource *res;
	int ret;

	node = of_get_child_by_name(dev->of_node, "power-sequencer");
	if (!node)
		return -EINVAL;
	child = of_platform_device_create(node, NULL, dev);
	of_node_put(node);
	if (!child)
		return -ENODEV;
	ret = devm_add_action_or_reset(dev, consys_destroy_child, &child->dev);
	if (ret)
		return ret;
	/* LK supplies GPS states on the parent. Keep CONN pinmux separate. */
	p->pins = devm_pinctrl_get(&child->dev);
	if (IS_ERR(p->pins))
		return dev_err_probe(dev, PTR_ERR(p->pins), "CONSYS pins resource\n");
	p->on = pinctrl_lookup_state(p->pins, "conn-on");
	if (IS_ERR(p->on))
		return dev_err_probe(dev, PTR_ERR(p->on), "CONSYS on resource\n");
	p->off = pinctrl_lookup_state(p->pins, "conn-off");
	if (IS_ERR(p->off))
		return dev_err_probe(dev, PTR_ERR(p->off), "CONSYS off resource\n");
	res = platform_get_resource(child, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x180b3000 || resource_size(res) != 0x100)
		return -EINVAL;
	p->afe = devm_ioremap_resource(dev, res);
	if (IS_ERR(p->afe))
		return dev_err_probe(dev, PTR_ERR(p->afe), "CONSYS afe resource\n");
	/* genpd_dev_pm_attach_by_id passes power_on=false. The virtual
	 * device is suspended until the ordered runtime PM vote below.
	 */
	p->domain = dev_pm_domain_attach_by_id(&child->dev, 0);
	if (IS_ERR_OR_NULL(p->domain))
		return dev_err_probe(dev, p->domain ? PTR_ERR(p->domain) : -ENODEV,
				     "CONSYS deferred domain attach\n");
	/*
	 * The Wi-Fi and Bluetooth firmware keeps running while Linux sleeps.
	 * Otherwise genpd turns its domain off in every system sleep.
	 */
	dev_pm_syscore_device(p->domain, true);
	return devm_add_action_or_reset(dev, consys_detach, p->domain);
}

int mt6761_consys_power_init(struct platform_device *pdev, struct mt6761_consys_power *p)
{
	struct device *dev = &pdev->dev;
	int ret;

	ret = mt6761_consys_get_resources(pdev, &p->res);
	if (ret)
		return ret;
	p->misc_on = devm_platform_ioremap_resource(pdev, 8);
	if (IS_ERR(p->misc_on))
		return dev_err_probe(dev, PTR_ERR(p->misc_on), "CONSYS misc_on resource\n");
	p->pwrap = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,pwrap");
	if (IS_ERR(p->pwrap))
		return dev_err_probe(dev, PTR_ERR(p->pwrap), "CONSYS pwrap resource\n");
	ret = consys_attach(p);
	if (ret)
		return ret;
	consys_gps_pins(p);
	return devm_pm_runtime_enable(dev);
}
#endif

/* The 4.19 CONSYS power-on parks the GPS LNA pin in its init state before
 * GPS is first used. Without this the pin keeps the LK output setting until
 * the first GPS session ends. A failed GPS pin must not stop Wi-Fi or
 * Bluetooth.
 */
static void consys_gps_idle(struct mt6761_consys_power *p)
{
	int ret;

	if (!p->gps_pins || (p->held & CONN_GPS_LNA))
		return;
	ret = pinctrl_select_state(p->gps_pins, p->gps_init);
	if (ret)
		dev_warn(p->res.dev, "GPS LNA idle state failed: %d\n", ret);
}

static u32 consys_mpu_read(unsigned int field, unsigned int group)
{
	struct arm_smccc_res res;

	arm_smccc_smc(CONN_EMI_SMC, 2, field, CONN_MPU_REGION, group, 0, 0, 0, &res);
	return res.a0;
}

/* BSP region 25 grants only AP (0) and CONN (2) access. Group 0 requests
 * a lock until reboot. Never replace a conflicting existing owner.
 */
static int consys_protect(struct mt6761_consys_resources *r)
{
	const u32 forbid = 0xb6db6d;
	const u32 apc[] = { BIT(31) | (forbid & ~(7U | (7U << 6))), forbid };
	u32 start = r->emi_base >> 16;
	u32 end = (r->emi_base + r->emi_size - 1) >> 16;
	/* mpu_v1.c uses the low 24 bits for DRAM-relative page numbers. */
	u32 sa = consys_mpu_read(0, 0) & 0xffffff;
	u32 ea = consys_mpu_read(1, 0) & 0xffffff;
	u32 actual[2];
	int i;

	if ((sa || ea) && (sa != start - (CONN_DRAM_BASE >> 16) ||
			   ea != end - (CONN_DRAM_BASE >> 16)))
		return -EBUSY;
	if (!r->emi_lock_requested && !(consys_mpu_read(2, 0) & BIT(31))) {
		for (i = 1; i >= 0; i--) {
			struct arm_smccc_res res;

			arm_smccc_smc(CONN_EMI_SMC, 0, start | (CONN_MPU_REGION << 24),
				      end | (i << 24), apc[i], 0, 0, 0, &res);
			if (res.a0)
				return -EIO;
		}
		r->emi_lock_requested = true;
	}
	sa = consys_mpu_read(0, 0) & 0xffffff;
	ea = consys_mpu_read(1, 0) & 0xffffff;
	/* The lock request is not echoed by the F21 firmware. Check all
	 * sixteen 3-bit domain permissions on every power-up.
	 */
	actual[0] = consys_mpu_read(2, 0);
	actual[1] = consys_mpu_read(2, 1);
	if (sa != start - (CONN_DRAM_BASE >> 16) || ea != end - (CONN_DRAM_BASE >> 16) ||
	    ((actual[0] ^ apc[0]) & ~BIT(31)) || actual[1] != apc[1]) {
#ifdef __KERNEL__
		dev_err(r->dev, "CONSYS region %d readback pages %#x-%#x APC %#x/%#x\n",
			CONN_MPU_REGION, sa, ea, actual[0], actual[1]);
#endif
		return -EACCES;
	}
	return 0;
}

static int consys_remap(struct mt6761_consys_resources *r)
{
	u32 base = r->emi_base >> 24;
	unsigned int val;
	int ret;

	ret = consys_protect(r);
	if (ret)
		return ret;
	ret = regmap_update_bits(r->infra, 0x380, 0xfff, base);
	if (ret)
		return ret;
	ret = regmap_update_bits(r->infra, 0x388, 0xfff0000, 0x100000);
	if (ret)
		return ret;
	ret = regmap_read(r->infra, 0x380, &val);
	if (ret || (val & 0xfff) != base)
		return ret ?: -EIO;
	ret = regmap_read(r->infra, 0x388, &val);
	if (ret || (val & 0xfff0000) != 0x100000)
		return ret ?: -EIO;
	return 0;
}

static int consys_stage(struct mt6761_consys_power *p)
{
	struct mt6761_consys_resources *r = &p->res;
	struct mt6761_consys_version v;
	void __iomem *emi;
	unsigned int i;
	int ret;

	ret = mt6761_consys_read_version(r, &v);
	if (ret)
		return ret;
	ret = mt6761_wmt_patch_load(&p->bundle, r->dev, 0x6761, v.ip, v.hw, v.rom, r->emi_size);
	if (ret)
		return ret;
	/* The patch loader validated every offset and pinned the four files.
	 * Only access the no-map reservation via a temporary Device mapping.
	 */
	emi = ioremap(r->emi_base, r->emi_size);
	if (!emi)
		return -ENOMEM;
	for (i = 0; i < MT6761_PATCH_MCU; i++) {
		const struct mt6761_wmt_ram *ram = &p->bundle.ram[i];

		memcpy_toio(emi + ram->offset, ram->data, ram->size);
		memcpy_toio(emi + ram->build_offset, ram->data - 48, 15);
		writeb(0, emi + ram->build_offset + 15);
	}
	/* Drain posted DRAM writes before allowing MCU fetch. */
	wmb();
	readb(emi + p->bundle.ram[MT6761_RAM_MCU].offset);
	iounmap(emi);
	return 0;
}

static int consys_reset(struct mt6761_consys_resources *r, bool assert_reset)
{
	unsigned int val;
	int ret;

	ret = regmap_write_bits(r->rgu, 0x18, 0xff000000U | CONN_RESET,
				CONN_RESET_KEY | (assert_reset ? CONN_RESET : 0));
	if (ret)
		return ret;
	ret = regmap_read(r->rgu, 0x18, &val);
	if (ret)
		return ret;
	return !!(val & CONN_RESET) == assert_reset ? 0 : -EIO;
}

static int consys_rail_on(struct mt6761_consys_power *p, unsigned int rail, int uv)
{
	struct regulator *reg = p->res.rails[rail];
	int ret;

	ret = regulator_set_voltage(reg, uv, uv);
	if (ret)
		return ret;
	p->held |= CONN_VOLTAGE(rail);
	ret = regulator_enable(reg);
	if (!ret)
		p->held |= BIT(rail);
	return ret;
}

static int consys_rail_off(struct mt6761_consys_power *p, unsigned int rail)
{
	int ret;

	if (p->held & BIT(rail)) {
		ret = regulator_disable(p->res.rails[rail]);
		if (ret)
			return ret;
		p->held &= ~BIT(rail);
	}
	if (p->held & CONN_VOLTAGE(rail)) {
		ret = regulator_set_voltage(p->res.rails[rail], 0, INT_MAX);
		if (ret)
			return ret;
		p->held &= ~CONN_VOLTAGE(rail);
	}
	return 0;
}

static int consys_vcn28(struct mt6761_consys_power *p)
{
	struct regmap *pmic = p->res.pmic;
	int ret;

	ret = regmap_read(pmic, MT6357_LDO_VCN28_OP_EN, &p->vcn28_en);
	if (ret)
		return ret;
	ret = regmap_read(pmic, MT6357_LDO_VCN28_OP_CFG, &p->vcn28_cfg);
	if (ret)
		return ret;
	p->held |= CONN_VCN28_MODE;
	ret = regmap_write(pmic, MT6357_LDO_VCN28_OP_EN_CLR, BIT(1));
	if (ret)
		return ret;
	ret = regmap_write(pmic, MT6357_LDO_VCN28_OP_CFG_CLR, BIT(1));
	if (ret)
		return ret;
	return consys_rail_on(p, MT6761_VCN28, 2800000);
}

static int consys_boot(struct mt6761_consys_power *p)
{
	void __iomem *mcu = p->res.mcu;
	unsigned int i;
	int ret;

	ret = consys_stage(p);
	if (ret)
		return ret;
	writel((readl(p->misc_on + 0x200) & 0xffff0000) | 0x2223, p->misc_on + 0x200);
	writel(readl(p->misc_on + 0x204) & ~BIT(0), p->misc_on + 0x204);
	writel(readl(mcu + 0x150) | BIT(0) | BIT(15) | BIT(21), mcu + 0x150);
	writel(0x4, p->afe + 0x10);
	writel(0xef904400, p->afe + 0x40);
	writel(0xefc82200, p->afe + 0x48);
	writel(0xfbf21102, p->afe + 0x68);
	readl(p->afe + 0x68);
	p->held |= CONN_RELEASED;
	ret = consys_reset(&p->res, false);
	if (ret)
		return ret;
	for (i = 0; i < 11; i++) {
		if (readl(mcu + 0x600) == 0x1d1e) {
			msleep(20);
			return 0;
		}
		msleep(20);
	}
	return -ETIMEDOUT;
}

static int consys_domain_off(struct mt6761_consys_power *p)
{
	unsigned int a, b;
	int ret;

	if (p->held & CONN_DOMAIN) {
		ret = pm_runtime_put_sync_suspend(p->domain);
		p->held &= ~CONN_DOMAIN;
		if (ret < 0)
			return ret;
	}
	/* genpd can defer power-off. Do not drop supplies on uncertain state. */
	ret = regmap_read(p->res.spm, 0x180, &a);
	if (ret)
		return ret;
	ret = regmap_read(p->res.spm, 0x184, &b);
	if (ret)
		return ret;
	if ((a | b) & BIT(1))
		return -EBUSY;
	p->held &= ~CONN_CHECK_OFF;
	return 0;
}

/* F21 4.19 wmt_ctrl_gps_lna_set() selects PIN_STA_DEINIT on stop.
 * wmt_plat_soc_gps_lna_ctrl() selects init (low, slew-rate 0).
 * The separate output-low state uses slew-rate 1 on this board.
 * Hold the supply until the pin has returned to its idle state.
 */
int mt6761_consys_gps_lna(struct mt6761_consys_power *p, bool on)
{
	int ret;

	if (!on && !(p->held & CONN_GPS_LNA))
		return 0;
	if (!p->gps_pins)
		return -ENODEV;
	if (on) {
		if (!p->ready || !p->calibrated || !(p->held & BIT(MT6761_VCN28)))
			return -EHOSTDOWN;
		/* A failed pin change can leave a partially applied state. */
		p->held |= CONN_GPS_LNA;
		return pinctrl_select_state(p->gps_pins, p->gps_high);
	}
	ret = pinctrl_select_state(p->gps_pins, p->gps_init);
	if (!ret)
		p->held &= ~CONN_GPS_LNA;
	return ret;
}

int mt6761_consys_power_off(struct mt6761_consys_power *p)
{
	int ret;

	ret = mt6761_consys_gps_lna(p, false);
	if (ret)
		return ret;
	p->ready = false;
	p->calibrated = false;
	if (p->held & CONN_RELEASED) {
		ret = consys_reset(&p->res, true);
		if (ret)
			return ret;
		p->held &= ~CONN_RELEASED;
	}
	if (p->held & CONN_CHECK_OFF) {
		ret = consys_domain_off(p);
		if (ret)
			return ret;
	}
	mt6761_wmt_patch_release(&p->bundle);
	ret = consys_rail_off(p, MT6761_VCN28);
	if (ret)
		return ret;
	if (p->held & CONN_VCN28_MODE) {
		ret = regmap_update_bits(p->res.pmic, MT6357_LDO_VCN28_OP_CFG,
					 BIT(1), p->vcn28_cfg);
		if (ret)
			return ret;
		ret = regmap_update_bits(p->res.pmic, MT6357_LDO_VCN28_OP_EN,
					 BIT(1), p->vcn28_en);
		if (ret)
			return ret;
		p->held &= ~CONN_VCN28_MODE;
	}
	if (p->held & CONN_PINS) {
		ret = pinctrl_select_state(p->pins, p->off);
		if (ret)
			return ret;
		p->held &= ~CONN_PINS;
	}
	ret = consys_rail_off(p, MT6761_VCN33_BT);
	if (ret)
		return ret;
	ret = consys_rail_off(p, MT6761_VCN18);
	if (ret)
		return ret;
	if (p->held & CONN_OWNER) {
		pm_runtime_put_sync_suspend(p->res.dev);
		p->held &= ~CONN_OWNER;
	}
	return 0;
}

int mt6761_consys_power_on(struct mt6761_consys_power *p)
{
	const char *stage = "domain idle";
	unsigned int val;
	int ret, cleanup;

	if (p->held)
		return -EBUSY;
	ret = pm_runtime_resume_and_get(p->res.dev);
	if (ret < 0)
		return ret;
	p->held = CONN_OWNER;
	ret = consys_domain_off(p);
	if (ret)
		goto fail;
	stage = "EMI remap";
	ret = consys_remap(&p->res);
	if (ret)
		goto fail;
	stage = "VCN18";
	ret = consys_rail_on(p, MT6761_VCN18, 1800000);
	if (ret)
		goto fail;
	stage = "VCN33 BT";
	ret = consys_rail_on(p, MT6761_VCN33_BT, 3300000);
	if (ret)
		goto fail;
	p->held |= CONN_PINS;
	stage = "pin mux";
	ret = pinctrl_select_state(p->pins, p->on);
	if (ret)
		goto fail;
	consys_gps_idle(p);
	udelay(150);
	/* F21 WMT_SOC.cfg selects co-clock. Hardware drives XO_WCN through
	 * PWRAP; BSP clk_buf_ctrl tracks the vote for BBLPM only.
	 */
	stage = "XO_WCN";
	ret = regmap_read(p->pwrap, 0x188, &val);
	if (ret)
		goto fail;
	if (!(val & BIT(1))) {
		ret = -EHOSTDOWN;
		goto fail;
	}
	stage = "VCN28";
	ret = consys_vcn28(p);
	if (ret)
		goto fail;
	stage = "reset";
	ret = consys_reset(&p->res, true);
	if (ret)
		goto fail;
	p->held |= CONN_CHECK_OFF;
	stage = "domain resume";
	ret = pm_runtime_resume_and_get(p->domain);
	if (ret < 0)
		goto fail;
	p->held |= CONN_DOMAIN;
	udelay(10);
	stage = "MCU boot";
	ret = consys_boot(p);
	if (ret)
		goto fail;
	p->ready = true;
	return 0;
fail:
	dev_err(p->res.dev, "CONSYS %s failed: %d, votes %#lx\n", stage, ret, p->held);
	cleanup = mt6761_consys_power_off(p);
	return cleanup ?: ret;
}

int mt6761_consys_calibrated(struct mt6761_consys_power *p)
{
	int ret;

	if (!p->ready)
		return -EHOSTDOWN;
	if (p->calibrated)
		return 0;
	ret = consys_rail_off(p, MT6761_VCN28);
	if (!ret)
		p->calibrated = true;
	return ret;
}

/* F21 WMT_SOC.cfg selects co-clock and the external GPS LNA. The
 * calibration vote must be gone before GPS can control this supply.
 * The shared power owner serializes this with link start and stop.
 */
int mt6761_consys_gps_supply(struct mt6761_consys_power *p, bool on)
{
	int ret, cleanup;

	if (!p->ready || !p->calibrated)
		return -EHOSTDOWN;
	if (!on && (p->held & CONN_GPS_LNA))
		return -EBUSY;
	if (!on)
		return consys_rail_off(p, MT6761_VCN28);
	if (p->held & BIT(MT6761_VCN28))
		return 0;
	ret = consys_rail_on(p, MT6761_VCN28, 2800000);
	if (!ret)
		return 0;
	cleanup = consys_rail_off(p, MT6761_VCN28);
	return cleanup ?: ret;
}
