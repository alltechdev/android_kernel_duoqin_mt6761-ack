/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2019 MediaTek Inc.
 * Adapted from drivers/misc/mediatek/eccci/mt6761/md_sys1_platform.c,
 * cldma_reg.h, modem_reg_base.h and md_sys1_platform.h at
 * 032680ae0e12609682d8338738559392d79cbb1b.
 */
#ifndef MT6761_MD1_ACCESS_H
#define MT6761_MD1_ACCESS_H

#ifdef __KERNEL__
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#endif

#include "mt6761-md1-pll.h"

#define MD1_CLK_MOD		(BIT(8) | BIT(9))
#define MD1_AP2MD_DUMMY		0x370
#define MD1_SRCCLKENA		0xf0c
#define MD1_MD2PERI_SET		0x2a8
#define MD1_MD2PERI_CLR		0x2ac
#define MD1_MD2PERI_RDY		0x258
#define MD1_MD2PERI		BIT(6)
#define MD1_PERI2MD_SET		0x2a0
#define MD1_PERI2MD_RDY		0x228
#define MD1_PERI2MD		BIT(7)

/*
 * The caller serializes all transitions in sleepable context. Use uncached
 * ordered MMIO maps. A failed step requires explicit domain shutdown before
 * cleanup. A release error can leave the modem executing.
 */
struct mt6761_md1_access {
	struct regmap *topckgen;
	struct regmap *infra;
	struct regmap *mixed;
	struct regmap *pll;
	struct regmap *sw;
	struct regmap *rgu;	/* AP view at 0x200f0100 */
	struct regmap *boot;	/* MD_BOOT_VECTOR_EN at 0x20000024 */
	enum {
		MD1_OFF,
		MD1_PREPARED,
		MD1_READY,
		MD1_RELEASED,
		MD1_SOURCE_OFF,
		MD1_FAILED,
		MD1_RELEASE_FAILED,
	} state;
};

/* The BSP uses a separate VCORE OPP request around modem startup. */
static inline int mt6761_md1_prepare(struct mt6761_md1_access *a, struct regulator *vmodem)
{
	int ret;

	if (a->state != MD1_OFF)
		return -EBUSY;
	if (!a->topckgen || !a->infra || !a->mixed || !a->pll || !a->sw ||
	    !a->rgu || !a->boot || !vmodem)
		return -EINVAL;
	a->state = MD1_FAILED;
	ret = regmap_update_bits(a->topckgen, 0, MD1_CLK_MOD, 0);
	if (ret)
		return ret;
	/* Complete the top clock change before switching the supply. */
	mb();
	ret = regulator_set_voltage(vmodem, 800000, 800000);
	if (ret)
		return ret;
	ret = regulator_sync_voltage(vmodem);
	if (!ret)
		a->state = MD1_PREPARED;
	return ret;
}

/* Protection controls use write-one SET/CLR aliases and separate ACKs. */
static inline int mt6761_md1_protect(struct regmap *infra, unsigned int cmd,
				     unsigned int status, unsigned int mask,
				     unsigned int expected)
{
	unsigned int val;
	int ret;

	ret = regmap_write(infra, cmd, mask);
	if (ret)
		return ret;
	return regmap_read_poll_timeout(infra, status, val, (val & mask) == expected,
					10, 100000);
}

/* Caller has exited flight mode, powered MD1 and notified the power budget manager. */
static inline int mt6761_md1_pre_access(struct mt6761_md1_access *a)
{
	int ret;

	if (a->state != MD1_PREPARED)
		return -EINVAL;
	a->state = MD1_FAILED;
	ret = regmap_update_bits(a->infra, MD1_AP2MD_DUMMY, BIT(0), 0);
	if (ret)
		return ret;
	ret = mt6761_md1_protect(a->infra, MD1_MD2PERI_SET, MD1_MD2PERI_RDY, MD1_MD2PERI,
				 MD1_MD2PERI);
	if (ret)
		return ret;
	ret = regmap_update_bits(a->infra, MD1_SRCCLKENA, 0xff, 0x21);
	if (ret)
		return ret;
	/* Finish enabling the reference clock before accessing modem registers. */
	mb();
	ret = mt6761_md1_pll_init(a->mixed, a->pll, a->sw);
	if (ret)
		return ret;
	/* Disable the MD watchdog before releasing the modem CPU. */
	ret = regmap_write(a->rgu, 0, 0x55000030);
	if (!ret)
		a->state = MD1_READY;
	return ret;
}

/* Call only with the image, shared memory and transport ready for MD1. */
static inline int mt6761_md1_release(struct mt6761_md1_access *a)
{
	unsigned int val;
	int ret;

	if (a->state != MD1_READY)
		return -EINVAL;
	a->state = MD1_RELEASE_FAILED;
	/* Publish handoff data and complete modem setup before boot. */
	mb();
	ret = regmap_write(a->boot, 0, 1);
	if (ret)
		return ret;
	/* Flush the boot write before cutting AP access, as in md_cd_let_md_go. */
	ret = regmap_read(a->boot, 0, &val);
	if (ret)
		return ret;
	ret = mt6761_md1_protect(a->infra, MD1_PERI2MD_SET, MD1_PERI2MD_RDY, MD1_PERI2MD,
				 MD1_PERI2MD);
	if (ret)
		return ret;
	ret = mt6761_md1_protect(a->infra, MD1_MD2PERI_CLR, MD1_MD2PERI_RDY, MD1_MD2PERI, 0);
	if (ret)
		return ret;
	ret = regmap_update_bits(a->infra, MD1_AP2MD_DUMMY, BIT(0), BIT(0));
	if (!ret)
		a->state = MD1_RELEASED;
	return ret;
}

/* Caller must confirm MTCMOS is off, including on error recovery. */
static inline int mt6761_md1_source_off(struct mt6761_md1_access *a)
{
	int ret;

	if (a->state == MD1_OFF || a->state == MD1_SOURCE_OFF)
		return -EINVAL;
	a->state = MD1_FAILED;
	ret = regmap_update_bits(a->infra, MD1_SRCCLKENA, 0xff, 0);
	if (!ret)
		a->state = MD1_SOURCE_OFF;
	return ret;
}

/* Enter flight mode before this call, then withdraw the power budget request. */
static inline int mt6761_md1_gate(struct mt6761_md1_access *a)
{
	int ret;

	if (a->state != MD1_SOURCE_OFF)
		return -EINVAL;
	a->state = MD1_FAILED;
	ret = regmap_update_bits(a->topckgen, 0, MD1_CLK_MOD, MD1_CLK_MOD);
	if (!ret)
		a->state = MD1_OFF;
	return ret;
}
#endif
