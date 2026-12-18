// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 AFE power control. Based on set_chip_afe_enable(), EnableAfe()
 * and AudDrv_Clk_Off() in kernel-f21 032680ae0e12609682d8338738559392d79cbb1b
 * sound/soc/mediatek/{mt6765/mt6765-sound.c,mt6765/mtk-auddrv-clk.c,
 * common_int/mtk-soc-afe-control.c}.
 * Copyright (c) 2019 MediaTek Inc.
 * Author: Michael Hsiao <michael.hsiao@mediatek.com>
 */
#include <linux/device.h>
#include <linux/regmap.h>

#include "mt6761-afe-clk.h"
#include "mt6761-afe-pm.h"
#include "mt6761-afe-voice.h"

#define AFE_DAC_CON0		0x0010
#define AFE_ON			BIT(0)
#define AFE_MEMIF_ENABLE	(GENMASK(9, 1) | BIT(27) | BIT(29))
#define AFE_DAC_MON		0x02ec
#define AFE_IRQ_MCU_CON0	0x03a0
#define AFE_IRQ_MCU_CLR		0x03a8
#define AFE_IRQ_MCU_EN		0x03b4
#define AFE_PCM_IRQS		(BIT(1) | BIT(2))

static int clocks_off(struct mt6761_afe_power *p)
{
	int ret = mt6761_afe_clk_suspend(p->clks);

	if (!ret)
		p->clocks_on = false;
	return ret;
}

int mt6761_afe_power_up(struct mt6761_afe_power *p)
{
	int ret;

	if (p->afe_on)
		return 0;

	/* The idle parent change can fail during a previous rollback. */
	if (!p->clocks_on) {
		ret = mt6761_afe_clk_resume(p->clks);
		if (ret)
			return ret;
		p->clocks_on = true;
	}

	ret = regmap_update_bits(p->map, AFE_DAC_CON0, AFE_ON, AFE_ON);
	if (ret) {
		if (clocks_off(p))
			dev_err(p->dev, "Failed to unwind AFE clocks\n");
		return ret;
	}
	p->afe_on = true;
	return 0;
}

/* The PCM path double-clears pending periods while the target is routed.
 * Before gating the AFE, verify that DMA, timers and their routes are idle.
 */
static int check_idle(struct regmap *map)
{
	unsigned int val;
	int ret;

	ret = regmap_read(map, AFE_DAC_CON0, &val);
	if (ret || (val & AFE_MEMIF_ENABLE))
		return ret ?: -EBUSY;
	ret = regmap_read(map, MT6761_PCM2_INTF_CON, &val);
	if (ret || (val & BIT(0)))
		return ret ?: -EBUSY;
	ret = regmap_read(map, AFE_IRQ_MCU_CON0, &val);
	if (ret || (val & AFE_PCM_IRQS))
		return ret ?: -EBUSY;
	ret = regmap_read(map, AFE_IRQ_MCU_EN, &val);
	if (ret || (val & AFE_PCM_IRQS))
		return ret ?: -EBUSY;
	return 0;
}

int mt6761_afe_power_down(struct mt6761_afe_power *p)
{
	unsigned int val;
	int ret;

	if (!p->clocks_on)
		return 0;
	if (!p->afe_on)
		return clocks_off(p);
	ret = check_idle(p->map);
	if (ret)
		return ret;
	ret = regmap_update_bits(p->map, AFE_DAC_CON0, AFE_ON, 0);
	if (ret)
		return ret;

	/* Unlike MT6797, DAC_CON0[27] enables VUL2. Poll DAC_MON[0]. */
	ret = regmap_read_poll_timeout(p->map, AFE_DAC_MON, val,
				       !(val & BIT(0)), 10, 1000000);
	/* Limit the final BSP double clear to the PCM timers we own. */
	if (!ret)
		ret = regmap_write(p->map, AFE_IRQ_MCU_CLR, AFE_PCM_IRQS);
	if (!ret)
		ret = regmap_write(p->map, AFE_IRQ_MCU_CLR, AFE_PCM_IRQS);
	if (!ret)
		ret = clocks_off(p);
	if (ret) {
		/* A failed runtime suspend must leave the active path usable. */
		if (regmap_update_bits(p->map, AFE_DAC_CON0, AFE_ON, AFE_ON))
			dev_err(p->dev, "Failed to restore AFE after suspend error\n");
		return ret;
	}

	p->afe_on = false;
	return 0;
}
