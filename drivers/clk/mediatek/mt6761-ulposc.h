/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6761 oscillator and ABIST sequence, Copyright 2026 alltechdev.
 * Based on MediaTek clk-mt6761.c and mt6765/dispsys/ddp_pwm_mux.c.
 * Copyright (c) 2019 MediaTek Inc.
 * Author of clk-mt6761.c: Owen Chen <owen.chen@mediatek.com>
 */
#ifndef MT6761_ULPOSC_H
#define MT6761_ULPOSC_H

#include <linux/delay.h>
#include <linux/regmap.h>

#define ULPOSC_CTRL	0x458
#define ULPOSC_EN	BIT(0)
#define ULPOSC_CG	BIT(2)
#define ULPOSC_BITS	(ULPOSC_EN | ULPOSC_CG)

#define ULPOSC_MISC	0x104
#define ULPOSC_DEBUG	0x10c
#define ULPOSC_CALI	0x220
#define ULPOSC_COUNT	0x224
#define ULPOSC_BUSY	BIT(4)
#define ULPOSC_ABIST	37

struct mt6761_osc {
	struct regmap *spm;
	struct regmap *top;
	u32 owned;
};

static int mt6761_osc_bit(struct mt6761_osc *osc, u32 bit, bool on)
{
	u32 value;
	int ret;

	ret = regmap_write_bits(osc->spm, ULPOSC_CTRL, bit, on ? bit : 0);
	if (ret)
		return ret;
	/* Complete the SPM write before sampling the bit or timing its settle. */
	mb();
	ret = regmap_read(osc->spm, ULPOSC_CTRL, &value);
	if (ret)
		return ret;
	return !!(value & bit) == on ? 0 : -EIO;
}

/* Keep firmware-owned bits set. Never remove power behind a stuck gate. */
static int mt6761_osc_put(struct mt6761_osc *osc)
{
	int ret;

	if (osc->owned & ULPOSC_CG) {
		ret = mt6761_osc_bit(osc, ULPOSC_CG, false);
		if (ret)
			return ret;
		osc->owned &= ~ULPOSC_CG;
		udelay(150);
	}
	if (osc->owned & ULPOSC_EN) {
		ret = mt6761_osc_bit(osc, ULPOSC_EN, false);
		if (ret)
			return ret;
		osc->owned &= ~ULPOSC_EN;
	}
	return 0;
}

static int mt6761_osc_get(struct mt6761_osc *osc)
{
	u32 value;
	int ret;

	if (osc->owned) {
		ret = mt6761_osc_put(osc);
		if (ret)
			return ret;
	}
	ret = regmap_read(osc->spm, ULPOSC_CTRL, &value);
	if (ret)
		return ret;
	if ((value & ULPOSC_BITS) == ULPOSC_CG)
		return -EIO;
	if (!(value & ULPOSC_EN)) {
		osc->owned |= ULPOSC_EN;
		ret = mt6761_osc_bit(osc, ULPOSC_EN, true);
		if (ret)
			goto unwind;
	}
	if (!(value & ULPOSC_CG)) {
		udelay(150);
		osc->owned |= ULPOSC_CG;
		ret = mt6761_osc_bit(osc, ULPOSC_CG, true);
		if (ret)
			goto unwind;
	}
	return 0;

unwind:
	return mt6761_osc_put(osc) ?: ret;
}

/* The clock controller owns this meter exclusively during probe. Restore all
 * four saved values even on timeout. Never disturb an active measurement.
 */
static int mt6761_osc_measure(struct regmap *top, unsigned long *rate)
{
	static const u32 regs[] = { ULPOSC_DEBUG, ULPOSC_MISC, ULPOSC_CALI, ULPOSC_COUNT };
	u32 saved[ARRAY_SIZE(regs)], value = 0, count = 0;
	unsigned int i;
	int ret, err;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = regmap_read(top, regs[i], &saved[i]);
		if (ret)
			return ret;
	}
	if (saved[2] & ULPOSC_BUSY)
		return -EBUSY;
	ret = regmap_write(top, ULPOSC_DEBUG,
			   (saved[0] & 0xffc0fffc) | (ULPOSC_ABIST << 16));
	if (!ret)
		ret = regmap_write(top, ULPOSC_MISC, (saved[1] & 0x00ffffff) | (3 << 24));
	if (!ret)
		ret = regmap_write(top, ULPOSC_CALI, 0x1000);
	if (!ret)
		ret = regmap_write(top, ULPOSC_CALI, 0x1010);
	for (i = 0; !ret && i <= 10000; i++) {
		ret = regmap_read(top, ULPOSC_CALI, &value);
		if (ret || !(value & ULPOSC_BUSY))
			break;
		udelay(10);
	}
	if (!ret && (value & ULPOSC_BUSY))
		ret = -ETIMEDOUT;
	if (!ret)
		ret = regmap_read(top, ULPOSC_COUNT, &count);
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		err = regmap_write(top, regs[i], saved[i]);
		if (!ret)
			ret = err;
	}
	if (ret)
		return ret;
	count &= 0xffff;
	if (!count || count == 0xffff)
		return -ERANGE;
	/* Preserve BSP integer kHz rounding before reversing the /4 prescaler. */
	count = count * 26000U / 1024;
	if (sizeof(unsigned long) == 4 && count > U32_MAX / 4000U)
		return -ERANGE;
	*rate = count * 4000UL;
	return 0;
}
#endif
