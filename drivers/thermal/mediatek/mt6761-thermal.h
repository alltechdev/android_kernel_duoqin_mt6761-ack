/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MT6761 thermal controller startup, derived from MediaTek mtk_tc.c
 * (Copyright (C) 2019 MediaTek Inc.) and mtk_ts_cpu_noBank.c in
 * kernel/drivers/misc/mediatek/thermal at 032680ae0e1.
 * Uses the register definitions in auxadc_thermal.c.
 */
#ifndef MT6761_THERMAL_H
#define MT6761_THERMAL_H

#include <linux/iopoll.h>

#include "mt6761-calibration.h"

#define MT6761_MONINT		0x00c
#define MT6761_MONIDET2		0x01c
#define MT6761_PROTCTL		0x0c0
#define MT6761_PROTTC		0x0cc
#define MT6761_HOT_IRQ		BIT(31)
#define MT6761_AHB_STATUS	0xf18
#define MT6761_PTP_SPARE0	0xf20
#define MT6761_PTP_SPARE1	0xf24
#define MT6761_PTP_SPARE2	0xf28
#define MT6761_PAUSE		0x10e
#define MT6761_SENTINEL		0xda1
#define MT6761_ADC_CHANNEL	11

/* The controller needs one synthetic conversion on all four points after
 * reset. Keep the ADC and analog mux out of this loopback transaction.
 * The caller must reset TC0 on failure before releasing either clock.
 */
static inline int mt6761_thermal_prime(void __iomem *base, u32 phys)
{
	static const u32 msr[] = { TEMP_MSR0, TEMP_MSR1, TEMP_MSR2, TEMP_MSR3 };
	unsigned int i;
	u32 val;
	int ret;

	writel(BIT(12) | MT6761_SENTINEL, base + MT6761_PTP_SPARE2);
	writel(1, base + TEMP_MONCTL1);
	writel(1, base + TEMP_MONCTL2);
	writel(1, base + TEMP_AHBPOLL);
	writel(0xff, base + TEMP_AHBTO);
	writel(0, base + TEMP_MONIDET0);
	writel(0, base + TEMP_MONIDET1);
	writel(0, base + TEMP_MSRCTL0);
	writel(1, base + TEMP_ADCPNP0);
	writel(2, base + TEMP_ADCPNP1);
	writel(3, base + TEMP_ADCPNP2);
	writel(4, base + TEMP_ADCPNP3);
	writel(phys + MT6761_PTP_SPARE0, base + TEMP_PNPMUXADDR);
	writel(phys + MT6761_PTP_SPARE0, base + TEMP_ADCMUXADDR);
	writel(phys + MT6761_PTP_SPARE1, base + TEMP_ADCENADDR);
	writel(phys + MT6761_PTP_SPARE2, base + TEMP_ADCVALIDADDR);
	writel(phys + MT6761_PTP_SPARE2, base + TEMP_ADCVOLTADDR);
	writel(0, base + TEMP_RDCTRL);
	writel(TEMP_ADCVALIDMASK_VALID_HIGH | TEMP_ADCVALIDMASK_VALID_POS(12),
	       base + TEMP_ADCVALIDMASK);
	writel(0, base + TEMP_ADCVOLTAGESHIFT);
	writel(TEMP_ADCWRITECTRL_ADC_PNP_WRITE | TEMP_ADCWRITECTRL_ADC_MUX_WRITE,
	       base + TEMP_ADCWRITECTRL);
	writel(0, base + MT6761_MONINT);
	writel(0xf, base + TEMP_MONCTL0);

	for (i = 0; i < ARRAY_SIZE(msr); i++) {
		ret = readl_poll_timeout(base + msr[i], val,
					 (val & 0xfff) == MT6761_SENTINEL, 5, 1000);
		if (ret)
			goto stop;
	}

	ret = readl_poll_timeout(base + MT6761_AHB_STATUS, val, !(val >> 16), 5, 1000);
	if (!ret)
		writel(readl(base + TEMP_MSRCTL1) | MT6761_PAUSE, base + TEMP_MSRCTL1);
stop:
	writel(0, base + TEMP_MONCTL0);
	return ret;
}

/* Only after successful priming. TC0 uses three real points, in MCU order. */
static inline int mt6761_thermal_start(void __iomem *base, void __iomem *adc,
					u32 adc_phys, u32 apmixed_phys)
{
	static const u32 msr[] = { TEMP_MSR0, TEMP_MSR1, TEMP_MSR2 };
	const u32 channel = BIT(MT6761_ADC_CHANNEL);
	const u32 data = adc_phys + AUXADC_DATA(MT6761_ADC_CHANNEL);
	unsigned int i;
	u32 val;
	int ret;

	writel(readl(adc) & ~channel, adc);
	writel(channel, adc + AUXADC_CON1_CLR_V);
	writel(TEMP_MONCTL1_PERIOD_UNIT(12), base + TEMP_MONCTL1);
	writel(TEMP_MONCTL2_FILTER_INTERVAL(1) | TEMP_MONCTL2_SENSOR_INTERVAL(59),
	       base + TEMP_MONCTL2);
	writel(TEMP_AHBPOLL_ADC_POLL_INTERVAL(781), base + TEMP_AHBPOLL);
	writel(0x492, base + TEMP_MSRCTL0); /* Average middle two of four. */
	writel(0xffffffff, base + TEMP_AHBTO);
	writel(0, base + TEMP_MONIDET0);
	writel(0, base + TEMP_MONIDET1);
	writel(0, base + MT6761_MONIDET2);
	writel(channel, base + TEMP_ADCMUX);
	writel(adc_phys + AUXADC_CON1_CLR_V, base + TEMP_ADCMUXADDR);
	writel(channel, base + TEMP_ADCEN);
	writel(adc_phys + AUXADC_CON1_SET_V, base + TEMP_ADCENADDR);
	writel(data, base + TEMP_ADCVALIDADDR);
	writel(data, base + TEMP_ADCVOLTADDR);
	writel(0, base + TEMP_RDCTRL);
	writel(TEMP_ADCVALIDMASK_VALID_HIGH | TEMP_ADCVALIDMASK_VALID_POS(12),
	       base + TEMP_ADCVALIDMASK);
	writel(0, base + TEMP_ADCVOLTAGESHIFT);
	writel(0, base + TEMP_ADCPNP0);
	writel(1, base + TEMP_ADCPNP1);
	writel(2, base + TEMP_ADCPNP2);
	writel(apmixed_phys + APMIXED_SYS_TS_CON1, base + TEMP_PNPMUXADDR);
	writel(TEMP_ADCWRITECTRL_ADC_PNP_WRITE | TEMP_ADCWRITECTRL_ADC_MUX_WRITE,
	       base + TEMP_ADCWRITECTRL);
	writel(channel, adc + AUXADC_CON1_SET_V);
	writel(7, base + TEMP_MONCTL0);
	writel(readl(base + TEMP_MSRCTL1) & ~MT6761_PAUSE, base + TEMP_MSRCTL1);

	/* A plausible room temperature can have the same code as the test
	 * pattern. Require evidence of replacement once per point, then
	 * accept that code normally for the rest of this power cycle.
	 */
	for (i = 0; i < ARRAY_SIZE(msr); i++) {
		ret = readl_poll_timeout(base + msr[i], val,
					 (val & 0xfff) && (val & 0xfff) != MT6761_SENTINEL,
					 1000, 250000);
		if (ret) {
			writel(0, base + TEMP_MONCTL0);
			writel(channel, adc + AUXADC_CON1_CLR_V);
			return ret;
		}
	}

	return 0;
}

/* TC0 uses the first point's calibration for its high trip, even though
 * the framework reports the maximum temperature across all three points.
 * Program this before exposing the zone and after each controller reset.
 */
static inline int mt6761_thermal_protect(void __iomem *base,
					 const struct mt6761_calibration *cal, int mc)
{
	u32 interrupts;
	int raw;

	if (mc <= 0 || mc > 150000)
		return -EINVAL;
	raw = mt6761_trip_code(cal, 0, mc);
	if (raw <= 0 || raw > 0xfff)
		return -ERANGE;

	/* Apply the vendor offset while replacing the threshold. */
	writel(readl(base + MT6761_PROTCTL) | 0x3ff, base + MT6761_PROTCTL);
	interrupts = readl(base + MT6761_MONINT);
	writel(0, base + MT6761_MONINT);
	writel(BIT(17), base + MT6761_PROTCTL);
	writel(raw, base + MT6761_PROTTC);
	writel(interrupts | MT6761_HOT_IRQ, base + MT6761_MONINT);
	writel(readl(base + MT6761_PROTCTL) & ~0xfff, base + MT6761_PROTCTL);

	if (readl(base + MT6761_PROTTC) != raw ||
	    !(readl(base + MT6761_MONINT) & MT6761_HOT_IRQ))
		return -EIO;

	return 0;
}
#endif
