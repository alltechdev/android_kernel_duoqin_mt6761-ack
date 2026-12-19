// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6761 CPU power-off and system sleep
 *
 * PSCI CPU_OFF of the MT6761 firmware parks a core without cutting its power.
 * Another core has to request that afterwards. Without the request the next
 * CPU_ON finds the core powered, reports success and never resets it.
 *
 * The firmware also offers PSCI SYSTEM_SUSPEND, but that call ends in an
 * assertion and never returns. The F21 Pro BSP sleeps through the SPM instead.
 * Until there is an SPM driver, wait on the boot core with the other cores off
 * and the tick and timekeeping stopped.
 *
 * Based on the F21 Pro 4.19 BSP, base/power/hps_v3/mtk_hotplug_cb.c.
 * Copyright (c) 2016 MediaTek Inc.
 */

#define pr_fmt(fmt) "mt6761-suspend: " fmt

#include <linux/arm-smccc.h>
#include <linux/cpuhotplug.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/psci.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/suspend.h>

#include <asm/cputype.h>
#include <asm/proc-fns.h>
#include <asm/smp_plat.h>

#include <uapi/linux/psci.h>

#define MT6761_SIP_POWER_DOWN_CORE	MTK_SIP_SMC_CMD(0x212)

/* Runs on a live core, after PSCI has reported the dead one as off. */
static int mt6761_cpu_dead(unsigned int cpu)
{
	u64 mpidr = cpu_logical_map(cpu);
	struct arm_smccc_res res;

	/* The BSP never switches the boot core off. */
	if (!cpu)
		return 0;
	/* The firmware waits for the power switch without a limit. */
	if (!psci_ops.affinity_info ||
	    psci_ops.affinity_info(mpidr, 0) != PSCI_0_2_AFFINITY_LEVEL_OFF) {
		pr_err("CPU%u is not parked, its power stays on\n", cpu);
		return 0;
	}
	/* A core reports off shortly before its final WFI. */
	usleep_range(1000, 2000);
	arm_smccc_smc(MT6761_SIP_POWER_DOWN_CORE, MPIDR_AFFINITY_LEVEL(mpidr, 0),
		      0, 0, 0, 0, 0, 0, &res);
	return 0;
}

static int mt6761_suspend_enter(suspend_state_t state)
{
	/* Interrupts are masked at the core, but an armed line still ends WFI. */
	cpu_do_idle();
	return 0;
}

static const struct platform_suspend_ops mt6761_suspend_ops = {
	.valid = suspend_valid_only_mem,
	.enter = mt6761_suspend_enter,
};

static int __init mt6761_suspend_init(void)
{
	int ret;

	if (!of_machine_is_compatible("mediatek,mt6761"))
		return 0;

	ret = cpuhp_setup_state_nocalls(CPUHP_BP_PREPARE_DYN, "soc/mediatek/mt6761:power",
					NULL, mt6761_cpu_dead);
	/* In no case keep the PSCI operations. */
	suspend_set_ops(ret < 0 ? NULL : &mt6761_suspend_ops);
	return ret < 0 ? ret : 0;
}
late_initcall(mt6761_suspend_init);
