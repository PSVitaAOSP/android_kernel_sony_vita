// SPDX-License-Identifier: GPL-2.0
/*
 * Suspend to RAM on the Vita, as Sony's standby. The boot loader makes ScePower's secure calls
 * and SMC 0x11A in standby mode, whose routine puts the DRAM in self refresh before Ernie cuts
 * the SoC's power (device/sony/vita bootloader, main.c: restart_through_resume; the Vita emulator
 * docs/syscon.md, Power). CPUs 1-3 are offline in the boot loader by then. CPU0 saves its
 * state (cpu_suspend) and the GIC's (the CPU PM notifiers) and returns to the boot loader with
 * cpu_resume's physical address. The power button brings the SoC back through the secure
 * kernel loader's resume: the boot loader starts again, sets the devices up as at its first
 * start and jumps there. Every block of the SoC was reset, the SCU included.
 *
 * Linux's drivers take the Pervasive gates and resets the Vita OS and the boot loader left
 * them; after the power cut only the boot loader's own are set up again. So the units Linux
 * drives get their gate and reset words back early in the resume (syscore), clocks before
 * resets, as they were at the suspend: from Venezia (+0x30) to the UARTs, the timers and SPM.
 * Not the ARM, the GPU (SMC 0x110, which psp2sgx makes), the LPDDR2 interfaces or Bigmac.
 */

#include <linux/cpu_pm.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/sizes.h>
#include <linux/suspend.h>
#include <linux/syscore_ops.h>

#include <asm/smp_scu.h>
#include <asm/suspend.h>

#include "vita.h"

static void __iomem *vita_scu;

#define VITA_PERV_RESET		0xe3101000
#define VITA_PERV_GATE		0xe3102000

static const struct {
	u16 first, last;
} vita_perv_units[] = {
	{ 0x030, 0x138 },	/* Venezia, VIP, DMAC0-6, CSI, DSI, IFTU, USB, SDIF, the card,
				 * I2S, SrcMix, SPDIF, GPIO, SPI0-2, I2C0-1, UART0-6 */
	{ 0x170, 0x178 },	/* timers, SPM */
};

static void __iomem *vita_perv_reset, *vita_perv_gate;
static u32 vita_perv_saved[2][0x200 / 4];

static int vita_perv_suspend(void *data)
{
	unsigned int i, off;

	for (i = 0; i < ARRAY_SIZE(vita_perv_units); i++) {
		for (off = vita_perv_units[i].first; off <= vita_perv_units[i].last; off += 4) {
			vita_perv_saved[0][off / 4] = readl_relaxed(vita_perv_gate + off);
			vita_perv_saved[1][off / 4] = readl_relaxed(vita_perv_reset + off);
		}
	}
	return 0;
}

static void vita_perv_resume(void *data)
{
	unsigned int i, page, off;

	for (page = 0; page < 2; page++) {
		void __iomem *base = page ? vita_perv_reset : vita_perv_gate;

		for (i = 0; i < ARRAY_SIZE(vita_perv_units); i++)
			for (off = vita_perv_units[i].first; off <= vita_perv_units[i].last; off += 4)
				writel_relaxed(vita_perv_saved[page][off / 4], base + off);
		wmb();
	}
}

static const struct syscore_ops vita_perv_syscore_ops = {
	.suspend = vita_perv_suspend,
	.resume = vita_perv_resume,
};

static struct syscore vita_perv_syscore = {
	.ops = &vita_perv_syscore_ops,
};

static int vita_pm_finish(unsigned long resume)
{
	vita_return_to_bootloader(VITA_WARM_MAGIC, VITA_WARM_SUSPEND, resume);
}

static int vita_pm_enter(suspend_state_t state)
{
	int ret;

	cpu_pm_enter();
	cpu_cluster_pm_enter();
	/* ARM code, which a Thumb-2 kernel's symbol marks Thumb: the boot loader enters in ARM */
	ret = cpu_suspend(__pa_symbol(cpu_resume_arm) & ~1ul, vita_pm_finish);
	scu_enable(vita_scu);
	cpu_cluster_pm_exit();
	cpu_pm_exit();
	return ret;
}

static const struct platform_suspend_ops vita_pm_ops = {
	.enter = vita_pm_enter,
	.valid = suspend_valid_only_mem,
};

/* after vita_restart_init, which reads the boot loader's entry */
static int __init vita_pm_init(void)
{
	if (!of_machine_is_compatible("sony,vita") || !vita_bootloader_entry)
		return 0;
	vita_scu = ioremap(scu_a9_get_base(), SZ_256);
	vita_perv_reset = ioremap(VITA_PERV_RESET, SZ_4K);
	vita_perv_gate = ioremap(VITA_PERV_GATE, SZ_4K);
	if (!vita_scu || !vita_perv_reset || !vita_perv_gate)
		return -ENOMEM;
	register_syscore(&vita_perv_syscore);
	suspend_set_ops(&vita_pm_ops);
	return 0;
}
late_initcall_sync(vita_pm_init);
