// SPDX-License-Identifier: GPL-2.0
/*
 * Restart and power-off on the Vita: back to the boot loader, never a reset of the console.
 *
 * The boot loader stays in memory under Linux: it reserves its region (a reserved-memory
 * node) and names its entry in /chosen (vita,bootloader-entry). To restart, CPUs 1-3 are
 * taken offline into it (platsmp.c: the boot loader parks them where boot_secondary finds
 * them), then CPU0 follows with the reason: the boot loader starts Android, recovery or
 * fastboot again, or powers the Vita off through the secure kernel (device/sony/vita
 * bootloader, main.c: warm entry). The boot loader runs with the MMU and caches off, so
 * every cache level is written back and emptied first; the PL310 stays enabled (its
 * control register is the secure world's).
 */

#include <linux/array_size.h>
#include <linux/cpu.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/printk.h>
#include <linux/reboot.h>
#include <linux/string.h>

#include <asm/cacheflush.h>
#include <asm/idmap.h>
#include <asm/outercache.h>
#include <asm/proc-fns.h>

#include "vita.h"

u32 vita_bootloader_entry;

void __noreturn vita_return_to_bootloader(u32 magic, u32 reason, u32 resume)
{
	void (*jump)(u32 entry, u32 magic, u32 reason, u32 resume);

	jump = (void *)virt_to_idmap(vita_bootloader_jump);
	local_irq_disable();
	local_fiq_disable();
	flush_cache_all();
	cpu_proc_fin();
	flush_cache_all();
	/* CPU0 comes last: the L2 is written back and emptied once no other CPU uses it */
	if (magic)
		outer_flush_all();
	setup_mm_for_reboot();
	jump(vita_bootloader_entry, magic, reason, resume);
	unreachable();
}

/* The boot loader's start must not find a CPU of ours running */
static int vita_offline_secondaries(struct sys_off_data *data)
{
	smp_shutdown_nonboot_cpus(reboot_cpu);
	return NOTIFY_DONE;
}

static int vita_restart(struct sys_off_data *data)
{
	u32 reason = VITA_WARM_REBOOT;

	if (data->cmd && !strcmp(data->cmd, "recovery"))
		reason = VITA_WARM_RECOVERY;
	else if (data->cmd && !strcmp(data->cmd, "bootloader"))
		reason = VITA_WARM_BOOTLOADER;
	vita_return_to_bootloader(VITA_WARM_MAGIC, reason, 0);
}

static int vita_power_off(struct sys_off_data *data)
{
	vita_return_to_bootloader(VITA_WARM_MAGIC, VITA_WARM_POWER_OFF, 0);
}

static const struct {
	enum sys_off_mode mode;
	int (*cb)(struct sys_off_data *data);
} handlers[] __initconst = {
	{ SYS_OFF_MODE_RESTART_PREPARE, vita_offline_secondaries },
	{ SYS_OFF_MODE_POWER_OFF_PREPARE, vita_offline_secondaries },
	{ SYS_OFF_MODE_RESTART, vita_restart },
	{ SYS_OFF_MODE_POWER_OFF, vita_power_off },
};

static int __init vita_restart_init(void)
{
	struct device_node *chosen = of_find_node_by_path("/chosen");
	struct sys_off_handler *h;
	unsigned int i;
	int err;

	if (!of_machine_is_compatible("sony,vita"))
		return 0;
	err = of_property_read_u32(chosen, "vita,bootloader-entry", &vita_bootloader_entry);
	of_node_put(chosen);
	if (err) {
		pr_warn("vita: no boot loader to return to: restart and power-off stay unsupported\n");
		return 0;
	}
	/*
	 * Not SYS_OFF_PRIO_PLATFORM: that priority has one static handler, and every
	 * registration with NULL data would overwrite it (tbk127: the restart's prepare
	 * step ran the power-off with CPUs 1-3 still in Linux).
	 */
	for (i = 0; i < ARRAY_SIZE(handlers); i++) {
		h = register_sys_off_handler(handlers[i].mode, SYS_OFF_PRIO_DEFAULT,
					     handlers[i].cb, NULL);
		if (IS_ERR(h)) {
			pr_err("vita: sys-off handler %u: %ld\n", i, PTR_ERR(h));
			return PTR_ERR(h);
		}
	}
	pr_info("vita: restart and power-off return to the boot loader at %#x\n",
		vita_bootloader_entry);
	return 0;
}
late_initcall(vita_restart_init);
