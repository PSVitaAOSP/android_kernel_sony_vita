/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __MACH_VITA_H
#define __MACH_VITA_H

#include <linux/types.h>

void vita_earlyfb_map_io(void);
void vita_earlyfb_init(void);

/* restart.c: the boot loader Linux returns to (0 when it named none) */
extern u32 vita_bootloader_entry;
#define VITA_WARM_MAGIC		0x5741524d	/* "WARM" */

/* what the boot loader does with CPU0 (main.c: enum warm_reason) */
enum vita_warm_reason {
	VITA_WARM_REBOOT,
	VITA_WARM_RECOVERY,
	VITA_WARM_BOOTLOADER,
	VITA_WARM_POWER_OFF,
	VITA_WARM_SUSPEND,	/* standby; `resume` is cpu_resume's physical address */
};

void __noreturn vita_return_to_bootloader(u32 magic, u32 reason, u32 resume);
void vita_bootloader_jump(u32 entry, u32 magic, u32 reason, u32 resume);

#endif
