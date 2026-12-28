// SPDX-License-Identifier: GPL-2.0-only
/*
 * The media bus, bus 1 of the secure world's SMC 0x110 (r0 the bus, r1 1 start or 0 stop):
 * Venezia and the VIP. Its start resets both units, so it runs once, for whichever driver
 * comes first, as in the Vita OS, where Venezia's start brings it up and the VIP's never does
 * (the Vita hardware notes).
 */
#include <linux/device.h>
#include <linux/export.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/syscore_ops.h>

#include "vita-media-bus.h"

#define SMC_BUS		0x110
#define SMC_BUS_MEDIA	1

static DEFINE_MUTEX(bus_lock);
static bool bus_on;

/* Suspend to RAM powers off the media bus; re-run SMC 0x110 on the next start. */
static void vita_media_bus_syscore_resume(void *data)
{
	bus_on = false;
}

static const struct syscore_ops vita_media_bus_syscore_ops = {
	.resume = vita_media_bus_syscore_resume,
};

static struct syscore vita_media_bus_syscore = {
	.ops = &vita_media_bus_syscore_ops,
};

static int __init vita_media_bus_init(void)
{
	register_syscore(&vita_media_bus_syscore);
	return 0;
}
subsys_initcall(vita_media_bus_init);

static u32 bus_smc(u32 bus, u32 command)
{
	register u32 r0 asm("r0") = bus;
	register u32 r1 asm("r1") = command;
	register u32 r12 asm("r12") = SMC_BUS;

	asm volatile(".arch_extension sec\n\tsmc #0"
		     : "+r"(r0) : "r"(r1), "r"(r12) : "r2", "r3", "memory");
	return r0;
}

int vita_media_bus_start(struct device *dev)
{
	u32 ret = 0;

	mutex_lock(&bus_lock);
	if (!bus_on) {
		ret = bus_smc(SMC_BUS_MEDIA, 1);
		if (ret)
			dev_err(dev, "SMC 0x110 (bus 1, start) returned %#x\n", ret);
		else
			bus_on = true;
	}
	mutex_unlock(&bus_lock);
	return ret ? -EIO : 0;
}
EXPORT_SYMBOL_GPL(vita_media_bus_start);

MODULE_DESCRIPTION("PlayStation Vita media bus");
MODULE_LICENSE("GPL");
