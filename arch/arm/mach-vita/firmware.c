// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sony's firmware for Venezia, the VIP and the WLAN/BT module. The Vita-side loader has
 * the Vita OS decrypt it from os0:kd, as Sony's drivers do; the boot loader keeps it in its
 * reserved region and names it in /chosen: vita,firmware (address and size pairs) and
 * vita,firmware-names. It is served as built-in firmware, so request_firmware() finds it
 * from the first driver on, without a file system or userspace.
 */
#include <linux/firmware.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>

static int __init vita_firmware_init(void)
{
	struct device_node *chosen;
	int i, n, err = 0;

	if (!of_machine_is_compatible("sony,vita"))
		return 0;
	chosen = of_find_node_by_path("/chosen");
	n = of_property_count_strings(chosen, "vita,firmware-names");
	if (n <= 0) {
		pr_warn("vita: no firmware from the boot loader: Venezia, the VIP, Wi-Fi and "
			"Bluetooth stay off (boot from the Vita OS through the loader)\n");
		goto out;
	}
	for (i = 0; i < n; i++) {
		const char *name;
		u32 pa, size;
		void *data;

		err = of_property_read_string_index(chosen, "vita,firmware-names", i, &name);
		err = err ?: of_property_read_u32_index(chosen, "vita,firmware", 2 * i, &pa);
		err = err ?: of_property_read_u32_index(chosen, "vita,firmware", 2 * i + 1, &size);
		if (err)
			break;
		data = memremap(pa, size, MEMREMAP_WB);
		if (!data) {
			err = -ENOMEM;
			break;
		}
		err = firmware_add_builtin(name, data, size);
		if (err)
			break;
		pr_info("vita: firmware %s, %u bytes at %#x\n", name, size, pa);
	}
	if (err)
		pr_err("vita: the boot loader's firmware, entry %d: %d\n", i, err);
out:
	of_node_put(chosen);
	return err;
}
arch_initcall(vita_firmware_init);
