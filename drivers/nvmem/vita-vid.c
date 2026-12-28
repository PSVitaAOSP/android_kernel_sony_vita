// SPDX-License-Identifier: GPL-2.0
/*
 * PlayStation Vita ScePervasiveVid (0xE3104000): the chip's own voltage IDs,
 * one 32-bit word per rail and clock level, read-only and different from
 * chip to chip [WIKI Pervasive, ScePervasiveVid]. ScePower reads them once
 * and asks Syscon for 0x8A - vid, in 10 mV units, for each level it sets.
 * The device tree names the words as nvmem cells.
 *
 * A level that takes several IDs (the GPU's, with its crossbar's on the same
 * rail) gets the highest of their voltages, as ScePower gives the rail.
 */

#include <linux/io.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/pm_opp.h>
#include <linux/slab.h>
#include <linux/soc/sony/vita-vid.h>
#include <linux/platform_device.h>

static int vita_vid_read(void *context, unsigned int offset, void *val,
			 size_t bytes)
{
	void __iomem *base = context;
	u32 *buf = val;

	for (; bytes >= sizeof(u32); bytes -= sizeof(u32), offset += sizeof(u32))
		*buf++ = readl(base + offset);

	return 0;
}

/*
 * The smallest ID among np's cells named NAME or NAME-*, the highest of their
 * voltages; 0 if any of them reads 0, an ID the chip does not have.
 */
int vita_vid_read_min(struct device_node *np, const char *name, u32 *vid)
{
	size_t len = strlen(name);
	struct property *prop;
	const char *cell_name;
	bool found = false;

	*vid = U32_MAX;
	of_property_for_each_string(np, "nvmem-cell-names", prop, cell_name) {
		struct nvmem_cell *cell;
		size_t size;
		u32 *buf;

		if (strncmp(cell_name, name, len) ||
		    (cell_name[len] && cell_name[len] != '-'))
			continue;

		cell = of_nvmem_cell_get(np, cell_name);
		if (IS_ERR(cell))
			return PTR_ERR(cell);
		buf = nvmem_cell_read(cell, &size);
		nvmem_cell_put(cell);
		if (IS_ERR(buf))
			return PTR_ERR(buf);
		if (size != sizeof(*buf)) {
			kfree(buf);
			return -EINVAL;
		}
		*vid = min(*vid, *buf);
		kfree(buf);
		found = true;
	}

	return found ? 0 : -ENOENT;
}
EXPORT_SYMBOL_GPL(vita_vid_read_min);

/*
 * Each OPP of dev's table at the voltage of its "vid" cells; an OPP whose ID
 * the chip does not have is disabled. Before the table's first use.
 */
int vita_vid_opp_set_voltages(struct device *dev)
{
	unsigned long freq;
	int ret;

	for (freq = 0; ; freq++) {
		struct dev_pm_opp *opp = dev_pm_opp_find_freq_ceil(dev, &freq);
		struct device_node *np;
		unsigned long uv;
		u32 vid;

		if (IS_ERR(opp))
			return 0;

		np = dev_pm_opp_get_of_node(opp);
		dev_pm_opp_put(opp);
		ret = vita_vid_read_min(np, "vid", &vid);
		of_node_put(np);
		if (ret)
			return dev_err_probe(dev, ret, "%lu kHz: no voltage ID\n",
					     freq / 1000);

		if (!vid || vid >= VITA_VID_REF_UV / VITA_VID_STEP_UV) {
			dev_warn(dev, "%lu kHz: voltage ID 0x%x, OPP disabled\n",
				 freq / 1000, vid);
			dev_pm_opp_disable(dev, freq);
			continue;
		}

		uv = VITA_VID_REF_UV - vid * VITA_VID_STEP_UV;
		ret = dev_pm_opp_adjust_voltage(dev, freq, uv, uv, uv);
		if (ret)
			return ret;

		dev_info(dev, "%lu kHz at %lu mV (voltage ID 0x%x)\n",
			 freq / 1000, uv / 1000, vid);
	}
}
EXPORT_SYMBOL_GPL(vita_vid_opp_set_voltages);

static int vita_vid_probe(struct platform_device *pdev)
{
	struct nvmem_config config = {
		.dev = &pdev->dev,
		.name = "vita-vid",
		.id = NVMEM_DEVID_NONE,
		.owner = THIS_MODULE,
		.read_only = true,
		.word_size = sizeof(u32),
		.stride = sizeof(u32),
		.reg_read = vita_vid_read,
	};
	struct resource *res;
	void __iomem *base;

	base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(base))
		return PTR_ERR(base);

	config.size = resource_size(res);
	config.priv = base;

	return PTR_ERR_OR_ZERO(devm_nvmem_register(&pdev->dev, &config));
}

static const struct of_device_id vita_vid_of_match[] = {
	{ .compatible = "sony,vita-vid" },
	{ }
};
MODULE_DEVICE_TABLE(of, vita_vid_of_match);

static struct platform_driver vita_vid_driver = {
	.probe = vita_vid_probe,
	.driver = {
		.name = "vita-vid",
		.of_match_table = vita_vid_of_match,
	},
};
module_platform_driver(vita_vid_driver);

MODULE_DESCRIPTION("PlayStation Vita voltage ID (ScePervasiveVid) driver");
MODULE_LICENSE("GPL");
