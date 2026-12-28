// SPDX-License-Identifier: GPL-2.0
/*
 * PlayStation Vita clock generator: a P1P40167 derivative on I2C bus 0 (0x69), fed by a 27 MHz
 * crystal [the Vita hardware notes]. Register 1 gates its outputs; the 22.5792 MHz camera
 * clock is bit 3, which SceClockgen sets and clears for SceCamera (clockgen.skprx 3.65
 * SceClockgenForDriver_06663ECA and _82F39378).
 *
 * Each register is reached a byte at a time through command 0x80 | index, as SceClockgen reads
 * registers 0-2 at boot and writes register 1. On revision byte 0x2F (register 0) SceClockgen
 * leaves the outputs alone, and so does this driver: the clock is reported as on.
 */

#include <linux/clk-provider.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>

#include <dt-bindings/clock/sony,vita-clockgen.h>

#define CLOCKGEN_BYTE(reg)	(0x80 | (reg))
#define CLOCKGEN_ID		0
#define CLOCKGEN_ID_FIXED	0x2f
#define CLOCKGEN_OUTPUTS	1
#define CLOCKGEN_CAMERA		BIT(3)
#define CAMERA_RATE		22579200

struct vita_clockgen {
	struct i2c_client *client;
	struct mutex lock;
	u8 outputs;		/* register 1 as last read or written */
	bool fixed;		/* revision 0x2F: the outputs are not switched */
	struct clk_hw camera;
};

static int vita_clockgen_set_camera(struct vita_clockgen *cg, bool on)
{
	u8 outputs;
	int ret = 0;

	if (cg->fixed)
		return 0;
	mutex_lock(&cg->lock);
	outputs = on ? cg->outputs | CLOCKGEN_CAMERA : cg->outputs & ~CLOCKGEN_CAMERA;
	if (outputs != cg->outputs) {
		ret = i2c_smbus_write_byte_data(cg->client, CLOCKGEN_BYTE(CLOCKGEN_OUTPUTS), outputs);
		if (!ret)
			cg->outputs = outputs;
	}
	mutex_unlock(&cg->lock);
	return ret;
}

static int vita_clockgen_camera_prepare(struct clk_hw *hw)
{
	return vita_clockgen_set_camera(container_of(hw, struct vita_clockgen, camera), true);
}

static void vita_clockgen_camera_unprepare(struct clk_hw *hw)
{
	vita_clockgen_set_camera(container_of(hw, struct vita_clockgen, camera), false);
}

static int vita_clockgen_camera_is_prepared(struct clk_hw *hw)
{
	struct vita_clockgen *cg = container_of(hw, struct vita_clockgen, camera);

	return cg->fixed || (cg->outputs & CLOCKGEN_CAMERA);
}

static unsigned long vita_clockgen_camera_recalc_rate(struct clk_hw *hw, unsigned long parent)
{
	return CAMERA_RATE;
}

static const struct clk_ops vita_clockgen_camera_ops = {
	.prepare = vita_clockgen_camera_prepare,
	.unprepare = vita_clockgen_camera_unprepare,
	.is_prepared = vita_clockgen_camera_is_prepared,
	.recalc_rate = vita_clockgen_camera_recalc_rate,
};

static struct clk_hw *vita_clockgen_get(struct of_phandle_args *spec, void *data)
{
	struct vita_clockgen *cg = data;

	if (spec->args[0] != VITA_CLOCKGEN_CAMERA)
		return ERR_PTR(-EINVAL);
	return &cg->camera;
}

static int vita_clockgen_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct clk_init_data init = {
		.name = "vita-clockgen-camera",
		.ops = &vita_clockgen_camera_ops,
	};
	struct vita_clockgen *cg;
	int id, outputs, ret;

	cg = devm_kzalloc(dev, sizeof(*cg), GFP_KERNEL);
	if (!cg)
		return -ENOMEM;
	cg->client = client;
	mutex_init(&cg->lock);

	id = i2c_smbus_read_byte_data(client, CLOCKGEN_BYTE(CLOCKGEN_ID));
	if (id < 0)
		return dev_err_probe(dev, id, "no clock generator\n");
	outputs = i2c_smbus_read_byte_data(client, CLOCKGEN_BYTE(CLOCKGEN_OUTPUTS));
	if (outputs < 0)
		return dev_err_probe(dev, outputs, "reading the output gates\n");
	cg->fixed = id == CLOCKGEN_ID_FIXED;
	cg->outputs = outputs;
	dev_info(dev, "revision 0x%02x, outputs 0x%02x\n", id, outputs);

	cg->camera.init = &init;
	ret = devm_clk_hw_register(dev, &cg->camera);
	if (ret)
		return ret;
	return devm_of_clk_add_hw_provider(dev, vita_clockgen_get, cg);
}

static const struct of_device_id vita_clockgen_of_match[] = {
	{ .compatible = "sony,vita-clockgen" },
	{ }
};
MODULE_DEVICE_TABLE(of, vita_clockgen_of_match);

static struct i2c_driver vita_clockgen_driver = {
	.probe = vita_clockgen_probe,
	.driver = {
		.name = "vita-clockgen",
		.of_match_table = vita_clockgen_of_match,
	},
};
module_i2c_driver(vita_clockgen_driver);

MODULE_DESCRIPTION("PlayStation Vita clock generator (camera clock)");
MODULE_LICENSE("GPL");
