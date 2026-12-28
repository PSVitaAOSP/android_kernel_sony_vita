// SPDX-License-Identifier: GPL-2.0
/*
 * PlayStation Vita core rails, set by Syscon (Ernie) command 0x088E with
 * [rail, value] as sceSysconCtrlVoltageForDriver (NID 0x7F198FA2) sends it.
 * The value is the voltage in 10 mV units:
 * ScePower asks for 0x8A - vid, 1.38 V less the chip's voltage ID in 10 mV
 * steps [WIKI Pervasive, ScePervasiveVid].
 *
 * On boards whose Syscon hardware info byte 2 is below 0x60, or is 0x70,
 * SceSyscon sends values from 0x40 up as 0x8C - value and accepts only
 * 0x4D to 0x8C there, as the Android boot loader's set_voltage() does too.
 * This driver offers 0x4D (0.77 V) to 0x8A (1.38 V) on every board.
 *
 * No Syscon command is known to read a rail back. The boot loader sets the
 * rails from the chip's voltage IDs, so a rail node names the IDs it used
 * ("boot-vid", "boot-vid-*"); without one, the rail's voltage is unknown until it is first
 * set, and the regulator core sets it to the rail's minimum when it registers.
 */

#include <linux/mfd/vita-syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/slab.h>
#include <linux/soc/sony/vita-vid.h>

#define SYSCON_CMD_SET_VOLTAGE		0x088e
#define SYSCON_CMD_HDMI_CEC_POWER	0x0886
#define SYSCON_CMD_MOTION_POWER		0x0887
#define SYSCON_CMD_SD_POWER		0x0888
#define SYSCON_CMD_ACC_POWER		0x0889
#define SYSCON_CMD_WIRELESS_POWER	0x088a
#define SYSCON_CMD_RMR_POWER		0x089b
#define SYSCON_CMD_DEVKIT_USB_POWER	0x089c
#define SYSCON_CMD_DOLCE_USB_POWER	0x08c5

#define VITA_RAIL_MIN_VALUE	0x4d
#define VITA_RAIL_MAX_VALUE	0x8a
#define VITA_RAIL_STEP_UV	10000
#define VITA_VID_REF_VALUE	0x8a	/* 1.38 V, less the voltage ID */

enum vita_rail {
	VITA_RAIL_VDD = 1,	/* IFTU, DMAC, internal and camera buses */
	VITA_RAIL_VDDA,		/* ARM cores and L2 cache */
	VITA_RAIL_VDDC,		/* codec engine, Venezia */
	VITA_RAIL_VDDG,		/* GPU, GPU crossbar */
	VITA_RAIL_COUNT,
};

enum vita_gate {
	VITA_GATE_HDMI_CEC,	/* ADV7533 CDC HPD input (ksceSysconCtrlHdmiCecPower) */
	VITA_GATE_MOTION,	/* motion sensor (Barkley) power */
	VITA_GATE_SD_POWER,	/* GameCard slot reader power (ksceSysconCtrlSdPower) */
	VITA_GATE_USB_ACC,	/* accessory / USB0 VBUS (ksceSysconCtrlAccPower) */
	VITA_GATE_WLANBT,	/* Marvell 88W8787 WLAN/BT supply */
	VITA_GATE_RMR_POWER,	/* removable media / memory card power (ksceSysconCtrlRMRPower) */
	VITA_GATE_USB_DEVKIT,	/* DevKit/PCH-1000 USB2 VBUS (ksceSysconCtrlDevKitUsbPower) */
	VITA_GATE_USB_DOLCE,	/* PS TV USB2 power (ksceSysconCtrlDolceUsbPower) */
	VITA_GATE_COUNT,
};

struct vita_gate_desc {
	unsigned int id;
	const char *name;
	u16 cmd;
	bool skip_downloader;
};

struct vita_syscon_regulator {
	struct vita_syscon *syscon;
	unsigned int value[VITA_RAIL_COUNT];	/* 0: not set yet */
	bool gate_enabled[VITA_GATE_COUNT];
};

static unsigned int vita_rail_encode(struct vita_syscon *syscon,
				     unsigned int value)
{
	u32 hw = syscon->hardware_info & 0xff0000;

	if (value >= 0x40 && (hw < 0x600000 || hw == 0x700000))
		return 0x8c - value;
	return value;
}

/* Selectors are the Syscon values themselves */
static int vita_rail_set_voltage_sel(struct regulator_dev *rdev,
				     unsigned int sel)
{
	struct vita_syscon_regulator *vreg = rdev_get_drvdata(rdev);
	struct vita_syscon *syscon = vreg->syscon;
	int rail = rdev_get_id(rdev);
	int ret;

	ret = syscon->short_command_write(syscon, SYSCON_CMD_SET_VOLTAGE,
					  rail | vita_rail_encode(syscon, sel) << 8, 2);
	if (ret)
		return ret;

	vreg->value[rail] = sel;
	return 0;
}

static int vita_rail_get_voltage_sel(struct regulator_dev *rdev)
{
	struct vita_syscon_regulator *vreg = rdev_get_drvdata(rdev);

	return vreg->value[rdev_get_id(rdev)] ?: -ENOTRECOVERABLE;
}

static const struct regulator_ops vita_rail_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.set_voltage_sel = vita_rail_set_voltage_sel,
	.get_voltage_sel = vita_rail_get_voltage_sel,
};

#define VITA_RAIL(_id, _name)						\
	{								\
		.name = _name,						\
		.of_match = _name,					\
		.id = _id,						\
		.ops = &vita_rail_ops,					\
		.type = REGULATOR_VOLTAGE,				\
		.owner = THIS_MODULE,					\
		.n_voltages = VITA_RAIL_MAX_VALUE + 1,			\
		.linear_min_sel = VITA_RAIL_MIN_VALUE,			\
		.min_uV = VITA_RAIL_MIN_VALUE * VITA_RAIL_STEP_UV,	\
		.uV_step = VITA_RAIL_STEP_UV,				\
	}

static const struct regulator_desc vita_rails[] = {
	VITA_RAIL(VITA_RAIL_VDD, "vdd"),
	VITA_RAIL(VITA_RAIL_VDDA, "vdda"),
	VITA_RAIL(VITA_RAIL_VDDC, "vddc"),
	VITA_RAIL(VITA_RAIL_VDDG, "vddg"),
};

static const struct vita_gate_desc vita_gates[VITA_GATE_COUNT] = {
	[VITA_GATE_HDMI_CEC]   = { VITA_GATE_HDMI_CEC,   "hdmi-cec",   SYSCON_CMD_HDMI_CEC_POWER,   false },
	[VITA_GATE_MOTION]     = { VITA_GATE_MOTION,     "motion",     SYSCON_CMD_MOTION_POWER,     false },
	[VITA_GATE_SD_POWER]   = { VITA_GATE_SD_POWER,   "sd-power",   SYSCON_CMD_SD_POWER,         true  },
	[VITA_GATE_USB_ACC]    = { VITA_GATE_USB_ACC,    "usb-acc",    SYSCON_CMD_ACC_POWER,        false },
	[VITA_GATE_WLANBT]     = { VITA_GATE_WLANBT,     "wlanbt",     SYSCON_CMD_WIRELESS_POWER,   false },
	[VITA_GATE_RMR_POWER]  = { VITA_GATE_RMR_POWER,  "rmr-power",  SYSCON_CMD_RMR_POWER,        true  },
	[VITA_GATE_USB_DEVKIT] = { VITA_GATE_USB_DEVKIT, "usb-devkit", SYSCON_CMD_DEVKIT_USB_POWER, false },
	[VITA_GATE_USB_DOLCE]  = { VITA_GATE_USB_DOLCE,  "usb-dolce",  SYSCON_CMD_DOLCE_USB_POWER,  false },
};

static int vita_gate_set(struct regulator_dev *rdev, bool on)
{
	struct vita_syscon_regulator *vreg = rdev_get_drvdata(rdev);
	const struct vita_gate_desc *g = &vita_gates[rdev_get_id(rdev)];
	int ret;

	if (g->skip_downloader && (vreg->syscon->mode & SYSCON_MODE_DOWNLOADER))
		return 0;

	ret = vreg->syscon->short_command_write(vreg->syscon, g->cmd, on ? 1 : 0, 2);
	if (!ret)
		vreg->gate_enabled[g->id] = on;
	return ret;
}

static int vita_gate_enable(struct regulator_dev *rdev)
{
	return vita_gate_set(rdev, true);
}

static int vita_gate_disable(struct regulator_dev *rdev)
{
	return vita_gate_set(rdev, false);
}

static int vita_gate_is_enabled(struct regulator_dev *rdev)
{
	struct vita_syscon_regulator *vreg = rdev_get_drvdata(rdev);

	return vreg->gate_enabled[rdev_get_id(rdev)];
}

static const struct regulator_ops vita_gate_ops = {
	.enable = vita_gate_enable,
	.disable = vita_gate_disable,
	.is_enabled = vita_gate_is_enabled,
};

#define VITA_GATE(_id, _name)				\
	[_id] = {					\
		.name = _name,				\
		.of_match = _name,			\
		.id = _id,				\
		.ops = &vita_gate_ops,			\
		.type = REGULATOR_VOLTAGE,		\
		.owner = THIS_MODULE,			\
	}

static const struct regulator_desc vita_gate_descs[VITA_GATE_COUNT] = {
	VITA_GATE(VITA_GATE_HDMI_CEC,   "hdmi-cec"),
	VITA_GATE(VITA_GATE_MOTION,     "motion"),
	VITA_GATE(VITA_GATE_SD_POWER,   "sd-power"),
	VITA_GATE(VITA_GATE_USB_ACC,    "usb-acc"),
	VITA_GATE(VITA_GATE_WLANBT,     "wlanbt"),
	VITA_GATE(VITA_GATE_RMR_POWER,  "rmr-power"),
	VITA_GATE(VITA_GATE_USB_DEVKIT, "usb-devkit"),
	VITA_GATE(VITA_GATE_USB_DOLCE,  "usb-dolce"),
};

/*
 * The value the boot loader set a rail to, or 0 if the node does not say: the
 * highest voltage of its "boot-vid" cells (several where ScePower takes the
 * highest of the IDs a rail's users need).
 */
static int vita_rail_boot_value(struct device *dev, const char *name,
				unsigned int *value)
{
	struct device_node *np __free(device_node) =
		of_get_child_by_name(dev->of_node, name);
	u32 vid;
	int ret;

	*value = 0;
	if (!np)
		return 0;

	ret = vita_vid_read_min(np, "boot-vid", &vid);
	if (ret == -ENOENT)
		return 0;
	if (ret)
		return dev_err_probe(dev, ret, "%s: cannot read the boot voltage ID\n",
				     name);

	if (vid <= VITA_VID_REF_VALUE - VITA_RAIL_MIN_VALUE)
		*value = VITA_VID_REF_VALUE - vid;
	else
		dev_warn(dev, "%s: boot voltage ID 0x%x ignored\n", name, vid);

	return 0;
}

static int vita_syscon_regulator_probe(struct platform_device *pdev)
{
	struct regulator_config config = { .dev = &pdev->dev };
	struct vita_syscon_regulator *vreg;
	int i, ret;

	vreg = devm_kzalloc(&pdev->dev, sizeof(*vreg), GFP_KERNEL);
	if (!vreg)
		return -ENOMEM;

	vreg->syscon = dev_get_drvdata(pdev->dev.parent);
	config.driver_data = vreg;

	for (i = 0; i < ARRAY_SIZE(vita_rails); i++) {
		struct regulator_dev *rdev;

		ret = vita_rail_boot_value(&pdev->dev, vita_rails[i].name,
					   &vreg->value[vita_rails[i].id]);
		if (ret)
			return ret;

		rdev = devm_regulator_register(&pdev->dev, &vita_rails[i], &config);
		if (IS_ERR(rdev))
			return dev_err_probe(&pdev->dev, PTR_ERR(rdev),
					     "cannot register %s\n",
					     vita_rails[i].name);
	}

	for (i = 0; i < ARRAY_SIZE(vita_gates); i++) {
		struct device_node *np __free(device_node) =
			of_get_child_by_name(pdev->dev.of_node, vita_gates[i].name);
		struct regulator_dev *rdev;

		if (!np || !of_device_is_available(np))
			continue;

		rdev = devm_regulator_register(&pdev->dev, &vita_gate_descs[i], &config);
		if (IS_ERR(rdev))
			return dev_err_probe(&pdev->dev, PTR_ERR(rdev),
					     "cannot register %s\n",
					     vita_gates[i].name);
	}

	return 0;
}

static struct platform_driver vita_syscon_regulator_driver = {
	.probe = vita_syscon_regulator_probe,
	.driver = {
		.name = "vita-syscon-regulator",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
module_platform_driver(vita_syscon_regulator_driver);

MODULE_DESCRIPTION("PlayStation Vita Syscon core rail regulators");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:vita-syscon-regulator");
