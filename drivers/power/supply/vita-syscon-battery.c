// SPDX-License-Identifier: GPL-2.0
/*
 * PlayStation Vita battery and power input, read from Syscon (Ernie) as
 * ScePower reads them:
 *
 * - command 0x0800, a status word: bit 6 a battery, bit 1 charging (which
 *   ScePower believes only while the power is online);
 * - the gauge's commands 0x0900 on, which SceSyscon sends to Syscon newer
 *   than 0x70503 (older ones had 0x08xx commands; Second Loader refuses those);
 * - the power-online bit (an AC adapter or USB power) in the status byte of
 *   every Syscon reply, whose changes the MFD reports.
 *
 * Without a battery at probe only the power input registers: Android then
 * takes the device as always plugged in, where a battery reading 0% while
 * unplugged would shut it down.
 */

#include <linux/jiffies.h>
#include <linux/mfd/vita-syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>

#define CMD_STATUS		0x0800
#define CMD_REMAIN_CAP		0x0900	/* mAh */
#define CMD_VOLT		0x0901	/* mV */
#define CMD_PERCENT		0x0902
#define CMD_TEMP		0x0981	/* 0.01 degree C */
#define CMD_CURRENT		0x0983	/* mA, signed 16 bits */
#define CMD_FULL_CAP		0x098a	/* mAh, what ScePower takes the charge's share of */

#define STATUS_CHARGING		BIT(1)
#define STATUS_BATTERY		BIT(6)

#define BARYON_GAUGE_CMDS	0x70504
/* DEM-3000G/H (Syscon hardware 0x31xxxx): ScePower ignores their battery bit */
#define HW_IGNORE_BATTERY	0x310000

struct vita_battery {
	struct device *dev;
	struct vita_syscon *syscon;
	struct power_supply *battery, *mains;
	struct notifier_block nb;
	struct mutex status_lock;
	unsigned long status_expires;
	bool status_valid;
	bool cached_present, cached_online, cached_charging;
};

/*
 * A reply's data, up to four bytes, as a little-endian word as SceSyscon reads
 * it, at least size bytes of it; and the reply's status byte
 */
static int vita_battery_read(struct vita_battery *vb, u16 cmd, unsigned int size,
			     u32 *val, u8 *mode)
{
	u8 rx[SYSCON_RX_HEADER_SIZE + 4 + 1] = {};
	unsigned int len;
	int ret;

	ret = vb->syscon->command_read(vb->syscon, cmd, rx, sizeof(rx));
	if (ret < 0)
		return ret;
	/* the length counts the result, the data and the checksum */
	if (rx[SYSCON_RX_LENGTH] < size + 2) {
		dev_err(vb->dev, "Syscon 0x%04x: %d bytes, %u expected\n", cmd,
			rx[SYSCON_RX_LENGTH] - 2, size);
		return -EPROTO;
	}
	len = rx[SYSCON_RX_LENGTH] - 2;
	*val = 0;
	memcpy(val, &rx[SYSCON_RX_DATA], min(len, 4u));
	le32_to_cpus(val);
	if (mode)
		*mode = rx[SYSCON_RX_STATUS_LO];
	return 0;
}

static int vita_battery_status(struct vita_battery *vb, bool *present, bool *online,
			       bool *charging)
{
	u32 status;
	u8 mode;
	int ret;

	mutex_lock(&vb->status_lock);
	if (vb->status_valid && time_before(jiffies, vb->status_expires)) {
		*present = vb->cached_present;
		*online = vb->cached_online;
		*charging = vb->cached_charging;
		mutex_unlock(&vb->status_lock);
		return 0;
	}
	ret = vita_battery_read(vb, CMD_STATUS, 2, &status, &mode);
	if (ret) {
		mutex_unlock(&vb->status_lock);
		return ret;
	}
	*present = status & STATUS_BATTERY;
	if ((vb->syscon->hardware_info & 0xff0000) == HW_IGNORE_BATTERY)
		*present = false;
	*online = mode & SYSCON_MODE_POWER_ONLINE;
	*charging = *online && (status & STATUS_CHARGING);
	vb->cached_present = *present;
	vb->cached_online = *online;
	vb->cached_charging = *charging;
	vb->status_expires = jiffies + 2 * HZ;
	vb->status_valid = true;
	mutex_unlock(&vb->status_lock);
	return 0;
}

static int vita_battery_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct vita_battery *vb = power_supply_get_drvdata(psy);
	bool present, online, charging;
	u32 raw;
	int ret;

	ret = vita_battery_status(vb, &present, &online, &charging);
	if (ret)
		return ret;
	if (psp == POWER_SUPPLY_PROP_PRESENT) {
		val->intval = present;
		return 0;
	}
	if (!present)
		return -ENODEV;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		if (charging) {
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		} else if (online) {
			ret = vita_battery_read(vb, CMD_PERCENT, 1, &raw, NULL);
			val->intval = raw >= 100 ? POWER_SUPPLY_STATUS_FULL :
						   POWER_SUPPLY_STATUS_NOT_CHARGING;
		} else {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		}
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = vita_battery_read(vb, CMD_PERCENT, 1, &raw, NULL);
		val->intval = raw;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = vita_battery_read(vb, CMD_VOLT, 2, &raw, NULL);
		val->intval = raw * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = vita_battery_read(vb, CMD_CURRENT, 2, &raw, NULL);
		val->intval = (s16)raw * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		ret = vita_battery_read(vb, CMD_REMAIN_CAP, 2, &raw, NULL);
		val->intval = raw * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		ret = vita_battery_read(vb, CMD_FULL_CAP, 2, &raw, NULL);
		val->intval = raw * 1000;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = vita_battery_read(vb, CMD_TEMP, 2, &raw, NULL);
		val->intval = (s16)raw / 10;
		break;
	default:
		return -EINVAL;
	}
	return ret;
}

static int vita_mains_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct vita_battery *vb = power_supply_get_drvdata(psy);
	bool present, online, charging;
	int ret;

	if (psp != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;
	ret = vita_battery_status(vb, &present, &online, &charging);
	if (ret)
		return ret;
	val->intval = online;
	return 0;
}

static const enum power_supply_property vita_battery_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_TEMP,
};

static const enum power_supply_property vita_mains_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc vita_battery_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = vita_battery_props,
	.num_properties = ARRAY_SIZE(vita_battery_props),
	.get_property = vita_battery_get_property,
};

static const struct power_supply_desc vita_mains_desc = {
	.name = "ac",
	.type = POWER_SUPPLY_TYPE_MAINS,
	.properties = vita_mains_props,
	.num_properties = ARRAY_SIZE(vita_mains_props),
	.get_property = vita_mains_get_property,
};

static int vita_battery_mode_changed(struct notifier_block *nb, unsigned long mode, void *data)
{
	struct vita_battery *vb = container_of(nb, struct vita_battery, nb);

	mutex_lock(&vb->status_lock);
	vb->status_valid = false;
	mutex_unlock(&vb->status_lock);
	power_supply_changed(vb->mains);
	if (vb->battery)
		power_supply_changed(vb->battery);
	return NOTIFY_OK;
}

static void vita_battery_unregister_notifier(void *data)
{
	struct vita_battery *vb = data;

	blocking_notifier_chain_unregister(&vb->syscon->mode_notifier, &vb->nb);
}

static int vita_battery_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = {};
	struct vita_battery *vb;
	static char *supplied_to[] = { "battery" };
	bool present, online, charging;
	int ret;

	vb = devm_kzalloc(dev, sizeof(*vb), GFP_KERNEL);
	if (!vb)
		return -ENOMEM;
	vb->dev = dev;
	mutex_init(&vb->status_lock);
	vb->syscon = dev_get_drvdata(dev->parent);
	if (vb->syscon->baryon_version < BARYON_GAUGE_CMDS)
		return dev_err_probe(dev, -ENODEV, "Syscon 0x%x predates the 0x09xx battery commands\n",
				     vb->syscon->baryon_version);

	ret = vita_battery_status(vb, &present, &online, &charging);
	if (ret)
		return dev_err_probe(dev, ret, "reading the battery status\n");

	cfg.drv_data = vb;
	cfg.fwnode = dev_fwnode(dev);
	if (present) {
		vb->battery = devm_power_supply_register(dev, &vita_battery_desc, &cfg);
		if (IS_ERR(vb->battery))
			return PTR_ERR(vb->battery);
		cfg.supplied_to = supplied_to;
		cfg.num_supplicants = ARRAY_SIZE(supplied_to);
	} else {
		dev_info(dev, "no battery: the power input only\n");
	}
	vb->mains = devm_power_supply_register(dev, &vita_mains_desc, &cfg);
	if (IS_ERR(vb->mains))
		return PTR_ERR(vb->mains);

	vb->nb.notifier_call = vita_battery_mode_changed;
	ret = blocking_notifier_chain_register(&vb->syscon->mode_notifier, &vb->nb);
	if (ret)
		return ret;
	return devm_add_action_or_reset(dev, vita_battery_unregister_notifier, vb);
}

static const struct of_device_id vita_battery_of_match[] = {
	{ .compatible = "sony,vita-syscon-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, vita_battery_of_match);

static struct platform_driver vita_battery_driver = {
	.driver = {
		.name = "vita-syscon-battery",
		.of_match_table = vita_battery_of_match,
	},
	.probe = vita_battery_probe,
};
module_platform_driver(vita_battery_driver);

MODULE_DESCRIPTION("PlayStation Vita Syscon battery and power input");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:vita-syscon-battery");
