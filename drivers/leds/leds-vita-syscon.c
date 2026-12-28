// SPDX-License-Identifier: GPL-2.0-only
/*
 * PlayStation Vita Syscon (Ernie) LED driver.
 *
 * Exposes standard Linux LED class devices for the Ernie-controlled LEDs
 * traced from Sony's syscon.skprx / power.skprx (3.65):
 *   - vita-charge:
 *       PCH-1000/DevKit: Syscon 0x089E (0=inhibit/off, 1=auto-charge orange, 2=blink/alt)
 *       PCH-2000/PS TV:  Syscon 0x0820 + mode (0=off, 1=solid, 2=blink)
 *   - vita-ps-pwm:
 *       PCH-1000/DevKit: Syscon 0x0891 (0x40 off / 0xC0 on) and 0x089D (PWM/breathing)
 */
#include <linux/leds.h>
#include <linux/mfd/vita-syscon.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#define SYSCON_CMD_DOLCE_LED_BASE	0x0820
#define SYSCON_CMD_CTRL_LED		0x0891
#define SYSCON_CMD_PS_LED_PWM		0x089d
#define SYSCON_CMD_CHARGE_LED		0x089e

struct vita_syscon_leds {
	struct vita_syscon *syscon;
	struct led_classdev charge;
	struct led_classdev ps_pwm;
	bool is_dolce_or_2000;
};

static int vita_charge_led_set(struct led_classdev *cdev, enum led_brightness val)
{
	struct vita_syscon_leds *l = container_of(cdev, struct vita_syscon_leds, charge);
	u32 mode = min_t(u32, val, 2);

	if (l->is_dolce_or_2000)
		return l->syscon->short_command_write(l->syscon,
						      SYSCON_CMD_DOLCE_LED_BASE + mode, 0, 1);
	return l->syscon->short_command_write(l->syscon, SYSCON_CMD_CHARGE_LED, mode, 2);
}

static int vita_ps_pwm_led_set(struct led_classdev *cdev, enum led_brightness val)
{
	struct vita_syscon_leds *l = container_of(cdev, struct vita_syscon_leds, ps_pwm);

	if (val == 0)
		return l->syscon->short_command_write(l->syscon, SYSCON_CMD_CTRL_LED, 0x40, 2);
	if (val == 1)
		return l->syscon->short_command_write(l->syscon, SYSCON_CMD_CTRL_LED, 0xc0, 2);
	/* val == 2: Ernie hardware breathing/blink mode via 0x089D */
	return l->syscon->short_command_write(l->syscon, SYSCON_CMD_PS_LED_PWM,
					      0x01 | ((u32)(0x21) << 8), 3);
}

static int vita_syscon_leds_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vita_syscon *syscon = dev_get_drvdata(dev->parent);
	struct vita_syscon_leds *l;
	u32 hw = syscon->hardware_info & 0xff0000u;
	int ret;

	l = devm_kzalloc(dev, sizeof(*l), GFP_KERNEL);
	if (!l)
		return -ENOMEM;
	l->syscon = syscon;
	/* PCH-2000 (0x80xxxx/0x82xxxx) and PS TV/Dolce (hwflags[0] & 8) use 0x0820..0x0822 */
	l->is_dolce_or_2000 = (hw >= 0x800000u) || (syscon->hardware_flags[0] & 0x08);

	l->charge.name = "vita-charge";
	l->charge.max_brightness = 2;
	l->charge.flags = LED_CORE_SUSPENDRESUME;
	l->charge.brightness_set_blocking = vita_charge_led_set;
	ret = devm_led_classdev_register(dev, &l->charge);
	if (ret)
		return ret;

	if (!l->is_dolce_or_2000) {
		l->ps_pwm.name = "vita-ps-pwm";
		l->ps_pwm.max_brightness = 2;
		l->ps_pwm.flags = LED_CORE_SUSPENDRESUME;
		l->ps_pwm.brightness_set_blocking = vita_ps_pwm_led_set;
		ret = devm_led_classdev_register(dev, &l->ps_pwm);
		if (ret)
			return ret;
	}
	return 0;
}

static const struct of_device_id vita_syscon_leds_of_match[] = {
	{ .compatible = "sony,vita-syscon-leds" },
	{ }
};
MODULE_DEVICE_TABLE(of, vita_syscon_leds_of_match);

static struct platform_driver vita_syscon_leds_driver = {
	.driver = {
		.name = "vita-syscon-leds",
		.of_match_table = vita_syscon_leds_of_match,
	},
	.probe = vita_syscon_leds_probe,
};
module_platform_driver(vita_syscon_leds_driver);

MODULE_DESCRIPTION("PlayStation Vita Syscon LED driver");
MODULE_LICENSE("GPL");
