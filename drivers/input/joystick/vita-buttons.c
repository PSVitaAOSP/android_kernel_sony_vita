// SPDX-License-Identifier: GPL-2.0
// Copyright (C) 2021 Sergi Granell

#include <linux/kernel.h>
#include <linux/device.h>
#include <linux/input.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/types.h>
#include <linux/mfd/vita-syscon.h>
#include <linux/unaligned.h>

/*
 * Syscon command 0x101 answers four button bytes and four analog bytes (left
 * stick x/y, right stick x/y, 0x80 at rest). The bits below are positions in
 * the little-endian word of the button bytes. SceCtrl (ctrl.skprx 3.65,
 * CtrlSysconPollDone at 0x81002314) moves them into its own layout and then
 * XORs that with 0x4037fcf9: every button is active low except the bits of
 * the last byte (headphone detect and two unknown ones). ACTIVE_LOW_MASK is
 * the same inversion in this layout.
 */
#define CTRL_UP		BIT(0)
#define CTRL_RIGHT	BIT(1)
#define CTRL_DOWN	BIT(2)
#define CTRL_LEFT	BIT(3)
#define CTRL_TRIANGLE	BIT(4)
#define CTRL_CIRCLE	BIT(5)
#define CTRL_CROSS	BIT(6)
#define CTRL_SQUARE	BIT(7)
#define CTRL_SELECT	BIT(8)
#define CTRL_LTRIGGER	BIT(9)
#define CTRL_RTRIGGER	BIT(10)
#define CTRL_START	BIT(11)
#define CTRL_PSBUTTON	BIT(12)
#define CTRL_POWER	BIT(14)
#define CTRL_VOLUP	BIT(16)
#define CTRL_VOLDOWN	BIT(17)
#define CTRL_HEADPHONE	BIT(27)

#define ACTIVE_LOW_MASK	0x00037fff

#define STICK_FUZZ	2
#define STICK_FLAT	12

static const struct {
	u32 bit;
	unsigned int code;
} vita_buttons_map[] = {
	{ CTRL_UP,		BTN_DPAD_UP },
	{ CTRL_DOWN,		BTN_DPAD_DOWN },
	{ CTRL_LEFT,		BTN_DPAD_LEFT },
	{ CTRL_RIGHT,		BTN_DPAD_RIGHT },
	{ CTRL_CROSS,		BTN_SOUTH },	/* BTN_A */
	{ CTRL_CIRCLE,		BTN_EAST },	/* BTN_B */
	{ CTRL_SQUARE,		BTN_WEST },	/* BTN_Y (BTN_X is north) */
	{ CTRL_TRIANGLE,	BTN_NORTH },
	{ CTRL_LTRIGGER,	BTN_TL },
	{ CTRL_RTRIGGER,	BTN_TR },
	{ CTRL_SELECT,		BTN_SELECT },
	{ CTRL_START,		BTN_START },
	{ CTRL_PSBUTTON,	KEY_HOMEPAGE },
	{ CTRL_VOLUP,		KEY_VOLUMEUP },
	{ CTRL_VOLDOWN,		KEY_VOLUMEDOWN },
	{ CTRL_POWER,		KEY_POWER },
};

struct vita_syscon_buttons {
	struct vita_syscon *syscon;
	struct input_dev *input;
	struct device *dev;
	u8 last_payload[8];
	unsigned int idle_polls;
	bool slow;
};

static int vita_syscon_buttons_set_analog(struct vita_syscon *syscon, bool enable)
{
	u32 mode = 0;

	if (enable)
		mode = syscon->baryon_version < 0x90202 ? 1 : 3;
	return syscon->short_command_write(syscon, 0x180, mode, 2);
}

static void vita_syscon_buttons_poll(struct input_dev *input)
{
	struct vita_syscon_buttons *pad = input_get_drvdata(input);
	u8 data[SYSCON_RX_HEADER_SIZE + 8 + 1];
	u8 *payload = &data[SYSCON_RX_DATA];
	u32 buttons;
	int i, ret;

	memset(data, 0, sizeof(data));

	/* 0x104 would add the analog pressure of the arrow keys */
	ret = pad->syscon->command_read(pad->syscon, 0x101, data, sizeof(data));
	if (ret < 0 || data[SYSCON_RX_LENGTH] < 8 + 2)
		return;

	buttons = (payload[0] | (payload[1] << 8) | (payload[2] << 16) |
		   (payload[3] << 24)) ^ ACTIVE_LOW_MASK;

	input_report_abs(input, ABS_X, payload[4]);
	input_report_abs(input, ABS_Y, payload[5]);
	input_report_abs(input, ABS_RX, payload[6]);
	input_report_abs(input, ABS_RY, payload[7]);

	for (i = 0; i < ARRAY_SIZE(vita_buttons_map); i++)
		input_report_key(input, vita_buttons_map[i].code,
				 !!(buttons & vita_buttons_map[i].bit));
	/* Set while a plug is in the jack (SceCtrl's SCE_CTRL_HEADPHONE) */
	input_report_switch(input, SW_HEADPHONE_INSERT, !!(buttons & CTRL_HEADPHONE));

	input_sync(input);

	/* Back off Syscon SPI polling (16 ms -> 50 ms) after ~500 ms idle */
	if (memcmp(pad->last_payload, payload, 4) != 0 ||
	    abs((int)payload[4] - (int)pad->last_payload[4]) > 2 ||
	    abs((int)payload[5] - (int)pad->last_payload[5]) > 2 ||
	    abs((int)payload[6] - (int)pad->last_payload[6]) > 2 ||
	    abs((int)payload[7] - (int)pad->last_payload[7]) > 2) {
		memcpy(pad->last_payload, payload, 8);
		pad->idle_polls = 0;
		if (pad->slow) {
			input_set_poll_interval(input, 16);
			pad->slow = false;
		}
	} else if (!pad->slow && ++pad->idle_polls >= 32) {
		input_set_poll_interval(input, 50);
		pad->slow = true;
	}
}

static int vita_syscon_buttons_probe(struct platform_device *pdev)
{
	int err, i;
	struct vita_syscon_buttons *pad;
	struct input_dev *idev;
	struct device *dev = &pdev->dev;
	struct vita_syscon *syscon = dev_get_drvdata(dev->parent);

	pad = devm_kzalloc(dev, sizeof(struct vita_syscon_buttons), GFP_KERNEL);
	if (!pad)
		return -ENOMEM;
	platform_set_drvdata(pdev, pad);

	pad->syscon = syscon;
	pad->dev = dev;

	idev = devm_input_allocate_device(dev);
	if (!idev)
		return -ENOMEM;

	pad->input = idev;
	input_set_drvdata(idev, pad);
	idev->name = "Vita Buttons";
	idev->phys = "vita_syscon_buttons";
	idev->dev.parent = pad->dev;
	idev->id.bustype = BUS_SPI;

	input_set_abs_params(idev, ABS_X, 0, 255, STICK_FUZZ, STICK_FLAT);
	input_set_abs_params(idev, ABS_Y, 0, 255, STICK_FUZZ, STICK_FLAT);
	input_set_abs_params(idev, ABS_RX, 0, 255, STICK_FUZZ, STICK_FLAT);
	input_set_abs_params(idev, ABS_RY, 0, 255, STICK_FUZZ, STICK_FLAT);

	for (i = 0; i < ARRAY_SIZE(vita_buttons_map); i++)
		input_set_capability(idev, EV_KEY, vita_buttons_map[i].code);
	input_set_capability(idev, EV_SW, SW_HEADPHONE_INSERT);
	input_set_capability(idev, EV_KEY, KEY_WAKEUP);
	device_init_wakeup(dev, true);

	err = input_setup_polling(idev, vita_syscon_buttons_poll);
	if (err) {
		dev_err(pad->dev, "failed to set up polling: %d\n", err);
		return err;
	}

	input_set_poll_interval(idev, 16);

	err = vita_syscon_buttons_set_analog(syscon, true);
	if (err)
		dev_warn(pad->dev, "failed to enable analog sampling: %d\n", err);

	err = input_register_device(idev);
	if (err) {
		dev_err(pad->dev,
			"failed to register input device: %d\n", err);
		return err;
	}

	return 0;
}

/*
 * What brought the SoC back from a suspend: Ernie's wakeup factor (Syscon 0x0010), whose low
 * seven bits are a reason. ScePower wakes silently for reasons 1, 2, 15, 29 and 30 and turns
 * the screen on for the others (its resume, power.skprx 3.65 FUN_81001120: reason - 1 against
 * 0x30004003). DevKit: Ernie's alarm was reason 1 (susp8a), and so was every power button press
 * (ga36, 0xFF81); a power-on from the CP board is 14. A reason 1 wake is the alarm's only when
 * the SoC went down with an alarm set (rtc-vita's alarm_at_suspend: by this resume the alarm
 * timers' own resume has moved Ernie's to the next one) and the 0x11 counter has reached it.
 * The screen's wakes report KEY_WAKEUP, which Android takes as the power button's.
 */
#define WAKEUP_SILENT	0x30004003u
#define WAKEUP_ALARM	1
#define ALARM_NONE	0xffffffffu

static int vita_syscon_buttons_ticks(struct vita_syscon *syscon, u16 cmd, u32 *ticks)
{
	u8 rx[SYSCON_RX_HEADER_SIZE + 5 + 1];
	int ret;

	ret = syscon->command_read(syscon, cmd, rx, sizeof(rx));
	if (ret < 0)
		return ret;
	*ticks = get_unaligned_le32(&rx[SYSCON_RX_DATA]);
	return 0;
}

static int vita_syscon_buttons_suspend(struct device *dev)
{
	struct vita_syscon_buttons *pad = dev_get_drvdata(dev);

	vita_syscon_buttons_set_analog(pad->syscon, false);
	return 0;
}

static int vita_syscon_buttons_resume(struct device *dev)
{
	struct vita_syscon_buttons *pad = dev_get_drvdata(dev);
	u8 data[SYSCON_RX_HEADER_SIZE + 4];
	unsigned int reason;
	u32 now, alarm;
	int ret;

	vita_syscon_buttons_set_analog(pad->syscon, true);

	memset(data, 0, sizeof(data));
	ret = pad->syscon->command_read(pad->syscon, 0x0010, data, sizeof(data));
	if (ret < 0)
		return ret;
	reason = data[SYSCON_RX_DATA] & 0x7f;
	if (reason == WAKEUP_ALARM) {
		alarm = pad->syscon->alarm_at_suspend;
		ret = vita_syscon_buttons_ticks(pad->syscon, 0x11, &now);
		if (ret < 0)
			return ret;
		if (alarm != ALARM_NONE && now >= alarm)
			return 0;
	} else if (reason && reason - 1 < 30 && (WAKEUP_SILENT & BIT(reason - 1))) {
		return 0;
	}
	pm_wakeup_event(dev, 0);
	input_report_key(pad->input, KEY_WAKEUP, 1);
	input_sync(pad->input);
	input_report_key(pad->input, KEY_WAKEUP, 0);
	input_sync(pad->input);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vita_syscon_buttons_pm,
				vita_syscon_buttons_suspend,
				vita_syscon_buttons_resume);

static const struct of_device_id vita_syscon_buttons_of_match[] = {
	{ .compatible = "vita,syscon-buttons" },
	{ },
};
MODULE_DEVICE_TABLE(of, vita_syscon_buttons_of_match);

static struct platform_driver vita_syscon_buttons_driver = {
	.driver = {
		.name = "vita-syscon-buttons",
		.of_match_table = vita_syscon_buttons_of_match,
		.pm = pm_sleep_ptr(&vita_syscon_buttons_pm),
	},
	.probe = vita_syscon_buttons_probe,
};
module_platform_driver(vita_syscon_buttons_driver);

MODULE_AUTHOR("Sergi Granell");
MODULE_DESCRIPTION("PlayStation Vita buttons driver");
MODULE_LICENSE("GPL");
