// SPDX-License-Identifier: GPL-2.0
/*
 * PlayStation Vita cameras [the Vita hardware notes, docs/display.md]: two OmniVision VGA
 * sensors on I2C, each behind a serial receiver (CSI) and a capture engine (CIF), driven as
 * firmware 3.65's SceCamera and SceLowio drive them:
 *
 * - Power: the camera bus clock at 166 MHz (BaseClk +0x44 = 5), the clock generator's camera
 *   clock and 1.5 ms, one 1 ms pulse of the sensors' shared reset (GPIO0 9) after boot, then
 *   the sensor's power-down line low (GPIO0 10 front, 11 back) and 2 ms; at power-off the bus
 *   back at 41 MHz (1), as SceCamera's last close leaves it.
 * - The CIF writes planar YUV 4:2:2 into three slots in the SRAM at 0x1C000000, which both
 *   ports share, so one camera runs at a time; it is set up and started before the CSI, and
 *   the sensor's scripts run last, ending in stream on.
 * - Each finished slot goes through IFTU2 (vita-iftu2), memory to memory, into the queued
 *   buffer as YUV 4:2:0, as SceCamera converts its 4:2:0 output.
 * - The sensor scripts are SceCamera's entries {register, value, mask}: a mask other than 0xFF
 *   is a read-modify-write, runs of consecutive registers go in one write of up to 60 bytes,
 *   and the camera's flip bits (0x3820 VFLIP and 0x3821 HMIRROR) are inverted on the way. The start
 *   table is what SceCamera wrote for VGA YUV 4:2:2 at 30 fps (traced in the Vita QEMU emulator,
 *   the masks from camera.skprx's frame-rate scripts), its flip registers as camera.skprx's
 *   tables hold them, before the inversion (0x3820 0x00, 0x3821 0x10).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "vita-iftu2.h"

#define CAM_WIDTH		640
#define CAM_HEIGHT		480
#define CAM_FPS			30
#define CAM_SLOTS		3
#define CAM_SLOT_Y		(CAM_WIDTH * CAM_HEIGHT)
#define CAM_SLOT_C		(CAM_WIDTH / 2 * CAM_HEIGHT)
#define CAM_SLOT_SIZE		(CAM_SLOT_Y + 2 * CAM_SLOT_C)
#define CAM_PORTS		2

/* CIF, as SceCsiForDriver_2AFEA1B0 programs it */
#define CIF_STOP		0x00
#define CIF_START		0x04
#define CIF_RUNNING		0x08
#define CIF_MODE		0x0c
#define CIF_14			0x14
#define CIF_18			0x18
#define CIF_FORMAT		0x24
#define CIF_28			0x28
#define CIF_30			0x30
#define CIF_WIDTH		0x34
#define CIF_38			0x38
#define CIF_HEIGHT		0x3c
#define CIF_40			0x40
#define CIF_Y_PITCH		0x50
#define CIF_C_PITCH		0x5c
#define CIF_90			0x90
#define CIF_DONE_SLOT		0xb4
#define CIF_STATUS		0xbc
#define CIF_STATUS_FRAME	BIT(24)
#define CIF_C0			0xc0
#define CIF_MODE_YUV422		0x301101	/* planar 4:2:2: 0x301100 | (0x10 >> 4) */
#define CIF_FORMAT_YUV422	0xff0000	/* 0xff0000 | (0x10 & 0xf) */

/* CSI, as SceCsiForDriver_FC165297 and _4AE39F26 do */
#define CSI_ENABLE		0x00
#define CSI_RUN			0x08
#define CSI_28			0x28
#define CSI_8C			0x8c
#define CSI_CONFIG		0x100
#define CSI_CONFIG_SCECAMERA	0x14


#define MISC_CSI_OFF		0x144	/* 1 holds the CSI and CIF off; reset value 1 */
#define PERV_CSI(p)		(0x70 + (p) * 4)
#define BASECLK_CAMERA_BUS	0x44
#define BASECLK_CAMERA_166MHZ	5
#define BASECLK_CAMERA_41MHZ	1	/* SceCamera's close: kscePowerSetCameraBusClockFrequency(0) */

/* The sensors: 16-bit big-endian register addresses, bursts of up to 60 bytes */
#define OV_STREAM		0x0100
#define OV_SOFT_RESET		0x0103
#define OV_CHIP_ID		0x300a
#define OV_VFLIP		0x3820
#define OV_HMIRROR		0x3821
#define OV_FLIP_BITS		0x06
#define OV_BURST		60
#define OV_CHIP_ID_VALUE	0x7735

struct vita_cam_reg {
	u16 reg;
	u8 val;
	u8 mask;
};

/* SceCamera's start for VGA, YUV 4:2:2, 30 fps: soft resets, the scripts, stream on */
static const struct vita_cam_reg vita_cam_start_vga30[] = {
	{ 0x0103, 0x01, 0xff }, { 0x0100, 0x00, 0xff }, { 0x0103, 0x01, 0xff }, { 0x3037, 0x02, 0xff },
	{ 0x3039, 0x00, 0xff }, { 0x3034, 0x18, 0xff }, { 0x3036, 0x40, 0xff }, { 0x3035, 0x40, 0xf0 },
	{ 0x3662, 0x10, 0xff }, { 0x3106, 0x09, 0xff }, { 0x3020, 0x31, 0xff }, { 0x3663, 0x01, 0xff },
	{ 0x3007, 0x80, 0xff }, { 0x303d, 0x20, 0xff }, { 0x303c, 0x11, 0xff }, { 0x303b, 0x08, 0xff },
	{ 0x303a, 0x00, 0xff }, { 0x3821, 0x10, 0xff }, { 0x3660, 0x90, 0xff }, { 0x3622, 0x00, 0xff },
	{ 0x3820, 0x00, 0xff }, { 0x3600, 0x98, 0xff }, { 0x3601, 0x4c, 0xff }, { 0x3602, 0x0e, 0xff },
	{ 0x3603, 0x24, 0xff }, { 0x3620, 0x53, 0xff }, { 0x3621, 0x10, 0xff }, { 0x3604, 0xc1, 0xff },
	{ 0x3631, 0x2a, 0xff }, { 0x3633, 0x65, 0xff }, { 0x3634, 0x01, 0xff }, { 0x3701, 0x33, 0xff },
	{ 0x3704, 0x28, 0xff }, { 0x370c, 0x30, 0xff }, { 0x370d, 0x03, 0xff }, { 0x3712, 0x05, 0xff },
	{ 0x3613, 0x00, 0xff }, { 0x3707, 0x67, 0xff }, { 0x3823, 0x00, 0xff }, { 0x4500, 0x32, 0xff },
	{ 0x5000, 0xcf, 0xff }, { 0x5484, 0x63, 0xff }, { 0x5485, 0x6e, 0xff }, { 0x5486, 0x78, 0xff },
	{ 0x5487, 0x80, 0xff }, { 0x5488, 0x88, 0xff }, { 0x5489, 0x90, 0xff }, { 0x5800, 0x00, 0xff },
	{ 0x5801, 0x00, 0xff }, { 0x5802, 0x01, 0xff }, { 0x5803, 0x40, 0xff }, { 0x5804, 0x00, 0xff },
	{ 0x5805, 0xf0, 0xff }, { 0x5806, 0x28, 0xff }, { 0x5807, 0x2a, 0xff }, { 0x5808, 0x3a, 0xff },
	{ 0x5308, 0x30, 0xff }, { 0x5306, 0x00, 0xff }, { 0x5180, 0x50, 0xff }, { 0x5184, 0x73, 0xff },
	{ 0x5185, 0x50, 0xff }, { 0x5186, 0x49, 0xff }, { 0x5187, 0xab, 0xff }, { 0x518b, 0x3f, 0xff },
	{ 0x518c, 0x26, 0xff }, { 0x3035, 0x20, 0xf0 }, { 0x3036, 0x44, 0xff }, { 0x3037, 0x12, 0xff },
	{ 0x3020, 0x09, 0xff }, { 0x3016, 0x18, 0xff }, { 0x3827, 0xec, 0xff }, { 0x4601, 0x16, 0xff },
	{ 0x4837, 0x28, 0xff }, { 0x3018, 0x04, 0xff }, { 0x5a24, 0x00, 0xff }, { 0x3a18, 0x00, 0xff },
	{ 0x3a19, 0xfe, 0xff }, { 0x3a1a, 0x06, 0xff }, { 0x3623, 0x03, 0xff }, { 0x3006, 0x12, 0xff },
	{ 0x3c00, 0x80, 0xff }, { 0x3c01, 0x36, 0xff }, { 0x3c04, 0x18, 0xff }, { 0x3c05, 0x70, 0xff },
	{ 0x3c06, 0x00, 0xff }, { 0x3c07, 0x20, 0xff }, { 0x3c08, 0x00, 0xff }, { 0x3c09, 0xc2, 0xff },
	{ 0x3c0a, 0x9c, 0xff }, { 0x3c0b, 0x40, 0xff }, { 0x380c, 0x03, 0xff }, { 0x380d, 0x14, 0xff },
	{ 0x380e, 0x01, 0xff }, { 0x380f, 0xfc, 0xff }, { 0x5091, 0x00, 0xff }, { 0x3810, 0x00, 0xff },
	{ 0x3811, 0x04, 0xff }, { 0x3812, 0x00, 0xff }, { 0x3813, 0x04, 0xff }, { 0x3808, 0x02, 0xff },
	{ 0x3809, 0x80, 0xff }, { 0x380a, 0x01, 0xff }, { 0x380b, 0xe0, 0xff }, { 0x3800, 0x00, 0xff },
	{ 0x3801, 0x04, 0xff }, { 0x3802, 0x00, 0xff }, { 0x3803, 0x00, 0xff }, { 0x3804, 0x02, 0xff },
	{ 0x3805, 0x8b, 0xff }, { 0x3806, 0x01, 0xff }, { 0x3807, 0xe7, 0xff }, { 0x4300, 0x3f, 0xff },
	{ 0x501f, 0x01, 0xff }, { 0x4301, 0x80, 0xff }, { 0x4001, 0x02, 0xff }, { 0x4004, 0x04, 0xff },
	{ 0x4051, 0x00, 0xff }, { 0x4002, 0x45, 0xff }, { 0x3632, 0xc9, 0xff }, { 0x5000, 0xcf, 0xff },
	{ 0x5001, 0xa7, 0xff }, { 0x5780, 0x5f, 0xff }, { 0x3c00, 0x04, 0xff }, { 0x4009, 0x0c, 0xff },
	{ 0x3a18, 0x01, 0xff }, { 0x3a19, 0x00, 0xff }, { 0x3a0c, 0xa4, 0xff }, { 0x3a0f, 0x56, 0xff },
	{ 0x3a10, 0x4e, 0xff }, { 0x3a1b, 0x57, 0xff }, { 0x3a1e, 0x4d, 0xff }, { 0x5025, 0x01, 0xff },
	{ 0x5481, 0x0a, 0xff }, { 0x5482, 0x12, 0xff }, { 0x5483, 0x21, 0xff }, { 0x5484, 0x3d, 0xff },
	{ 0x5485, 0x4b, 0xff }, { 0x5486, 0x58, 0xff }, { 0x5487, 0x65, 0xff }, { 0x5488, 0x70, 0xff },
	{ 0x5489, 0x79, 0xff }, { 0x548a, 0x82, 0xff }, { 0x548b, 0x94, 0xff }, { 0x548c, 0xa3, 0xff },
	{ 0x548d, 0xbf, 0xff }, { 0x548e, 0xd6, 0xff }, { 0x548f, 0xeb, 0xff }, { 0x5490, 0x1c, 0xff },
	{ 0x5800, 0x00, 0xff }, { 0x5801, 0x00, 0xff }, { 0x5802, 0x01, 0xff }, { 0x5803, 0x48, 0xff },
	{ 0x5804, 0x00, 0xff }, { 0x5805, 0xf4, 0xff }, { 0x5806, 0x1c, 0xff }, { 0x5807, 0x21, 0xff },
	{ 0x5808, 0x2e, 0xff }, { 0x5809, 0x03, 0xff }, { 0x580a, 0x0c, 0xff }, { 0x580b, 0x30, 0xff },
	{ 0x5381, 0x22, 0xff }, { 0x5382, 0x3a, 0xff }, { 0x5383, 0x24, 0xff }, { 0x5384, 0x06, 0xff },
	{ 0x5385, 0x7a, 0xff }, { 0x5386, 0x80, 0xff }, { 0x5387, 0x6c, 0xff }, { 0x5388, 0x59, 0xff },
	{ 0x5389, 0x13, 0xff }, { 0x538b, 0x98, 0xff }, { 0x538a, 0x01, 0xff }, { 0x5308, 0x00, 0xff },
	{ 0x5300, 0x18, 0xff }, { 0x5301, 0x20, 0xff }, { 0x5302, 0x38, 0xff }, { 0x5303, 0x18, 0xff },
	{ 0x5304, 0x18, 0xff }, { 0x5305, 0x20, 0xff }, { 0x5306, 0x0a, 0xff }, { 0x5307, 0x20, 0xff },
	{ 0x5580, 0x02, 0xff }, { 0x5589, 0x18, 0xff }, { 0x558a, 0x00, 0xff }, { 0x558b, 0x80, 0xff },
	{ 0x5583, 0x3f, 0xff }, { 0x5584, 0x20, 0xff }, { 0x5180, 0x54, 0xff }, { 0x5182, 0x41, 0xff },
	{ 0x5183, 0x31, 0xff }, { 0x5184, 0x80, 0xff }, { 0x5185, 0x57, 0xff }, { 0x5186, 0xab, 0xff },
	{ 0x5187, 0x8d, 0xff }, { 0x5188, 0x11, 0xff }, { 0x5189, 0x1c, 0xff }, { 0x518a, 0x0e, 0xff },
	{ 0x518b, 0x43, 0xff }, { 0x518c, 0x2e, 0xff }, { 0x518d, 0xf0, 0xff }, { 0x518e, 0x04, 0xff },
	{ 0x519b, 0x02, 0xff }, { 0x518f, 0x52, 0xff }, { 0x5190, 0x00, 0xff }, { 0x5191, 0xff, 0xff },
	{ 0x5192, 0x00, 0xff }, { 0x5193, 0xff, 0xff }, { 0x5194, 0x00, 0xff }, { 0x3a08, 0x01, 0x03 },
	{ 0x3a09, 0x30, 0xff }, { 0x3a0e, 0x01, 0x3f }, { 0x3a0a, 0x00, 0x03 }, { 0x3a0b, 0xfe, 0xff },
	{ 0x3a0d, 0x02, 0x3f }, { 0x3a05, 0x24, 0xff }, { 0x4800, 0x24, 0xff }, { 0x0100, 0x00, 0xff },
	{ 0x3663, 0x01, 0xff }, { 0x3037, 0x12, 0xff }, { 0x3020, 0x09, 0xff }, { 0x3034, 0x18, 0xff },
	{ 0x3036, 0x44, 0xff }, { 0x4300, 0x3f, 0xff }, { 0x501f, 0x01, 0xff }, { 0x4301, 0x80, 0xff },
	{ 0x5000, 0xcf, 0xff }, { 0x3800, 0x00, 0xff }, { 0x3801, 0x04, 0xff }, { 0x3802, 0x00, 0xff },
	{ 0x3803, 0x00, 0xff }, { 0x3804, 0x02, 0xff }, { 0x3805, 0x8b, 0xff }, { 0x3806, 0x01, 0xff },
	{ 0x3807, 0xe7, 0xff }, { 0x3808, 0x02, 0xff }, { 0x3809, 0x80, 0xff }, { 0x380a, 0x01, 0xff },
	{ 0x380b, 0xe0, 0xff }, { 0x3810, 0x00, 0xff }, { 0x3811, 0x04, 0xff }, { 0x3812, 0x00, 0xff },
	{ 0x3813, 0x04, 0xff }, { 0x380c, 0x03, 0xff }, { 0x380d, 0x14, 0xff }, { 0x380e, 0x01, 0xff },
	{ 0x380f, 0xfc, 0xff }, { 0x3814, 0x11, 0xff }, { 0x3815, 0x11, 0xff }, { 0x3820, 0x00, 0xff },
	{ 0x3821, 0x10, 0xff }, { 0x3622, 0x00, 0xff }, { 0x3660, 0x90, 0xff }, { 0x4001, 0x02, 0xff },
	{ 0x4004, 0x04, 0xff }, { 0x4608, 0x00, 0xff }, { 0x4609, 0x80, 0xff }, { 0x0100, 0x00, 0xff },
	{ 0x380c, 0x03, 0xff }, { 0x380d, 0x14, 0xff }, { 0x380e, 0x01, 0xff }, { 0x380f, 0xfc, 0xff },
	{ 0x3035, 0x40, 0xf0 }, { 0x3a08, 0x00, 0x03 }, { 0x3a09, 0x98, 0xff }, { 0x3a0a, 0x00, 0x03 },
	{ 0x3a0b, 0x7e, 0xff }, { 0x3a0d, 0x04, 0x3f }, { 0x3a0e, 0x03, 0x3f }, { 0x4837, 0x52, 0xff },
	{ 0x3632, 0x29, 0xff }, { 0x0100, 0x00, 0xff }, { 0x5381, 0x22, 0xff }, { 0x5382, 0x3a, 0xff },
	{ 0x5383, 0x24, 0xff }, { 0x5384, 0x06, 0xff }, { 0x5385, 0x7a, 0xff }, { 0x5386, 0x80, 0xff },
	{ 0x5387, 0x6c, 0xff }, { 0x5388, 0x59, 0xff }, { 0x5389, 0x13, 0xff }, { 0x538b, 0x98, 0xff },
	{ 0x538a, 0x01, 0xff }, { 0x4303, 0xff, 0xff }, { 0x4305, 0x00, 0xff }, { 0x4307, 0xff, 0xff },
	{ 0x4309, 0x00, 0xff }, { 0x430b, 0xff, 0xff }, { 0x430d, 0x00, 0xff }, { 0x5580, 0x02, 0xff },
	{ 0x5587, 0x00, 0xff }, { 0x0100, 0x01, 0xff },
};

struct vita_cam_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct vita_camera;

struct vita_cam_port {
	struct vita_camera *cam;
	unsigned int index;		/* CSI/CIF port */
	unsigned int camera;		/* SceCamera's number: 0 front, 1 back */
	void __iomem *cif, *csi;
	struct i2c_client *sensor;
	struct gpio_desc *powerdown;
	int irq;			/* the CIF's, enabled only while the port is powered */
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex lock;		/* the queue and the video device */
	struct list_head buffers;	/* queued, waiting for a frame; under cam->lock */
	unsigned int sequence;
};

struct vita_camera {
	struct device *dev;
	struct v4l2_device v4l2;
	struct vita_iftu2 *iftu2;
	void __iomem *misc, *reset, *gate, *baseclk;
	phys_addr_t sram;
	struct clk *clk;
	struct gpio_desc *reset_gpio;
	bool sensors_reset;
	struct vita_cam_port ports[CAM_PORTS];
	spinlock_t lock;
	struct vita_cam_port *streaming;	/* the one port running; under cam->lock */
	struct vita_cam_buffer *converting;	/* IFTU2's job; under cam->lock */
	wait_queue_head_t converted;
	struct mutex power_lock;		/* streaming's start and stop */
};

static struct vita_cam_buffer *to_vita_cam_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct vita_cam_buffer, vb);
}

static int vita_cam_sensor_send(struct vita_cam_port *port, u16 reg, const u8 *data,
				unsigned int len)
{
	u8 buf[2 + OV_BURST];
	int ret;

	if (WARN_ON(len > OV_BURST))
		return -EINVAL;
	buf[0] = reg >> 8;
	buf[1] = reg;
	memcpy(buf + 2, data, len);
	ret = i2c_master_send(port->sensor, buf, len + 2);
	return ret < 0 ? ret : 0;
}

static int vita_cam_sensor_read(struct vita_cam_port *port, u16 reg, u8 *val)
{
	u8 addr[2] = { reg >> 8, reg };
	struct i2c_msg msgs[2] = {
		{ .addr = port->sensor->addr, .len = 2, .buf = addr },
		{ .addr = port->sensor->addr, .flags = I2C_M_RD, .len = 1, .buf = val },
	};
	int ret = i2c_transfer(port->sensor->adapter, msgs, 2);

	return ret == 2 ? 0 : ret < 0 ? ret : -EIO;
}

/* SceCamera's script player (camera.skprx 0x81008988) */
static int vita_cam_sensor_script(struct vita_cam_port *port, const struct vita_cam_reg *regs,
				  unsigned int count)
{
	u8 burst[OV_BURST];
	unsigned int i, n = 0;
	u16 start = 0;
	int ret;

	for (i = 0; i < count; i++) {
		const struct vita_cam_reg *r = &regs[i];
		u8 val = r->val;

		if (r->mask != 0xff) {
			ret = vita_cam_sensor_read(port, r->reg, &val);
			if (ret)
				return ret;
			val = (val & ~r->mask) | (r->val & r->mask);
		}
		if (r->reg == OV_VFLIP || r->reg == OV_HMIRROR)
			val ^= OV_FLIP_BITS;
		if (!n)
			start = r->reg;
		burst[n++] = val;
		if (i + 1 < count && regs[i + 1].reg == r->reg + 1 && n < OV_BURST)
			continue;
		ret = vita_cam_sensor_send(port, start, burst, n);
		if (ret)
			return ret;
		n = 0;
		/* SceCamera waits 5 ms after the reset */
		if (r->reg == OV_SOFT_RESET && (val & 1))
			usleep_range(5000, 6000);
	}
	return 0;
}

static void vita_cam_perv_set(void __iomem *reg, u32 bits, bool on)
{
	u32 v = readl(reg);

	writel(on ? v | bits : v & ~bits, reg);
	readl(reg);
}

static int vita_cam_power_on(struct vita_cam_port *port)
{
	struct vita_camera *cam = port->cam;
	int ret;

	writel(BASECLK_CAMERA_166MHZ, cam->baseclk + BASECLK_CAMERA_BUS);
	ret = clk_prepare_enable(cam->clk);
	if (ret)
		return ret;
	usleep_range(1500, 2000);
	if (!cam->sensors_reset) {
		gpiod_set_value_cansleep(cam->reset_gpio, 1);
		usleep_range(1000, 1500);
		gpiod_set_value_cansleep(cam->reset_gpio, 0);
		cam->sensors_reset = true;
	}
	gpiod_set_value_cansleep(port->powerdown, 0);
	usleep_range(2000, 2500);
	return 0;
}

/* one port is powered at a time (streaming is exclusive, the probe checks them in turn) */
static void vita_cam_power_off(struct vita_cam_port *port)
{
	gpiod_set_value_cansleep(port->powerdown, 1);
	clk_disable_unprepare(port->cam->clk);
	writel(BASECLK_CAMERA_41MHZ, port->cam->baseclk + BASECLK_CAMERA_BUS);
}

/* SceCsiForDriver_2AFEA1B0: three SRAM slots of planar YUV 4:2:2, then start */
static void vita_cam_cif_start(struct vita_cam_port *port)
{
	static const u16 slot_regs[CAM_SLOTS][3] = {
		{ 0x4c, 0x54, 0x58 }, { 0x78, 0x7c, 0x80 }, { 0x84, 0x88, 0x8c },
	};
	struct vita_camera *cam = port->cam;
	void __iomem *cif = port->cif;
	unsigned int s;

	vita_cam_perv_set(cam->gate + PERV_CSI(port->index), 1, true);
	vita_cam_perv_set(cam->reset + PERV_CSI(port->index), 1, false);
	writel(CIF_MODE_YUV422, cif + CIF_MODE);
	writel(CIF_FORMAT_YUV422, cif + CIF_FORMAT);
	writel(0, cif + CIF_14);
	writel(2, cif + CIF_28);
	for (s = 0; s < CAM_SLOTS; s++) {
		u32 y = cam->sram + s * CAM_SLOT_SIZE;

		writel(y, cif + slot_regs[s][0]);
		writel(y + CAM_SLOT_Y, cif + slot_regs[s][1]);
		writel(y + CAM_SLOT_Y + CAM_SLOT_C, cif + slot_regs[s][2]);
	}
	writel(CAM_WIDTH, cif + CIF_Y_PITCH);
	writel(CAM_WIDTH / 2, cif + CIF_C_PITCH);
	writel(CAM_WIDTH, cif + CIF_WIDTH);
	writel(0, cif + CIF_38);
	writel(CAM_HEIGHT, cif + CIF_HEIGHT);
	writel(0, cif + CIF_40);
	writel(0, cif + CIF_30);
	writel(0, cif + CIF_90);
	writel(0x100000, cif + CIF_C0);
	writel(1, cif + CIF_18);
	writel(1, cif + CIF_START);
}

/* SceCsiForDriver_A1D1805D: the frame in flight ends, then the engine stops */
static void vita_cam_cif_stop(struct vita_cam_port *port)
{
	void __iomem *cif = port->cif;
	u32 v;

	writel(1, cif + CIF_STOP);
	if (readl_poll_timeout(cif + CIF_RUNNING, v, !(v & 1), 1000, 300000))
		dev_warn(port->cam->dev, "CIF%u still running\n", port->index);
}

static void vita_cam_csi_start(struct vita_cam_port *port)
{
	writel(0, port->csi + CSI_8C);
	writel(0x1000, port->csi + CSI_28);
	writel(CSI_CONFIG_SCECAMERA, port->csi + CSI_CONFIG);
	writel(1, port->csi + CSI_ENABLE);
	writel(1, port->csi + CSI_RUN);
}

static void vita_cam_csi_stop(struct vita_cam_port *port)
{
	writel(0, port->csi + CSI_RUN);
	writel(0, port->csi + CSI_ENABLE);
	vita_cam_perv_set(port->cam->gate + PERV_CSI(port->index), 1, false);
}

static void vita_cam_converted(void *ctx)
{
	struct vita_camera *cam = ctx;
	struct vita_cam_buffer *buf;

	spin_lock(&cam->lock);
	buf = cam->converting;
	spin_unlock(&cam->lock);
	if (buf)
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
	spin_lock(&cam->lock);
	cam->converting = NULL;
	spin_unlock(&cam->lock);
	wake_up(&cam->converted);
}

/* ksceIftuCsc as SceCamera calls it for 4:2:0, 1:1; a busy IFTU2 drops the frame. Under cam->lock. */
static int vita_cam_convert(struct vita_camera *cam, unsigned int slot, dma_addr_t dst)
{
	u32 src = cam->sram + slot * CAM_SLOT_SIZE;
	const struct vita_iftu2_job job = {
		.src_format = VITA_IFTU2_FMT_YCBCR422,
		.width = CAM_WIDTH,
		.height = CAM_HEIGHT,
		.src = { src, src + CAM_SLOT_Y, src + CAM_SLOT_Y + CAM_SLOT_C },
		.dst_format = VITA_IFTU2_FMT_YCBCR420,
		.dst = { dst, dst + CAM_SLOT_Y, dst + CAM_SLOT_Y + CAM_SLOT_Y / 4 },
	};

	return vita_iftu2_start(cam->iftu2, &job, vita_cam_converted, cam);
}

static irqreturn_t vita_cam_cif_irq(int irq, void *data)
{
	struct vita_cam_port *port = data;
	struct vita_camera *cam = port->cam;
	struct vita_cam_buffer *buf;
	u32 status = readl(port->cif + CIF_STATUS);
	unsigned int slot;

	writel(status, port->cif + CIF_STATUS);
	if (!(status & CIF_STATUS_FRAME))
		return IRQ_NONE;
	slot = readl(port->cif + CIF_DONE_SLOT);

	spin_lock(&cam->lock);
	buf = list_first_entry_or_null(&port->buffers, struct vita_cam_buffer, list);
	if (cam->streaming == port && !cam->converting && buf && slot >= 1 && slot <= CAM_SLOTS &&
	    !vita_cam_convert(cam, slot - 1, vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0))) {
		list_del(&buf->list);
		buf->vb.vb2_buf.timestamp = ktime_get_ns();
		buf->vb.sequence = port->sequence;
		cam->converting = buf;
	}
	port->sequence++;
	spin_unlock(&cam->lock);
	return IRQ_HANDLED;
}

static int vita_cam_queue_setup(struct vb2_queue *q, unsigned int *nbuffers,
				unsigned int *nplanes, unsigned int sizes[],
				struct device *alloc_devs[])
{
	unsigned int size = CAM_SLOT_Y * 3 / 2;

	if (*nplanes)
		return *nplanes != 1 || sizes[0] < size ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int vita_cam_buf_prepare(struct vb2_buffer *vb)
{
	unsigned int size = CAM_SLOT_Y * 3 / 2;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, size);
	return 0;
}

static void vita_cam_buf_queue(struct vb2_buffer *vb)
{
	struct vita_cam_port *port = vb2_get_drv_priv(vb->vb2_queue);
	struct vita_cam_buffer *buf = to_vita_cam_buffer(vb);
	unsigned long flags;

	spin_lock_irqsave(&port->cam->lock, flags);
	list_add_tail(&buf->list, &port->buffers);
	spin_unlock_irqrestore(&port->cam->lock, flags);
}

static void vita_cam_return_buffers(struct vita_cam_port *port, enum vb2_buffer_state state)
{
	struct vita_cam_buffer *buf, *next;
	unsigned long flags;
	LIST_HEAD(list);

	spin_lock_irqsave(&port->cam->lock, flags);
	list_splice_init(&port->buffers, &list);
	spin_unlock_irqrestore(&port->cam->lock, flags);
	list_for_each_entry_safe(buf, next, &list, list)
		vb2_buffer_done(&buf->vb.vb2_buf, state);
}

static int vita_cam_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vita_cam_port *port = vb2_get_drv_priv(q);
	struct vita_camera *cam = port->cam;
	unsigned long flags;
	int ret;

	mutex_lock(&cam->power_lock);
	spin_lock_irqsave(&cam->lock, flags);
	ret = cam->streaming ? -EBUSY : 0;
	if (!ret) {
		cam->streaming = port;
		port->sequence = 0;
	}
	spin_unlock_irqrestore(&cam->lock, flags);
	if (ret)
		goto err_return;

	ret = vita_cam_power_on(port);
	if (ret)
		goto err_idle;
	enable_irq(port->irq);
	vita_cam_cif_start(port);
	vita_cam_csi_start(port);
	ret = vita_cam_sensor_script(port, vita_cam_start_vga30, ARRAY_SIZE(vita_cam_start_vga30));
	if (ret) {
		dev_err(cam->dev, "%s camera: the sensor's start failed (%d)\n",
			port->vdev.name, ret);
		vita_cam_cif_stop(port);
		vita_cam_csi_stop(port);
		disable_irq(port->irq);
		vita_cam_power_off(port);
		goto err_idle;
	}
	mutex_unlock(&cam->power_lock);
	return 0;

err_idle:
	spin_lock_irqsave(&cam->lock, flags);
	cam->streaming = NULL;
	spin_unlock_irqrestore(&cam->lock, flags);
err_return:
	mutex_unlock(&cam->power_lock);
	vita_cam_return_buffers(port, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void vita_cam_stop_streaming(struct vb2_queue *q)
{
	struct vita_cam_port *port = vb2_get_drv_priv(q);
	struct vita_camera *cam = port->cam;
	unsigned long flags;
	u8 off = 0;

	mutex_lock(&cam->power_lock);
	vita_cam_sensor_send(port, OV_STREAM, &off, 1);
	vita_cam_cif_stop(port);
	vita_cam_csi_stop(port);
	spin_lock_irqsave(&cam->lock, flags);
	cam->streaming = NULL;
	spin_unlock_irqrestore(&cam->lock, flags);
	/* IFTU2 takes well under a frame; its interrupt returns the buffer */
	if (!wait_event_timeout(cam->converted, !READ_ONCE(cam->converting),
				msecs_to_jiffies(100))) {
		struct vita_cam_buffer *orphan;

		dev_warn(cam->dev, "IFTU2 did not finish\n");
		vita_iftu2_abort(cam->iftu2);
		spin_lock_irqsave(&cam->lock, flags);
		orphan = cam->converting;
		cam->converting = NULL;
		spin_unlock_irqrestore(&cam->lock, flags);
		if (orphan)
			vb2_buffer_done(&orphan->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
	disable_irq(port->irq);
	vita_cam_power_off(port);
	mutex_unlock(&cam->power_lock);
	vita_cam_return_buffers(port, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops vita_cam_vb2_ops = {
	.queue_setup = vita_cam_queue_setup,
	.buf_prepare = vita_cam_buf_prepare,
	.buf_queue = vita_cam_buf_queue,
	.start_streaming = vita_cam_start_streaming,
	.stop_streaming = vita_cam_stop_streaming,
};

static void vita_cam_fill_format(struct v4l2_pix_format *pix)
{
	pix->width = CAM_WIDTH;
	pix->height = CAM_HEIGHT;
	pix->pixelformat = V4L2_PIX_FMT_YUV420;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = CAM_WIDTH;
	pix->sizeimage = CAM_SLOT_Y * 3 / 2;
	pix->colorspace = V4L2_COLORSPACE_SRGB;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_SRGB;
}

static int vita_cam_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct vita_cam_port *port = video_drvdata(file);

	strscpy(cap->driver, "vita-camera", sizeof(cap->driver));
	strscpy(cap->card, port->vdev.name, sizeof(cap->card));
	return 0;
}

static int vita_cam_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_YUV420;
	return 0;
}

static int vita_cam_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	vita_cam_fill_format(&f->fmt.pix);
	return 0;
}

static int vita_cam_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vita_cam_port *port = video_drvdata(file);

	if (vb2_is_busy(&port->queue))
		return -EBUSY;
	vita_cam_fill_format(&f->fmt.pix);
	return 0;
}

static int vita_cam_enum_framesizes(struct file *file, void *priv,
				    struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || fsize->pixel_format != V4L2_PIX_FMT_YUV420)
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fsize->discrete.width = CAM_WIDTH;
	fsize->discrete.height = CAM_HEIGHT;
	return 0;
}

static int vita_cam_enum_frameintervals(struct file *file, void *priv,
					struct v4l2_frmivalenum *fival)
{
	if (fival->index || fival->pixel_format != V4L2_PIX_FMT_YUV420 ||
	    fival->width != CAM_WIDTH || fival->height != CAM_HEIGHT)
		return -EINVAL;
	fival->type = V4L2_FRMIVAL_TYPE_DISCRETE;
	fival->discrete.numerator = 1;
	fival->discrete.denominator = CAM_FPS;
	return 0;
}

static int vita_cam_parm(struct file *file, void *priv, struct v4l2_streamparm *a)
{
	if (a->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	a->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	a->parm.capture.timeperframe.numerator = 1;
	a->parm.capture.timeperframe.denominator = CAM_FPS;
	a->parm.capture.readbuffers = 0;
	return 0;
}

static int vita_cam_enum_input(struct file *file, void *priv, struct v4l2_input *inp)
{
	struct vita_cam_port *port = video_drvdata(file);

	if (inp->index)
		return -EINVAL;
	inp->type = V4L2_INPUT_TYPE_CAMERA;
	strscpy(inp->name, port->vdev.name, sizeof(inp->name));
	return 0;
}

static int vita_cam_g_input(struct file *file, void *priv, unsigned int *i)
{
	*i = 0;
	return 0;
}

static int vita_cam_s_input(struct file *file, void *priv, unsigned int i)
{
	return i ? -EINVAL : 0;
}

static const struct v4l2_ioctl_ops vita_cam_ioctl_ops = {
	.vidioc_querycap = vita_cam_querycap,
	.vidioc_enum_fmt_vid_cap = vita_cam_enum_fmt,
	.vidioc_g_fmt_vid_cap = vita_cam_fmt,
	.vidioc_try_fmt_vid_cap = vita_cam_fmt,
	.vidioc_s_fmt_vid_cap = vita_cam_s_fmt,
	.vidioc_enum_framesizes = vita_cam_enum_framesizes,
	.vidioc_enum_frameintervals = vita_cam_enum_frameintervals,
	.vidioc_g_parm = vita_cam_parm,
	.vidioc_s_parm = vita_cam_parm,
	.vidioc_enum_input = vita_cam_enum_input,
	.vidioc_g_input = vita_cam_g_input,
	.vidioc_s_input = vita_cam_s_input,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations vita_cam_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
	.poll = vb2_fop_poll,
};

/* The chip ID, read once the sensor is powered as for a start */
static int vita_cam_sensor_check(struct vita_cam_port *port)
{
	u8 hi = 0, lo = 0;
	int ret;

	ret = vita_cam_power_on(port);
	if (ret)
		return ret;
	ret = vita_cam_sensor_read(port, OV_CHIP_ID, &hi);
	if (!ret)
		ret = vita_cam_sensor_read(port, OV_CHIP_ID + 1, &lo);
	vita_cam_power_off(port);
	if (ret)
		return ret;
	if ((hi << 8 | lo) != OV_CHIP_ID_VALUE)
		return -ENODEV;
	return 0;
}

static void vita_cam_put_sensor(void *data)
{
	put_device(data);
}

static int vita_cam_port_probe(struct vita_camera *cam, struct device_node *np)
{
	struct platform_device *pdev = to_platform_device(cam->dev);
	struct device_node *sensor_np;
	struct vita_cam_port *port;
	char name[8];
	u32 index, camera;
	int irq, ret;

	ret = of_property_read_u32(np, "reg", &index);
	if (ret || index >= CAM_PORTS)
		return dev_err_probe(cam->dev, -EINVAL, "%pOF: a port needs reg 0 or 1\n", np);
	ret = of_property_read_u32(np, "sony,camera", &camera);
	if (ret || camera > 1)
		return dev_err_probe(cam->dev, -EINVAL, "%pOF: sony,camera is 0 or 1\n", np);
	port = &cam->ports[index];
	port->cam = cam;
	port->index = index;
	port->camera = camera;
	INIT_LIST_HEAD(&port->buffers);
	mutex_init(&port->lock);

	snprintf(name, sizeof(name), "cif%u", index);
	port->cif = devm_platform_ioremap_resource_byname(pdev, name);
	if (IS_ERR(port->cif))
		return PTR_ERR(port->cif);
	snprintf(name, sizeof(name), "csi%u", index);
	port->csi = devm_platform_ioremap_resource_byname(pdev, name);
	if (IS_ERR(port->csi))
		return PTR_ERR(port->csi);
	snprintf(name, sizeof(name), "cif%u", index);
	irq = platform_get_irq_byname(pdev, name);
	if (irq < 0)
		return irq;
	/*
	 * Enabled only while the port is powered: the CIF's registers fault (an imprecise
	 * external abort) once vita_cam_power_off has gated the camera clock, and an interrupt
	 * the CIF raised as it stopped could still reach the handler then.
	 */
	ret = devm_request_irq(cam->dev, irq, vita_cam_cif_irq, IRQF_NO_AUTOEN,
			       dev_name(cam->dev), port);
	if (ret)
		return ret;
	port->irq = irq;

	port->powerdown = devm_fwnode_gpiod_get(cam->dev, of_fwnode_handle(np), "powerdown",
						GPIOD_OUT_HIGH, camera ? "camera back" : "camera front");
	if (IS_ERR(port->powerdown))
		return dev_err_probe(cam->dev, PTR_ERR(port->powerdown), "%pOF: powerdown\n", np);
	sensor_np = of_parse_phandle(np, "sony,sensor", 0);
	if (!sensor_np)
		return dev_err_probe(cam->dev, -EINVAL, "%pOF: no sony,sensor\n", np);
	port->sensor = of_find_i2c_device_by_node(sensor_np);
	of_node_put(sensor_np);
	if (!port->sensor)
		return -EPROBE_DEFER;
	ret = devm_add_action_or_reset(cam->dev, vita_cam_put_sensor, &port->sensor->dev);
	if (ret)
		return ret;
	ret = vita_cam_sensor_check(port);
	if (ret)
		return dev_err_probe(cam->dev, ret, "%s camera: no sensor\n",
				     camera ? "back" : "front");

	port->queue.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	port->queue.io_modes = VB2_MMAP | VB2_DMABUF;
	port->queue.drv_priv = port;
	port->queue.buf_struct_size = sizeof(struct vita_cam_buffer);
	port->queue.ops = &vita_cam_vb2_ops;
	port->queue.mem_ops = &vb2_dma_contig_memops;
	port->queue.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	/* cached buffers on request (V4L2_MEMORY_FLAG_NON_COHERENT), for CPU readers */
	port->queue.allow_cache_hints = 1;
	port->queue.min_queued_buffers = 1;
	port->queue.lock = &port->lock;
	port->queue.dev = cam->dev;
	ret = vb2_queue_init(&port->queue);
	if (ret)
		return ret;

	strscpy(port->vdev.name, camera ? "vita-camera-back" : "vita-camera-front",
		sizeof(port->vdev.name));
	port->vdev.fops = &vita_cam_fops;
	port->vdev.ioctl_ops = &vita_cam_ioctl_ops;
	port->vdev.v4l2_dev = &cam->v4l2;
	port->vdev.queue = &port->queue;
	port->vdev.lock = &port->lock;
	port->vdev.release = video_device_release_empty;
	port->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(&port->vdev, port);
	ret = video_register_device(&port->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		return ret;
	dev_info(cam->dev, "%s camera on port %u: %s\n", camera ? "back" : "front", index,
		 video_device_node_name(&port->vdev));
	return 0;
}

static void __iomem *vita_cam_map_shared(struct platform_device *pdev, const char *name)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!res)
		return IOMEM_ERR_PTR(-EINVAL);
	return devm_ioremap(&pdev->dev, res->start, resource_size(res)) ?:
	       IOMEM_ERR_PTR(-ENOMEM);
}

static void vita_cam_remove(struct platform_device *pdev)
{
	struct vita_camera *cam = platform_get_drvdata(pdev);
	unsigned int i;

	for (i = 0; i < CAM_PORTS; i++)
		if (video_is_registered(&cam->ports[i].vdev))
			vb2_video_unregister_device(&cam->ports[i].vdev);
	v4l2_device_unregister(&cam->v4l2);
}

static int vita_cam_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vita_camera *cam;
	struct resource *res;
	int ret;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	cam->dev = dev;
	spin_lock_init(&cam->lock);
	init_waitqueue_head(&cam->converted);
	mutex_init(&cam->power_lock);
	platform_set_drvdata(pdev, cam);

	cam->iftu2 = devm_vita_iftu2_get(dev);
	if (IS_ERR(cam->iftu2))
		return PTR_ERR(cam->iftu2);
	cam->reset = vita_cam_map_shared(pdev, "reset");
	if (IS_ERR(cam->reset))
		return PTR_ERR(cam->reset);
	cam->gate = vita_cam_map_shared(pdev, "gate");
	if (IS_ERR(cam->gate))
		return PTR_ERR(cam->gate);
	cam->baseclk = vita_cam_map_shared(pdev, "baseclk");
	if (IS_ERR(cam->baseclk))
		return PTR_ERR(cam->baseclk);
	cam->misc = vita_cam_map_shared(pdev, "misc");
	if (IS_ERR(cam->misc))
		return PTR_ERR(cam->misc);
	/* 1 after a cold reset: SceLowio clears it on resume and nothing in 3.65 sets it */
	writel(0, cam->misc + MISC_CSI_OFF);
	/* Only the CIF and IFTU2 reach the SRAM: it is not mapped */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram");
	if (!res || resource_size(res) < CAM_SLOTS * CAM_SLOT_SIZE)
		return dev_err_probe(dev, -EINVAL, "the SRAM needs %u bytes\n",
				     CAM_SLOTS * CAM_SLOT_SIZE);
	cam->sram = res->start;

	cam->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(cam->clk))
		return dev_err_probe(dev, PTR_ERR(cam->clk), "camera clock\n");
	cam->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(cam->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(cam->reset_gpio), "sensor reset\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = v4l2_device_register(dev, &cam->v4l2);
	if (ret)
		return ret;
	for_each_available_child_of_node_scoped(dev->of_node, np) {
		ret = vita_cam_port_probe(cam, np);
		if (ret) {
			vita_cam_remove(pdev);
			return ret;
		}
	}
	return 0;
}

static const struct of_device_id vita_cam_of_match[] = {
	{ .compatible = "sony,vita-camera" },
	{ }
};
MODULE_DEVICE_TABLE(of, vita_cam_of_match);

static struct platform_driver vita_cam_driver = {
	.probe = vita_cam_probe,
	.remove = vita_cam_remove,
	.driver = {
		.name = "vita-camera",
		.of_match_table = vita_cam_of_match,
	},
};
module_platform_driver(vita_cam_driver);

MODULE_DESCRIPTION("PlayStation Vita cameras (CSI and CIF)");
MODULE_LICENSE("GPL");
