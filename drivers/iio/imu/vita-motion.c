// SPDX-License-Identifier: GPL-2.0
/*
 * PlayStation Vita motion sensors through Barkley, the STM32F100 on SceSpi1 that
 * samples the accelerometer and the gyroscope [WIKI Barkley]. This follows Sony's
 * motion.skprx (3.65; the DevKit's is the same file):
 *
 * - Power (FUN_81001108): Syscon 0x887 on, GPIO 27 high (the MCU's application, not
 *   its loader), GPIO 28 an input, SceSpi1 out of reset and configured, Pervasive
 *   Misc 0x188 bit 0 clear (ScePervasiveForDriver_132E514A), then Syscon 0x88F's
 *   reset of device 2: held, 2 ms, released, 80 ms.
 * - Frames (FUN_81001e7c, FUN_81002188): 59 bytes each way. A length L, subpackets
 *   (type, their length including those two bytes, data), a zero, and the 8-bit sum
 *   of the L - 1 bytes before it. The MCU answers a request in a later transfer; an
 *   empty frame (03 00 03) fetches the answer. Each transfer is followed by 2 ms.
 * - Start (FUN_81005624): 0c (device information, answered by a 07: FUN_8100142c,
 *   FUN_81000c94), 04 <block> 0 then 04 <block> 1 until the block is in
 *   (calibration blocks 0 and 1), 06 <mode>, 0f 01. Sony's 85 is for later boards:
 *   the Barkley's firmware takes packet IDs below 0x10 and answers others with
 *   status 0x451 ("Invalid Packet ID", motionC-01 0x08004b40).
 * - Sampling: 02 every 8 ms while a process samples (SceMotionDev's thread; it
 *   registers no interrupt). Here 02 goes out at the fastest rate an enabled
 *   buffer asked for (sampling_frequency, from 8 ms to 1 s), and each sensor
 *   pushes only the samples its rate is due for: Android's orientation
 *   listener wants the accelerometer at about 15 Hz, not the MCU's 2 ms slots.
 *   The answer (FUN_810027e4) holds a format, a rate (its low nibble the
 *   milliseconds between samples), the first slot's sample number
 *   (Sony's time stamp is that times the rate's milliseconds), four flag bits
 *   per slot for up to six slots, then each slot's fields: bit 0 four bytes, bit 1
 *   the gyroscope (six bytes; twelve in format 0), bit 2 the accelerometer, bit 3
 *   six bytes. Sony's library takes the gyroscope from bit 1 and the accelerometer
 *   from bit 2 (driver_us.suprx 0x8100a52c, 0x8100a478).
 *
 * Every slot holds a gyroscope sample (500 Hz on the DevKit), every fifth the
 * accelerometer's too (100 Hz): each has an IIO device of its own, vita-motion-gyro
 * and vita-motion-accel, with its raw counts. Calibration block 0 (accelerometer
 * and gyroscope references) goes to user space through sysfs, which converts them
 * as Sony's library does. Device IDs from 0x2000 (later boards) do not speak this
 * protocol.
 */

#include <linux/bitfield.h>
#include <linux/bitrev.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/regulator/consumer.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/freezer.h>
#include <linux/kthread.h>
#include <linux/mfd/vita-syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/sched.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#define SPI_RXFIFO		0x00
#define SPI_TXFIFO		0x04
#define SPI_CTL			0x08
#define SPI_CLKDIV		0x0c
#define SPI_START		0x10
#define SPI_UNK14		0x14
#define SPI_FLUSH		0x18
#define SPI_UNK20		0x20
#define SPI_UNK24		0x24
#define SPI_RXCOUNT		0x28
#define SPI_TXCOUNT		0x2c

#define PERV_GATE_SPI1		0x108
#define PERV_MISC_MOTION	0x188

#define SYSCON_CMD_DEVICE_RESET	0x88f
#define SYSCON_DEVICE_MOTION	2

#define FRAME			59
#define POLL_US			8000	/* SceMotionDev's period, the fastest here */
#define GYRO_US			2000	/* each slot's gyroscope sample */
#define ACCEL_US		10000	/* every fifth slot's accelerometer sample */
#define MAG_US			10000	/* Barkley AK8975 / PCH-2000 AK09911 rate */
#define SLOWEST_US		1000000
#define BLOCK_MAX		0x200
#define CALIB_HEADER		12
#define CALIB_RECORD		20

#define CMD_SAMPLES		0x02
#define CMD_CALIB		0x04
#define CMD_MODE		0x06
#define CMD_INFO		0x0c
#define CMD_RUN			0x0f
#define REPLY_STATUS		0x01
#define REPLY_INFO		0x07

#define SLOT_FIELD4		BIT(0)
#define SLOT_GYRO		BIT(1)
#define SLOT_ACCEL		BIT(2)
#define SLOT_MAG		BIT(3)

/* PCH-2000 variant 0x820000: SPI1 ICM-20608 + I2C1 AK09911 (7-bit 0x0c) */
#define ICM_WHO_AM_I		0x75
#define ICM_WHO_AM_I_VAL	0xaf
#define ICM_SMPLRT_DIV		0x19
#define ICM_CONFIG		0x1a
#define ICM_GYRO_CONFIG		0x1b
#define ICM_ACCEL_CONFIG	0x1c
#define ICM_FIFO_EN		0x23
#define ICM_USER_CTRL		0x6a
#define ICM_PWR_MGMT_1		0x6b
#define ICM_FIFO_COUNTH		0x72
#define ICM_FIFO_R_W		0x74

#define AK09911_ADDR		0x0c
#define AK09911_WIA1		0x00
#define AK09911_ST1		0x10
#define AK09911_HXL		0x11
#define AK09911_CNTL2		0x31
#define AK09911_ASAX		0x60

enum { VM_ACCEL, VM_GYRO, VM_MAG, VM_SENSORS };

struct vita_motion;

struct vm_sensor {
	struct vita_motion *vm;
	unsigned int kind;
	unsigned int native_us;		/* the MCU's sample period */
	unsigned int period_us;		/* sampling_frequency's: pushed at most this often */
	s64 next_ns;			/* the next sample due to be pushed, 0 from the start */
	struct {
		u16 chan[3];
		aligned_s64 timestamp;
	} scan;
};

struct vita_motion {
	struct device *dev;
	void __iomem *spi;
	void __iomem *misc;
	void __iomem *gate;
	struct reset_control *rst;
	struct gpio_desc *boot;
	struct gpio_desc *status;
	struct vita_syscon *syscon;
	struct regulator *vdd;
	bool powered;
	struct iio_dev *iio[VM_SENSORS];
	struct mutex run_lock;		/* the poller and its users */
	unsigned int users;
	bool mag_enabled;		/* true while VM_MAG buffer is active */
	bool is_icm;			/* PCH-2000 0x820000: SPI1 ICM-20608 + I2C1 AK09911 */
	struct i2c_adapter *ak_adap;
	u8 ak_asa[3];
	bool ak_present;
	u32 icm_acc_sum[3];
	u8 icm_acc_cnt;
	struct task_struct *poller;
	struct mutex lock;		/* the link and the samples below */
	u8 tx[FRAME];
	u8 rx[FRAME];
	u8 info[22];
	u16 id;
	u8 mode;
	u16 status_code;
	u8 calib[2][BLOCK_MAX];
	unsigned int calib_len[2];
	u16 last[VM_SENSORS][3];
	bool have_last[VM_SENSORS];
	s64 xfer_end;			/* CLOCK_BOOTTIME */
	s64 ts_last;
	s64 period_ns;
	u16 seq_last;
	bool ts_started;
	unsigned long lost;
	unsigned long answers[7];	/* by the new samples they held */
	unsigned long empty;
};

static int vm_syscon(struct vita_motion *vm, u16 cmd, u32 data, int len)
{
	return vm->syscon->short_command_write(vm->syscon, cmd, data, len);
}

static void vm_rmw(void __iomem *reg, u32 clear, u32 set)
{
	writel((readl(reg) & ~clear) | set, reg);
	readl(reg);
}

/* FUN_81003ee0 with SceSpi1 set up by FUN_81003e08(6, 500, 0x3b, 0); every wait bounded */
static int vm_xfer(struct vita_motion *vm)
{
	void __iomem *spi = vm->spi;
	int i, ret = 0, stop;
	u32 v;

	vm_rmw(vm->gate + PERV_GATE_SPI1, 0, 1);
	vm_rmw(spi + SPI_FLUSH, 0, 2);
	if (readl(spi + SPI_RXCOUNT)) {
		ret = -EIO;
		goto out;
	}
	vm_rmw(spi + SPI_FLUSH, 0, 1);
	if (readl(spi + SPI_TXCOUNT) & 0x1f8) {
		ret = -EIO;
		goto out;
	}
	for (i = 0; i < FRAME; i++)
		writel(vm->tx[i], spi + SPI_TXFIFO);
	writel(1, spi + SPI_START);
	ret = readl_poll_timeout_atomic(spi + SPI_START, v, v & 1, 1, 1000);
	if (ret)
		goto end;
	usleep_range(1300, 1400);
	ret = readl_poll_timeout(spi + SPI_TXCOUNT, v, !v, 500, 20000);
	if (ret)
		goto end;
	for (i = 0; i < FRAME; i++) {
		ret = readl_poll_timeout(spi + SPI_RXCOUNT, v, v, 100, 10000);
		if (ret)
			goto end;
		vm->rx[i] = readl(spi + SPI_RXFIFO);
	}
end:
	writel(0, spi + SPI_START);
	stop = readl_poll_timeout_atomic(spi + SPI_START, v, !(v & 1), 1, 1000);
	ret = ret ?: stop;
	vm->xfer_end = ktime_get_boottime_ns();
out:
	vm_rmw(vm->gate + PERV_GATE_SPI1, 1, 0);
	usleep_range(2000, 2100);
	return ret;
}

/* One request (subpackets back to back, or none), sent and its answer frame received */
static int vm_send(struct vita_motion *vm, const u8 *sub, int len)
{
	u8 sum = 0;
	int i;

	memset(vm->tx, 0, FRAME);
	vm->tx[0] = len + 3;
	memcpy(vm->tx + 1, sub, len);
	for (i = 0; i < len + 2; i++)
		sum += vm->tx[i];
	vm->tx[len + 2] = sum;
	return vm_xfer(vm);
}

/*
 * The subpacket of @type in the received frame: its data (after type and length) and
 * the data's length. 0 if the frame holds none (or nothing); a broken frame is an error.
 */
static int vm_find(struct vita_motion *vm, u8 type, const u8 **data)
{
	const u8 *rx = vm->rx;
	unsigned int l = rx[0], pos = 1, sl;
	u8 sum = 0;
	int i;

	if (!l)
		return 0;
	if (l < 3 || l > FRAME)
		return -EPROTO;
	for (i = 0; i < l - 1; i++)
		sum += rx[i];
	if (sum != rx[l - 1])
		return -EBADMSG;
	while (pos + 2 <= l - 2 && rx[pos]) {
		sl = rx[pos + 1];
		if (sl < 2 || pos + sl > l - 2)
			return -EPROTO;
		/* A status (an error code, then 0) is no answer: Sony's callbacks fetch again */
		if (rx[pos] == REPLY_STATUS && sl == 6)
			vm->status_code = get_unaligned_le16(rx + pos + 2);
		if (rx[pos] == type) {
			*data = rx + pos + 2;
			return sl - 2;
		}
		pos += sl;
	}
	return 0;
}

/* A request and its answer, fetched with empty frames (FUN_81000b1c's retries) */
static int vm_ask(struct vita_motion *vm, const u8 *sub, int len, u8 type, const u8 **data)
{
	int tries, ret;

	vm->status_code = 0;
	ret = vm_send(vm, sub, len);
	for (tries = 0; !ret && tries < 10; tries++) {
		ret = vm_find(vm, type, data);
		if (ret)
			return ret;
		ret = vm_send(vm, NULL, 0);
	}
	if (!ret)
		dev_err(vm->dev, "no answer to %02x; last status %#x, frame %*ph\n", sub[0],
			vm->status_code, 16, vm->rx);
	return ret ?: -ETIMEDOUT;
}

/* FUN_810012c0 and FUN_81000e94: one calibration block, in chunks of up to 48 bytes */
static int vm_read_block(struct vita_motion *vm, u8 block)
{
	const u8 first[] = { CMD_CALIB, 4, block, 0 }, next[] = { CMD_CALIB, 4, block, 1 };
	unsigned int total = 0, got = 0, n, count, step;
	const u8 *d;
	int ret;

	ret = vm_send(vm, first, sizeof(first));
	for (step = 1; !ret && step < 64; step++) {
		ret = vm_find(vm, CMD_CALIB, &d);
		if (ret < 0)
			return ret;
		if (ret >= 6 && d[0] == block) {
			n = d[5];
			if (!total)
				total = get_unaligned_le16(d + 1);
			if (!total || total > BLOCK_MAX || get_unaligned_le16(d + 1) != total ||
			    get_unaligned_le16(d + 3) != got || n > ret - 6 || got + n > total)
				return -EPROTO;
			memcpy(vm->calib[block] + got, d + 6, n);
			got += n;
			if (got == total)
				break;
		}
		ret = (step & 1) ? vm_send(vm, NULL, 0) : vm_send(vm, next, sizeof(next));
	}
	if (ret < 0)
		return ret;
	if (!total || got != total)
		return -ETIMEDOUT;
	count = get_unaligned_le16(vm->calib[block] + 10);
	if (count < 1 || count > 25 || total != CALIB_HEADER + count * CALIB_RECORD)
		return -EPROTO;
	vm->calib_len[block] = total;
	return 0;
}

static void vm_power_off(struct vita_motion *vm)
{
	vm_syscon(vm, SYSCON_CMD_DEVICE_RESET, SYSCON_DEVICE_MOTION << 8, 3);
	vm_rmw(vm->misc + PERV_MISC_MOTION, 0, 1);
	reset_control_assert(vm->rst);
	gpiod_set_value(vm->boot, 0);
	if (vm->powered) {
		regulator_disable(vm->vdd);
		vm->powered = false;
	}
}

static int vm_power_on(struct vita_motion *vm)
{
	int ret;

	if (!vm->powered) {
		ret = regulator_enable(vm->vdd);
		if (ret)
			return ret;
		vm->powered = true;
	}
	gpiod_set_value(vm->boot, 1);
	ret = reset_control_deassert(vm->rst);
	if (ret)
		goto err_off;
	vm_rmw(vm->gate + PERV_GATE_SPI1, 0, 1);
	writel(0x30001, vm->spi + SPI_CTL);
	writel(6, vm->spi + SPI_CLKDIV);
	writel(0x20007, vm->spi + SPI_UNK14);
	writel(0, vm->spi + SPI_UNK20);
	writel(0xf01, vm->spi + SPI_UNK24);
	vm_rmw(vm->gate + PERV_GATE_SPI1, 1, 0);
	vm_rmw(vm->misc + PERV_MISC_MOTION, 1, 0);
	ret = vm_syscon(vm, SYSCON_CMD_DEVICE_RESET, SYSCON_DEVICE_MOTION << 8, 3);
	if (ret)
		goto err_off;
	usleep_range(2000, 2100);
	ret = vm_syscon(vm, SYSCON_CMD_DEVICE_RESET, 1 | SYSCON_DEVICE_MOTION << 8, 3);
	if (ret)
		goto err_off;
	msleep(80);
	return 0;

err_off:
	gpiod_set_value(vm->boot, 0);
	regulator_disable(vm->vdd);
	vm->powered = false;
	return ret;
}

static int vm_start(struct vita_motion *vm)
{
	const u8 info[] = { CMD_INFO, 2 };
	const u8 *d;
	int ret, b;

	ret = vm_ask(vm, info, sizeof(info), REPLY_INFO, &d);
	if (ret < 0)
		return dev_err_probe(vm->dev, ret, "no device information\n");
	if (ret < sizeof(vm->info))
		return dev_err_probe(vm->dev, -EPROTO, "device information %*ph\n", ret, d);
	/*
	 * FUN_81000c94 keeps the answer as the device information: the ID first, and
	 * byte 3 the board, which libMotion's axis mapping reads (sceMotionDevGetDeviceInfo)
	 */
	memcpy(vm->info, d, sizeof(vm->info));
	vm->id = get_unaligned_le16(d);
	if (vm->id >= 0x2000)
		return dev_err_probe(vm->dev, -ENODEV, "device ID %#x: not a Barkley\n", vm->id);
	/* FUN_81005624: mode 6 for IDs 0x1010-0x12ff whose halfword at 10 is below 0x21 */
	vm->mode = vm->id - 0x1010 < 0x2f0 && get_unaligned_le16(d + 10) < 0x21 ? 6 : 1;

	for (b = 0; b < 2; b++) {
		ret = vm_read_block(vm, b);
		if (ret)
			return dev_err_probe(vm->dev, ret, "calibration block %d\n", b);
	}
	dev_info(vm->dev, "Barkley ID %#x, board %#x, mode %u; calibration %u and %u records\n",
		 vm->id, vm->info[3], vm->mode, get_unaligned_le16(vm->calib[0] + 10),
		 get_unaligned_le16(vm->calib[1] + 10));
	return 0;
}

static int vm_run(struct vita_motion *vm)
{
	const u8 mode[] = { CMD_MODE, 3, vm->mode };
	const u8 run[] = { CMD_RUN, 3, vm->mag_enabled ? 0 : 1 };
	int ret;

	mutex_lock(&vm->lock);
	ret = vm_send(vm, mode, sizeof(mode)) ?: vm_send(vm, run, sizeof(run));
	mutex_unlock(&vm->lock);
	return ret;
}

static int vm_set_barkley_state(struct vita_motion *vm, u8 state)
{
	const u8 run[] = { CMD_RUN, 3, state };
	int ret;

	mutex_lock(&vm->lock);
	ret = vm_send(vm, run, sizeof(run));
	mutex_unlock(&vm->lock);
	return ret;
}

/* ---- PCH-2000 (0x820000): SPI1 bit-reversed ICM-20608 + I2C1 AK09911 ---- */

static int icm_spi_xfer(struct vita_motion *vm, const u8 *tx, u8 *rx, int len)
{
	void __iomem *spi = vm->spi;
	int i, ret = 0, stop;
	u32 v;

	vm_rmw(vm->gate + PERV_GATE_SPI1, 0, 1);
	vm_rmw(spi + SPI_FLUSH, 0, 2);
	vm_rmw(spi + SPI_FLUSH, 0, 1);
	for (i = 0; i < len; i++)
		writel(bitrev8(tx[i]), spi + SPI_TXFIFO);
	writel(1, spi + SPI_START);
	ret = readl_poll_timeout_atomic(spi + SPI_START, v, v & 1, 1, 1000);
	if (ret)
		goto end;
	ret = readl_poll_timeout(spi + SPI_TXCOUNT, v, !v, 50, 10000);
	if (ret)
		goto end;
	for (i = 0; i < len; i++) {
		ret = readl_poll_timeout(spi + SPI_RXCOUNT, v, v, 20, 5000);
		if (ret)
			goto end;
		rx[i] = bitrev8(readl(spi + SPI_RXFIFO) & 0xff);
	}
end:
	writel(0, spi + SPI_START);
	stop = readl_poll_timeout_atomic(spi + SPI_START, v, !(v & 1), 1, 1000);
	vm_rmw(vm->gate + PERV_GATE_SPI1, 1, 0);
	return ret ?: stop;
}

static int icm_write_reg(struct vita_motion *vm, u8 reg, u8 val)
{
	u8 tx[2] = { reg & 0x7f, val }, rx[2];

	return icm_spi_xfer(vm, tx, rx, 2);
}

static int icm_read_regs(struct vita_motion *vm, u8 reg, u8 *buf, int len)
{
	u8 tx[128] = { reg | 0x80 }, rx[128];
	int ret;

	if (len + 1 > sizeof(tx))
		return -EINVAL;
	ret = icm_spi_xfer(vm, tx, rx, len + 1);
	if (!ret)
		memcpy(buf, rx + 1, len);
	return ret;
}

static int ak_i2c_read(struct vita_motion *vm, u8 reg, u8 *buf, int len)
{
	struct i2c_msg msgs[2] = {
		{ .addr = AK09911_ADDR, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = AK09911_ADDR, .flags = I2C_M_RD, .len = len, .buf = buf },
	};

	if (!vm->ak_adap)
		return -ENODEV;
	return i2c_transfer(vm->ak_adap, msgs, 2) == 2 ? 0 : -EIO;
}

static int ak_i2c_write(struct vita_motion *vm, u8 reg, u8 val)
{
	u8 data[2] = { reg, val };
	struct i2c_msg msg = { .addr = AK09911_ADDR, .flags = 0, .len = 2, .buf = data };

	if (!vm->ak_adap)
		return -ENODEV;
	return i2c_transfer(vm->ak_adap, &msg, 1) == 1 ? 0 : -EIO;
}

static void icm_build_synth_calib(struct vita_motion *vm)
{
	/*
	 * Synthesize standard Sony 20-byte calibration records for ±4g / ±2000 dps
	 * offset-binary counts (neutral = 32768) and AK09911 mag scale so userspace
	 * sensors.vita uses the exact same math on PCH-2000 as on Barkley.
	 */
	static const u32 ref_1g = 0x3f800000u;	/* +1.0f */
	static const u32 ref_n1g = 0xbf800000u;	/* -1.0f */
	static const u32 ref_540 = 0x44070000u;	/* +540.0f dps */
	static const u32 ref_n540 = 0xc4070000u;	/* -540.0f dps */
	u8 *b = vm->calib[0];
	u8 *p = b + CALIB_HEADER;
	int a;

	memset(b, 0, BLOCK_MAX);
	put_unaligned_le16(13, b + 10);
	/* Accel ±1g = ±8192 counts around 32768 */
	for (a = 0; a < 3; a++) {
		u32 c[3] = { 32768, 32768, 32768 };

		c[a] = 32768 + 8192;
		p[1] = 0; p[2] = a; p[3] = 1;
		put_unaligned_le32(ref_1g, p + 4);
		put_unaligned_le32(c[0], p + 8);
		put_unaligned_le32(c[1], p + 12);
		put_unaligned_le32(c[2], p + 16);
		p += CALIB_RECORD;

		c[a] = 32768 - 8192;
		p[1] = 0; p[2] = a; p[3] = 1;
		put_unaligned_le32(ref_n1g, p + 4);
		put_unaligned_le32(c[0], p + 8);
		put_unaligned_le32(c[1], p + 12);
		put_unaligned_le32(c[2], p + 16);
		p += CALIB_RECORD;
	}
	/* Gyro ±540 dps = ±(540 / 2000 * 32768) = ±8847 counts around 32768 */
	for (a = 0; a < 3; a++) {
		u32 c[3] = { 32768, 32768, 32768 };

		c[a] = 32768 + 8847;
		p[1] = 1; p[2] = a; p[3] = 1;
		put_unaligned_le32(ref_540, p + 4);
		put_unaligned_le32(c[0], p + 8);
		put_unaligned_le32(c[1], p + 12);
		put_unaligned_le32(c[2], p + 16);
		p += CALIB_RECORD;

		c[a] = 32768 - 8847;
		p[1] = 1; p[2] = a; p[3] = 1;
		put_unaligned_le32(ref_n540, p + 4);
		put_unaligned_le32(c[0], p + 8);
		put_unaligned_le32(c[1], p + 12);
		put_unaligned_le32(c[2], p + 16);
		p += CALIB_RECORD;
	}
	/* Gyro rest neutral */
	p[1] = 1; p[2] = 4; p[3] = 1;
	put_unaligned_le32(32768, p + 8);
	put_unaligned_le32(32768, p + 12);
	put_unaligned_le32(32768, p + 16);
	vm->calib_len[0] = CALIB_HEADER + 13 * CALIB_RECORD;

	/* Block 1: AK09911 mag offset=0, scale = 1.5 (raw<<2 -> 0.15 uT/LSB * 10 / 4 = 0.375) */
	b = vm->calib[1];
	p = b + CALIB_HEADER;
	memset(b, 0, BLOCK_MAX);
	put_unaligned_le16(2, b + 10);
	p[1] = 2; p[2] = 4; p[3] = 0; /* offset = 0.0f */
	p += CALIB_RECORD;
	p[1] = 2; p[2] = 6; p[3] = 0; /* scale = 0.375f -> (0.375 * (raw<<2))/10 = 0.15 uT */
	put_unaligned_le32(0x3ec00000u, p + 8);
	put_unaligned_le32(0x3ec00000u, p + 12);
	put_unaligned_le32(0x3ec00000u, p + 16);
	vm->calib_len[1] = CALIB_HEADER + 2 * CALIB_RECORD;
}

static void vita_motion_put_adap(void *data)
{
	i2c_put_adapter(data);
}

static int icm_probe_hw(struct vita_motion *vm)
{
	u8 who = 0, wia[2] = {};
	int ret, tries;

	ret = reset_control_deassert(vm->rst);
	if (ret)
		return ret;
	vm_rmw(vm->gate + PERV_GATE_SPI1, 0, 1);
	writel(0x30001, vm->spi + SPI_CTL);
	writel(3, vm->spi + SPI_CLKDIV);
	writel(0x20007, vm->spi + SPI_UNK14);
	writel(0, vm->spi + SPI_UNK20);
	writel(0xf01, vm->spi + SPI_UNK24);
	vm_rmw(vm->gate + PERV_GATE_SPI1, 1, 0);

	msleep(20);
	for (tries = 0; tries < 3; tries++) {
		icm_write_reg(vm, ICM_PWR_MGMT_1, 0x01);
		msleep(5);
		ret = icm_read_regs(vm, ICM_WHO_AM_I, &who, 1);
		if (!ret && who == ICM_WHO_AM_I_VAL)
			break;
		icm_write_reg(vm, ICM_PWR_MGMT_1, 0x80);
		msleep(100);
	}
	if (who != ICM_WHO_AM_I_VAL)
		return dev_err_probe(vm->dev, -ENODEV, "PCH-2000 IMU WHO_AM_I=%#x\n", who);

	icm_write_reg(vm, ICM_SMPLRT_DIV, 0x01);	/* 500 Hz */
	icm_write_reg(vm, ICM_CONFIG, 0x01);		/* DLPF */
	icm_write_reg(vm, ICM_GYRO_CONFIG, 0x18);	/* +-2000 dps */
	icm_write_reg(vm, ICM_ACCEL_CONFIG, 0x08);	/* +-4 g */
	icm_write_reg(vm, ICM_USER_CTRL, 0x50);		/* FIFO_EN | I2C_IF_DIS */
	icm_write_reg(vm, ICM_PWR_MGMT_1, 0x41);	/* sleep until active */

	vm->id = 0x2060;
	vm->info[3] = 7;

	/* Optional I2C1 AK09911 compass (GPIO0 pin 28 reset pulse if available) */
	if (!vm->ak_adap) {
		vm->ak_adap = i2c_get_adapter(1);
		if (vm->ak_adap) {
			ret = devm_add_action_or_reset(vm->dev, vita_motion_put_adap, vm->ak_adap);
			if (ret) {
				vm->ak_adap = NULL;
				return ret;
			}
		}
	}
	if (vm->ak_adap) {
		if (vm->status) {
			gpiod_direction_output(vm->status, 0);
			udelay(10);
			gpiod_set_value(vm->status, 1);
			udelay(150);
		}
		if (!ak_i2c_read(vm, AK09911_WIA1, wia, 2) &&
		    wia[0] == 0x48 && wia[1] == 0x05) {
			ak_i2c_write(vm, AK09911_CNTL2, 0x1f);
			udelay(150);
			ak_i2c_read(vm, AK09911_ASAX, vm->ak_asa, 3);
			ak_i2c_write(vm, AK09911_CNTL2, 0x00);
			udelay(150);
			vm->ak_present = true;
		}
	}

	icm_build_synth_calib(vm);
	dev_info(vm->dev, "PCH-2000 ICM-20608 ready (AK09911=%d)\n", vm->ak_present);
	return 0;
}

static int icm_start(struct vita_motion *vm)
{
	mutex_lock(&vm->lock);
	icm_write_reg(vm, ICM_PWR_MGMT_1, 0x01);
	msleep(20);
	icm_write_reg(vm, ICM_FIFO_EN, 0x00);
	icm_write_reg(vm, ICM_USER_CTRL, 0x10);
	icm_write_reg(vm, ICM_USER_CTRL, 0x14);
	icm_write_reg(vm, ICM_USER_CTRL, 0x50);
	icm_write_reg(vm, ICM_FIFO_EN, 0x78);
	vm->icm_acc_cnt = 0;
	memset(vm->icm_acc_sum, 0, sizeof(vm->icm_acc_sum));
	mutex_unlock(&vm->lock);
	return 0;
}

static void icm_stop(struct vita_motion *vm)
{
	mutex_lock(&vm->lock);
	icm_write_reg(vm, ICM_FIFO_EN, 0x00);
	icm_write_reg(vm, ICM_PWR_MGMT_1, 0x41);
	mutex_unlock(&vm->lock);
}

static void icm_poll_once(struct vita_motion *vm)
{
	u8 cnt_b[2], raw[120], ak_st = 0, ak_buf[8];
	u16 cnt, samples, i;
	s64 now = ktime_get_boottime_ns();
	int k;

	if (icm_read_regs(vm, ICM_FIFO_COUNTH, cnt_b, 2))
		return;
	cnt = get_unaligned_be16(cnt_b) & 0x1fff;
	samples = cnt / 12;
	if (samples > 10) {
		icm_write_reg(vm, ICM_FIFO_EN, 0x00);
		icm_write_reg(vm, ICM_USER_CTRL, 0x10);
		icm_write_reg(vm, ICM_USER_CTRL, 0x14);
		icm_write_reg(vm, ICM_USER_CTRL, 0x50);
		icm_write_reg(vm, ICM_FIFO_EN, 0x78);
		return;
	}
	if (samples && !icm_read_regs(vm, ICM_FIFO_R_W, raw, samples * 12)) {
		for (i = 0; i < samples; i++) {
			const u8 *e = raw + i * 12;
			u16 acc[3], gyr[3];
			s64 ts = now - (s64)(samples - 1 - i) * GYRO_US * NSEC_PER_USEC;

			for (k = 0; k < 3; k++) {
				acc[k] = get_unaligned_be16(e + k * 2) ^ 0x8000u;
				gyr[k] = get_unaligned_be16(e + 6 + k * 2) ^ 0x8000u;
				vm->icm_acc_sum[k] += acc[k];
			}
			memcpy(vm->last[VM_GYRO], gyr, sizeof(gyr));
			vm->have_last[VM_GYRO] = true;
			{
				struct iio_dev *indio = vm->iio[VM_GYRO];
				struct vm_sensor *s = iio_priv(indio);
				s64 off = iio_get_time_ns(indio) - ktime_get_boottime_ns();
				s64 period = READ_ONCE(s->period_us) * NSEC_PER_USEC;

				if (ts + s->native_us * (NSEC_PER_USEC / 2) >= s->next_ns) {
					s->next_ns = ts + period;
					memcpy(s->scan.chan, gyr, sizeof(gyr));
					iio_push_to_buffers_with_ts(indio, &s->scan,
								    sizeof(s->scan), ts + off);
				}
			}
			if (++vm->icm_acc_cnt >= 5) {
				u16 avg[3] = {
					vm->icm_acc_sum[0] / 5,
					vm->icm_acc_sum[1] / 5,
					vm->icm_acc_sum[2] / 5,
				};
				struct iio_dev *indio = vm->iio[VM_ACCEL];
				struct vm_sensor *s = iio_priv(indio);
				s64 off = iio_get_time_ns(indio) - ktime_get_boottime_ns();
				s64 period = READ_ONCE(s->period_us) * NSEC_PER_USEC;

				vm->icm_acc_cnt = 0;
				memset(vm->icm_acc_sum, 0, sizeof(vm->icm_acc_sum));
				memcpy(vm->last[VM_ACCEL], avg, sizeof(avg));
				vm->have_last[VM_ACCEL] = true;
				if (ts + s->native_us * (NSEC_PER_USEC / 2) >= s->next_ns) {
					s->next_ns = ts + period;
					memcpy(s->scan.chan, avg, sizeof(avg));
					iio_push_to_buffers_with_ts(indio, &s->scan,
								    sizeof(s->scan), ts + off);
				}
			}
		}
	}

	if (vm->ak_present && vm->mag_enabled && vm->iio[VM_MAG]) {
		if (!ak_i2c_read(vm, AK09911_ST1, &ak_st, 1) && (ak_st & 1) &&
		    !ak_i2c_read(vm, AK09911_HXL, ak_buf, 8)) {
			struct iio_dev *indio = vm->iio[VM_MAG];
			struct vm_sensor *s = iio_priv(indio);
			s64 off = iio_get_time_ns(indio) - ktime_get_boottime_ns();
			u16 mag[3];

			for (k = 0; k < 3; k++) {
				s16 v = (s16)get_unaligned_le16(ak_buf + k * 2);

				v = (s16)(((int)v * (vm->ak_asa[k] + 128)) >> 7);
				mag[k] = (u16)(v << 2);
			}
			memcpy(vm->last[VM_MAG], mag, sizeof(mag));
			vm->have_last[VM_MAG] = true;
			memcpy(s->scan.chan, mag, sizeof(mag));
			iio_push_to_buffers_with_ts(indio, &s->scan, sizeof(s->scan), now + off);
		}
		ak_i2c_write(vm, AK09911_CNTL2, 0x01);
	}
}

/*
 * Sample times. The MCU numbers its samples, but its clock is not the CPU's (2.003 ms
 * for its 2 ms on the DevKit), and an answer's newest sample was taken shortly before
 * the request it answers reached the MCU (@asked). A phase-locked estimate follows:
 * the newest sample's time moves a sixteenth of the way to @asked each answer, the
 * period by 1/256 of the error a sample, and the times in between are spaced evenly.
 */
static void vm_stamp(struct vita_motion *vm, u16 newest, s64 nominal_ns, s64 asked,
		     s64 *ts, int n)
{
	unsigned int gap, i;
	s64 pred, corr, step;

	if (!vm->ts_started) {
		vm->period_ns = nominal_ns;
		vm->ts_last = asked - n * nominal_ns;
		vm->seq_last = newest - n;
		vm->ts_started = true;
	}
	gap = (u16)(newest - vm->seq_last);
	WRITE_ONCE(vm->lost, vm->lost + gap - n);
	pred = vm->ts_last + gap * vm->period_ns;
	corr = clamp(div_s64(asked - pred, 16), -(gap * vm->period_ns) / 4,
		     (gap * vm->period_ns) / 4);
	vm->period_ns = clamp(vm->period_ns + div_s64(asked - pred, 256 * gap),
			      nominal_ns - nominal_ns / 16, nominal_ns + nominal_ns / 16);
	step = div_s64(pred + corr - vm->ts_last, gap);
	for (i = 0; i < n; i++)
		ts[i] = vm->ts_last + (gap - n + 1 + i) * step;
	vm->ts_last = pred + corr;
	vm->seq_last = newest;
}

/* FUN_810027e4: the slots of an answer, each new one pushed to its sensors' buffers */
static void vm_samples(struct vita_motion *vm, const u8 *d, int len, s64 asked)
{
	unsigned int format = d[0], period_ms = d[1] & 0xf, flags, slot, need, pos = 8;
	u32 slots = get_unaligned_le32(d + 4);
	u16 seq = get_unaligned_le16(d + 2), newest = 0;
	struct { u16 v[VM_SENSORS][3]; unsigned int flags; } s[6];
	s64 ts[6], off;
	int n = 0, i, k;

	for (slot = 0; slot < 6; slot++, seq++) {
		flags = (slots >> (slot * 4)) & 0xf;
		need = (flags & SLOT_FIELD4 ? 4 : 0) + (flags & SLOT_GYRO ? (format ? 6 : 12) : 0) +
		       (flags & SLOT_ACCEL ? 6 : 0) + (flags & SLOT_MAG ? 6 : 0);
		if (!need || pos + need > len)
			break;
		/* not a slot already pushed (sent again) */
		if (vm->ts_started && (s16)(seq - vm->seq_last) <= 0) {
			pos += need;
			continue;
		}
		pos += flags & SLOT_FIELD4 ? 4 : 0;
		if (flags & SLOT_GYRO) {
			for (i = 0; i < 3; i++)
				s[n].v[VM_GYRO][i] = get_unaligned_le16(d + pos + 2 * i);
			pos += format ? 6 : 12;
		}
		if (flags & SLOT_ACCEL) {
			for (i = 0; i < 3; i++)
				s[n].v[VM_ACCEL][i] = get_unaligned_le16(d + pos + 2 * i);
			pos += 6;
		}
		if (flags & SLOT_MAG) {
			for (i = 0; i < 3; i++)
				s[n].v[VM_MAG][i] = get_unaligned_le16(d + pos + 2 * i);
			pos += 6;
		}
		s[n++].flags = flags;
		newest = seq;
	}
	vm->answers[n]++;
	if (!n || !period_ms)
		return;
	vm_stamp(vm, newest, period_ms * NSEC_PER_MSEC, asked, ts, n);
	for (k = 0; k < VM_SENSORS; k++) {
		struct iio_dev *indio = vm->iio[k];
		struct vm_sensor *sensor;
		unsigned int bit = k == VM_GYRO ? SLOT_GYRO :
				   (k == VM_ACCEL ? SLOT_ACCEL : SLOT_MAG);

		if (!indio)
			continue;
		sensor = iio_priv(indio);

		/* the estimate runs on CLOCK_BOOTTIME; each device stamps in its own clock */
		off = iio_get_time_ns(indio) - ktime_get_boottime_ns();
		s64 period = READ_ONCE(sensor->period_us) * NSEC_PER_USEC;

		for (i = 0; i < n; i++) {
			if (!(s[i].flags & bit))
				continue;
			memcpy(vm->last[k], s[i].v[k], sizeof(vm->last[k]));
			vm->have_last[k] = true;
			/* at the client's rate: within half a sample of its due time */
			if (ts[i] + sensor->native_us * (NSEC_PER_USEC / 2) < sensor->next_ns)
				continue;
			sensor->next_ns = sensor->next_ns && ts[i] - sensor->next_ns < period / 2 ?
					  sensor->next_ns + period : ts[i] + period;
			memcpy(sensor->scan.chan, s[i].v[k], sizeof(sensor->scan.chan));
			iio_push_to_buffers_with_ts(indio, &sensor->scan, sizeof(sensor->scan),
						    ts[i] + off);
		}
	}
}

/* The fastest period an enabled buffer asked for, not under SceMotionDev's 8 ms */
static unsigned int vm_poll_us(struct vita_motion *vm)
{
	unsigned int us = SLOWEST_US;
	int k;

	for (k = 0; k < VM_SENSORS; k++) {
		struct vm_sensor *sensor;

		if (!vm->iio[k])
			continue;
		sensor = iio_priv(vm->iio[k]);
		if (iio_buffer_enabled(vm->iio[k]))
			us = min(us, READ_ONCE(sensor->period_us));
	}
	return max_t(unsigned int, us, POLL_US);
}

static int vm_poll(void *arg)
{
	struct vita_motion *vm = arg;
	const u8 req[] = { CMD_SAMPLES, 2 };
	unsigned int errors = 0;
	ktime_t next = ktime_get();
	const u8 *d;
	s64 wait, asked;
	int ret;

	/* frozen across a suspend: the SPI controller and Barkley come back in vm_resume */
	set_freezable();
	while (!kthread_freezable_should_stop(NULL)) {
		mutex_lock(&vm->lock);
		if (vm->is_icm) {
			icm_poll_once(vm);
			ret = 0;
		} else {
			/* the answer comes with this transfer; the request went with the last */
			asked = vm->xfer_end;
			ret = vm_send(vm, req, sizeof(req));
			if (!ret)
				ret = vm_find(vm, CMD_SAMPLES, &d);
			if (ret >= 8)
				vm_samples(vm, d, ret, asked);
			else if (!ret)
				vm->empty++;
		}
		mutex_unlock(&vm->lock);
		if (ret < 0 && !errors++)
			dev_err(vm->dev, "sampling: %d (only the first error is logged)\n", ret);
		next = ktime_add_us(next, vm_poll_us(vm));
		wait = ktime_us_delta(next, ktime_get());
		if (wait > 0)
			usleep_range_idle(wait, wait + 200);
		else
			next = ktime_get();
	}
	return 0;
}

/* The poller runs while either sensor's buffer is on */
static int vm_buffer_postenable(struct iio_dev *indio)
{
	struct vm_sensor *sensor = iio_priv(indio);
	struct vita_motion *vm = sensor->vm;
	int ret = 0;

	mutex_lock(&vm->run_lock);
	mutex_lock(&vm->lock);
	sensor->next_ns = 0;
	mutex_unlock(&vm->lock);
	if (sensor->kind == VM_MAG)
		vm->mag_enabled = true;
	if (vm->users++) {
		if (!vm->is_icm && sensor->kind == VM_MAG)
			vm_set_barkley_state(vm, 0);
		goto out;
	}
	ret = vm->is_icm ? icm_start(vm) : vm_run(vm);
	if (ret)
		goto fail;
	vm->have_last[VM_ACCEL] = vm->have_last[VM_GYRO] = vm->have_last[VM_MAG] = false;
	vm->ts_started = false;
	vm->poller = kthread_create(vm_poll, vm, "vita-motion");
	if (IS_ERR(vm->poller)) {
		ret = PTR_ERR(vm->poller);
		vm->poller = NULL;
		goto fail;
	}
	/* above the scheduler's ordinary tasks, as Sony's SceMotionDev (priority 0x2a) */
	sched_set_fifo_low(vm->poller);
	wake_up_process(vm->poller);
	goto out;
fail:
	if (sensor->kind == VM_MAG)
		vm->mag_enabled = false;
	vm->users--;
out:
	mutex_unlock(&vm->run_lock);
	return ret;
}

static int vm_buffer_predisable(struct iio_dev *indio)
{
	struct vm_sensor *sensor = iio_priv(indio);
	struct vita_motion *vm = sensor->vm;

	mutex_lock(&vm->run_lock);
	if (sensor->kind == VM_MAG) {
		vm->mag_enabled = false;
		if (vm->users > 1 && !vm->is_icm)
			vm_set_barkley_state(vm, 1);
	}
	if (!--vm->users) {
		kthread_stop(vm->poller);
		vm->poller = NULL;
		if (vm->is_icm)
			icm_stop(vm);
		else
			vm_set_barkley_state(vm, 3);
	}
	mutex_unlock(&vm->run_lock);
	return 0;
}

static const struct iio_buffer_setup_ops vm_buffer_ops = {
	.postenable = vm_buffer_postenable,
	.predisable = vm_buffer_predisable,
};

static int vm_read_raw(struct iio_dev *indio, struct iio_chan_spec const *chan, int *val,
		       int *val2, long mask)
{
	struct vm_sensor *sensor = iio_priv(indio);
	struct vita_motion *vm = sensor->vm;
	int ret = -EBUSY;
	u64 uhz;

	if (mask == IIO_CHAN_INFO_SAMP_FREQ) {
		uhz = div_u64(1000000ULL * USEC_PER_SEC, READ_ONCE(sensor->period_us));
		*val = div_u64_rem(uhz, 1000000, (u32 *)val2);
		return IIO_VAL_INT_PLUS_MICRO;
	}
	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;
	mutex_lock(&vm->lock);
	if (vm->poller && vm->have_last[sensor->kind]) {
		*val = vm->last[sensor->kind][chan->scan_index];
		ret = IIO_VAL_INT;
	}
	mutex_unlock(&vm->lock);
	return ret;
}

/* sampling_frequency: up to the sensor's own rate, down to 1 Hz */
static int vm_write_raw(struct iio_dev *indio, struct iio_chan_spec const *chan, int val,
			int val2, long mask)
{
	struct vm_sensor *sensor = iio_priv(indio);
	u64 uhz;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;
	if (val < 0 || val2 < 0 || (!val && !val2))
		return -EINVAL;
	uhz = (u64)val * 1000000 + val2;
	WRITE_ONCE(sensor->period_us,
		   clamp_t(u64, div64_u64(1000000ULL * USEC_PER_SEC, uhz), sensor->native_us,
			   SLOWEST_US));
	return 0;
}

static const struct iio_info vm_info = {
	.read_raw = vm_read_raw,
	.write_raw = vm_write_raw,
};

#define VM_CHAN(_type, _axis, _index) {					\
	.type = _type,							\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.scan_index = _index,						\
	.scan_type = { .sign = 'u', .realbits = 16, .storagebits = 16,	\
		       .endianness = IIO_CPU },				\
}

static const struct iio_chan_spec vm_accel_channels[] = {
	VM_CHAN(IIO_ACCEL, X, 0),
	VM_CHAN(IIO_ACCEL, Y, 1),
	VM_CHAN(IIO_ACCEL, Z, 2),
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static const struct iio_chan_spec vm_gyro_channels[] = {
	VM_CHAN(IIO_ANGL_VEL, X, 0),
	VM_CHAN(IIO_ANGL_VEL, Y, 1),
	VM_CHAN(IIO_ANGL_VEL, Z, 2),
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static const struct iio_chan_spec vm_mag_channels[] = {
	{
		.type = IIO_MAGN,
		.modified = 1,
		.channel2 = IIO_MOD_X,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.scan_index = 0,
		.scan_type = { .sign = 's', .realbits = 16, .storagebits = 16,
			       .endianness = IIO_CPU },
	},
	{
		.type = IIO_MAGN,
		.modified = 1,
		.channel2 = IIO_MOD_Y,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.scan_index = 1,
		.scan_type = { .sign = 's', .realbits = 16, .storagebits = 16,
			       .endianness = IIO_CPU },
	},
	{
		.type = IIO_MAGN,
		.modified = 1,
		.channel2 = IIO_MOD_Z,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),
		.scan_index = 2,
		.scan_type = { .sign = 's', .realbits = 16, .storagebits = 16,
			       .endianness = IIO_CPU },
	},
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static ssize_t calibration_read(struct file *f, struct kobject *kobj,
				const struct bin_attribute *attr, char *buf, loff_t off,
				size_t count)
{
	struct vita_motion *vm = dev_get_drvdata(kobj_to_dev(kobj));

	return memory_read_from_buffer(buf, count, &off, vm->calib[0], vm->calib_len[0]);
}
static const BIN_ATTR_RO(calibration, BLOCK_MAX);

static ssize_t calibration_mag_read(struct file *f, struct kobject *kobj,
				    const struct bin_attribute *attr, char *buf, loff_t off,
				    size_t count)
{
	struct vita_motion *vm = dev_get_drvdata(kobj_to_dev(kobj));

	return memory_read_from_buffer(buf, count, &off, vm->calib[1], vm->calib_len[1]);
}
static const BIN_ATTR_RO(calibration_mag, BLOCK_MAX);

static ssize_t hardware_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct vita_motion *vm = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", vm->info[3]);
}
static DEVICE_ATTR_RO(hardware);

static ssize_t device_id_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct vita_motion *vm = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%#x\n", vm->id);
}
static DEVICE_ATTR_RO(device_id);

/* Samples the MCU numbered but no answer held: a poll came too late */
static ssize_t lost_samples_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct vita_motion *vm = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%lu\n", READ_ONCE(vm->lost));
}
static DEVICE_ATTR_RO(lost_samples);

/* Polls answered by an empty frame, then answers by the new samples they held (0-6) */
static ssize_t answers_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct vita_motion *vm = dev_get_drvdata(dev);
	unsigned long a[ARRAY_SIZE(vm->answers)], empty;

	mutex_lock(&vm->lock);
	memcpy(a, vm->answers, sizeof(a));
	empty = vm->empty;
	mutex_unlock(&vm->lock);
	return sysfs_emit(buf, "%lu %lu %lu %lu %lu %lu %lu %lu\n", empty, a[0], a[1], a[2], a[3],
			  a[4], a[5], a[6]);
}
static DEVICE_ATTR_RO(answers);

static struct attribute *vm_attrs[] = {
	&dev_attr_hardware.attr,
	&dev_attr_device_id.attr,
	&dev_attr_lost_samples.attr,
	&dev_attr_answers.attr,
	NULL
};

static const struct bin_attribute *const vm_bin_attrs[] = {
	&bin_attr_calibration,
	&bin_attr_calibration_mag,
	NULL
};

static const struct attribute_group vm_group = {
	.attrs = vm_attrs,
	.bin_attrs = vm_bin_attrs,
};

static void __iomem *vm_map_shared(struct platform_device *pdev, const char *name)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!res)
		return IOMEM_ERR_PTR(-EINVAL);
	return devm_ioremap(&pdev->dev, res->start, resource_size(res)) ?:
	       IOMEM_ERR_PTR(-ENOMEM);
}

static void vm_power_off_action(void *arg)
{
	vm_power_off(arg);
}

static int vm_add_sensor(struct vita_motion *vm, unsigned int kind, const char *name,
			 const struct iio_chan_spec *channels, int num_channels)
{
	struct iio_dev *indio;
	struct vm_sensor *sensor;
	int ret;

	indio = devm_iio_device_alloc(vm->dev, sizeof(*sensor));
	if (!indio)
		return -ENOMEM;
	sensor = iio_priv(indio);
	sensor->vm = vm;
	sensor->kind = kind;
	sensor->native_us = kind == VM_GYRO ? GYRO_US :
			    (kind == VM_ACCEL ? ACCEL_US : MAG_US);
	sensor->period_us = sensor->native_us;
	vm->iio[kind] = indio;
	indio->name = name;
	indio->info = &vm_info;
	indio->channels = channels;
	indio->num_channels = num_channels;
	indio->modes = INDIO_DIRECT_MODE;
	ret = devm_iio_kfifo_buffer_setup(vm->dev, indio, &vm_buffer_ops);
	if (ret)
		return ret;
	return devm_iio_device_register(vm->dev, indio);
}

static int vm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct device *sdev;
	struct vita_motion *vm;
	int ret;

	vm = devm_kzalloc(dev, sizeof(*vm), GFP_KERNEL);
	if (!vm)
		return -ENOMEM;
	vm->dev = dev;
	mutex_init(&vm->lock);
	mutex_init(&vm->run_lock);
	platform_set_drvdata(pdev, vm);

	np = of_parse_phandle(dev->of_node, "sony,syscon", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no sony,syscon\n");
	sdev = bus_find_device(&spi_bus_type, NULL, np, device_match_of_node);
	of_node_put(np);
	if (!sdev)
		return -EPROBE_DEFER;
	vm->syscon = dev_get_drvdata(sdev);
	/* suspended before Syscon and its SPI controller: vm_suspend talks to Syscon */
	if (vm->syscon && !device_link_add(dev, sdev, DL_FLAG_AUTOREMOVE_CONSUMER)) {
		put_device(sdev);
		return dev_err_probe(dev, -EINVAL, "no device link to Syscon\n");
	}
	put_device(sdev);
	if (!vm->syscon)
		return -EPROBE_DEFER;

	vm->spi = devm_platform_ioremap_resource_byname(pdev, "spi");
	if (IS_ERR(vm->spi))
		return PTR_ERR(vm->spi);
	vm->misc = vm_map_shared(pdev, "misc");
	if (IS_ERR(vm->misc))
		return PTR_ERR(vm->misc);
	vm->gate = vm_map_shared(pdev, "gate");
	if (IS_ERR(vm->gate))
		return PTR_ERR(vm->gate);
	vm->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(vm->rst))
		return PTR_ERR(vm->rst);
	vm->boot = devm_gpiod_get(dev, "boot", GPIOD_OUT_LOW);
	if (IS_ERR(vm->boot))
		return PTR_ERR(vm->boot);
	vm->status = devm_gpiod_get(dev, "status", GPIOD_IN);
	if (IS_ERR(vm->status))
		return PTR_ERR(vm->status);
	vm->vdd = devm_regulator_get(dev, "motion");
	if (IS_ERR(vm->vdd))
		return dev_err_probe(dev, PTR_ERR(vm->vdd), "no motion supply\n");

	if ((vm->syscon->hardware_info & 0xff0000u) == 0x820000u) {
		vm->is_icm = true;
		ret = icm_probe_hw(vm);
		if (ret)
			return ret;
	} else {
		ret = vm_power_on(vm);
		if (ret)
			return dev_err_probe(dev, ret, "power on\n");
		ret = devm_add_action_or_reset(dev, vm_power_off_action, vm);
		if (ret)
			return ret;
		ret = vm_start(vm);
		if (ret)
			return ret;
	}

	ret = devm_device_add_group(dev, &vm_group);
	if (ret)
		return ret;
	ret = vm_add_sensor(vm, VM_ACCEL, "vita-motion-accel", vm_accel_channels,
			    ARRAY_SIZE(vm_accel_channels));
	if (ret)
		return ret;
	ret = vm_add_sensor(vm, VM_GYRO, "vita-motion-gyro", vm_gyro_channels,
			    ARRAY_SIZE(vm_gyro_channels));
	if (ret)
		return ret;
	if (!vm->is_icm || vm->ak_present) {
		ret = vm_add_sensor(vm, VM_MAG, "vita-motion-mag", vm_mag_channels,
				    ARRAY_SIZE(vm_mag_channels));
		if (ret)
			return ret;
	}
	return 0;
}

/*
 * A suspend to RAM cuts the SoC's power and Barkley's (Syscon): Barkley is powered off as at
 * the driver's removal and brought up again as at its probe, sampling again if a buffer is on.
 */
static int vm_suspend(struct device *dev)
{
	struct vita_motion *vm = dev_get_drvdata(dev);

	if (vm->is_icm) {
		icm_stop(vm);
		if (vm->status)
			gpiod_set_value(vm->status, 0);
		reset_control_assert(vm->rst);
	} else {
		vm_power_off(vm);
	}
	return 0;
}

static int vm_resume(struct device *dev)
{
	struct vita_motion *vm = dev_get_drvdata(dev);
	int ret;

	if (vm->is_icm) {
		ret = icm_probe_hw(vm);
		if (ret)
			return ret;
		mutex_lock(&vm->run_lock);
		if (vm->users)
			ret = icm_start(vm);
		mutex_unlock(&vm->run_lock);
		return ret;
	}
	ret = vm_power_on(vm);
	if (ret)
		return ret;
	mutex_lock(&vm->run_lock);
	if (vm->users)
		ret = vm_run(vm);
	mutex_unlock(&vm->run_lock);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vm_pm_ops, vm_suspend, vm_resume);

static const struct of_device_id vm_of_match[] = {
	{ .compatible = "sony,vita-motion" },
	{ }
};
MODULE_DEVICE_TABLE(of, vm_of_match);

static struct platform_driver vm_driver = {
	.driver = {
		.name = "vita-motion",
		.of_match_table = vm_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.pm = pm_sleep_ptr(&vm_pm_ops),
	},
	.probe = vm_probe,
};
module_platform_driver(vm_driver);

MODULE_DESCRIPTION("PlayStation Vita motion sensors (Barkley)");
MODULE_LICENSE("GPL");
