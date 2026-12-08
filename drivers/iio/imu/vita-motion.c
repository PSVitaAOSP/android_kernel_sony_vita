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
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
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

#define SYSCON_CMD_MOTION_POWER	0x887
#define SYSCON_CMD_DEVICE_RESET	0x88f
#define SYSCON_DEVICE_MOTION	2

#define FRAME			59
#define POLL_US			8000	/* SceMotionDev's period, the fastest here */
#define GYRO_US			2000	/* each slot's gyroscope sample */
#define ACCEL_US		10000	/* every fifth slot's accelerometer sample */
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
#define SLOT_FIELD3		BIT(3)

enum { VM_ACCEL, VM_GYRO, VM_SENSORS };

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
	struct iio_dev *iio[VM_SENSORS];
	struct mutex run_lock;		/* the poller and its users */
	unsigned int users;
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
	vm_syscon(vm, SYSCON_CMD_MOTION_POWER, 0, 2);
}

static int vm_power_on(struct vita_motion *vm)
{
	int ret;

	ret = vm_syscon(vm, SYSCON_CMD_MOTION_POWER, 1, 2);
	if (ret)
		return ret;
	gpiod_set_value(vm->boot, 1);
	ret = reset_control_deassert(vm->rst);
	if (ret)
		return ret;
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
		return ret;
	usleep_range(2000, 2100);
	ret = vm_syscon(vm, SYSCON_CMD_DEVICE_RESET, 1 | SYSCON_DEVICE_MOTION << 8, 3);
	msleep(80);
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
	const u8 mode[] = { CMD_MODE, 3, vm->mode }, run[] = { CMD_RUN, 3, 1 };
	int ret;

	mutex_lock(&vm->lock);
	ret = vm_send(vm, mode, sizeof(mode)) ?: vm_send(vm, run, sizeof(run));
	mutex_unlock(&vm->lock);
	return ret;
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
		       (flags & SLOT_ACCEL ? 6 : 0) + (flags & SLOT_FIELD3 ? 6 : 0);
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
		pos += flags & SLOT_FIELD3 ? 6 : 0;
		s[n++].flags = flags;
		newest = seq;
	}
	vm->answers[n]++;
	if (!n || !period_ms)
		return;
	vm_stamp(vm, newest, period_ms * NSEC_PER_MSEC, asked, ts, n);
	for (k = 0; k < VM_SENSORS; k++) {
		struct iio_dev *indio = vm->iio[k];
		struct vm_sensor *sensor = iio_priv(indio);
		unsigned int bit = k == VM_GYRO ? SLOT_GYRO : SLOT_ACCEL;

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
		struct vm_sensor *sensor = iio_priv(vm->iio[k]);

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
		/* the answer comes with this transfer; the request went with the last */
		asked = vm->xfer_end;
		ret = vm_send(vm, req, sizeof(req));
		if (!ret)
			ret = vm_find(vm, CMD_SAMPLES, &d);
		if (ret >= 8)
			vm_samples(vm, d, ret, asked);
		else if (!ret)
			vm->empty++;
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
	if (vm->users++)
		goto out;
	ret = vm_run(vm);
	if (ret)
		goto fail;
	vm->have_last[VM_ACCEL] = vm->have_last[VM_GYRO] = false;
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
	if (!--vm->users) {
		kthread_stop(vm->poller);
		vm->poller = NULL;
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

static ssize_t calibration_read(struct file *f, struct kobject *kobj,
				const struct bin_attribute *attr, char *buf, loff_t off,
				size_t count)
{
	struct vita_motion *vm = dev_get_drvdata(kobj_to_dev(kobj));

	return memory_read_from_buffer(buf, count, &off, vm->calib[0], vm->calib_len[0]);
}
static const BIN_ATTR_RO(calibration, BLOCK_MAX);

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
	sensor->native_us = kind == VM_GYRO ? GYRO_US : ACCEL_US;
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

	ret = vm_power_on(vm);
	if (ret)
		return dev_err_probe(dev, ret, "power on\n");
	ret = devm_add_action_or_reset(dev, vm_power_off_action, vm);
	if (ret)
		return ret;
	ret = vm_start(vm);
	if (ret)
		return ret;

	ret = devm_device_add_group(dev, &vm_group);
	if (ret)
		return ret;
	ret = vm_add_sensor(vm, VM_ACCEL, "vita-motion-accel", vm_accel_channels,
			    ARRAY_SIZE(vm_accel_channels));
	if (ret)
		return ret;
	return vm_add_sensor(vm, VM_GYRO, "vita-motion-gyro", vm_gyro_channels,
			     ARRAY_SIZE(vm_gyro_channels));
}

/*
 * A suspend to RAM cuts the SoC's power and Barkley's (Syscon): Barkley is powered off as at
 * the driver's removal and brought up again as at its probe, sampling again if a buffer is on.
 */
static int vm_suspend(struct device *dev)
{
	vm_power_off(dev_get_drvdata(dev));
	return 0;
}

static int vm_resume(struct device *dev)
{
	struct vita_motion *vm = dev_get_drvdata(dev);
	int ret;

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
