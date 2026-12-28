// SPDX-License-Identifier: GPL-2.0
/*
 * PlayStation Vita IFTU2 [the Vita hardware notes, IFTU2]: the image format unit no display scans
 * out, run memory to memory as SceLowio's ksceIftuCsc runs it, for the cameras and the video
 * decoder. One job at a time: vita_iftu2_start() from any context (a busy unit refuses),
 * vita_iftu2_run() waits for it. Users name it with a sony,iftu2 phandle.
 */

#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/soc/sony/vita-iftu2.h>
#include <linux/spinlock.h>
#include <linux/wait.h>

#include "vita-iftu2.h"

/* bank 0 */
#define IFTU_START		0x00
#define IFTU_STATUS		0x40
#define IFTU_UPDATE		0x50
#define IFTU_INT_ENABLE		0x58
#define IFTU_ALPHA		0x8c
#define IFTU_CSC(n)		(0x104 + (n) * 4)
#define IFTU_PERIOD		0x180
#define IFTU_SRC(n)		(0x200 + (n) * 4)
#define IFTU_SRC_FORMAT		0x240
#define IFTU_SRC_WIDTH		0x244
#define IFTU_SRC_HEIGHT		0x248
#define IFTU_SRC_LEFTOVER	0x254		/* SceIftuFrameBuf's leftover_stride */
#define IFTU_SRC_ALIGN		0x258		/* and leftover_align */
#define IFTU_DST(n)		(0x280 + (n) * 4)
#define IFTU_DST_FORMAT		0x2a0
#define IFTU_DST_WIDTH		0x2a4
#define IFTU_DST_HEIGHT		0x2a8
#define IFTU_DST_LEFTOVER	0x2b4		/* plane 0's bytes past the picture a line */
#define IFTU_DST_ALIGN		0x2b8		/* the chroma planes': Sony's (width >> 1) & 0xf */
#define IFTU_SCALE_X		0x2c0
#define IFTU_SCALE_Y		0x2c4
#define IFTU_UNIT_SCALE		0x10000

#define PERV_IFTU		0x88	/* ScePervasiveReset and ScePervasiveGate */

/*
 * ksceIftuCsc's two matrices (+0x104-+0x168), as SceCamera's 4:2:0 job and SceAvcodec's VIP job
 * pass them: YCbCr to RGB and back, BT.601 limited range, with 10-bit clamps
 */
static const u16 vita_iftu2_csc[] = {
	0x040, 0x202, 0x254, 0x000, 0x331, 0x254, 0xf38, 0xe60, 0x254, 0x408, 0x000,
	0x040, 0x202, 0x083, 0x102, 0x032, 0xfb4, 0xf6c, 0x0e0, 0x0e0, 0xf44, 0xfdc,
	0x3af, 0x040, 0x3c3, 0x040,
};

struct vita_iftu2 {
	struct device *dev;
	void __iomem *regs;
	int irq;
	spinlock_t lock;
	bool busy;			/* under lock */
	bool quiesced;			/* block new jobs across PERV_IFTU reset; under lock */
	bool in_reset;			/* skip MMIO in abort while reset is asserted; under lock */
	void (*done)(void *ctx);	/* the running job's; under lock */
	void *ctx;
	wait_queue_head_t idle;
	struct mutex run_lock;		/* vita_iftu2_run's job and completion */
	struct completion run_done;
	u32 last_status;		/* the last job's IFTU_STATUS */
};

static DEFINE_MUTEX(vita_iftu2_global_lock);
static struct vita_iftu2 *vita_iftu2_global;

static bool vita_iftu2_rgb(u32 format)
{
	return format == VITA_IFTU2_FMT_RGBA || format == VITA_IFTU2_FMT_BGRA;
}

static u32 vita_iftu2_pitch(const struct vita_iftu2_job *job)
{
	if (job->dst_pitch)
		return job->dst_pitch;
	return vita_iftu2_rgb(job->dst_format) ? job->width * 4 : job->width;
}

/*
 * Three planes: the 4:2:0 chroma rows IFTU2 writes are a multiple of 16 bytes (a 432-wide
 * picture's 224, Sony's padding of 8; DevKit omx5), so the lines are the width rounded up to 32
 * and both paddings follow from it
 */
static int vita_iftu2_check(struct vita_iftu2 *iftu, const struct vita_iftu2_job *job)
{
	u32 pitch = vita_iftu2_pitch(job);
	bool ok;

	if (vita_iftu2_rgb(job->dst_format))
		ok = pitch >= job->width * 4;
	else if (job->dst_format == VITA_IFTU2_FMT_NV12)
		ok = pitch == job->width;
	else if (job->dst_format == VITA_IFTU2_FMT_VNZ_AVC)
		ok = pitch >= job->width && !(pitch & 15);
	else
		ok = pitch == ALIGN(job->width, 32);
	if (job->width & 15 || !ok) {
		dev_err(iftu->dev, "job %ux%u, format %#x, pitch %u: not one IFTU2 takes\n",
			job->width, job->height, job->dst_format, pitch);
		return -EINVAL;
	}
	return 0;
}

/* Under iftu->lock */
static void vita_iftu2_program(struct vita_iftu2 *iftu, const struct vita_iftu2_job *job)
{
	void __iomem *r = iftu->regs;
	bool rgb = vita_iftu2_rgb(job->dst_format);
	u32 pad = vita_iftu2_pitch(job) - job->width * (rgb ? 4 : 1);
	unsigned int i;

	writel(1, r + IFTU_PERIOD);
	for (i = 0; i < ARRAY_SIZE(vita_iftu2_csc); i++)
		writel(vita_iftu2_csc[i], r + IFTU_CSC(i));
	writel(0xff, r + IFTU_ALPHA);
	for (i = 0; i < 3; i++)
		writel(job->src[i], r + IFTU_SRC(i));
	writel(job->src_format, r + IFTU_SRC_FORMAT);
	writel(job->width, r + IFTU_SRC_WIDTH);
	writel(job->height, r + IFTU_SRC_HEIGHT);
	writel(0, r + IFTU_SRC_LEFTOVER);
	writel(0, r + IFTU_SRC_ALIGN);
	for (i = 0; i < 3; i++)
		writel(job->dst[i], r + IFTU_DST(i));
	writel(job->dst_format, r + IFTU_DST_FORMAT);
	writel(job->width, r + IFTU_DST_WIDTH);
	writel(job->height, r + IFTU_DST_HEIGHT);
	writel(pad, r + IFTU_DST_LEFTOVER);
	writel(rgb || job->dst_format == VITA_IFTU2_FMT_NV12 ? 0 :
	       job->dst_format == VITA_IFTU2_FMT_VNZ_AVC ? pad : pad / 2, r + IFTU_DST_ALIGN);
	writel(IFTU_UNIT_SCALE, r + IFTU_SCALE_X);
	writel(IFTU_UNIT_SCALE, r + IFTU_SCALE_Y);
	writel(3, r + IFTU_UPDATE);
	writel(0x108, r + IFTU_INT_ENABLE);
	writel(1, r + IFTU_START);
}

/* -EBUSY while another job runs; done() is called from the interrupt once this one ends */
int vita_iftu2_start(struct vita_iftu2 *iftu, const struct vita_iftu2_job *job,
		     void (*done)(void *ctx), void *ctx)
{
	unsigned long flags;
	int ret = vita_iftu2_check(iftu, job);

	if (ret)
		return ret;
	spin_lock_irqsave(&iftu->lock, flags);
	if (iftu->busy || iftu->quiesced) {
		spin_unlock_irqrestore(&iftu->lock, flags);
		return -EBUSY;
	}
	iftu->busy = true;
	iftu->done = done;
	iftu->ctx = ctx;
	vita_iftu2_program(iftu, job);
	spin_unlock_irqrestore(&iftu->lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(vita_iftu2_start);

static void vita_iftu2_run_done(void *ctx)
{
	complete(ctx);
}

void vita_iftu2_abort(struct vita_iftu2 *iftu)
{
	unsigned long flags;

	spin_lock_irqsave(&iftu->lock, flags);
	if (!iftu->in_reset) {
		writel(0, iftu->regs + IFTU_INT_ENABLE);
		writel(0, iftu->regs + IFTU_START);
		writel(0, iftu->regs + IFTU_STATUS);
		readl(iftu->regs + IFTU_STATUS);
	}
	iftu->busy = false;
	iftu->done = NULL;
	iftu->ctx = NULL;
	spin_unlock_irqrestore(&iftu->lock, flags);
	synchronize_irq(iftu->irq);
	wake_up_all(&iftu->idle);
}
EXPORT_SYMBOL_GPL(vita_iftu2_abort);

/*
 * Block new IFTU2 jobs, let any in-flight job finish (or abort it), and mask
 * the IRQ across a caller-performed PERV_RESET + PERV_IFTU pulse.
 * Must be paired with vita_iftu2_resume().
 */
void vita_iftu2_quiesce(void)
{
	struct vita_iftu2 *iftu;
	unsigned long flags;
	bool busy;

	mutex_lock(&vita_iftu2_global_lock);
	iftu = vita_iftu2_global;
	if (!iftu)
		return;
	spin_lock_irqsave(&iftu->lock, flags);
	iftu->quiesced = true;
	busy = iftu->busy;
	spin_unlock_irqrestore(&iftu->lock, flags);
	if (busy && !wait_event_timeout(iftu->idle, !READ_ONCE(iftu->busy),
					msecs_to_jiffies(100))) {
		dev_warn(iftu->dev, "quiesce timed out with job in flight; aborting\n");
		vita_iftu2_abort(iftu);
	}
	disable_irq(iftu->irq);
	spin_lock_irqsave(&iftu->lock, flags);
	iftu->in_reset = true;
	spin_unlock_irqrestore(&iftu->lock, flags);
}
EXPORT_SYMBOL_GPL(vita_iftu2_quiesce);

void vita_iftu2_resume(void)
{
	struct vita_iftu2 *iftu = vita_iftu2_global;
	unsigned long flags;

	if (iftu) {
		writel(0, iftu->regs + IFTU_STATUS);
		readl(iftu->regs + IFTU_STATUS);
		spin_lock_irqsave(&iftu->lock, flags);
		iftu->in_reset = false;
		iftu->quiesced = false;
		spin_unlock_irqrestore(&iftu->lock, flags);
		enable_irq(iftu->irq);
		wake_up_all(&iftu->idle);
	}
	mutex_unlock(&vita_iftu2_global_lock);
}
EXPORT_SYMBOL_GPL(vita_iftu2_resume);

/* IFTU2 takes well under a frame: a job unfinished after 100 ms is an error */
int vita_iftu2_run(struct vita_iftu2 *iftu, const struct vita_iftu2_job *job)
{
	struct completion run_done;
	int ret;

	init_completion(&run_done);
	mutex_lock(&iftu->run_lock);
	while ((ret = vita_iftu2_start(iftu, job, vita_iftu2_run_done, &run_done)) == -EBUSY) {
		if (!wait_event_timeout(iftu->idle,
					!READ_ONCE(iftu->busy) && !READ_ONCE(iftu->quiesced),
					msecs_to_jiffies(100))) {
			ret = -ETIMEDOUT;
			break;
		}
	}
	if (!ret && !wait_for_completion_timeout(&run_done, msecs_to_jiffies(100))) {
		vita_iftu2_abort(iftu);
		ret = -ETIMEDOUT;
	}
	mutex_unlock(&iftu->run_lock);
	if (ret)
		dev_err(iftu->dev, "job from %#x (format %#x): %d\n", job->src[0], job->src_format,
			ret);
	return ret;
}
EXPORT_SYMBOL_GPL(vita_iftu2_run);

static irqreturn_t vita_iftu2_irq(int irq, void *data)
{
	struct vita_iftu2 *iftu = data;
	void (*done)(void *ctx);
	void *ctx;

	iftu->last_status = readl(iftu->regs + IFTU_STATUS);
	writel(0, iftu->regs + IFTU_STATUS);
	spin_lock(&iftu->lock);
	if (!iftu->busy || !iftu->done) {
		spin_unlock(&iftu->lock);
		return IRQ_NONE;
	}
	done = iftu->done;
	ctx = iftu->ctx;
	iftu->busy = false;
	iftu->done = NULL;
	iftu->ctx = NULL;
	spin_unlock(&iftu->lock);
	wake_up_all(&iftu->idle);
	done(ctx);
	return IRQ_HANDLED;
}

static void vita_iftu2_put(void *data)
{
	put_device(data);
}

/* The sony,iftu2 phandle's unit; the caller is unbound before it */
struct vita_iftu2 *devm_vita_iftu2_get(struct device *dev)
{
	struct device_node *np = of_parse_phandle(dev->of_node, "sony,iftu2", 0);
	struct platform_device *pdev;
	struct vita_iftu2 *iftu;
	int ret;

	if (!np)
		return ERR_PTR(dev_err_probe(dev, -EINVAL, "no sony,iftu2\n"));
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);
	ret = devm_add_action_or_reset(dev, vita_iftu2_put, &pdev->dev);
	if (ret)
		return ERR_PTR(ret);
	iftu = platform_get_drvdata(pdev);
	if (!iftu)
		return ERR_PTR(-EPROBE_DEFER);
	if (!device_link_add(dev, &pdev->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		return ERR_PTR(dev_err_probe(dev, -EINVAL, "no link to IFTU2\n"));
	return iftu;
}
EXPORT_SYMBOL_GPL(devm_vita_iftu2_get);

/* The words SceLowio's ksceIftuCsc writes */
static const u16 vita_iftu2_dump_ranges[][2] = {
	{ 0x000, 0x000 }, { 0x040, 0x040 }, { 0x050, 0x050 }, { 0x058, 0x058 }, { 0x080, 0x090 },
	{ 0x100, 0x168 }, { 0x180, 0x180 }, { 0x200, 0x208 }, { 0x220, 0x228 }, { 0x240, 0x26c },
	{ 0x280, 0x288 }, { 0x2a0, 0x2b8 }, { 0x2c0, 0x2d4 },
};


/* Pervasive pages other drivers map too: not requested */
static void __iomem *vita_iftu2_map_shared(struct platform_device *pdev, const char *name)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!res)
		return IOMEM_ERR_PTR(-EINVAL);
	return devm_ioremap(&pdev->dev, res->start, resource_size(res)) ?: IOMEM_ERR_PTR(-ENOMEM);
}

static void vita_iftu2_perv_set(void __iomem *reg, u32 bits, bool on)
{
	u32 v = readl(reg);

	writel(on ? v | bits : v & ~bits, reg);
	readl(reg);
}

static void vita_iftu2_clear_global(void *data)
{
	mutex_lock(&vita_iftu2_global_lock);
	if (vita_iftu2_global == data)
		vita_iftu2_global = NULL;
	mutex_unlock(&vita_iftu2_global_lock);
}

static int vita_iftu2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *reset, *gate;
	struct vita_iftu2 *iftu;
	int irq, ret;

	iftu = devm_kzalloc(dev, sizeof(*iftu), GFP_KERNEL);
	if (!iftu)
		return -ENOMEM;
	iftu->dev = dev;
	spin_lock_init(&iftu->lock);
	init_waitqueue_head(&iftu->idle);
	mutex_init(&iftu->run_lock);
	init_completion(&iftu->run_done);

	iftu->regs = devm_platform_ioremap_resource_byname(pdev, "iftu2");
	if (IS_ERR(iftu->regs))
		return PTR_ERR(iftu->regs);
	reset = vita_iftu2_map_shared(pdev, "reset");
	if (IS_ERR(reset))
		return PTR_ERR(reset);
	gate = vita_iftu2_map_shared(pdev, "gate");
	if (IS_ERR(gate))
		return PTR_ERR(gate);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	/* SceLowio's IFTU start: an access before the reset is released aborts, and so do all after */
	mutex_lock(&vita_iftu2_global_lock);
	vita_iftu2_perv_set(gate + PERV_IFTU, 1, true);
	vita_iftu2_perv_set(reset + PERV_IFTU, 1, false);
	writel(0, iftu->regs + IFTU_STATUS);
	iftu->irq = irq;
	ret = devm_request_irq(dev, irq, vita_iftu2_irq, 0, dev_name(dev), iftu);
	if (ret) {
		mutex_unlock(&vita_iftu2_global_lock);
		return ret;
	}
	vita_iftu2_global = iftu;
	mutex_unlock(&vita_iftu2_global_lock);
	ret = devm_add_action_or_reset(dev, vita_iftu2_clear_global, iftu);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, iftu);
	return 0;
}

static const struct of_device_id vita_iftu2_of_match[] = {
	{ .compatible = "sony,vita-iftu2" },
	{ }
};
MODULE_DEVICE_TABLE(of, vita_iftu2_of_match);

static struct platform_driver vita_iftu2_driver = {
	.probe = vita_iftu2_probe,
	.driver = {
		.name = "vita-iftu2",
		.of_match_table = vita_iftu2_of_match,
	},
};
module_platform_driver(vita_iftu2_driver);

MODULE_DESCRIPTION("PlayStation Vita IFTU2, memory to memory");
MODULE_LICENSE("GPL");
