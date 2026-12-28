// SPDX-License-Identifier: GPL-2.0-only
/*
 * The PlayStation Vita's VIP ("Venezia Image Processing"), its video decoder: two big-endian
 * MeP processing units running Sony's firmware (vipimg) out of a 1 MiB block of main memory,
 * which they see at 0x800000 through Pervasive2 +0x100.  Brought up as SceCodecEngineWrapper
 * does (3.65: power-on 0x8100d184, the library's init 0x810040c0, the first start 0x8100a5e4;
 * the Vita hardware notes).
 *
 * The firmware file is vipimg.skprx's segment as the ARM copies it: 64-bit units byte-reversed
 * for the units' big-endian 64-bit bus, so the ARM reads a unit's 32-bit word at offset ^ 4.
 *
 * Decoding follows the library's stream open (0x81004a98) and access-unit submission
 * (0x8100a82c): the units poll the block's stream words and a bitstream ring, take each access
 * unit behind a PES header, and queue the decoded pictures, interrupting the ARM (ID 56) as they
 * go. Their addresses are physical ones; frame memory alone is seen through a window
 * (Pervasive2 +0x110 for CDRAM) at 0x20000000.
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/soc/sony/vita-vid.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/unaligned.h>
#include <drm/drm_mm.h>
#include <drm/psp2sgx_cdram.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-vmalloc.h>

#include "vita-iftu2.h"
#include "vita-media-bus.h"

#define VIP_FIRMWARE		"vita/vipimg.bin"
#define VIP_BLOCK_SIZE		0x100000u
#define VIP_BLOCK_ALIGN		0x400000u	/* as the Vita OS's block, 0x40c00000 */
#define VIP_IMAGE_MAX		0xbf000u	/* what Sony's loader copies */

/* the library's areas in the block (0x81007058, 0x81007074, 0x81007090) */
#define VIP_LOCKS		0xc3500u	/* +0x34, +0x74: each unit's lock word */
#define VIP_STATE		0xc3580u	/* +0 unit 0's state, +0x20 unit 1's; +8, +0x28 commands */
#define VIP_CONFIG		0xc3800u
#define  VIP_CONFIG_TASK	0x00cu		/* the running stream's task */
#define  VIP_CONFIG_BUSY	0x100u		/* bit 7: no stream may open */
#define  VIP_CONFIG_STREAM	0x10cu		/* the stream's parameters (0x8100807c) */
#define  VIP_CONFIG_114		0x114u		/* bit 31 refuses streams without bit 10 */
#define  VIP_CONFIG_ARM_WAITS	0x710u		/* 1 while the ARM sleeps on the interrupt */
#define  VIP_CONFIG_718		0x718u		/* cleared after each wait */
#define  VIP_CONFIG_IRQ_MASK	0x2c4u		/* the units' interrupts to the ARM, under lock 5 */
#define VIP_STATE_READY		1u
#define VIP_STATE_BUSY		2u
#define VIP_STATE_SUSPENDED	5u
/* modes (0x81004310): the units' command word is the mode + 1, then both doorbells */
#define VIP_MODE_SUSPEND	3u	/* to state 5 (0x810082c0) */
#define VIP_MODE_RESUME		4u	/* from state 5 back to 1 or 2 (0x8100a3d0) */
#define VIP_IRQ_MASK		0xfeff0070u	/* Sony's after the start (0x8100a6ba) */

/*
 * A stream's words (0x81004a98): its task (+0 1, +4 its buffer table, +0x10 a 64-bit mask of
 * its buffers, cleared by the units once they have taken it), the table, the engine's view of
 * each buffer, and two stream areas used in turn, each holding 64-byte buffer descriptors.
 */
#define VIP_TASK(s)		(0xbf000u + 0x20 * (s))
#define VIP_TASK_TABLE(s)	(0xbf100u + 0x100 * (s))
#define VIP_ENGINE(s, b)	(0xbf500u + 0x1000 * (s) + 0x40 * (b))
#define VIP_AREA(a)		(0xc4000u + 0x4000 * (a))
#define VIP_CC000		0xcc000u
#define VIP_D9000		0xd9000u
#define VIP_D9400		0xd9400u
#define VIP_DA000		0xda000u
#define VIP_DE000		0xde000u
/* a buffer descriptor: four pointers, each with a valid byte (bits 24-31) in the word before */
#define BUF_LOCK		0x00	/* TAS lock 3's address for the units (0xe310b004) */
#define BUF_BASE		0x04
#define BUF_SIZE		0x08
#define BUF_VALID(n)		(0x10 + 8 * (n))
#define BUF_PTR(n)		(0x14 + 8 * (n))
#define  BUF_VALID_BIT		0x1000000u
#define BUF_RING		0x00	/* the bitstream: pointer 0 the ARM's write position */
#define  BUF_RING_END		0x0c	/* bits 16-23: the stream's end, cleared once the units have it */
#define BUF_WORK0		0x04
#define BUF_WORK1		0x08
#define BUF_0C			0x0c
#define BUF_10			0x10
#define BUF_14			0x14
#define BUF_18			0x18
#define BUF_OUT			0x1c	/* decoded pictures: pointer 0 the units', 1 the ARM's read */
#define ENGINE_20		0x20
/* the library's task slots as the player uses them: the query in 0, the stream after it in 1 */
#define VIP_SLOT_QUERY		0
#define VIP_SLOT_STREAM		1
#define VIP_OUT_ENTRY		0x10	/* +0xc: the picture's description in the block */

/* a stream's memory */
#define VIP_RING_SLACK		0x400u		/* kept free as Sony does (0x8100973c) */
#define VIP_FRAME_GRAIN		0x40000u	/* frame memory's size, in 256 KiB steps */
#define VIP_FRAME_MAX		(64u << 20)
#define VIP_FRAME_ALIGN		(1u << 20)
#define VIP_WINDOW_CDRAM	0x20000000u	/* frame memory in CDRAM, as the units see it */
#define VIP_PES_HEADER		32

/* the interrupt's status bits to the library's events (0x810076f0) */
#define EV_DONE			0x1u		/* status 0-3 */
#define EV_PICTURE		0x2u		/* status 7 */
#define EV_AU			0x4u		/* status 24: an access unit taken */
#define EV_8			0x8u		/* status 15 */
#define EV_ERROR		0x100u		/* status 8-10 */
#define EV_RESET		0x200u		/* status 12 */
#define EV_1000			0x1000u		/* status 14 */
#define EV_2000			0x2000u		/* status 13 */

/* ScePervasiveMailbox: the units' interrupt status, its acknowledge, their doorbells */
#define MBOX_STATUS(u)		(0x050 + 4 * (u))
#define MBOX_ACK(u)		(0x0d0 + 4 * (u))
#define MBOX_DOORBELL(u)	(0x150 + 4 * (u))

/* ScePervasiveTas0-7: a lock reads 1 while another holds it, 0 when taken */
#define TAS_LOCK(n)		((n) * 0x1000)
#define VIP_TAS_LOCKS		0
#define VIP_TAS_STREAM		2
#define VIP_TAS_AREA		3		/* the stream area's descriptors */
#define VIP_TAS_CONFIG		5

#define GATE_VIP		0x34
#define BASECLK_VIP		0x30
#define  BASECLK_VIP_111MHZ	4		/* the fastest at the boot voltage (ScePower) */
#define  BASECLK_VIP_222MHZ	6		/* requires VDDC VID +0x60 (power.skprx) */

/* SMC 0x111: a reset the secure world keeps, named by the page offset's low 12 bits */
#define SMC_RESET		0x111
#define  SMC_RESET_VIP_BUS	0x180

/* Pervasive2: the units' window onto the block and their bus set-up (0x8100a55c, 0x8100d184) */
#define P2_BLOCK		0x100
#define P2_WINDOW_CDRAM		0x110		/* frame memory's PA, the units' 0x20000000 */
#define P2_WINDOW_MAIN		0x114		/* the same in main memory, at the units' 0 */
#define P2_118			0x118
#define P2_11C			0x11c
#define P2_120			0x120
#define P2_200			0x200
#define P2_REGION(n)		(0x204 + 4 * (n))	/* fenced start, block start, end, fenced end */
#define P2_IFTU_CDRAM		0xf60		/* frame memory's PA for IFTU2's reads of the VIP format */
#define P2_F68			0xf68
#define P2_F6C			0xf6c
#define P2_F70			0xf70

struct vip_ctx;

struct vita_vip {
	struct device *dev;
	void __iomem *mbox, *tas, *gate, *baseclk, *p2;
	struct reset_control *reset;
	struct regulator *vddc;
	u32 vddc_uv_111;
	u32 vddc_uv_222;
	int irq;
	void *block;
	phys_addr_t block_pa;
	const struct firmware *fw;
	bool on;
	struct mutex lock;

	spinlock_t events_lock;
	u32 events;		/* the library's events, as its interrupt handler sets them */
	wait_queue_head_t wait;

	/* the stream */
	struct drm_mm_node frame;	/* frame memory in CDRAM */
	phys_addr_t frame_pa;
	u32 frame_size;
	u32 width, height, refs;	/* the query's picture size and references */
	u32 last_w, last_h, last_refs, last_len;	/* cached query result */
	void *frame_va;
	struct vita_iftu2 *iftu2;
	void *work[2];			/* buffers 4 and 8 */
	dma_addr_t work_pa[2];
	u32 work_size;			/* each half's */
	void *ring;			/* buffer 0 */
	dma_addr_t ring_pa;
	u32 ring_size;
	u32 area;			/* the stream area in use */
	bool open;

	/* the V4L2 decoder */
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m;
	struct mutex vdev_lock;		/* ioctls and both queues; before lock */
	struct vip_ctx *ctx;		/* the open decoder; set under lock */
};

static u32 block_read(struct vita_vip *vip, u32 off)
{
	return READ_ONCE(*(u32 *)(vip->block + (off ^ 4)));
}

static void block_write(struct vita_vip *vip, u32 off, u32 value)
{
	WRITE_ONCE(*(u32 *)(vip->block + (off ^ 4)), value);
}

static u32 area_read(struct vita_vip *vip, u32 buf, u32 off)
{
	return block_read(vip, vip->area + 0x40 * buf + off);
}

static void area_write(struct vita_vip *vip, u32 buf, u32 off, u32 value)
{
	block_write(vip, vip->area + 0x40 * buf + off, value);
}

static u32 vip_smc(u32 service, u32 arg0, u32 arg1)
{
	register u32 r0 asm("r0") = arg0;
	register u32 r1 asm("r1") = arg1;
	register u32 r12 asm("r12") = service;

	asm volatile(".arch_extension sec\n\tsmc #0"
		     : "+r"(r0) : "r"(r1), "r"(r12) : "r2", "r3", "memory");
	return r0;
}

static int tas_take(struct vita_vip *vip, unsigned int n)
{
	unsigned int i;
	u32 v;

	for (i = 0; i < 8; i++) {
		if (readl(vip->tas + TAS_LOCK(n)) != 1)
			return 0;
		cpu_relax();
	}
	return readl_poll_timeout(vip->tas + TAS_LOCK(n), v, v != 1, 25, 100000);
}

static void tas_give(struct vita_vip *vip, unsigned int n)
{
	writel(0, vip->tas + TAS_LOCK(n));
}

static void vip_dec_irq(struct vita_vip *vip);

static irqreturn_t vip_irq(int irq, void *data)
{
	static const struct { u32 status, event; } map[] = {
		{ 0xf, EV_DONE }, { BIT(7), EV_PICTURE }, { BIT(24), EV_AU }, { BIT(15), EV_8 },
		{ 0x700, EV_ERROR }, { BIT(12), EV_RESET }, { BIT(14), EV_1000 },
		{ BIT(13), EV_2000 },
	};
	struct vita_vip *vip = data;
	u32 st = readl(vip->mbox + MBOX_STATUS(0)), ev = 0;
	unsigned int i;

	if (!st)
		return IRQ_NONE;
	for (i = 0; i < ARRAY_SIZE(map); i++)
		if (st & map[i].status)
			ev |= map[i].event;
	writel(st, vip->mbox + MBOX_ACK(0));
	spin_lock(&vip->events_lock);
	vip->events |= ev;
	spin_unlock(&vip->events_lock);
	wake_up(&vip->wait);
	vip_dec_irq(vip);
	return IRQ_HANDLED;
}

static int vip_mode(struct vita_vip *vip, u32 val);
static int vip_stream_close(struct vita_vip *vip);

/*
 * Sony's stop (hook 0x2c): the units suspended (mode 3, both states 5), then the power-down
 * (0x8100d254): both resets and the clock; the gate and the bus stay on.
 */
static void vip_off(struct vita_vip *vip)
{
	if (vip->on) {
		if (vip->open && vip_stream_close(vip))
			dev_warn(vip->dev, "the units did not close the stream\n");
		if (vip_mode(vip, VIP_MODE_SUSPEND))
			dev_warn(vip->dev, "the units did not suspend\n");
		disable_irq(vip->irq);
	}
	vip->open = false;
	reset_control_assert(vip->reset);
	vip_smc(SMC_RESET, SMC_RESET_VIP_BUS, 1);
	writel(0, vip->baseclk + BASECLK_VIP);
	if (vip->vddc_uv_111) {
		int ret = regulator_set_voltage(vip->vddc, vip->vddc_uv_111, 1200000);

		if (ret)
			dev_warn(vip->dev, "cannot lower vddc to %u uV (%d)\n",
				 vip->vddc_uv_111, ret);
	}
	vip->on = false;
}

static int vip_on(struct vita_vip *vip)
{
	static const u32 config[][2] = {
		{ 0x008, 0xe310a004 }, { 0x2c8, 0xe310d004 }, { VIP_CONFIG_IRQ_MASK, 0xffffffff },
		{ 0x028, 0x80000 },
		{ 0x13c, 0x22 }, { 0x148, 0x108080 }, { 0x14c, 1 }, { 0x154, 0 }, { 0x158, 0 },
		{ 0x33c, 0x22 }, { 0x348, 0x108080 }, { 0x34c, 1 }, { 0x354, 0 }, { 0x358, 0 },
	};
	u32 s0, s1, i;
	int ret;

	if (!vip->fw) {
		const struct firmware *fw;

		ret = request_firmware(&fw, VIP_FIRMWARE, vip->dev);
		if (ret) {
			dev_err(vip->dev, "no %s (vipimg.skprx's segment, ARM order): %d\n",
				VIP_FIRMWARE, ret);
			return ret;
		}
		if (fw->size > VIP_IMAGE_MAX || fw->size & 7) {
			dev_err(vip->dev, "%s: %zu bytes, not a vipimg segment\n",
				VIP_FIRMWARE, fw->size);
			release_firmware(fw);
			return -EINVAL;
		}
		vip->fw = fw;
	}
	reset_control_assert(vip->reset);
	memset(vip->block, 0, VIP_BLOCK_SIZE);
	memcpy(vip->block, vip->fw->data, vip->fw->size);
	/* the media bus: the boot loader's power change leaves it down */
	ret = vita_media_bus_start(vip->dev);
	if (ret)
		return ret;
	writel(0xffffffff, vip->mbox + MBOX_STATUS(0));
	writel(0xffffffff, vip->mbox + MBOX_STATUS(1));

	/* power-on (0x8100d184) */
	writel(readl(vip->gate + GATE_VIP) | 1, vip->gate + GATE_VIP);
	ret = vip_smc(SMC_RESET, SMC_RESET_VIP_BUS, 0);
	if (ret == 1)
		dev_dbg(vip->dev, "SMC 0x111 deasserted (prev 1)\n");
	else if (ret)
		dev_warn(vip->dev, "SMC 0x111 returned %#x\n", ret);
	writel(vip->block_pa, vip->p2 + P2_BLOCK);
	if (vip->frame_va) {
		writel(vip->frame_pa, vip->p2 + P2_WINDOW_CDRAM);
		writel(0, vip->p2 + P2_118);
		writel(vip->frame_pa, vip->p2 + P2_IFTU_CDRAM);
	} else {
		writel(0, vip->p2 + P2_WINDOW_MAIN);
		writel(0, vip->p2 + P2_11C);
	}
	dmb(sy);
	writel(0, vip->p2 + P2_F6C);
	writel(0, vip->p2 + P2_F68);
	writel(0x1d000000, vip->p2 + P2_120);
	writel(0x1d000000, vip->p2 + P2_F70);
	writel(0x1d001100, vip->p2 + P2_200);
	/*
	 * The units reach no memory inside the fenced range but the block: the Vita OS fences its
	 * kernel (sysmem region 1, 0x40200000-0x42600000) and gives them buffers outside it. Ours
	 * come from anywhere in main memory, so only the block is named.
	 */
	writel(vip->block_pa, vip->p2 + P2_REGION(0));
	writel(vip->block_pa, vip->p2 + P2_REGION(1));
	writel(vip->block_pa + VIP_BLOCK_SIZE, vip->p2 + P2_REGION(2));
	writel(vip->block_pa + VIP_BLOCK_SIZE, vip->p2 + P2_REGION(3));
	dmb(sy);
	if (vip->vddc_uv_222) {
		ret = regulator_set_voltage(vip->vddc, vip->vddc_uv_222, 1200000);
		if (ret) {
			dev_warn(vip->dev, "cannot raise vddc to %u uV (%d), staying at 111 MHz\n",
				 vip->vddc_uv_222, ret);
			writel(BASECLK_VIP_111MHZ, vip->baseclk + BASECLK_VIP);
		} else {
			writel(BASECLK_VIP_222MHZ, vip->baseclk + BASECLK_VIP);
		}
	} else {
		writel(BASECLK_VIP_111MHZ, vip->baseclk + BASECLK_VIP);
	}

	/* the library's init (0x810040c0): the block's words, then the units out of reset */
	block_write(vip, VIP_LOCKS + 0x34, 0xe3108004);
	block_write(vip, VIP_LOCKS + 0x74, 0xe3108004);
	for (i = 0; i < ARRAY_SIZE(config); i++)
		block_write(vip, VIP_CONFIG + config[i][0], config[i][1]);
	wmb();
	reset_control_deassert(vip->reset);

	/* both units ready, or both busy (0x8100a5e4) */
	ret = read_poll_timeout(block_read, s0, (s0 == VIP_STATE_READY || s0 == VIP_STATE_BUSY) &&
				block_read(vip, VIP_STATE + 0x20) == s0, 1000, 1000000, false,
				vip, VIP_STATE);
	s1 = block_read(vip, VIP_STATE + 0x20);
	if (ret) {
		dev_err(vip->dev, "the units did not start: state %#x %#x, status %#x %#x\n",
			s0, s1, readl(vip->mbox + MBOX_STATUS(0)), readl(vip->mbox + MBOX_STATUS(1)));
		vip_off(vip);
		return ret;
	}
	ret = tas_take(vip, VIP_TAS_CONFIG);
	if (ret) {
		dev_err(vip->dev, "lock %d stays taken\n", VIP_TAS_CONFIG);
		vip_off(vip);
		return ret;
	}
	block_write(vip, VIP_CONFIG + VIP_CONFIG_IRQ_MASK, VIP_IRQ_MASK);
	tas_give(vip, VIP_TAS_CONFIG);
	vip->events = 0;
	enable_irq(vip->irq);
	vip->on = true;
	dev_dbg(vip->dev, "started: state %u %u, firmware words %#x %#x\n", s0, s1,
		 block_read(vip, 0x83004), block_read(vip, 0x82ff8));
	return 0;
}

/* a buffer descriptor (0x81003f8c): the ARM's pointers valid as the kind's bits say */
static void vip_buffer(struct vita_vip *vip, u32 buf, u32 base, u32 size, u32 kind)
{
	unsigned int n;

	area_write(vip, buf, BUF_LOCK, 0xe310b004);
	area_write(vip, buf, BUF_BASE, base);
	area_write(vip, buf, BUF_SIZE, size);
	area_write(vip, buf, 0xc, 0);
	for (n = 0; n < 4; n++) {
		area_write(vip, buf, BUF_VALID(n), base && kind & BIT(n) ? BUF_VALID_BIT : 0);
		area_write(vip, buf, BUF_PTR(n), base);
	}
	for (n = 0x30; n < 0x40; n += 4)
		area_write(vip, buf, n, 0);
}

static void vip_engine(struct vita_vip *vip, u32 s, u32 b, const u32 *w, unsigned int n)
{
	unsigned int i;

	for (i = 0; i < 16; i++)
		block_write(vip, VIP_ENGINE(s, b) + 4 * i, i < n ? w[i] : 0);
}

/* a task: its table, then the 64-bit mask of the engines it uses */
static void vip_task(struct vita_vip *vip, u32 s, u64 mask)
{
	unsigned int i;

	block_write(vip, VIP_TASK(s), 1);
	block_write(vip, VIP_TASK(s) + 4, vip->block_pa + VIP_TASK_TABLE(s));
	for (i = 8; i < 0x20; i += 4)
		block_write(vip, VIP_TASK(s) + i, i == 0x10 ? lower_32_bits(mask) :
						  i == 0x14 ? upper_32_bits(mask) : 0);
	for (i = 0; i < 64; i++)
		if (mask & BIT_ULL(i))
			block_write(vip, VIP_TASK_TABLE(s) + 4 * i,
				    vip->block_pa + VIP_ENGINE(s, i));
}

static bool vip_task_taken(struct vita_vip *vip, u32 s)
{
	return !block_read(vip, VIP_TASK(s) + 0x10) && !block_read(vip, VIP_TASK(s) + 0x14);
}

/*
 * The finished query's retirement (0x81003b8c): its task's bit 0 cleared and the units' task
 * pointer emptied under lock 2, before the stream's task takes it.
 */
static int vip_task_retire(struct vita_vip *vip, u32 s)
{
	int ret;

	if (!vip_task_taken(vip, s))
		return -EBUSY;
	block_write(vip, VIP_TASK(s), block_read(vip, VIP_TASK(s)) & ~1u);
	ret = tas_take(vip, VIP_TAS_STREAM);
	if (ret)
		return ret;
	block_write(vip, VIP_CONFIG + VIP_CONFIG_TASK, 0);
	tas_give(vip, VIP_TAS_STREAM);
	return 0;
}

/*
 * The work memory and the ring for a picture size and its references, as Sony's 0x8100cf70: the
 * tier follows the references' bytes (YUV 4:2:0) and one picture's. Work is split into halves.
 */
static int vip_sizes(struct vita_vip *vip, u32 *work, u32 *ring)
{
	u32 w = vip->width, h = vip->height, refs = vip->refs ?: 1, frame, all;

	if (w < 0x40 || w > 0x780 || h < 0x40 || h > 0x440 || refs > 16) {
		dev_err(vip->dev, "no decoder for %ux%u with %u references\n", w, h, refs);
		return -EINVAL;
	}
	frame = w * h * 3 / 2;
	all = w * h * 3 * refs / 2;
	if (all <= 0x1bd800 && frame <= 0x4a400) {
		*work = 0x140000 / 2;
		*ring = 0x80000;
	} else if (all <= 0x697800 && frame <= 0x151800) {
		*work = 0x400000 / 2;
		*ring = 0x100000;
	} else if (all <= 0xc00000) {
		*work = 0x700000 / 2;
		*ring = 0x200000;
	} else {
		dev_err(vip->dev, "no decoder for %ux%u with %u references\n", w, h, refs);
		return -EINVAL;
	}
	return 0;
}

/* CONFIG +0x72c for the ring's size (0x8100cf40) */
static u32 vip_ring_limit(u32 ring)
{
	if (ring <= 0x17e80)
		return ring - 0x10;
	if (ring <= 0x80000)
		return 0x17e80;
	if (ring <= 0x100000)
		return 0xa8c00;
	return 0x17e800;
}

/*
 * The first stream's open, as 0x81004a98 does it for AVC (kind 2: buffers 0, 1 and 0x20) with
 * the parameters 0x8100807c passes; the units take it from CONFIG +0xc.
 */
static int vip_stream_open(struct vita_vip *vip)
{
	static const u32 locks[][2] = {
		{ 0x00, 0x80000000 }, { 0x04, 0 }, { 0x08, 0 }, { 0x0c, 0x80000000 }, { 0x10, 0 },
		{ 0x14, 0 }, { 0x24, 0x80000000 }, { 0x28, 0 }, { 0x2c, 0 },
	};
	u32 pa = vip->block_pa, a;
	bool taken;
	int ret;

	if (block_read(vip, VIP_CONFIG + VIP_CONFIG_BUSY) & 0x80 ||
	    block_read(vip, VIP_CONFIG + VIP_CONFIG_114) & BIT(31)) {
		dev_err(vip->dev, "the units take no stream: CONFIG +0x100 %#x, +0x114 %#x\n",
			block_read(vip, VIP_CONFIG + VIP_CONFIG_BUSY),
			block_read(vip, VIP_CONFIG + VIP_CONFIG_114));
		return -EBUSY;
	}
	block_write(vip, VIP_CONFIG + VIP_CONFIG_STREAM, 0x28072);
	block_write(vip, VIP_CONFIG + 0x110, 0x11);
	block_write(vip, VIP_CONFIG + 0x118, 0);
	block_write(vip, VIP_CONFIG + 0x728, 0x1000);
	block_write(vip, VIP_CONFIG + 0x72c, vip_ring_limit(vip->ring_size));
	ret = tas_take(vip, VIP_TAS_STREAM);
	if (ret)
		return ret;
	block_write(vip, VIP_CONFIG + 0x120, 0x80000000);
	block_write(vip, VIP_CONFIG + 0x124, 0);
	block_write(vip, VIP_CONFIG + 0x140, 0x80000000);
	block_write(vip, VIP_CONFIG + 0x144, 0);
	tas_give(vip, VIP_TAS_STREAM);
	ret = tas_take(vip, VIP_TAS_LOCKS);
	if (ret)
		return ret;
	for (a = 0; a < ARRAY_SIZE(locks); a++)
		block_write(vip, VIP_LOCKS + locks[a][0], locks[a][1]);
	tas_give(vip, VIP_TAS_LOCKS);

	/* the library starts on area 0 and turns to the other before each open */
	vip->area = VIP_AREA(1);
	vip_buffer(vip, BUF_18, pa + VIP_D9400, 0x200, 2);
	vip_buffer(vip, BUF_10, pa + VIP_DE000, 0x4000, 0);
	vip_buffer(vip, BUF_OUT, pa + VIP_D9000, 0x200, 2);
	vip_buffer(vip, BUF_0C, 0, 0, 2);
	vip_buffer(vip, BUF_RING, vip->ring_pa, vip->ring_size, 1);
	vip_buffer(vip, BUF_WORK0, vip->work_pa[0], vip->work_size, 0);
	vip_buffer(vip, BUF_WORK1, vip->work_pa[1], vip->work_size, 0);
	vip_buffer(vip, BUF_14, pa + VIP_DA000, 0x4000, 0);

	/* the task: engines 0, 1 and 0x20 (kind 2) */
	vip_task(vip, VIP_SLOT_STREAM, BIT_ULL(0) | BIT_ULL(1) | BIT_ULL(ENGINE_20));
	a = pa + vip->area;
	{
		const u32 e0[] = { 0x144000, 0x1010000, a, a + 0x100, a + 0x400 };
		const u32 e1[] = { 0x184000, 0x1010000, a + 0x100, a + 0x400, a + 0x200, a + 0x500 };
		const u32 e20[] = { 0x344000, 0x1010000, a + 0x200, a + 0x500, a + 0x300, a + 0x600,
				    a + 0x700, VIP_WINDOW_CDRAM, vip->frame_size,
				    a + 0x2000, 0x2000,
				    pa + VIP_CC000, 0xc8b0 };

		vip_engine(vip, VIP_SLOT_STREAM, 0, e0, ARRAY_SIZE(e0));
		vip_engine(vip, VIP_SLOT_STREAM, 1, e1, ARRAY_SIZE(e1));
		vip_engine(vip, VIP_SLOT_STREAM, ENGINE_20, e20, ARRAY_SIZE(e20));
	}
	wmb();
	ret = vip_task_retire(vip, VIP_SLOT_QUERY);
	if (ret)
		return ret;
	block_write(vip, VIP_CONFIG + VIP_CONFIG_TASK, pa + VIP_TASK(VIP_SLOT_STREAM));
	ret = read_poll_timeout(vip_task_taken, taken, taken, 1000, 1000000, false, vip,
				VIP_SLOT_STREAM);
	if (ret) {
		dev_err(vip->dev, "the units did not take the stream: task mask %#x %#x\n",
			block_read(vip, VIP_TASK(VIP_SLOT_STREAM) + 0x10),
			block_read(vip, VIP_TASK(VIP_SLOT_STREAM) + 0x14));
		return ret;
	}
	vip->open = true;
	return 0;
}

static bool vip_close_done(struct vita_vip *vip)
{
	return vip_task_taken(vip, VIP_SLOT_QUERY) &&
	       (block_read(vip, VIP_ENGINE(VIP_SLOT_QUERY, 0)) & 0xff) == 1 &&
	       (block_read(vip, VIP_ENGINE(VIP_SLOT_QUERY, 1)) & 0xff) == 1 &&
	       (block_read(vip, VIP_ENGINE(VIP_SLOT_QUERY, ENGINE_20)) & 0xff) == 1;
}

/*
 * The stream's close (0x81005308), Sony's delete before its suspend: command 0x2010000 to the
 * stream's engines in the free slot, the stream's task retired and the close's in its place.
 * A start after a suspend with the stream left open never comes up.
 */
static int vip_stream_close(struct vita_vip *vip)
{
	static const u32 close[] = { 0x84000, 0x2010000 };
	bool done;
	int ret;

	vip_task(vip, VIP_SLOT_QUERY, BIT_ULL(0) | BIT_ULL(1) | BIT_ULL(ENGINE_20));
	vip_engine(vip, VIP_SLOT_QUERY, 0, close, ARRAY_SIZE(close));
	vip_engine(vip, VIP_SLOT_QUERY, 1, close, ARRAY_SIZE(close));
	vip_engine(vip, VIP_SLOT_QUERY, ENGINE_20, close, ARRAY_SIZE(close));
	wmb();
	ret = vip_task_retire(vip, VIP_SLOT_STREAM);
	if (ret)
		return ret;
	block_write(vip, VIP_CONFIG + VIP_CONFIG_TASK, vip->block_pa + VIP_TASK(VIP_SLOT_QUERY));
	ret = read_poll_timeout(vip_close_done, done, done, 1000, 1000000, false, vip);
	if (ret) {
		dev_err(vip->dev, "close: engines %#x %#x %#x\n",
			block_read(vip, VIP_ENGINE(VIP_SLOT_QUERY, 0)),
			block_read(vip, VIP_ENGINE(VIP_SLOT_QUERY, 1)),
			block_read(vip, VIP_ENGINE(VIP_SLOT_QUERY, ENGINE_20)));
		return ret;
	}
	block_write(vip, VIP_CONFIG + VIP_CONFIG_114, 0);
	ret = tas_take(vip, VIP_TAS_AREA);
	if (ret)
		return ret;
	area_write(vip, BUF_RING, BUF_RING_END, area_read(vip, BUF_RING, BUF_RING_END) & 0xffff);
	tas_give(vip, VIP_TAS_AREA);
	vip->open = false;
	return 0;
}

static bool vip_query_done(struct vita_vip *vip)
{
	return vip_task_taken(vip, VIP_SLOT_QUERY) &&
	       block_read(vip, VIP_ENGINE(VIP_SLOT_QUERY, ENGINE_20)) & 0xff;
}

/*
 * QueryDecoderMemSize's question to engine 0x20 (0x81004834): the frame memory a stream of
 * this size and number of references needs. Word 0's low byte comes back 1 with the size in
 * word 5.
 */
static int vip_query(struct vita_vip *vip, u32 width, u32 height, u32 refs, u32 *size)
{
	const u32 q[] = { 0x144000, 0x3020000, width, height, refs };
	u32 st;
	bool done;
	int ret;

	if (block_read(vip, VIP_CONFIG + VIP_CONFIG_BUSY) & 0x80)
		return -EBUSY;
	vip_task(vip, VIP_SLOT_QUERY, BIT_ULL(ENGINE_20));
	vip_engine(vip, VIP_SLOT_QUERY, ENGINE_20, q, ARRAY_SIZE(q));
	wmb();
	block_write(vip, VIP_CONFIG + VIP_CONFIG_TASK, vip->block_pa + VIP_TASK(VIP_SLOT_QUERY));
	ret = read_poll_timeout(vip_query_done, done, done, 1000, 1000000, false, vip);
	st = block_read(vip, VIP_ENGINE(VIP_SLOT_QUERY, ENGINE_20)) & 0xff;
	*size = block_read(vip, VIP_ENGINE(VIP_SLOT_QUERY, ENGINE_20) + 0x14);
	dev_dbg(vip->dev, "query %ux%u, %u references: state %u, frame memory %#x%s\n", width,
		 height, refs, st, *size, ret ? ", timed out" : "");
	if (ret)
		return ret;
	return st == 1 ? 0 : -EINVAL;
}

/* the ring's free bytes (0x81003cb0): up to the nearest of the units' read positions */
static u32 vip_ring_free(struct vita_vip *vip)
{
	u32 size = area_read(vip, BUF_RING, BUF_SIZE), w = area_read(vip, BUF_RING, BUF_PTR(0));
	u32 best = size, r, d;
	unsigned int n;

	for (n = 1; n < 4; n++) {
		if (!(area_read(vip, BUF_RING, BUF_VALID(n)) >> 24))
			continue;
		r = area_read(vip, BUF_RING, BUF_PTR(n));
		d = w < r ? r - w : size - w + r;
		best = min(best, d);
	}
	return best;
}

static void vip_pes_header(u8 *h, u64 pts, u64 dts)
{
	static const u8 head[9] = { 0, 0, 1, 0xe0, 0, 0, 0x85, 0, 0x16 };

	memcpy(h, head, sizeof(head));
	memset(h + 9, 0xff, VIP_PES_HEADER - 9 - 1);
	h[VIP_PES_HEADER - 1] = 0;
	if (pts == U64_MAX)
		return;
	h[7] = dts == U64_MAX ? 0x80 : 0xc0;
	h[9] = (pts >> 32 & 1) << 3 | (pts >> 30 & 3) << 1 | 1 | (dts == U64_MAX ? 0x20 : 0x30);
	h[10] = pts >> 22;
	h[11] = (pts >> 15 & 0x7f) << 1 | 1;
	h[12] = pts >> 7;
	h[13] = (pts & 0x7f) << 1 | 1;
	if (dts == U64_MAX)
		return;
	h[14] = (dts >> 32 & 1) << 3 | (dts >> 30 & 3) << 1 | 0x11;
	h[15] = dts >> 22;
	h[16] = (dts >> 15 & 0x7f) << 1 | 1;
	h[17] = dts >> 7;
	h[18] = (dts & 0x7f) << 1 | 1;
}

/* into the ring at the write position, published at the ring's end and after (0x8100a82c) */
static void vip_ring_put(struct vita_vip *vip, const u8 *p, u32 n)
{
	u32 base = area_read(vip, BUF_RING, BUF_BASE), size = area_read(vip, BUF_RING, BUF_SIZE);
	u8 *ring = vip->ring;
	u32 w = area_read(vip, BUF_RING, BUF_PTR(0)) - base, k;

	while (n) {
		k = min(n, size - w);
		memcpy(ring + w, p, k);
		p += k;
		n -= k;
		w = (w + k) % size;
		wmb();
		area_write(vip, BUF_RING, BUF_PTR(0), base + w);
	}
}

/* one PES packet: an access unit, with what goes before it (parameter sets) if any */
static int vip_submit(struct vita_vip *vip, const u8 *pre, u32 pre_len, const u8 *au, u32 len,
		      u64 pts, u64 dts)
{
	u8 h[VIP_PES_HEADER];
	u32 free = vip_ring_free(vip);

	if (free < VIP_RING_SLACK || pre_len + len + VIP_PES_HEADER > free - VIP_RING_SLACK)
		return -ENOSPC;
	vip_pes_header(h, pts, dts);
	vip_ring_put(vip, h, sizeof(h));
	if (pre_len)
		vip_ring_put(vip, pre, pre_len);
	vip_ring_put(vip, au, len);
	return 0;
}

/*
 * The stream's end (0x81005f3c): the units decode what the ring holds, hand back every picture
 * they keep, clear the flag and raise status 15 (EV_8). Sony's stop then collects pictures until
 * both (0x81009d58).
 */
static int vip_stream_end(struct vita_vip *vip)
{
	int ret = tas_take(vip, VIP_TAS_AREA);

	if (ret)
		return ret;
	area_write(vip, BUF_RING, BUF_RING_END,
		   (area_read(vip, BUF_RING, BUF_RING_END) & ~0xff0000u) | 0x10000);
	tas_give(vip, VIP_TAS_AREA);
	return 0;
}

static bool vip_stream_ended(struct vita_vip *vip)
{
	return !(area_read(vip, BUF_RING, BUF_RING_END) & 0xff0000);
}

/* the output queue's next picture (0x81003ea8) and its release (0x810064e8) */
static int vip_picture_next(struct vita_vip *vip, u32 *entry)
{
	u32 r;

	if (!(area_read(vip, BUF_OUT, BUF_VALID(1)) >> 24))
		return -EIO;
	r = area_read(vip, BUF_OUT, BUF_PTR(1));
	if (area_read(vip, BUF_OUT, BUF_PTR(0)) == r)
		return -EAGAIN;
	*entry = r - vip->block_pa;
	if (*entry >= VIP_BLOCK_SIZE - VIP_OUT_ENTRY)
		return -EIO;
	return 0;
}

/* the entry read: the queue moves on; the picture's frame stays the ARM's until released */
static void vip_entry_consume(struct vita_vip *vip, u32 entry)
{
	u32 base = area_read(vip, BUF_OUT, BUF_BASE), size = area_read(vip, BUF_OUT, BUF_SIZE);
	u32 next = vip->block_pa + entry + VIP_OUT_ENTRY;

	if (next >= base + size)
		next = base;
	wmb();
	area_write(vip, BUF_OUT, BUF_PTR(1), next);
}

/* The picture's luma as the units address it, from its description's +8 (0x810062a4) */
static u32 vip_picture_address(u32 desc)
{
	u32 a = desc + 0x400010;

	return (a >> 4 & 0x1ff8000) | (a << 10 & 0x1e000000) | (a & 0xe0007fff);
}

static u32 vip_events_take(struct vita_vip *vip, u32 mask)
{
	u32 ev;

	spin_lock_irq(&vip->events_lock);
	ev = vip->events;
	vip->events &= ~mask;
	spin_unlock_irq(&vip->events_lock);
	return ev;
}

static void vip_memory_free(struct vita_vip *vip)
{
	unsigned int i;

	for (i = 0; i < 2; i++) {
		if (vip->work[i])
			dma_free_coherent(vip->dev, vip->work_size, vip->work[i], vip->work_pa[i]);
		vip->work[i] = NULL;
	}
	if (vip->ring)
		dma_free_coherent(vip->dev, vip->ring_size, vip->ring, vip->ring_pa);
	vip->ring = NULL;
	if (!vip->frame_va)
		return;
	memunmap(vip->frame_va);
	psp2sgx_cdram_free(&vip->frame);
	vip->frame_va = NULL;
}

static int vip_memory(struct vita_vip *vip, u32 size)
{
	u32 work, ring;
	int ret;

	if (!size || size > VIP_FRAME_MAX) {
		dev_err(vip->dev, "frame memory of %#x bytes\n", size);
		return -EINVAL;
	}
	ret = vip_sizes(vip, &work, &ring);
	if (ret)
		return ret;
	size = ALIGN(size, VIP_FRAME_GRAIN);
	if (vip->frame_va && vip->frame_size == size &&
	    vip->work_size == work && vip->ring_size == ring)
		return 0;
	vip_memory_free(vip);
	vip->work_size = work;
	vip->ring_size = ring;
	vip->frame_size = size;
	ret = psp2sgx_cdram_alloc_aligned(vip->frame_size, VIP_FRAME_ALIGN, &vip->frame);
	if (ret) {
		dev_err(vip->dev, "frame CDRAM alloc %u KiB failed: %d\n",
			vip->frame_size >> 10, ret);
		return ret;
	}
	vip->frame_pa = vip->frame.start;
	vip->frame_va = memremap(vip->frame_pa, vip->frame_size, MEMREMAP_WC);
	if (!vip->frame_va)
		psp2sgx_cdram_free(&vip->frame);
	/* each piece on its own: work and ring together pass the page allocator's largest block */
	vip->work[0] = dma_alloc_coherent(vip->dev, vip->work_size, &vip->work_pa[0], GFP_KERNEL);
	vip->work[1] = dma_alloc_coherent(vip->dev, vip->work_size, &vip->work_pa[1], GFP_KERNEL);
	vip->ring = dma_alloc_coherent(vip->dev, vip->ring_size, &vip->ring_pa, GFP_KERNEL);
	if (!vip->frame_va || !vip->work[0] || !vip->work[1] || !vip->ring ||
	    vip->frame_pa & (VIP_FRAME_ALIGN - 1)) {
		dev_err(vip->dev, "stream memory: frame %pa, work %pad %pad, ring %pad\n",
			&vip->frame_pa, &vip->work_pa[0], &vip->work_pa[1], &vip->ring_pa);
		vip_memory_free(vip);
		return -ENOMEM;
	}
	return 0;
}

/*
 * A stream's start for vip->width, height and refs, as Sony's player: the size query on its own
 * start, a stop, frame memory of the answered size, then the decoder's start, whose open asks
 * again (0x8100807c through hook 0x10).
 */
static int vip_stream_start(struct vita_vip *vip)
{
	u32 len, work, ring, aligned;
	int ret;

	if (vip->on)
		vip_off(vip);
	if (!vip->frame_va && vip->last_len &&
	    vip->last_w == vip->width && vip->last_h == vip->height &&
	    vip->last_refs == vip->refs) {
		ret = vip_memory(vip, vip->last_len);
		if (ret)
			return ret;
	}
	ret = vip_on(vip);
	if (ret)
		return ret;
	ret = vip_query(vip, vip->width, vip->height, vip->refs, &len);
	if (ret) {
		vip_off(vip);
		return ret;
	}
	vip->last_w = vip->width;
	vip->last_h = vip->height;
	vip->last_refs = vip->refs;
	vip->last_len = len;
	aligned = ALIGN(len, VIP_FRAME_GRAIN);
	if (vip->frame_va && !vip_sizes(vip, &work, &ring) &&
	    vip->frame_size >= aligned && vip->work_size == work && vip->ring_size == ring) {
		/* Frame/work/ring memory already allocated and P2 windows programmed in vip_on */
		goto open_stream;
	}
	vip_off(vip);
	ret = vip_memory(vip, len);
	if (ret)
		return ret;
	ret = vip_on(vip);
	if (ret)
		return ret;
	ret = vip_query(vip, vip->width, vip->height, vip->refs, &len);
	if (ret)
		goto err_off;
	if (len > vip->frame_size) {
		dev_err(vip->dev, "frame memory: %#x needed, %#x given\n", len, vip->frame_size);
		ret = -EINVAL;
		goto err_off;
	}
open_stream:
	ret = vip_stream_open(vip);
	if (ret)
		goto err_off;
	dev_dbg(vip->dev, "stream open: %ux%u, %u references; ring %#x (%#x), work 2 x %#x, frame %pa\n",
		 vip->width, vip->height, vip->refs, area_read(vip, BUF_RING, BUF_BASE),
		 vip->ring_size, vip->work_size, &vip->frame_pa);
	return 0;

err_off:
	vip_off(vip);
	return ret;
}

static bool both_in(struct vita_vip *vip, u32 a, u32 b)
{
	u32 s0 = block_read(vip, VIP_STATE), s1 = block_read(vip, VIP_STATE + 0x20);

	return s0 == s1 && (s0 == a || s0 == b);
}

/* Sony's suspend and resume of the units, waiting as Sony does for both states */
static int vip_mode(struct vita_vip *vip, u32 val)
{
	u32 want_a, want_b;
	bool done;
	int ret;

	if (val == VIP_MODE_SUSPEND) {
		want_a = want_b = VIP_STATE_SUSPENDED;
	} else if (val == VIP_MODE_RESUME) {
		want_a = VIP_STATE_READY;
		want_b = VIP_STATE_BUSY;
	} else {
		return -EINVAL;
	}
	if (!vip->on)
		return -ENODEV;
	block_write(vip, VIP_STATE + 8, val + 1);
	block_write(vip, VIP_STATE + 0x28, val + 1);
	wmb();
	writel(1, vip->mbox + MBOX_DOORBELL(0));
	writel(1, vip->mbox + MBOX_DOORBELL(1));
	ret = read_poll_timeout(both_in, done, done, 1000, 1000000, false, vip, want_a, want_b);
	dev_dbg(vip->dev, "mode %u: state %#x %#x, status %#x %#x%s\n", val,
		 block_read(vip, VIP_STATE), block_read(vip, VIP_STATE + 0x20),
		 readl(vip->mbox + MBOX_STATUS(0)), readl(vip->mbox + MBOX_STATUS(1)),
		 ret ? ", timed out" : "");
	return ret;
}

static void __iomem *map_shared(struct platform_device *pdev, const char *name)
{
	struct resource *r = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	/* pages other drivers use too: mapped, not claimed */
	if (!r)
		return IOMEM_ERR_PTR(-EINVAL);
	return devm_ioremap(&pdev->dev, r->start, resource_size(r)) ?: IOMEM_ERR_PTR(-ENOMEM);
}

/*
 * The V4L2 stateful decoder (Documentation/userspace-api/media/v4l/dev-decoder.rst): H.264
 * access units on OUTPUT, one per buffer with start codes; on CAPTURE each picture as IFTU2
 * converts it from the units' frame memory, so CAPTURE buffers are never references. One stream
 * at a time: the units take one.
 *
 * A work item does everything, under vip->lock: started by a queued buffer, a command or the
 * units' interrupt, it hands out the pictures the units have, feeds access units while the ring
 * and the timestamp slots allow, and ends the stream for a drain or a new size.
 */
#define VIP_DEC_W_MIN		64
#define VIP_DEC_W_MAX		1920
#define VIP_DEC_H_MIN		64
#define VIP_DEC_H_MAX		1088
#define VIP_DEC_OUT_SIZE	(1u << 20)	/* OUTPUT's sizeimage unless the client asks more */
#define VIP_DEC_TS		64		/* access units in the units at once */
#define VIP_DEC_TS_AGE		32		/* fed that much before a picture out: gave none */
#define VIP_DEC_SPS_MAX		512
#define VIP_DEC_PPS_MAX		256
#define VIP_DEC_PPS_IDS		8
#define VIP_DEC_ALL_MAX		0xc00000u	/* the references' bytes, at most (0x8100cf70) */
#define VIP_DEC_PENDING		20		/* pictures awaiting display order: a DPB's 16 + 4 */

struct vip_fmt {
	u32 fourcc;
	u32 iftu;		/* IFTU2's destination format */
	u8 cpp;			/* plane 0's bytes a pixel */
	u8 planes;		/* 1 packed, 2 NV12's, 3 planar */
	bool cr_first;		/* YVU420 */
};

static const struct vip_fmt vip_fmts[] = {
	{ V4L2_PIX_FMT_NV12, VITA_IFTU2_FMT_NV12, 1, 2, false },
	{ V4L2_PIX_FMT_YUV420, VITA_IFTU2_FMT_YCBCR420, 1, 3, false },
	{ V4L2_PIX_FMT_YVU420, VITA_IFTU2_FMT_YCBCR420, 1, 3, true },
	{ V4L2_PIX_FMT_RGBA32, VITA_IFTU2_FMT_RGBA, 4, 1, false },
	{ V4L2_PIX_FMT_ABGR32, VITA_IFTU2_FMT_BGRA, 4, 1, false },
};

enum vip_dec_state {
	VIP_DEC_HEADER,		/* no SPS yet */
	VIP_DEC_SETUP,		/* the size known: the units start once CAPTURE streams */
	VIP_DEC_RUNNING,
	VIP_DEC_ENDING,		/* the stream's end sent: for a drain or a new size */
	VIP_DEC_STOPPED,	/* drained */
	VIP_DEC_ERROR,
};

struct vip_sps {
	u32 width, height;	/* coded, in macroblocks' pixels */
	u32 refs;		/* the pictures the units keep: the level's DPB, as the VIP holds it */
	u32 reorder;		/* pictures that may wait for an earlier one to show */
	struct v4l2_rect visible;
};

/* a picture the units handed back, kept until its turn in display order */
struct vip_pending {
	u32 info;		/* its description in the block */
	u64 pts;
};

/* an access unit in the units, for its picture's timestamp */
struct vip_ts {
	u64 pts;		/* 90 kHz, 33 bits: the PES header's */
	u64 timestamp;
	struct v4l2_timecode timecode;
	u32 flags;
	u32 seq;		/* in feeding order */
	bool used;
};

struct vip_nal {
	u32 len;
	u8 data[];
};

struct vip_ctx {
	struct v4l2_fh fh;
	struct vita_vip *vip;
	struct work_struct work;
	enum vip_dec_state state;
	bool have_header;	/* an SPS seen */
	bool cap_ok;		/* CAPTURE set up for the size: restarted or DEC_CMD_START since */
	bool started;		/* the units hold this stream */
	bool draining;		/* DEC_CMD_STOP: the stream ends once OUTPUT is fed */
	bool resizing;		/* ENDING for next's size */
	bool end_sent;
	bool params_due;	/* the SPS and PPS go before the next access unit */
	u32 events;
	struct vip_sps sps, next;
	u32 out_size;		/* OUTPUT's sizeimage */
	const struct vip_fmt *fmt;
	u32 bpl, size;		/* CAPTURE's bytesperline and sizeimage */
	struct vip_ts ts[VIP_DEC_TS];
	u32 seq, cap_seq;
	struct vip_pending pending[VIP_DEC_PENDING];
	u32 npending;
	/* the head OUTPUT buffer's scan, while it waits for room */
	struct vb2_v4l2_buffer *scanned;
	bool scan_slice, scan_sps;
	struct vip_sps scan;
	/* the last SPS and each PPS, sent again after the units restart */
	struct vip_nal *sps_nal;
	struct vip_nal *pps_nal[VIP_DEC_PPS_IDS];
	u8 *params;
	u32 params_len;
};

static struct vip_ctx *fh_to_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct vip_ctx, fh);
}

static struct vip_ctx *file_to_ctx(struct file *file)
{
	return fh_to_ctx(file_to_v4l2_fh(file));
}

static void vip_dec_kick(struct vip_ctx *ctx)
{
	queue_work(system_highpri_wq, &ctx->work);
}

/* an RBSP's bits, emulation prevention removed */
struct vip_bits {
	u8 buf[VIP_DEC_SPS_MAX];
	u32 len, pos;
	bool over;
};

static void bits_load(struct vip_bits *b, const u8 *p, u32 n)
{
	u32 i, zeros = 0;

	b->len = b->pos = 0;
	b->over = false;
	for (i = 0; i < n && b->len < sizeof(b->buf); i++) {
		if (zeros >= 2 && p[i] == 3) {
			zeros = 0;
			continue;
		}
		zeros = p[i] ? 0 : zeros + 1;
		b->buf[b->len++] = p[i];
	}
}

static u32 bits_u(struct vip_bits *b, unsigned int k)
{
	u32 v = 0;

	while (k--) {
		if (b->pos >= b->len * 8) {
			b->over = true;
			return 0;
		}
		v = v << 1 | (b->buf[b->pos >> 3] >> (7 - (b->pos & 7)) & 1);
		b->pos++;
	}
	return v;
}

static u32 bits_ue(struct vip_bits *b)
{
	unsigned int zeros = 0;

	while (!bits_u(b, 1)) {
		if (b->over || ++zeros > 31) {
			b->over = true;
			return 0;
		}
	}
	return (1u << zeros) - 1 + bits_u(b, zeros);
}

static s32 bits_se(struct vip_bits *b)
{
	u32 v = bits_ue(b);

	return v & 1 ? (s32)((v + 1) / 2) : -(s32)(v / 2);
}

/* H.264 table A-1's MaxDpbMbs */
static u32 vip_level_dpb_mbs(u32 level, bool level_1b)
{
	static const struct { u8 level; u32 mbs; } t[] = {
		{ 10, 396 }, { 11, 900 }, { 12, 2376 }, { 13, 2376 }, { 20, 2376 }, { 21, 4752 },
		{ 22, 8100 }, { 30, 8100 }, { 31, 18000 }, { 32, 20480 }, { 40, 32768 },
		{ 41, 32768 }, { 42, 34816 }, { 50, 110400 }, { 51, 184320 }, { 52, 184320 },
	};
	unsigned int i;

	if (level == 9 || level_1b)
		return 396;
	for (i = 0; i < ARRAY_SIZE(t); i++)
		if (t[i].level == level)
			return t[i].mbs;
	return 184320;
}

static void vip_parse_hrd(struct vip_bits *b)
{
	u32 i, n = bits_ue(b);

	bits_u(b, 8);
	for (i = 0; i <= n && !b->over; i++) {
		bits_ue(b);
		bits_ue(b);
		bits_u(b, 1);
	}
	bits_u(b, 20);
}

/* the VUI up to its bitstream restriction: true with max_num_reorder_frames if it has one */
static bool vip_parse_vui(struct vip_bits *b, u32 *reorder)
{
	bool nal, vcl;

	if (bits_u(b, 1) && bits_u(b, 8) == 255)
		bits_u(b, 32);
	if (bits_u(b, 1))
		bits_u(b, 1);
	if (bits_u(b, 1)) {
		bits_u(b, 4);
		if (bits_u(b, 1))
			bits_u(b, 24);
	}
	if (bits_u(b, 1)) {
		bits_ue(b);
		bits_ue(b);
	}
	if (bits_u(b, 1)) {
		bits_u(b, 32);
		bits_u(b, 32);
		bits_u(b, 1);
	}
	nal = bits_u(b, 1);
	if (nal)
		vip_parse_hrd(b);
	vcl = bits_u(b, 1);
	if (vcl)
		vip_parse_hrd(b);
	if (nal || vcl)
		bits_u(b, 1);
	bits_u(b, 1);
	if (!bits_u(b, 1))
		return false;
	bits_u(b, 1);
	bits_ue(b);
	bits_ue(b);
	bits_ue(b);
	bits_ue(b);
	*reorder = bits_ue(b);
	bits_ue(b);
	return !b->over;
}

/* an SPS (after its NAL header byte): the coded and visible size, the pictures to keep */
static int vip_parse_sps(struct vip_ctx *ctx, const u8 *p, u32 n, struct vip_sps *sps)
{
	struct vip_bits *b;
	u32 profile, constraints, level, chroma = 1, depth_y = 0, depth_c = 0, refs, mbs_w, mbs_h;
	u32 frame_mbs_only, crop[4] = { 0 }, dpb, i, j, last, next, frame, poc_type, reorder;
	bool reorder_given = false;
	int ret = -EINVAL;

	b = kmalloc(sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	bits_load(b, p, n);
	profile = bits_u(b, 8);
	constraints = bits_u(b, 8);
	level = bits_u(b, 8);
	bits_ue(b);
	if (profile == 100 || profile == 110 || profile == 122 || profile == 244 || profile == 44 ||
	    profile == 83 || profile == 86 || profile == 118 || profile == 128 || profile == 138 ||
	    profile == 139 || profile == 134 || profile == 135) {
		chroma = bits_ue(b);
		if (chroma == 3)
			bits_u(b, 1);
		depth_y = bits_ue(b);
		depth_c = bits_ue(b);
		bits_u(b, 1);
		if (bits_u(b, 1)) {
			for (i = 0; i < (chroma != 3 ? 8 : 12); i++) {
				if (!bits_u(b, 1))
					continue;
				for (j = 0, last = next = 8; j < (i < 6 ? 16 : 64) && !b->over; j++) {
					if (next)
						next = (last + bits_se(b) + 256) % 256;
					last = next ? next : last;
				}
			}
		}
	}
	bits_ue(b);
	poc_type = i = bits_ue(b);
	if (i == 0) {
		bits_ue(b);
	} else if (i == 1) {
		bits_u(b, 1);
		bits_se(b);
		bits_se(b);
		for (j = bits_ue(b); j && !b->over; j--)
			bits_se(b);
	}
	refs = bits_ue(b);
	bits_u(b, 1);
	mbs_w = bits_ue(b) + 1;
	mbs_h = bits_ue(b) + 1;
	frame_mbs_only = bits_u(b, 1);
	if (!frame_mbs_only)
		bits_u(b, 1);
	bits_u(b, 1);
	if (bits_u(b, 1))
		for (i = 0; i < 4; i++)
			crop[i] = bits_ue(b);
	if (bits_u(b, 1))
		reorder_given = vip_parse_vui(b, &reorder);
	if (b->over) {
		dev_err(ctx->vip->dev, "SPS: %u bytes, cut short\n", n);
		goto out;
	}
	if (chroma != 1 || depth_y || depth_c) {
		dev_err(ctx->vip->dev, "SPS: chroma format %u, %u/%u bits: the VIP decodes 4:2:0, 8 bits\n",
			chroma, depth_y + 8, depth_c + 8);
		goto out;
	}
	sps->width = mbs_w * 16;
	sps->height = mbs_h * 16 * (2 - frame_mbs_only);
	sps->visible.left = crop[0] * 2;
	sps->visible.top = crop[2] * 2 * (2 - frame_mbs_only);
	sps->visible.width = sps->width - (crop[0] + crop[1]) * 2;
	sps->visible.height = sps->height - (crop[2] + crop[3]) * 2 * (2 - frame_mbs_only);
	if (sps->width < VIP_DEC_W_MIN || sps->width > VIP_DEC_W_MAX ||
	    sps->height < VIP_DEC_H_MIN || sps->height > VIP_DEC_H_MAX ||
	    sps->visible.width > sps->width || sps->visible.height > sps->height ||
	    refs > 16) {
		dev_err(ctx->vip->dev, "SPS: %ux%u, %u references: past the VIP's %ux%u\n",
			sps->width, sps->height, refs, VIP_DEC_W_MAX, VIP_DEC_H_MAX);
		goto out;
	}
	/* the level's DPB at this size, as many as the VIP's frame memory holds */
	frame = sps->width * sps->height * 3 / 2;
	dpb = clamp(vip_level_dpb_mbs(level, level == 11 && constraints & 0x10) /
		    (sps->width / 16 * (sps->height / 16)), max(refs, 1u), 16u);
	while (dpb > max(refs, 1u) && frame * dpb > VIP_DEC_ALL_MAX)
		dpb--;
	if (frame * dpb > VIP_DEC_ALL_MAX) {
		dev_err(ctx->vip->dev, "SPS: %ux%u with %u references: past the VIP's frame memory\n",
			sps->width, sps->height, refs);
		goto out;
	}
	sps->refs = dpb;
	/* E.2.1's inference when the VUI does not say: none for frames in decoding order */
	if (reorder_given)
		sps->reorder = min(reorder, dpb);
	else if (poc_type == 2 || ((profile == 44 || profile == 86 || profile == 100 ||
				    profile == 110 || profile == 122 || profile == 244) &&
				   constraints & 0x10))
		sps->reorder = 0;
	else
		sps->reorder = dpb;
	ret = 0;
out:
	kfree(b);
	return ret;
}

static int vip_nal_keep(struct vip_ctx *ctx, struct vip_nal **slot, const u8 *p, u32 n, u32 max)
{
	struct vip_nal *nal;

	if (n > max) {
		dev_err(ctx->vip->dev, "parameter set of %u bytes: %u kept at most\n", n, max);
		return -EINVAL;
	}
	if (*slot && (*slot)->len == n && !memcmp((*slot)->data, p, n))
		return 0;
	nal = kmalloc(struct_size(nal, data, n), GFP_KERNEL);
	if (!nal)
		return -ENOMEM;
	nal->len = n;
	memcpy(nal->data, p, n);
	kfree(*slot);
	*slot = nal;
	return 0;
}

/* the kept SPS and PPS, each behind a start code: what goes before the units' next unit */
static int vip_params_build(struct vip_ctx *ctx)
{
	static const u8 start[4] = { 0, 0, 0, 1 };
	u32 len = 0, i;
	u8 *p;

	if (ctx->sps_nal)
		len += 4 + ctx->sps_nal->len;
	for (i = 0; i < VIP_DEC_PPS_IDS; i++)
		if (ctx->pps_nal[i])
			len += 4 + ctx->pps_nal[i]->len;
	p = krealloc(ctx->params, len ?: 1, GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	ctx->params = p;
	ctx->params_len = len;
	if (ctx->sps_nal) {
		memcpy(p, start, 4);
		memcpy(p + 4, ctx->sps_nal->data, ctx->sps_nal->len);
		p += 4 + ctx->sps_nal->len;
	}
	for (i = 0; i < VIP_DEC_PPS_IDS; i++) {
		if (!ctx->pps_nal[i])
			continue;
		memcpy(p, start, 4);
		memcpy(p + 4, ctx->pps_nal[i]->data, ctx->pps_nal[i]->len);
		p += 4 + ctx->pps_nal[i]->len;
	}
	return 0;
}

/*
 * A buffer's NAL units: whether it holds a slice, its SPS's size if it has one. Its SPS and
 * PPS are kept.
 */
static int vip_dec_scan(struct vip_ctx *ctx, const u8 *p, u32 n, bool *slice, bool *has_sps,
			struct vip_sps *sps)
{
	struct vip_bits *b = NULL;
	u32 i = 0, start, end, type, id;
	bool changed = false;
	int ret = 0;

	*slice = *has_sps = false;
	while (i + 3 <= n) {
		if (p[i] || p[i + 1] || p[i + 2] != 1) {
			i++;
			continue;
		}
		start = i + 3;
		end = start;
		while (end + 3 <= n) {
			if (p[end + 2] > 1)
				end += 3;
			else if (p[end + 1])
				end += 2;
			else if (p[end])
				end += 1;
			else
				break;
		}
		if (end + 3 > n)
			end = n;
		i = end;
		/* a 4-byte start code's zero belongs to the next unit */
		while (end > start && !p[end - 1] && end < n)
			end--;
		if (end <= start)
			continue;
		type = p[start] & 0x1f;
		if (type >= 1 && type <= 5) {
			*slice = true;
		} else if (type == 7) {
			ret = vip_parse_sps(ctx, p + start + 1, end - start - 1, sps);
			if (ret)
				break;
			*has_sps = true;
			ret = vip_nal_keep(ctx, &ctx->sps_nal, p + start, end - start,
					   VIP_DEC_SPS_MAX);
			changed = true;
		} else if (type == 8) {
			if (!b) {
				b = kmalloc(sizeof(*b), GFP_KERNEL);
				if (!b) {
					ret = -ENOMEM;
					break;
				}
			}
			bits_load(b, p + start + 1, min(end - start - 1, 8u));
			id = bits_ue(b);
			if (b->over || id >= VIP_DEC_PPS_IDS) {
				dev_err(ctx->vip->dev, "PPS %u: %u kept at most\n", id, VIP_DEC_PPS_IDS);
				ret = -EINVAL;
				break;
			}
			ret = vip_nal_keep(ctx, &ctx->pps_nal[id], p + start, end - start,
					   VIP_DEC_PPS_MAX);
			changed = true;
		}
		if (ret)
			break;
	}
	kfree(b);
	if (!ret && changed)
		ret = vip_params_build(ctx);
	return ret;
}

static void vip_dec_event(struct vip_ctx *ctx, u32 type)
{
	struct v4l2_event ev = { .type = type };

	if (type == V4L2_EVENT_SOURCE_CHANGE)
		ev.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION;
	v4l2_event_queue_fh(&ctx->fh, &ev);
}

/* CAPTURE's line and buffer for its format at the stream's size: IFTU2's (vita-iftu2.h) */
static void vip_dec_cap_size(const struct vip_fmt *fmt, u32 w, u32 h, u32 *bpl, u32 *size)
{
	if (fmt->planes == 1)
		*bpl = max(ALIGN(*bpl, 4), w * fmt->cpp);
	else if (fmt->planes == 2)
		*bpl = w;
	else
		*bpl = ALIGN(w, 32);
	*size = fmt->planes == 1 ? *bpl * h : *bpl * h * 3 / 2;
}

static u64 vip_pts(const struct vb2_v4l2_buffer *src)
{
	return div_u64(src->vb2_buf.timestamp * 9, 100000) & (BIT_ULL(33) - 1);
}

static struct vip_ts *vip_ts_free(struct vip_ctx *ctx)
{
	unsigned int i;

	for (i = 0; i < VIP_DEC_TS; i++)
		if (!ctx->ts[i].used)
			return &ctx->ts[i];
	return NULL;
}

/*
 * The access unit a picture came from: the oldest fed with its PTS. Units fed long enough
 * before it never gave a picture (the units keep 16 at most) and leave their slots.
 */
static int vip_ts_take(struct vip_ctx *ctx, u64 pts, struct vb2_v4l2_buffer *dst)
{
	struct vip_ts *best = NULL;
	unsigned int i;

	for (i = 0; i < VIP_DEC_TS; i++)
		if (ctx->ts[i].used && ctx->ts[i].pts == pts &&
		    (!best || (s32)(ctx->ts[i].seq - best->seq) < 0))
			best = &ctx->ts[i];
	if (!best) {
		dev_err_ratelimited(ctx->vip->dev, "a picture with PTS %#llx no access unit had\n",
				    pts);
		return -EIO;
	}
	dst->vb2_buf.timestamp = best->timestamp;
	dst->timecode = best->timecode;
	dst->flags = (dst->flags & ~V4L2_BUF_FLAG_TIMECODE) | best->flags;
	best->used = false;
	for (i = 0; i < VIP_DEC_TS; i++)
		if (ctx->ts[i].used && (s32)(best->seq - ctx->ts[i].seq) > VIP_DEC_TS_AGE)
			ctx->ts[i].used = false;
	return 0;
}

/*
 * The units hand pictures back in decoding order as they finish them: PES headers with a PTS
 * alone (the V4L2 timestamp) give no DTS for them to order by, and only a container's exact DTS
 * reorders them (vip25, vip26). Each is kept, its frame the ARM's, until more than the stream's
 * reorder depth wait; then the least PTS goes out, as H.264's output process bumps pictures.
 */
static int vip_dec_collect(struct vip_ctx *ctx)
{
	struct vita_vip *vip = ctx->vip;
	u32 entry, info, size;
	int ret;

	while (!(ret = vip_picture_next(vip, &entry))) {
		info = block_read(vip, entry + 0xc) - vip->block_pa;
		if (info >= VIP_BLOCK_SIZE - 0x40) {
			dev_err(vip->dev, "picture description at %#x, outside the block\n", info);
			return -EIO;
		}
		size = block_read(vip, info + 0x10);
		if (size >> 16 != ctx->sps.width || (size & 0xffff) != ctx->sps.height) {
			dev_err(vip->dev, "a %ux%u picture in a %ux%u stream\n", size >> 16,
				size & 0xffff, ctx->sps.width, ctx->sps.height);
			return -EIO;
		}
		if (ctx->npending == VIP_DEC_PENDING) {
			dev_err(vip->dev, "%u pictures waiting: past the stream's reorder depth %u\n",
				ctx->npending, ctx->sps.reorder);
			return -EIO;
		}
		ctx->pending[ctx->npending++] = (struct vip_pending){
			.info = info,
			.pts = block_read(vip, entry + 4) | (u64)(block_read(vip, entry + 8) & 1) << 32,
		};
		vip_entry_consume(vip, entry);
	}
	return ret == -EAGAIN ? 0 : ret;
}

/*
 * The next picture in display order into the next CAPTURE buffer, once more than the reorder
 * depth wait or the stream has ended: 1 given, 0 none due or nowhere to put it
 */
static int vip_dec_picture(struct vip_ctx *ctx, bool ended)
{
	struct vita_vip *vip = ctx->vip;
	struct vb2_v4l2_buffer *dst;
	struct vita_iftu2_job job = { .src_format = VITA_IFTU2_FMT_VIP };
	u32 info, cb, cr, i, first = 0;
	dma_addr_t a;
	u64 pts;
	int ret, ts;

	if (!ctx->npending || (!ended && ctx->npending <= ctx->sps.reorder))
		return 0;
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!dst)
		return 0;
	if (vb2_plane_size(&dst->vb2_buf, 0) < ctx->size) {
		dev_err(vip->dev, "CAPTURE buffer of %lu bytes for %u\n",
			vb2_plane_size(&dst->vb2_buf, 0), ctx->size);
		return -EINVAL;
	}
	for (i = 1; i < ctx->npending; i++)
		if (ctx->pending[i].pts < ctx->pending[first].pts)
			first = i;
	info = ctx->pending[first].info;
	pts = ctx->pending[first].pts;
	ctx->pending[first] = ctx->pending[--ctx->npending];
	a = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	job.width = ctx->sps.width;
	job.height = ctx->sps.height;
	job.src[0] = vip_picture_address(block_read(vip, info + 8));
	job.dst_format = ctx->fmt->iftu;
	job.dst_pitch = ctx->bpl;
	job.dst[0] = a;
	cb = a + ctx->bpl * job.height;
	cr = cb + ctx->bpl * job.height / 4;
	if (ctx->fmt->planes == 2) {
		job.dst[1] = cb;
	} else if (ctx->fmt->planes == 3) {
		job.dst[1] = ctx->fmt->cr_first ? cr : cb;
		job.dst[2] = ctx->fmt->cr_first ? cb : cr;
	}
	ret = vita_iftu2_run(vip->iftu2, &job);
	block_write(vip, info, 1);
	v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	ts = vip_ts_take(ctx, pts, dst);
	dst->sequence = ctx->cap_seq++;
	dst->field = V4L2_FIELD_NONE;
	vb2_set_plane_payload(&dst->vb2_buf, 0, ctx->size);
	v4l2_m2m_buf_done(dst, ret || ts ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	return 1;
}

/* the units' stream ended: its flag cleared and status 15 raised */
static bool vip_dec_ended(struct vip_ctx *ctx)
{
	return ctx->state == VIP_DEC_ENDING && ctx->end_sent && vip_stream_ended(ctx->vip) &&
	       ctx->events & EV_8;
}

static int vip_dec_end(struct vip_ctx *ctx)
{
	int ret = vip_stream_end(ctx->vip);

	if (ret)
		return ret;
	ctx->end_sent = true;
	ctx->state = VIP_DEC_ENDING;
	return 0;
}

/* OUTPUT's access units into the ring while it and the timestamp slots have room */
static int vip_dec_feed(struct vip_ctx *ctx)
{
	struct vita_vip *vip = ctx->vip;
	struct vb2_v4l2_buffer *src;
	struct vip_sps sps;
	struct vip_ts *ts;
	bool slice, has_sps;
	u32 n, need;
	u64 pts;
	u8 *p;
	int ret;

	while ((src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx))) {
		p = vb2_plane_vaddr(&src->vb2_buf, 0);
		n = vb2_get_plane_payload(&src->vb2_buf, 0);
		if (ctx->scanned != src) {
			ret = vip_dec_scan(ctx, p, n, &ctx->scan_slice, &ctx->scan_sps, &ctx->scan);
			if (ret)
				return ret;
			ctx->scanned = src;
		}
		slice = ctx->scan_slice;
		has_sps = ctx->scan_sps;
		sps = ctx->scan;
		if (has_sps && (sps.width != ctx->sps.width || sps.height != ctx->sps.height ||
				sps.refs > ctx->sps.refs)) {
			/* this buffer waits for the units' restart at the new size */
			ctx->next = sps;
			ctx->resizing = true;
			return vip_dec_end(ctx);
		}
		if (has_sps)
			ctx->sps.visible = sps.visible;
		if (slice) {
			ts = vip_ts_free(ctx);
			if (!ts)
				return 0;
			need = n + (ctx->params_due ? ctx->params_len : 0);
			if (need + VIP_PES_HEADER + VIP_RING_SLACK > vip->ring_size) {
				dev_err(vip->dev, "access unit of %u bytes: the ring holds %u\n", n,
					vip->ring_size);
				return -EFBIG;
			}
			pts = vip_pts(src);
			ret = vip_submit(vip, ctx->params_due ? ctx->params : NULL,
					 ctx->params_due ? ctx->params_len : 0, p, n, pts, U64_MAX);
			if (ret == -ENOSPC)
				return 0;
			if (ret)
				return ret;
			ctx->params_due = false;
			*ts = (struct vip_ts){
				.pts = pts, .timestamp = src->vb2_buf.timestamp,
				.timecode = src->timecode, .flags = src->flags & V4L2_BUF_FLAG_TIMECODE,
				.seq = ctx->seq++, .used = true,
			};
		}
		ctx->scanned = NULL;
		v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		v4l2_m2m_buf_done(src, VB2_BUF_STATE_DONE);
	}
	if (ctx->draining && !ctx->end_sent)
		return vip_dec_end(ctx);
	return 0;
}

/* the units' start for this stream: Sony's sequence, then its SPS and PPS before the next unit */
static int vip_dec_start(struct vip_ctx *ctx)
{
	struct vita_vip *vip = ctx->vip;
	int ret;

	vip->width = ctx->sps.width;
	vip->height = ctx->sps.height;
	vip->refs = ctx->sps.refs;
	ret = vip_stream_start(vip);
	if (ret)
		return ret;
	block_write(vip, VIP_CONFIG + VIP_CONFIG_ARM_WAITS, 1);
	ctx->started = true;
	ctx->end_sent = false;
	ctx->params_due = ctx->params_len;
	memset(ctx->ts, 0, sizeof(ctx->ts));
	ctx->npending = 0;
	vip_events_take(vip, ~0u);
	ctx->events = 0;
	ctx->state = VIP_DEC_RUNNING;
	return 0;
}

/* the units off: their pictures, kept or not, go with them */
static void vip_dec_stop_units(struct vip_ctx *ctx)
{
	if (ctx->started && ctx->vip->on)
		vip_off(ctx->vip);
	ctx->started = false;
	ctx->end_sent = false;
	ctx->npending = 0;
}

/*
 * The stream's end is done once the units cleared its flag, raised status 15 and have no
 * picture left: the next CAPTURE buffer goes back empty with V4L2_BUF_FLAG_LAST.
 */
static int vip_dec_ending(struct vip_ctx *ctx)
{
	struct vita_vip *vip = ctx->vip;
	struct vb2_v4l2_buffer *dst;
	u32 entry;
	int ret;

	if (ctx->started) {
		if (!vip_dec_ended(ctx))
			return 0;
		ret = vip_picture_next(vip, &entry);
		if (ret != -EAGAIN)
			return ret;
		if (ctx->npending)
			return 0;
	}
	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (!dst)
		return 0;
	vip_dec_stop_units(ctx);
	dst->sequence = ctx->cap_seq++;
	dst->field = V4L2_FIELD_NONE;
	dst->flags |= V4L2_BUF_FLAG_LAST;
	vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
	if (ctx->resizing) {
		ctx->resizing = false;
		ctx->sps = ctx->next;
		vip_dec_cap_size(ctx->fmt, ctx->sps.width, ctx->sps.height, &ctx->bpl, &ctx->size);
		ctx->state = VIP_DEC_SETUP;
		ctx->cap_ok = false;
		vip_dec_event(ctx, V4L2_EVENT_SOURCE_CHANGE);
	} else {
		ctx->draining = false;
		ctx->state = VIP_DEC_STOPPED;
		vip_dec_event(ctx, V4L2_EVENT_EOS);
	}
	return 0;
}

/* before the first SPS: buffers without one are dropped, as the decoder interface allows */
static int vip_dec_header(struct vip_ctx *ctx)
{
	struct vb2_v4l2_buffer *src;
	struct vip_sps sps;
	bool slice, has_sps;
	int ret;

	while ((src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx))) {
		ret = vip_dec_scan(ctx, vb2_plane_vaddr(&src->vb2_buf, 0),
				   vb2_get_plane_payload(&src->vb2_buf, 0), &slice, &has_sps, &sps);
		if (ret)
			return ret;
		ctx->scanned = NULL;
		if (has_sps) {
			dev_dbg(ctx->vip->dev, "stream: %ux%u, visible %ux%u, %u pictures kept, %u reordered\n",
				 sps.width, sps.height, sps.visible.width, sps.visible.height, sps.refs,
				 sps.reorder);
			ctx->sps = sps;
			ctx->have_header = true;
			ctx->cap_ok = false;
			ctx->bpl = 0;
			vip_dec_cap_size(ctx->fmt, sps.width, sps.height, &ctx->bpl, &ctx->size);
			ctx->state = VIP_DEC_SETUP;
			vip_dec_event(ctx, V4L2_EVENT_SOURCE_CHANGE);
			return 0;
		}
		v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		v4l2_m2m_buf_done(src, VB2_BUF_STATE_DONE);
	}
	return 0;
}

/*
 * Both queues fail every call until they stop streaming: a buffer queued again would come
 * straight back as an error, and a client that requeues those kept the work in a loop.
 */
static void vip_dec_fail(struct vip_ctx *ctx, int err)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *b;

	dev_err(ctx->vip->dev, "decoder stopped: %d\n", err);
	vip_dec_stop_units(ctx);
	ctx->state = VIP_DEC_ERROR;
	ctx->scanned = NULL;
	vb2_queue_error(v4l2_m2m_get_src_vq(m2m));
	vb2_queue_error(v4l2_m2m_get_dst_vq(m2m));
	while ((b = v4l2_m2m_src_buf_remove(m2m)))
		v4l2_m2m_buf_done(b, VB2_BUF_STATE_ERROR);
	while ((b = v4l2_m2m_dst_buf_remove(m2m)))
		v4l2_m2m_buf_done(b, VB2_BUF_STATE_ERROR);
}

static void vip_dec_work(struct work_struct *work)
{
	struct vip_ctx *ctx = container_of(work, struct vip_ctx, work);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vita_vip *vip = ctx->vip;
	struct vb2_v4l2_buffer *b;
	int ret = 0;

	mutex_lock(&vip->lock);
	/* the units interrupt again once this is cleared (0x8100a1d4) */
	if (ctx->started)
		block_write(vip, VIP_CONFIG + VIP_CONFIG_718, 0);
	ctx->events |= vip_events_take(vip, ~0u);
	switch (ctx->state) {
	case VIP_DEC_HEADER:
		ret = vip_dec_header(ctx);
		break;
	case VIP_DEC_SETUP:
		if (!vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m)) || !ctx->cap_ok ||
		    !v4l2_m2m_num_src_bufs_ready(m2m))
			break;
		ret = vip_dec_start(ctx);
		if (ret)
			break;
		fallthrough;
	case VIP_DEC_RUNNING:
	case VIP_DEC_ENDING:
		ret = vip_dec_collect(ctx);
		if (!ret && ctx->state == VIP_DEC_RUNNING)
			ret = vip_dec_feed(ctx);
		while (!ret && (ret = vip_dec_picture(ctx, vip_dec_ended(ctx))) > 0)
			ret = vip_dec_collect(ctx);
		if (!ret && ctx->state == VIP_DEC_RUNNING)
			ret = vip_dec_feed(ctx);
		if (!ret && ctx->state == VIP_DEC_ENDING)
			ret = vip_dec_ending(ctx);
		break;
	case VIP_DEC_STOPPED:
		break;
	case VIP_DEC_ERROR:
		while ((b = v4l2_m2m_src_buf_remove(m2m)))
			v4l2_m2m_buf_done(b, VB2_BUF_STATE_ERROR);
		while ((b = v4l2_m2m_dst_buf_remove(m2m)))
			v4l2_m2m_buf_done(b, VB2_BUF_STATE_ERROR);
		break;
	}
	if (ret < 0)
		vip_dec_fail(ctx, ret);
	mutex_unlock(&vip->lock);
}

static int vip_dec_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "vita-vip", sizeof(cap->driver));
	strscpy(cap->card, "PlayStation Vita VIP", sizeof(cap->card));
	return 0;
}

static int vip_dec_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (f->index)
			return -EINVAL;
		f->pixelformat = V4L2_PIX_FMT_H264;
		f->flags = V4L2_FMT_FLAG_COMPRESSED | V4L2_FMT_FLAG_DYN_RESOLUTION;
		return 0;
	}
	if (f->index >= ARRAY_SIZE(vip_fmts))
		return -EINVAL;
	f->pixelformat = vip_fmts[f->index].fourcc;
	return 0;
}

static const struct vip_fmt *vip_fmt_find(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vip_fmts); i++)
		if (vip_fmts[i].fourcc == fourcc)
			return &vip_fmts[i];
	return NULL;
}

static void vip_dec_colors(struct v4l2_pix_format *pix, bool rgb)
{
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_SMPTE170M;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
	pix->quantization = rgb ? V4L2_QUANTIZATION_FULL_RANGE : V4L2_QUANTIZATION_LIM_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_709;
}

static int vip_dec_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vip_ctx *ctx = file_to_ctx(file);
	struct v4l2_pix_format *pix = &f->fmt.pix;

	memset(pix, 0, sizeof(*pix));
	pix->width = ctx->sps.width;
	pix->height = ctx->sps.height;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		pix->pixelformat = V4L2_PIX_FMT_H264;
		pix->sizeimage = ctx->out_size;
		vip_dec_colors(pix, false);
		return 0;
	}
	pix->pixelformat = ctx->fmt->fourcc;
	pix->bytesperline = ctx->bpl;
	pix->sizeimage = ctx->size;
	vip_dec_colors(pix, ctx->fmt->planes == 1);
	return 0;
}

static int vip_dec_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vip_ctx *ctx = file_to_ctx(file);
	struct v4l2_pix_format *pix = &f->fmt.pix;
	const struct vip_fmt *fmt;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		pix->pixelformat = V4L2_PIX_FMT_H264;
		pix->width = clamp(ALIGN(pix->width, 16), (u32)VIP_DEC_W_MIN, (u32)VIP_DEC_W_MAX);
		pix->height = clamp(ALIGN(pix->height, 16), (u32)VIP_DEC_H_MIN, (u32)VIP_DEC_H_MAX);
		pix->bytesperline = 0;
		pix->sizeimage = pix->sizeimage ? clamp(pix->sizeimage, 64u << 10, 8u << 20) :
						  VIP_DEC_OUT_SIZE;
		vip_dec_colors(pix, false);
		return 0;
	}
	fmt = vip_fmt_find(pix->pixelformat) ?: &vip_fmts[0];
	pix->pixelformat = fmt->fourcc;
	if (ctx->state != VIP_DEC_HEADER) {
		pix->width = ctx->sps.width;
		pix->height = ctx->sps.height;
	} else {
		pix->width = clamp(ALIGN(pix->width, 16), (u32)VIP_DEC_W_MIN, (u32)VIP_DEC_W_MAX);
		pix->height = clamp(ALIGN(pix->height, 16), (u32)VIP_DEC_H_MIN, (u32)VIP_DEC_H_MAX);
	}
	vip_dec_cap_size(fmt, pix->width, pix->height, &pix->bytesperline, &pix->sizeimage);
	vip_dec_colors(pix, fmt->planes == 1);
	return 0;
}

static int vip_dec_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vip_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *q = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	int ret;

	if (vb2_is_busy(q))
		return -EBUSY;
	ret = vip_dec_try_fmt(file, priv, f);
	if (ret)
		return ret;
	mutex_lock(&ctx->vip->lock);
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->out_size = f->fmt.pix.sizeimage;
		if (ctx->state == VIP_DEC_HEADER) {
			ctx->sps.width = f->fmt.pix.width;
			ctx->sps.height = f->fmt.pix.height;
			ctx->sps.visible = (struct v4l2_rect){ 0, 0, f->fmt.pix.width,
							       f->fmt.pix.height };
		}
	} else {
		ctx->fmt = vip_fmt_find(f->fmt.pix.pixelformat);
		ctx->bpl = f->fmt.pix.bytesperline;
		ctx->size = f->fmt.pix.sizeimage;
	}
	mutex_unlock(&ctx->vip->lock);
	return 0;
}

static int vip_dec_g_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct vip_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
		s->r = ctx->sps.visible;
		return 0;
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		s->r = (struct v4l2_rect){ 0, 0, ctx->sps.width, ctx->sps.height };
		return 0;
	}
	return -EINVAL;
}

static int vip_dec_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *f)
{
	if (f->index || (f->pixel_format != V4L2_PIX_FMT_H264 && !vip_fmt_find(f->pixel_format)))
		return -EINVAL;
	f->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	f->stepwise = (struct v4l2_frmsize_stepwise){
		VIP_DEC_W_MIN, VIP_DEC_W_MAX, 16, VIP_DEC_H_MIN, VIP_DEC_H_MAX, 16 };
	return 0;
}

static int vip_dec_subscribe(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subscribe(fh, sub);
	}
	return -EINVAL;
}

static int vip_dec_decoder_cmd(struct file *file, void *priv, struct v4l2_decoder_cmd *dc)
{
	struct vip_ctx *ctx = file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	int ret = v4l2_m2m_ioctl_try_decoder_cmd(file, priv, dc);

	if (ret)
		return ret;
	mutex_lock(&ctx->vip->lock);
	if (dc->cmd == V4L2_DEC_CMD_STOP) {
		/* the units' stream ends once fed; without one, the LAST buffer comes at once */
		if (vb2_is_streaming(v4l2_m2m_get_src_vq(m2m)) &&
		    vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m))) {
			if (ctx->state == VIP_DEC_RUNNING ||
			    (ctx->state == VIP_DEC_SETUP && v4l2_m2m_num_src_bufs_ready(m2m)))
				ctx->draining = true;
			else if (ctx->state == VIP_DEC_SETUP || ctx->state == VIP_DEC_HEADER)
				ctx->state = VIP_DEC_ENDING;
		}
	} else {
		/* START: after a drain, or keeping CAPTURE's buffers after a new size */
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m));
		if (ctx->state == VIP_DEC_STOPPED)
			ctx->state = ctx->have_header ? VIP_DEC_SETUP : VIP_DEC_HEADER;
		ctx->cap_ok = true;
	}
	mutex_unlock(&ctx->vip->lock);
	vip_dec_kick(ctx);
	return 0;
}

static const struct v4l2_ioctl_ops vip_dec_ioctl_ops = {
	.vidioc_querycap = vip_dec_querycap,
	.vidioc_enum_fmt_vid_cap = vip_dec_enum_fmt,
	.vidioc_enum_fmt_vid_out = vip_dec_enum_fmt,
	.vidioc_g_fmt_vid_cap = vip_dec_g_fmt,
	.vidioc_g_fmt_vid_out = vip_dec_g_fmt,
	.vidioc_try_fmt_vid_cap = vip_dec_try_fmt,
	.vidioc_try_fmt_vid_out = vip_dec_try_fmt,
	.vidioc_s_fmt_vid_cap = vip_dec_s_fmt,
	.vidioc_s_fmt_vid_out = vip_dec_s_fmt,
	.vidioc_g_selection = vip_dec_g_selection,
	.vidioc_enum_framesizes = vip_dec_enum_framesizes,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_try_decoder_cmd,
	.vidioc_decoder_cmd = vip_dec_decoder_cmd,
	.vidioc_subscribe_event = vip_dec_subscribe,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int vip_dec_queue_setup(struct vb2_queue *q, unsigned int *nbufs, unsigned int *nplanes,
			       unsigned int sizes[], struct device *alloc_devs[])
{
	struct vip_ctx *ctx = vb2_get_drv_priv(q);
	u32 size = V4L2_TYPE_IS_OUTPUT(q->type) ? ctx->out_size : ctx->size;

	if (*nplanes)
		return *nplanes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int vip_dec_buf_prepare(struct vb2_buffer *vb)
{
	struct vip_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (!V4L2_TYPE_IS_OUTPUT(vb->type) && vb2_plane_size(vb, 0) < ctx->size)
		return -EINVAL;
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static void vip_dec_buf_queue(struct vb2_buffer *vb)
{
	struct vip_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
	vip_dec_kick(ctx);
}

static int vip_dec_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vip_ctx *ctx = vb2_get_drv_priv(q);

	mutex_lock(&ctx->vip->lock);
	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		ctx->seq = 0;
	} else {
		ctx->cap_seq = 0;
		ctx->cap_ok = true;
	}
	mutex_unlock(&ctx->vip->lock);
	vip_dec_kick(ctx);
	return 0;
}

/*
 * OUTPUT's stop is a seek: the units' stream goes, the next unit restarts them. CAPTURE's
 * keeps the units' pictures for its restart, unless the stream was drained.
 */
static void vip_dec_stop_streaming(struct vb2_queue *q)
{
	struct vip_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *b;

	mutex_lock(&ctx->vip->lock);
	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		vip_dec_stop_units(ctx);
		ctx->draining = ctx->resizing = false;
		ctx->scanned = NULL;
		if (ctx->state == VIP_DEC_ERROR)
			ctx->have_header = false;
		ctx->state = ctx->have_header ? VIP_DEC_SETUP : VIP_DEC_HEADER;
		while ((b = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(b, VB2_BUF_STATE_ERROR);
	} else {
		if (ctx->state == VIP_DEC_STOPPED)
			ctx->state = ctx->have_header ? VIP_DEC_SETUP : VIP_DEC_HEADER;
		while ((b = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(b, VB2_BUF_STATE_ERROR);
	}
	mutex_unlock(&ctx->vip->lock);
}

static const struct vb2_ops vip_dec_qops = {
	.queue_setup = vip_dec_queue_setup,
	.buf_prepare = vip_dec_buf_prepare,
	.buf_queue = vip_dec_buf_queue,
	.start_streaming = vip_dec_start_streaming,
	.stop_streaming = vip_dec_stop_streaming,
};

static int vip_dec_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct vip_ctx *ctx = priv;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src->io_modes = VB2_MMAP | VB2_USERPTR | VB2_DMABUF;
	src->drv_priv = ctx;
	src->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src->ops = &vip_dec_qops;
	src->mem_ops = &vb2_vmalloc_memops;
	src->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src->lock = &ctx->vip->vdev_lock;
	src->dev = ctx->vip->dev;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst->io_modes = VB2_MMAP | VB2_DMABUF;
	dst->drv_priv = ctx;
	dst->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst->ops = &vip_dec_qops;
	dst->mem_ops = &vb2_dma_contig_memops;
	dst->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst->lock = &ctx->vip->vdev_lock;
	dst->dev = ctx->vip->dev;
	dst->allow_cache_hints = 1;
	return vb2_queue_init(dst);
}

static int vip_dec_open(struct file *file)
{
	struct vita_vip *vip = video_drvdata(file);
	struct vip_ctx *ctx;
	int ret = 0;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->vip = vip;
	ctx->fmt = &vip_fmts[0];
	ctx->out_size = VIP_DEC_OUT_SIZE;
	INIT_WORK(&ctx->work, vip_dec_work);
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(vip->m2m, ctx, vip_dec_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		return ret;
	}
	mutex_lock(&vip->lock);
	if (vip->ctx)
		ret = -EBUSY;
	else
		WRITE_ONCE(vip->ctx, ctx);
	mutex_unlock(&vip->lock);
	if (ret) {
		v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		return ret;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;
}

static int vip_dec_release(struct file *file)
{
	struct vip_ctx *ctx = file_to_ctx(file);
	struct vita_vip *vip = ctx->vip;
	unsigned int i;

	mutex_lock(&vip->lock);
	WRITE_ONCE(vip->ctx, NULL);
	mutex_unlock(&vip->lock);
	synchronize_irq(vip->irq);
	cancel_work_sync(&ctx->work);
	mutex_lock(&vip->vdev_lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&vip->vdev_lock);
	cancel_work_sync(&ctx->work);
	mutex_lock(&vip->lock);
	vip_dec_stop_units(ctx);
	if (vip->on)
		vip_off(vip);
	vip_memory_free(vip);
	mutex_unlock(&vip->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx->sps_nal);
	for (i = 0; i < VIP_DEC_PPS_IDS; i++)
		kfree(ctx->pps_nal[i]);
	kfree(ctx->params);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations vip_dec_fops = {
	.owner = THIS_MODULE,
	.open = vip_dec_open,
	.release = vip_dec_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* m2m's queues and helpers only: the work item, not m2m's jobs, runs the stream */
static void vip_dec_device_run(void *priv)
{
}

static int vip_dec_job_ready(void *priv)
{
	return 0;
}

static const struct v4l2_m2m_ops vip_dec_m2m_ops = {
	.device_run = vip_dec_device_run,
	.job_ready = vip_dec_job_ready,
};

static int vip_dec_register(struct vita_vip *vip)
{
	struct video_device *vdev = &vip->vdev;
	int ret;

	mutex_init(&vip->vdev_lock);
	ret = v4l2_device_register(vip->dev, &vip->v4l2_dev);
	if (ret)
		return ret;
	vip->m2m = v4l2_m2m_init(&vip_dec_m2m_ops);
	if (IS_ERR(vip->m2m)) {
		ret = PTR_ERR(vip->m2m);
		goto err_v4l2;
	}
	strscpy(vdev->name, "vita-vip", sizeof(vdev->name));
	vdev->v4l2_dev = &vip->v4l2_dev;
	vdev->fops = &vip_dec_fops;
	vdev->ioctl_ops = &vip_dec_ioctl_ops;
	vdev->lock = &vip->vdev_lock;
	vdev->release = video_device_release_empty;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, vip);
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;
	dev_dbg(vip->dev, "decoder at %s\n", video_device_node_name(vdev));
	return 0;
err_m2m:
	v4l2_m2m_release(vip->m2m);
err_v4l2:
	v4l2_device_unregister(&vip->v4l2_dev);
	return ret;
}

static void vip_dec_unregister(struct vita_vip *vip)
{
	video_unregister_device(&vip->vdev);
	v4l2_m2m_release(vip->m2m);
	v4l2_device_unregister(&vip->v4l2_dev);
}

/* the units' interrupt: the decoder's work, if one is open */
static void vip_dec_irq(struct vita_vip *vip)
{
	struct vip_ctx *ctx = READ_ONCE(vip->ctx);

	if (ctx)
		vip_dec_kick(ctx);
}

static int vita_vip_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reserved_mem *rmem;
	struct device_node *np;
	struct vita_vip *vip;
	int ret;

	vip = devm_kzalloc(dev, sizeof(*vip), GFP_KERNEL);
	if (!vip)
		return -ENOMEM;
	vip->dev = dev;
	mutex_init(&vip->lock);
	spin_lock_init(&vip->events_lock);
	init_waitqueue_head(&vip->wait);
	vip->mbox = map_shared(pdev, "mailbox");
	vip->tas = map_shared(pdev, "tas");
	vip->gate = map_shared(pdev, "gate");
	vip->baseclk = map_shared(pdev, "baseclk");
	vip->p2 = map_shared(pdev, "pervasive2");
	if (IS_ERR(vip->mbox) || IS_ERR(vip->tas) || IS_ERR(vip->gate) || IS_ERR(vip->baseclk) ||
	    IS_ERR(vip->p2))
		return dev_err_probe(dev, -EINVAL, "registers missing\n");
	vip->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(vip->reset))
		return dev_err_probe(dev, PTR_ERR(vip->reset), "no reset\n");
	vip->vddc = devm_regulator_get_optional(dev, "vddc");
	if (IS_ERR(vip->vddc)) {
		if (PTR_ERR(vip->vddc) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(vip->vddc), "no vddc\n");
		vip->vddc = NULL;
	} else {
		u32 vid222, vid111;

		if (!vita_vid_read_min(dev->of_node, "vid-222", &vid222) &&
		    !vita_vid_read_min(dev->of_node, "vid-111", &vid111) &&
		    vid222 > 0 && vid222 < VITA_VID_REF_UV / VITA_VID_STEP_UV &&
		    vid111 > 0 && vid111 < VITA_VID_REF_UV / VITA_VID_STEP_UV) {
			u32 uv222 = VITA_VID_REF_UV - vid222 * VITA_VID_STEP_UV;
			u32 uv111 = VITA_VID_REF_UV - vid111 * VITA_VID_STEP_UV;

			if (uv222 >= 800000 && uv222 <= 1200000 &&
			    uv111 >= 800000 && uv111 <= 1200000 && uv222 >= uv111) {
				vip->vddc_uv_222 = uv222;
				vip->vddc_uv_111 = uv111;
				dev_info(dev, "222 MHz at %u mV (VID 0x%x), 111 MHz at %u mV (VID 0x%x)\n",
					 uv222 / 1000, vid222, uv111 / 1000, vid111);
			} else {
				dev_warn(dev, "out-of-range VDDC VIDs 0x%x/0x%x, staying at 111 MHz\n",
					 vid222, vid111);
			}
		}
	}

	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	rmem = np ? of_reserved_mem_lookup(np) : NULL;
	of_node_put(np);
	if (!rmem || rmem->size != VIP_BLOCK_SIZE || rmem->base & (VIP_BLOCK_ALIGN - 1))
		return dev_err_probe(dev, -EINVAL, "memory-region: 1 MiB, 4 MiB aligned\n");
	vip->block_pa = rmem->base;
	vip->block = devm_memremap(dev, rmem->base, VIP_BLOCK_SIZE, MEMREMAP_WC);
	if (IS_ERR(vip->block))
		return PTR_ERR(vip->block);
	vip->irq = platform_get_irq(pdev, 0);
	if (vip->irq < 0)
		return vip->irq;
	ret = devm_request_irq(dev, vip->irq, vip_irq, IRQF_NO_AUTOEN, "vita-vip", vip);
	if (ret)
		return ret;
	vip->iftu2 = devm_vita_iftu2_get(dev);
	if (IS_ERR(vip->iftu2))
		return PTR_ERR(vip->iftu2);

	platform_set_drvdata(pdev, vip);
	ret = vip_dec_register(vip);
	if (ret)
		return ret;
	dev_dbg(dev, "block at %pa\n", &vip->block_pa);
	return 0;
}

static void vita_vip_remove(struct platform_device *pdev)
{
	struct vita_vip *vip = platform_get_drvdata(pdev);

	vip_dec_unregister(vip);
	if (vip->on)
		vip_off(vip);
	vip_memory_free(vip);
	release_firmware(vip->fw);
}

static int vita_vip_suspend(struct device *dev)
{
	struct vita_vip *vip = dev_get_drvdata(dev);
	struct vip_ctx *ctx;

	mutex_lock(&vip->lock);
	ctx = vip->ctx;
	if (ctx && (ctx->started || work_busy(&ctx->work))) {
		mutex_unlock(&vip->lock);
		return -EBUSY;
	}
	if (vip->on)
		vip_off(vip);
	mutex_unlock(&vip->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vita_vip_pm, vita_vip_suspend, NULL);

static const struct of_device_id vita_vip_of_match[] = {
	{ .compatible = "sony,vita-vip" },
	{ }
};
MODULE_DEVICE_TABLE(of, vita_vip_of_match);

static struct platform_driver vita_vip_driver = {
	.probe = vita_vip_probe,
	.remove = vita_vip_remove,
	.driver = {
		.name = "vita-vip",
		.of_match_table = vita_vip_of_match,
		.pm = pm_sleep_ptr(&vita_vip_pm),
	},
};
module_platform_driver(vita_vip_driver);

MODULE_DESCRIPTION("PlayStation Vita VIP video decoder");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(VIP_FIRMWARE);
