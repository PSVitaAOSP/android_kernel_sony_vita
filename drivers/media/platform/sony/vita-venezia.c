// SPDX-License-Identifier: GPL-2.0-only
/*
 * The PlayStation Vita's Venezia: eight MeP cores running Sony's codec engine (vnzimg) out of
 * 4 MiB of main memory at 0x40800000, where the image's own address map puts it (reserved, in
 * the kernel's linear map: it lies below the kernel). Started as
 * SceCodecEngineWrapper starts it (3.65 0x81000980) and driven through its mailbox: eight
 * request slots in the scratch memory (SPRAM, 0x1f840000), a doorbell and a reply interrupt
 * each (the Vita hardware notes).
 *
 * Audio decoding as SceAvcodec asks for it (0x81004dd0-0x8100505c, traced on the DevKit): per
 * codec a family of commands, +0 the decoder's memory size, +1 create, +2 delete, +3 decode
 * one frame. Each takes a 0x80-byte block that Sony's wrapper copies into SPRAM; the frame is
 * read from its physical address, the PCM written to SPRAM. A decoder's memory comes from the
 * image's own 2 MiB heap (command 0x1f2). /dev/vita-venezia: a decoder per open file.
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <drm/drm_mm.h>
#include <drm/psp2sgx_cdram.h>
#include <uapi/linux/vita-venezia.h>

#include "vita-media-bus.h"

#define VNZ_FIRMWARE		"vita/vnzimg.bin"
#define VNZ_IMAGE_PA		0x40800000u	/* the image's address map assumes it */
#define VNZ_IMAGE_SIZE		0x400000u
#define VNZ_IMAGE_MAX		0x200000u	/* below its heap at 0x40a00000 */

/* the image's heaps: a count at +0x340, then {key, base, size} */
#define VNZ_HEAPS		0x340u
#define VNZ_HEAPS_MAX		8
#define VNZ_HEAP_CDRAM		0x3000u		/* 128 MiB of CDRAM at 0x20000000: Linux's */
/* what replaces it, from psp2sgx's CDRAM (the firmware does not start with it elsewhere) */
#define VNZ_HEAP_CDRAM_SIZE	0x10000u

/* SPRAM: the boot word, the slots' command blocks, and Sony's bounce area at the top */
#define SPRAM_PA		0x1f840000u
#define SPRAM_SIZE		0x20000u
#define SPRAM_BOOT		0x0		/* 1 before the release, 8 once up, 0x10000 stopped */
#define  BOOT_START		1u
#define  BOOT_UP		8u
#define  BOOT_STOPPED		0x10000u
#define SPRAM_SLOT(s)		(0x400 + 0x100 * (s))
#define  SLOT_CMD		0x00		/* bits 8:0 the command, 0x10000 asks for a reply */
#define  SLOT_SEQ		0x04
#define  SLOT_ARG(n)		(0x08 + 4 * (n))
#define  SLOT_RESULT		0x18
#define  SLOT_STATE		0x1c		/* | 1 taken, | 2 done */
#define  SLOT_PID		0x20
#define SPRAM_BLOCK		0x1fc00		/* a request's block, where Sony's wrapper puts it */
#define SPRAM_PCM		0x1bc00		/* decoded PCM, below the block */
#define SPRAM_PCM_MAX		(SPRAM_BLOCK - SPRAM_PCM)
#define CMD_REPLY		0x10000u
#define VNZ_SLOTS		8

/* the mailbox (ScePervasiveMailboxReg), shared with the VIP */
#define MBOX_REPLY(s)		(0x010 + 4 * (s))	/* raises interrupt 80 + slot */
#define MBOX_DOORBELL(s)	(0x110 + 4 * (s))
#define  MBOX_RING		0x12345678u

#define GATE_VENEZIA		0x30
#define BASECLK_VENEZIA		0x20
#define  BASECLK_VENEZIA_111MHZ	4	/* the fastest at the boot voltage (VDDC); the Vita OS
					 * decoded at 41 MHz (1) */

/* Pervasive2: Venezia's windows (0x81000980) */
#define P2_300			0x300
#define P2_FENCE(n)		(0x304 + 4 * (n))	/* fenced start, image, image end, end */
#define P2_LOCAL		0x380			/* the local window's 8 MiB, at 0x00800000 */
#define P2_UNCACHED(n)		(0x390 + 4 * (n))	/* 0xf0000000 + n * 32 MiB */
#define P2_PUBLIC(n)		(0x3a0 + 4 * (n))	/* 0xc0000000 + n * 128 MiB */
#define P2_UNCACHED2(n)		(0x3b0 + 4 * (n))
#define P2_LOCAL2		0x400
#define P2_E08			0xe08
#define P2_E44			0xe44

/* the wrapper's own commands */
#define CMD_ALLOC		0x1f2		/* kind, size: the address */
#define CMD_FREE		0x1f3		/* kind, address, size */
#define CMD_PERF_INIT		0x1f7		/* a word for the firmware: the first request */
#define CMD_CORES		0x1f9		/* work spread over six cores */
#define CMD_STOP		0x1fc		/* no reply: the boot word goes to 0x10000 */
#define CMD_JPEG_DECODE		0x1c0		/* SceAvcodec sceJpegDecodeMJpegYCbCr */
#define CMD_JPEG_ENCODE		0x1c5		/* SceAvcodec ksceJpegEncoderEncode */
#define MEM_LOCAL		1		/* the image's heap 0x1000, 2 MiB at 0x40a00000 */
#define VNZ_JPEG_MAX_IN		(2u << 20)
#define VNZ_JPEG_MAX_OUT	(8u << 20)

/* a decoder's block (SceAvcodec 0x810035ec) */
#define BLK_HANDLE		0		/* the codec << 16 | the stream's index */
#define BLK_ES			1
#define BLK_ES_SIZE		2		/* in: the most to read; out: consumed */
#define BLK_PCM			3
#define BLK_PCM_SIZE		4		/* in: room; out: decoded */
#define BLK_WORD_LENGTH		5
#define BLK_MEM			8
#define BLK_MEM_SIZE		9
#define BLK_INFO		12		/* SceAudiodecInfo: its size, then the words */
#define BLK_WORDS		32

#define CODEC_QUERY		0
#define CODEC_CREATE		1
#define CODEC_DELETE		2
#define CODEC_DECODE		3
#define VNZ_STREAMS		8		/* SCE_AUDIODEC_*_MAX_STREAMS */
#define VNZ_ES_BUF		0x1000u

static const struct vnz_codec {
	u32 type, cmd;
	u32 es_max, pcm_max;	/* what SceAvcodec puts in the block (DevKit trace) */
	u32 info_size;
} vnz_codecs[] = {
	{ VITA_VNZ_CODEC_MP3, 0xb0, 0x5a1, 0x1200, 0x0c },
	{ VITA_VNZ_CODEC_AAC, 0xc0, 0x700, 0x1000, 0x14 },
};

struct vita_venezia {
	struct device *dev;
	void __iomem *mbox, *gate, *baseclk, *p2, *spram;
	void *image;
	struct reset_control *reset;
	int irqs[VNZ_SLOTS];
	struct mutex lock;		/* the engine, SPRAM and every request */
	struct completion done;
	unsigned int slot;
	u32 seq;
	bool on, dead;
	unsigned int generation;	/* starts: decoders made before one are gone */
	unsigned long streams[ARRAY_SIZE(vnz_codecs)];
	void *es;			/* the frame, read by its physical address */
	dma_addr_t es_pa;
	struct drm_mm_node heap;	/* in place of the image's CDRAM heap */
	u32 perf;			/* 0x1f7's word: create's second argument */
	void *pcm;			/* the PCM out of SPRAM, on its way to the caller */
	struct miscdevice misc;
};

struct vnz_dec {
	struct vita_venezia *vnz;
	const struct vnz_codec *codec;
	u32 info[4];
	unsigned int index;
	unsigned int generation;
	u32 mem, mem_size;
	bool open;
};

static irqreturn_t vnz_irq(int irq, void *data)
{
	struct vita_venezia *vnz = data;
	irqreturn_t ret = IRQ_NONE;
	unsigned int s;

	for (s = 0; s < VNZ_SLOTS; s++) {
		u32 st = readl(vnz->mbox + MBOX_REPLY(s));

		if (!st)
			continue;
		writel(st, vnz->mbox + MBOX_REPLY(s));
		ret = IRQ_HANDLED;
		if (st & 0xffff)
			complete(&vnz->done);
		/* Venezia asking the ARM for something: never seen for audio, not served */
		if (st >> 16)
			dev_err_ratelimited(vnz->dev, "slot %u: request %#x from Venezia\n", s,
					    st >> 16);
	}
	return ret;
}

static int vnz_call(struct vita_venezia *vnz, u32 cmd, u32 a0, u32 a1, u32 a2, u32 a3,
		    u32 *result)
{
	unsigned int s = vnz->slot = (vnz->slot + 1) % VNZ_SLOTS;
	void __iomem *b = vnz->spram + SPRAM_SLOT(s);

	lockdep_assert_held(&vnz->lock);
	if (vnz->dead)
		return -EIO;
	writel(CMD_REPLY | cmd, b + SLOT_CMD);
	writel(vnz->seq++, b + SLOT_SEQ);
	writel(a0, b + SLOT_ARG(0));
	writel(a1, b + SLOT_ARG(1));
	writel(a2, b + SLOT_ARG(2));
	writel(a3, b + SLOT_ARG(3));
	writel(0, b + SLOT_RESULT);
	writel(0, b + SLOT_STATE);
	writel(0, b + SLOT_PID);
	reinit_completion(&vnz->done);
	wmb();
	writel(MBOX_RING, vnz->mbox + MBOX_DOORBELL(s));
	if (!wait_for_completion_timeout(&vnz->done, HZ)) {
		/* no recovery: the engine stays as it is for a look */
		dev_err(vnz->dev, "command %#x in slot %u: no reply (state %#x, boot word %#x)\n",
			cmd, s, readl(b + SLOT_STATE), readl(vnz->spram + SPRAM_BOOT));
		vnz->dead = true;
		return -ETIMEDOUT;
	}
	*result = readl(b + SLOT_RESULT);
	return 0;
}

static void vnz_block_write(struct vita_venezia *vnz, const u32 *blk)
{
	memcpy_toio(vnz->spram + SPRAM_BLOCK, blk, BLK_WORDS * 4);
}

static void vnz_block_read(struct vita_venezia *vnz, u32 *blk)
{
	memcpy_fromio(blk, vnz->spram + SPRAM_BLOCK, BLK_WORDS * 4);
}

static int vnz_load(struct vita_venezia *vnz)
{
	const struct firmware *fw;
	unsigned int i, n;
	dma_addr_t pa;
	u32 *heaps;
	int ret;

	ret = request_firmware(&fw, VNZ_FIRMWARE, vnz->dev);
	if (ret) {
		dev_err(vnz->dev, "no %s (vnzimg.skprx's segment, firmware/extract-vnzimg.py): %d\n",
			VNZ_FIRMWARE, ret);
		return ret;
	}
	if (fw->size > VNZ_IMAGE_MAX || fw->size < VNZ_HEAPS + 4 + 12 * VNZ_HEAPS_MAX) {
		dev_err(vnz->dev, "%s: %zu bytes, not a vnzimg segment\n", VNZ_FIRMWARE, fw->size);
		release_firmware(fw);
		return -EINVAL;
	}
	memset(vnz->image, 0, VNZ_IMAGE_SIZE);
	memcpy(vnz->image, fw->data, fw->size);
	release_firmware(fw);

	if (!drm_mm_node_allocated(&vnz->heap)) {
		ret = psp2sgx_cdram_alloc_aligned(VNZ_HEAP_CDRAM_SIZE, VNZ_HEAP_CDRAM_SIZE,
						  &vnz->heap);
		if (ret) {
			dev_err(vnz->dev, "no CDRAM for the image's heap: %d\n", ret);
			return ret;
		}
	}
	heaps = vnz->image + VNZ_HEAPS;
	n = heaps[0];
	if (n > VNZ_HEAPS_MAX) {
		dev_err(vnz->dev, "%u heaps in the image: not 3.65's table\n", n);
		return -EINVAL;
	}
	for (i = 0; i < n; i++) {
		u32 *h = heaps + 1 + 3 * i;

		if (h[0] != VNZ_HEAP_CDRAM)
			continue;
		h[1] = vnz->heap.start;
		h[2] = VNZ_HEAP_CDRAM_SIZE;
		/* written through the kernel's cached mapping: out to memory for Venezia */
		pa = dma_map_single(vnz->dev, vnz->image, VNZ_IMAGE_SIZE, DMA_TO_DEVICE);
		if (dma_mapping_error(vnz->dev, pa))
			return -ENOMEM;
		dma_unmap_single(vnz->dev, pa, VNZ_IMAGE_SIZE, DMA_TO_DEVICE);
		return 0;
	}
	dev_err(vnz->dev, "no CDRAM heap (key %#x) in the image's table\n", VNZ_HEAP_CDRAM);
	return -EINVAL;
}

/* SceCodecEngineWrapper's start (0x81000980) and first requests (0x81003590) */
static int vnz_start(struct vita_venezia *vnz)
{
	static const u32 uncached[4] = { 0x1e000000, 0x20000000, 0x22000000, 0x40000000 };
	static const u32 public[4] = { 0x18000000, 0x20000000, 0x40000000, 0x48000000 };
	u32 boot, result;
	unsigned int i;
	int ret;

	lockdep_assert_held(&vnz->lock);
	ret = vita_media_bus_start(vnz->dev);
	if (ret)
		return ret;
	reset_control_assert(vnz->reset);
	ret = vnz_load(vnz);
	if (ret)
		return ret;

	writel(BASECLK_VENEZIA_111MHZ, vnz->baseclk + BASECLK_VENEZIA);
	writel(readl(vnz->gate + GATE_VENEZIA) | 1, vnz->gate + GATE_VENEZIA);
	writel(0x1d001000, vnz->p2 + P2_300);
	/*
	 * The Vita OS fences its kernel (0x40200000-0x42600000) but for the image; Linux's
	 * buffers are anywhere in main memory, so only the image is named, as for the VIP.
	 */
	writel(VNZ_IMAGE_PA, vnz->p2 + P2_FENCE(0));
	writel(VNZ_IMAGE_PA, vnz->p2 + P2_FENCE(1));
	writel(VNZ_IMAGE_PA + VNZ_IMAGE_SIZE, vnz->p2 + P2_FENCE(2));
	writel(VNZ_IMAGE_PA + VNZ_IMAGE_SIZE, vnz->p2 + P2_FENCE(3));
	writel(VNZ_IMAGE_PA, vnz->p2 + P2_LOCAL);
	for (i = 0; i < 4; i++) {
		writel(uncached[i], vnz->p2 + P2_UNCACHED(i));
		writel(public[i], vnz->p2 + P2_PUBLIC(i));
		writel(uncached[i], vnz->p2 + P2_UNCACHED2(i));
	}
	writel(VNZ_IMAGE_PA, vnz->p2 + P2_LOCAL2);
	writel(0xffff0000, vnz->p2 + P2_E08);
	writel(1, vnz->p2 + P2_E44);

	for (i = 0; i < VNZ_SLOTS; i++)
		writel(readl(vnz->mbox + MBOX_REPLY(i)), vnz->mbox + MBOX_REPLY(i));
	writel(BOOT_START, vnz->spram + SPRAM_BOOT);
	wmb();
	reset_control_deassert(vnz->reset);
	ret = readl_poll_timeout(vnz->spram + SPRAM_BOOT, boot, boot == BOOT_UP, 100, 1000000);
	if (ret) {
		dev_err(vnz->dev, "the firmware did not come up: boot word %#x\n", boot);
		reset_control_assert(vnz->reset);
		return ret;
	}
	for (i = 0; i < VNZ_SLOTS; i++)
		enable_irq(vnz->irqs[i]);
	vnz->on = true;
	vnz->dead = false;
	vnz->generation++;
	memset(vnz->streams, 0, sizeof(vnz->streams));

	/* the performance monitor's word, as the wrapper's bounce in SPRAM */
	writel(0, vnz->spram + SPRAM_BLOCK);
	ret = vnz_call(vnz, CMD_PERF_INIT, SPRAM_PA + SPRAM_BLOCK, 0, 0, 0, &result);
	if (!ret && result)
		ret = -EIO;
	if (!ret)
		ret = vnz_call(vnz, CMD_CORES, 6, 0, 0, 0, &result);
	if (ret) {
		dev_err(vnz->dev, "start-up requests: %d (result %#x)\n", ret, result);
		return ret;
	}
	vnz->perf = readl(vnz->spram + SPRAM_BLOCK);
	dev_info(vnz->dev, "up: performance word %#x, six cores %#x\n", vnz->perf, result);
	return 0;
}

/* SceCodecEngineWrapper's stop (0x81000abc) */
static void vnz_stop(struct vita_venezia *vnz)
{
	void __iomem *b;
	unsigned int i;
	u32 boot;

	lockdep_assert_held(&vnz->lock);
	if (!vnz->on)
		return;
	if (!vnz->dead) {
		vnz->slot = (vnz->slot + 1) % VNZ_SLOTS;
		b = vnz->spram + SPRAM_SLOT(vnz->slot);
		writel(CMD_STOP, b + SLOT_CMD);
		writel(vnz->seq++, b + SLOT_SEQ);
		writel(0, b + SLOT_STATE);
		wmb();
		writel(MBOX_RING, vnz->mbox + MBOX_DOORBELL(vnz->slot));
		if (readl_poll_timeout(vnz->spram + SPRAM_BOOT, boot, boot == BOOT_STOPPED, 100,
				       100000))
			dev_err(vnz->dev, "no stop: boot word %#x\n", boot);
	}
	for (i = 0; i < VNZ_SLOTS; i++)
		disable_irq(vnz->irqs[i]);
	reset_control_assert(vnz->reset);
	writel(readl(vnz->gate + GATE_VENEZIA) & ~1u, vnz->gate + GATE_VENEZIA);
	vnz->on = false;
}

static void vnz_dec_block(struct vnz_dec *dec, u32 *blk)
{
	unsigned int i;

	memset(blk, 0, BLK_WORDS * 4);
	blk[BLK_HANDLE] = (dec->codec->type & 0x3fff) << 16 | dec->index;
	blk[BLK_WORD_LENGTH] = 16;
	blk[BLK_MEM] = dec->mem;
	blk[BLK_MEM_SIZE] = dec->mem_size;
	blk[BLK_INFO] = dec->codec->info_size;
	for (i = 0; i < dec->codec->info_size / 4 - 1; i++)
		blk[BLK_INFO + 1 + i] = dec->info[i];
}

/* SceAvcodec's library init (0x810037c8) and create (0x8100424c) for one stream */
static int vnz_dec_create(struct vnz_dec *dec)
{
	struct vita_venezia *vnz = dec->vnz;
	unsigned long *streams = &vnz->streams[dec->codec - vnz_codecs];
	u32 blk[BLK_WORDS], result;
	int ret;

	lockdep_assert_held(&vnz->lock);
	if (!vnz->on) {
		ret = vnz_start(vnz);
		if (ret)
			return ret;
	}
	dec->index = find_first_zero_bit(streams, VNZ_STREAMS);
	if (dec->index >= VNZ_STREAMS)
		return -EBUSY;

	memset(blk, 0, sizeof(blk));
	blk[BLK_HANDLE] = (dec->codec->type & 0x3fff) << 16;
	vnz_block_write(vnz, blk);
	ret = vnz_call(vnz, dec->codec->cmd + CODEC_QUERY, SPRAM_PA + SPRAM_BLOCK, 0, 0, 0,
		       &result);
	if (ret)
		return ret;
	vnz_block_read(vnz, blk);
	dec->mem_size = blk[BLK_MEM_SIZE];
	if (result || !dec->mem_size || dec->mem_size > 0x100000) {
		dev_err(vnz->dev, "codec %#x: memory size %#x, result %#x\n", dec->codec->type,
			dec->mem_size, result);
		return -EIO;
	}
	ret = vnz_call(vnz, CMD_ALLOC, MEM_LOCAL, dec->mem_size, 0, 0, &dec->mem);
	if (ret)
		return ret;
	if (!dec->mem)
		return -ENOMEM;

	/* as Sony's: the block names the buffers for create too */
	vnz_dec_block(dec, blk);
	blk[BLK_ES] = vnz->es_pa;
	blk[BLK_PCM] = SPRAM_PA + SPRAM_PCM;
	vnz_block_write(vnz, blk);
	/* SceAvcodec's: the block and the performance word (SceCodecEngineWrapper 6A1184EA(0)) */
	ret = vnz_call(vnz, dec->codec->cmd + CODEC_CREATE, SPRAM_PA + SPRAM_BLOCK, vnz->perf, 0,
		       0, &result);
	if (!ret && result) {
		dev_err(vnz->dev, "codec %#x: create: %#x\n", dec->codec->type, result);
		ret = -EINVAL;
	}
	if (ret) {
		vnz_call(vnz, CMD_FREE, MEM_LOCAL, dec->mem, dec->mem_size, 0, &result);
		return ret;
	}
	set_bit(dec->index, streams);
	dec->generation = vnz->generation;
	dec->open = true;
	return 0;
}

static void vnz_dec_delete(struct vnz_dec *dec)
{
	struct vita_venezia *vnz = dec->vnz;
	u32 blk[BLK_WORDS], result;

	lockdep_assert_held(&vnz->lock);
	if (!dec->open)
		return;
	dec->open = false;
	if (!vnz->on || dec->generation != vnz->generation)
		return;
	vnz_dec_block(dec, blk);
	vnz_block_write(vnz, blk);
	if (!vnz_call(vnz, dec->codec->cmd + CODEC_DELETE, SPRAM_PA + SPRAM_BLOCK, 0, 0, 0,
		      &result) && result)
		dev_err(vnz->dev, "codec %#x: delete: %#x\n", dec->codec->type, result);
	vnz_call(vnz, CMD_FREE, MEM_LOCAL, dec->mem, dec->mem_size, 0, &result);
	clear_bit(dec->index, &vnz->streams[dec->codec - vnz_codecs]);
}

static long vnz_open_ioctl(struct vnz_dec *dec, void __user *arg)
{
	struct vita_vnz_open op;
	unsigned int i;
	int ret;

	if (copy_from_user(&op, arg, sizeof(op)))
		return -EFAULT;
	if (dec->codec)
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(vnz_codecs); i++)
		if (vnz_codecs[i].type == op.codec)
			break;
	if (i == ARRAY_SIZE(vnz_codecs))
		return -EINVAL;
	if (op.codec == VITA_VNZ_CODEC_MP3 &&
	    (op.info[0] < 1 || op.info[0] > 2 || op.info[1] == 1 || op.info[1] > 3))
		return -EINVAL;
	if (op.codec == VITA_VNZ_CODEC_AAC &&
	    (op.info[0] > 1 || op.info[1] < 1 || op.info[1] > 2 || op.info[3] > 1))
		return -EINVAL;
	dec->codec = &vnz_codecs[i];
	memcpy(dec->info, op.info, sizeof(dec->info));
	mutex_lock(&dec->vnz->lock);
	ret = vnz_dec_create(dec);
	mutex_unlock(&dec->vnz->lock);
	if (ret)
		dec->codec = NULL;
	return ret;
}

/* SceAvcodec's decode (0x810044cc, pack 0x81004c40) */
static long vnz_decode_ioctl(struct vnz_dec *dec, void __user *arg)
{
	struct vita_venezia *vnz = dec->vnz;
	const struct vnz_codec *codec = dec->codec;
	struct vita_vnz_decode d;
	u32 blk[BLK_WORDS], result, pcm;
	int ret;

	if (copy_from_user(&d, arg, sizeof(d)))
		return -EFAULT;
	if (!codec)
		return -EINVAL;
	if (!d.es_size || d.es_size > codec->es_max)
		return -EINVAL;

	mutex_lock(&vnz->lock);
	if (dec->open && (!vnz->on || dec->generation != vnz->generation))
		dec->open = false;	/* Venezia restarted since (a suspend): a new decoder */
	if (!dec->open) {
		ret = vnz_dec_create(dec);
		if (ret)
			goto out;
	}
	memset(vnz->es, 0, codec->es_max);
	if (copy_from_user(vnz->es, u64_to_user_ptr(d.es), d.es_size)) {
		ret = -EFAULT;
		goto out;
	}
	vnz_dec_block(dec, blk);
	blk[BLK_ES] = vnz->es_pa;
	blk[BLK_ES_SIZE] = codec->es_max;
	blk[BLK_PCM] = SPRAM_PA + SPRAM_PCM;
	blk[BLK_PCM_SIZE] = codec->pcm_max;
	vnz_block_write(vnz, blk);
	wmb();
	ret = vnz_call(vnz, codec->cmd + CODEC_DECODE, SPRAM_PA + SPRAM_BLOCK, 1, 0, 1, &result);
	if (ret)
		goto out;
	vnz_block_read(vnz, blk);
	if (result) {
		dev_dbg(vnz->dev, "codec %#x: decode: %#x\n", codec->type, result);
		ret = -EIO;
		goto out;
	}
	pcm = blk[BLK_PCM_SIZE];
	if (pcm > SPRAM_PCM_MAX || blk[BLK_ES_SIZE] > d.es_size) {
		dev_err(vnz->dev, "codec %#x: %#x PCM bytes from %#x consumed of %#x\n",
			codec->type, pcm, blk[BLK_ES_SIZE], d.es_size);
		ret = -EIO;
		goto out;
	}
	if (pcm > d.pcm_size) {
		ret = -ENOSPC;
		goto out;
	}
	memcpy_fromio(vnz->pcm, vnz->spram + SPRAM_PCM, pcm);
	if (copy_to_user(u64_to_user_ptr(d.pcm), vnz->pcm, pcm)) {
		ret = -EFAULT;
		goto out;
	}
	d.es_size = blk[BLK_ES_SIZE];
	d.pcm_size = pcm;
	memcpy(d.info, &blk[BLK_INFO + 1], sizeof(d.info));
	ret = copy_to_user(arg, &d, sizeof(d)) ? -EFAULT : 0;
out:
	mutex_unlock(&vnz->lock);
	return ret;
}

/* Venezia hardware JPEG decode (cmd 0x1c0: avcodec.c:11097-11109) */
static long vnz_jpeg_decode_ioctl(struct vnz_dec *dec, void __user *arg)
{
	struct vita_venezia *vnz = dec->vnz;
	struct vita_vnz_jpeg_decode req;
	void *in_va = NULL, *out_va = NULL;
	dma_addr_t in_pa, out_pa;
	u32 blk[10] = {};
	u32 result = 0;
	u32 in_alloc, out_alloc;
	int ret;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	if (!req.in_size || req.in_size > VNZ_JPEG_MAX_IN ||
	    !req.out_size || req.out_size > VNZ_JPEG_MAX_OUT)
		return -EINVAL;
	if (req.downscale != 1 && req.downscale != 2 &&
	    req.downscale != 4 && req.downscale != 8)
		req.downscale = 1;
	if (!req.decode_mode)
		req.decode_mode = 1;

	in_alloc = ALIGN(req.in_size, 256);
	out_alloc = ALIGN(req.out_size, 256);
	in_va = dma_alloc_coherent(vnz->dev, in_alloc, &in_pa, GFP_KERNEL);
	out_va = dma_alloc_coherent(vnz->dev, out_alloc, &out_pa, GFP_KERNEL);
	if (!in_va || !out_va) {
		ret = -ENOMEM;
		goto err_free;
	}
	if (copy_from_user(in_va, u64_to_user_ptr(req.in_buf), req.in_size)) {
		ret = -EFAULT;
		goto err_free;
	}

	mutex_lock(&vnz->lock);
	if (!vnz->on) {
		ret = vnz_start(vnz);
		if (ret)
			goto err_unlock;
	}

	blk[0] = 0;
	blk[1] = (u32)in_pa;
	blk[2] = req.in_size;
	blk[3] = (u32)out_pa;
	blk[4] = req.out_size;
	blk[5] = req.decode_mode;
	blk[6] = req.downscale;
	memcpy_toio(vnz->spram + SPRAM_BLOCK, blk, sizeof(blk));
	wmb();

	ret = vnz_call(vnz, CMD_JPEG_DECODE, vnz->perf, SPRAM_PA + SPRAM_BLOCK, 0, 0, &result);
	if (!ret) {
		memcpy_fromio(blk, vnz->spram + SPRAM_BLOCK, sizeof(blk));
		if ((s32)result < 0) {
			dev_dbg(vnz->dev, "jpeg decode failed: %#x\n", result);
			ret = -EIO;
		}
	}
err_unlock:
	mutex_unlock(&vnz->lock);
	if (ret)
		goto err_free;

	if (copy_to_user(u64_to_user_ptr(req.out_buf), out_va, req.out_size)) {
		ret = -EFAULT;
		goto err_free;
	}
	req.width = (result >> 16) & 0xffff;
	req.height = result & 0xffff;
	req.sampling = blk[7];
	ret = copy_to_user(arg, &req, sizeof(req)) ? -EFAULT : 0;

err_free:
	if (out_va)
		dma_free_coherent(vnz->dev, out_alloc, out_va, out_pa);
	if (in_va)
		dma_free_coherent(vnz->dev, in_alloc, in_va, in_pa);
	return ret;
}

/* Venezia hardware JPEG encode (cmd 0x1c5: avcodec.c:12524-12536, 12783-12841) */
static long vnz_jpeg_encode_ioctl(struct vnz_dec *dec, void __user *arg)
{
	struct vita_venezia *vnz = dec->vnz;
	struct vita_vnz_jpeg_encode req;
	void *in_va = NULL, *out_va = NULL;
	dma_addr_t in_pa, out_pa;
	u8 ctx[0x180] = {};
	u32 result = 0;
	u32 in_alloc, out_cap;
	int ret;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	if ((req.pixel_format != VITA_VNZ_JPEG_FMT_YUV420 &&
	     req.pixel_format != VITA_VNZ_JPEG_FMT_YUV422) ||
	    !req.frame_w || !req.frame_h || (req.frame_w & 0xf) ||
	    (req.frame_h & (req.pixel_format == VITA_VNZ_JPEG_FMT_YUV420 ? 0xf : 0x7)) ||
	    req.valid_w > req.frame_w || req.valid_h > req.frame_h ||
	    !req.in_size || req.in_size > VNZ_JPEG_MAX_OUT ||
	    req.out_size < 256 || req.out_size > VNZ_JPEG_MAX_IN)
		return -EINVAL;

	in_alloc = ALIGN(req.in_size, 256);
	out_cap = round_down(req.out_size, 256);
	in_va = dma_alloc_coherent(vnz->dev, in_alloc, &in_pa, GFP_KERNEL);
	out_va = dma_alloc_coherent(vnz->dev, out_cap, &out_pa, GFP_KERNEL);
	if (!in_va || !out_va) {
		ret = -ENOMEM;
		goto err_free;
	}
	if (copy_from_user(in_va, u64_to_user_ptr(req.in_buf), req.in_size)) {
		ret = -EFAULT;
		goto err_free;
	}

	/* Populate 0x180-byte SceJpegEncoderContext per ksceJpegEncoderInit */
	*(u32 *)(ctx + 0x00) = (u32)out_pa;
	*(u32 *)(ctx + 0x04) = (u32)out_pa + out_cap;
	ctx[0x0d] = req.compression ? req.compression : 0x40;
	*(u16 *)(ctx + 0x14) = req.valid_w ? req.valid_w : req.frame_w;
	*(u16 *)(ctx + 0x16) = req.valid_h ? req.valid_h : req.frame_h;
	*(u16 *)(ctx + 0x18) = req.frame_w;
	*(u16 *)(ctx + 0x1a) = req.frame_h;
	ctx[0x1c] = req.pixel_format;
	ctx[0x1d] = req.header_mode ? 1 : 0;
	ctx[0x1f] = 0;

	mutex_lock(&vnz->lock);
	if (!vnz->on) {
		ret = vnz_start(vnz);
		if (ret)
			goto err_unlock;
	}

	memcpy_toio(vnz->spram + SPRAM_BLOCK, ctx, sizeof(ctx));
	wmb();

	ret = vnz_call(vnz, CMD_JPEG_ENCODE, vnz->perf, SPRAM_PA + SPRAM_BLOCK,
		       (u32)in_pa, req.in_size, &result);
	if (!ret && ((s32)result <= 0 || result > out_cap)) {
		dev_dbg(vnz->dev, "jpeg encode failed: %#x\n", result);
		ret = -EIO;
	}
err_unlock:
	mutex_unlock(&vnz->lock);
	if (ret)
		goto err_free;

	if (copy_to_user(u64_to_user_ptr(req.out_buf), out_va, result)) {
		ret = -EFAULT;
		goto err_free;
	}
	req.out_size = result;
	ret = copy_to_user(arg, &req, sizeof(req)) ? -EFAULT : 0;

err_free:
	if (out_va)
		dma_free_coherent(vnz->dev, out_cap, out_va, out_pa);
	if (in_va)
		dma_free_coherent(vnz->dev, in_alloc, in_va, in_pa);
	return ret;
}

static long vnz_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct vnz_dec *dec = file->private_data;

	switch (cmd) {
	case VITA_VNZ_IOC_OPEN:
		return vnz_open_ioctl(dec, (void __user *)arg);
	case VITA_VNZ_IOC_DECODE:
		return vnz_decode_ioctl(dec, (void __user *)arg);
	case VITA_VNZ_IOC_JPEG_DECODE:
		return vnz_jpeg_decode_ioctl(dec, (void __user *)arg);
	case VITA_VNZ_IOC_JPEG_ENCODE:
		return vnz_jpeg_encode_ioctl(dec, (void __user *)arg);
	}
	return -ENOTTY;
}

static int vnz_fopen(struct inode *inode, struct file *file)
{
	struct vita_venezia *vnz = container_of(file->private_data, struct vita_venezia, misc);
	struct vnz_dec *dec = kzalloc(sizeof(*dec), GFP_KERNEL);

	if (!dec)
		return -ENOMEM;
	dec->vnz = vnz;
	file->private_data = dec;
	return 0;
}

static int vnz_release(struct inode *inode, struct file *file)
{
	struct vnz_dec *dec = file->private_data;

	mutex_lock(&dec->vnz->lock);
	vnz_dec_delete(dec);
	mutex_unlock(&dec->vnz->lock);
	kfree(dec);
	return 0;
}

static const struct file_operations vnz_fops = {
	.owner = THIS_MODULE,
	.open = vnz_fopen,
	.release = vnz_release,
	.unlocked_ioctl = vnz_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void __iomem *map_shared(struct platform_device *pdev, const char *name)
{
	struct resource *r = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	/* pages other drivers use too: mapped, not claimed */
	if (!r)
		return IOMEM_ERR_PTR(-EINVAL);
	return devm_ioremap(&pdev->dev, r->start, resource_size(r)) ?: IOMEM_ERR_PTR(-ENOMEM);
}

static int vita_venezia_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vita_venezia *vnz;
	struct reserved_mem *rmem;
	struct device_node *np;
	struct resource *r;
	unsigned int i;
	int ret;

	vnz = devm_kzalloc(dev, sizeof(*vnz), GFP_KERNEL);
	if (!vnz)
		return -ENOMEM;
	vnz->dev = dev;
	mutex_init(&vnz->lock);
	init_completion(&vnz->done);
	vnz->mbox = map_shared(pdev, "mailbox");
	vnz->gate = map_shared(pdev, "gate");
	vnz->baseclk = map_shared(pdev, "baseclk");
	vnz->p2 = map_shared(pdev, "pervasive2");
	if (IS_ERR(vnz->mbox) || IS_ERR(vnz->gate) || IS_ERR(vnz->baseclk) || IS_ERR(vnz->p2))
		return dev_err_probe(dev, -EINVAL, "registers missing\n");
	r = platform_get_resource_byname(pdev, IORESOURCE_MEM, "spram");
	if (!r || r->start != SPRAM_PA || resource_size(r) != SPRAM_SIZE)
		return dev_err_probe(dev, -EINVAL, "spram: 128 KiB at %#x\n", SPRAM_PA);
	vnz->spram = devm_ioremap_resource(dev, r);
	if (IS_ERR(vnz->spram))
		return PTR_ERR(vnz->spram);
	vnz->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(vnz->reset))
		return dev_err_probe(dev, PTR_ERR(vnz->reset), "no reset\n");

	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	rmem = np ? of_reserved_mem_lookup(np) : NULL;
	of_node_put(np);
	if (!rmem || rmem->base != VNZ_IMAGE_PA || rmem->size != VNZ_IMAGE_SIZE)
		return dev_err_probe(dev, -EINVAL, "memory-region: 4 MiB at %#x\n", VNZ_IMAGE_PA);
	vnz->image = devm_memremap(dev, rmem->base, VNZ_IMAGE_SIZE, MEMREMAP_WB);
	if (IS_ERR(vnz->image))
		return PTR_ERR(vnz->image);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	vnz->es = dmam_alloc_coherent(dev, VNZ_ES_BUF, &vnz->es_pa, GFP_KERNEL);
	vnz->pcm = devm_kmalloc(dev, SPRAM_PCM_MAX, GFP_KERNEL);
	if (!vnz->es || !vnz->pcm)
		return -ENOMEM;

	for (i = 0; i < VNZ_SLOTS; i++) {
		vnz->irqs[i] = platform_get_irq(pdev, i);
		if (vnz->irqs[i] < 0)
			return vnz->irqs[i];
		ret = devm_request_irq(dev, vnz->irqs[i], vnz_irq, IRQF_NO_AUTOEN, "vita-venezia",
				       vnz);
		if (ret)
			return ret;
	}

	vnz->misc.minor = MISC_DYNAMIC_MINOR;
	vnz->misc.name = "vita-venezia";
	vnz->misc.fops = &vnz_fops;
	vnz->misc.parent = dev;
	vnz->misc.mode = 0666;
	platform_set_drvdata(pdev, vnz);
	return misc_register(&vnz->misc);
}

static void vita_venezia_remove(struct platform_device *pdev)
{
	struct vita_venezia *vnz = platform_get_drvdata(pdev);

	misc_deregister(&vnz->misc);
	mutex_lock(&vnz->lock);
	vnz_stop(vnz);
	mutex_unlock(&vnz->lock);
	if (drm_mm_node_allocated(&vnz->heap))
		psp2sgx_cdram_free(&vnz->heap);
}

/* Sony stops Venezia for a suspend and starts it again; decoders open across one are remade */
static int vita_venezia_suspend(struct device *dev)
{
	struct vita_venezia *vnz = dev_get_drvdata(dev);

	mutex_lock(&vnz->lock);
	vnz_stop(vnz);
	mutex_unlock(&vnz->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vita_venezia_pm, vita_venezia_suspend, NULL);

static const struct of_device_id vita_venezia_of_match[] = {
	{ .compatible = "sony,vita-venezia" },
	{ }
};
MODULE_DEVICE_TABLE(of, vita_venezia_of_match);

static struct platform_driver vita_venezia_driver = {
	.probe = vita_venezia_probe,
	.remove = vita_venezia_remove,
	.driver = {
		.name = "vita-venezia",
		.of_match_table = vita_venezia_of_match,
		.pm = pm_sleep_ptr(&vita_venezia_pm),
	},
};
module_platform_driver(vita_venezia_driver);

MODULE_DESCRIPTION("PlayStation Vita Venezia codec engine: audio decoding");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(VNZ_FIRMWARE);
