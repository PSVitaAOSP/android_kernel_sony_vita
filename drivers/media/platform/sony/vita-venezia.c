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
#include <linux/cma.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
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

#include "vita-iftu2.h"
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
#define VNZ_HEAP_CDRAM_SIZE	0x40000u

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
#define CMD_VID_ENG_QUERY_MEM	0x060		/* DSP0 video engine query work size */
#define CMD_VID_ENG_CREATE	0x061		/* DSP0 video engine create */
#define CMD_VID_ENG_DELETE	0x062		/* DSP0 video engine delete */
#define CMD_AVCENC_QUERY_MEM	0x010		/* AVC encoder query mem sizes */
#define CMD_AVCENC_CREATE	0x011		/* AVC encoder create + SPS/PPS + SetParam */
#define CMD_AVCENC_ENCODE	0x012		/* AVC encoder encode frame + GetNal */
#define CMD_AVCENC_STOP		0x013		/* AVC encoder flush/stop + GetNal */
#define CMD_AVCENC_DELETE	0x014		/* AVC encoder delete */
#define MEM_LOCAL		1		/* the image's heap 0x1000, 2 MiB at 0x40a00000 */
#define VNZ_JPEG_MAX_IN		(2u << 20)
#define VNZ_JPEG_MAX_OUT	(8u << 20)

#define VNZ_AVC_CMD_FLUSH	0x00
#define VNZ_AVC_CMD_NORMAL	0x01
#define VNZ_AVC_CMD_FORCE_IDR	0x20
#define VNZ_AVC_CMD_FORCE_I	0x40

struct vnz_vid_engine_ctrl {
	u32 work_header_pa;
	u32 engine_handle;
	u32 reserved_08[6];
	u32 num_dec_streams;
	u32 num_enc_streams;
	u32 max_mb_pool_param;
	u16 max_width;
	u16 pad_2e;
	u32 reserved_30[2];
	u32 work_buf_pa;
	u32 work_buf_size;
	u8  pad_40[0xc0];
} __packed;

struct vnz_avcenc_nal {
	u32 data_pa;
	u32 size;
	u8  nal_type;
	u8  nal_ref_idc;
	u16 pad;
} __packed;

struct vnz_avcenc_pic_slot {
	u32 y_buf_pa;
	u32 reserved_04[3];
	u16 width;
	u16 height;
	u16 pitch_y;
	u16 pitch_c;
	u8  encode_cmd;
	u8  pad_19[3];
	u32 out_au_count;
} __packed;

struct vnz_avcenc_au_info {
	u32 es_data_pa;
	u32 es_size;
	u32 num_nals;
	u8  pic_type;
	u8  field_0d;
	u8  status;
	u8  pad_0f;
	u32 info1;
	u32 info0;
	u8  pad_18[0xe8];
} __packed;

struct vnz_avcenc_ctrl {
	u32 priv_state_pa;
	u32 enc_handle;

	u32 engine_handle;
	u8  profile_idc;
	u8  level_idc;
	u16 width;
	u16 height;
	u8  reserved_12;
	u8  num_slices;
	u8  reserved_14;
	u8  num_ref_frames;
	u8  entropy_mode;
	u8  deblock_mode;
	u32 num_units_in_tick;
	u32 time_scale;
	u32 max_bitrate;
	u32 max_cpb_size;
	u8  preset_mode;
	u8  no_vui_flag;
	u8  idr_enable;
	u8  pad_2b;
	u32 sar_ptr_mep;
	u32 vui_ptr_mep;
	u32 reserved_34;

	u8  aspect_ratio_idc;
	u8  pad_39[3];
	u16 sar_width;
	u16 sar_height;
	u8  vui_color_present;
	u8  pad_41[3];
	u8  vui_video_format;
	u8  vui_full_range;
	u8  vui_color_desc_present;
	u8  vui_color_primaries;
	u8  vui_transfer_char;
	u8  vui_matrix_coeffs;
	u16 pad_4a;

	u32 sw_mem_pa;
	u32 sw_mem_size;
	u32 hw_work_pa;
	u32 hw_work_size;
	u32 es_max_size;

	struct vnz_avcenc_nal sps;
	struct vnz_avcenc_nal pps;

	u32 target_bitrate;
	u32 rc_max_br_or_iqp;
	u32 rc_vbv_or_pqp;
	u32 idr_interval;
	u32 dyn_num_units;
	u32 dyn_time_scale;

	u32 au_info_pa;
	u32 au_max_out;
	struct vnz_avcenc_nal nals[12];
	u32 sps_scratch_pa;
	u32 pps_scratch_pa;

	u32 cur_slot;
	struct vnz_avcenc_pic_slot slot[2];
	u32 reserved_174[2];
	u32 encode_arg6;
	u8  pad_180[0x80];
} __packed;

static_assert(sizeof(struct vnz_vid_engine_ctrl) == 0x100);
static_assert(offsetof(struct vnz_vid_engine_ctrl, work_buf_size) == 0x3c);
static_assert(sizeof(struct vnz_avcenc_nal) == 0x0c);
static_assert(sizeof(struct vnz_avcenc_pic_slot) == 0x20);
static_assert(sizeof(struct vnz_avcenc_au_info) == 0x100);
static_assert(sizeof(struct vnz_avcenc_ctrl) == 0x200);
static_assert(offsetof(struct vnz_avcenc_ctrl, sw_mem_pa) == 0x4c);
static_assert(offsetof(struct vnz_avcenc_ctrl, sps) == 0x60);
static_assert(offsetof(struct vnz_avcenc_ctrl, target_bitrate) == 0x78);
static_assert(offsetof(struct vnz_avcenc_ctrl, au_info_pa) == 0x90);
static_assert(offsetof(struct vnz_avcenc_ctrl, sps_scratch_pa) == 0x128);
static_assert(offsetof(struct vnz_avcenc_ctrl, cur_slot) == 0x130);
static_assert(offsetof(struct vnz_avcenc_ctrl, slot) == 0x134);
static_assert(offsetof(struct vnz_avcenc_ctrl, encode_arg6) == 0x17c);

/* Control & scratch block layout inside one coherent 0x800-byte allocation */
#define VNZ_AVC_OFF_ENG		0x000
#define VNZ_AVC_OFF_WORK_HDR	0x100
#define VNZ_AVC_OFF_PRIV	0x200
#define VNZ_AVC_OFF_AU_INFO	0x300
#define VNZ_AVC_OFF_SPS_SCR	0x400
#define VNZ_AVC_OFF_PPS_SCR	0x500
#define VNZ_AVC_OFF_ENC		0x600
#define VNZ_AVC_CTRL_SIZE	0x800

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
	struct cma *cma;
	struct page *image_pages;
	unsigned int open_fds;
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
	struct vita_iftu2 *iftu;	/* IFTU2 for AVC encoder 0x80020000 input conversion */
	bool avc_active;		/* single AVC encoder stream at a time */
	struct miscdevice misc;
};

/* Contiguous CDRAM buffer: always inside 0x20000000-0x27FFFFFF so Venezia's
 * 0x00804FDE maps it into L2-coherent public memory (0xC8000000-0xCFFFFFFF)
 * shared across all 8 MPE cores, using zero main RAM. */
struct vnz_cdram_buf {
	struct drm_mm_node node;
	void __iomem *iomem;
	void *va;
	u32 pa;
	u32 size;
};

struct vnz_avcenc {
	u16 width, height;
	u16 aligned_w, aligned_h;
	u8  pixel_format;
	unsigned int generation;
	bool engine_created;
	bool enc_created;
	bool stopped;

	struct vnz_cdram_buf ctrl;
	struct vnz_cdram_buf eng_work;
	struct vnz_cdram_buf sw_mem;
	struct vnz_cdram_buf hw_work;
	struct vnz_cdram_buf yuv;
	struct vnz_cdram_buf stage;
	u32 yuv_slot_size;
};

#define VNZ_JPEG_POOL_MAX	(2u << 20)	/* cache coherent DMA buffers up to 2 MiB per fd */

struct vnz_jpeg_buf {
	void *va;
	dma_addr_t pa;
	u32 size;
};

struct vnz_dec {
	struct vita_venezia *vnz;
	const struct vnz_codec *codec;
	u32 info[4];
	unsigned int index;
	unsigned int generation;
	u32 mem, mem_size;
	bool open;
	struct vnz_avcenc *avc;
	struct mutex jpeg_lock;
	struct vnz_jpeg_buf jpeg_in;
	struct vnz_jpeg_buf jpeg_out;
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

static int vnz_alloc_image(struct vita_venezia *vnz)
{
	phys_addr_t pa;

	if (vnz->image)
		return 0;
	if (!vnz->cma)
		return -ENODEV;
	vnz->image_pages = cma_alloc(vnz->cma, VNZ_IMAGE_SIZE >> PAGE_SHIFT, 0, false);
	if (!vnz->image_pages) {
		dev_err(vnz->dev, "failed to allocate 4 MiB CMA for Venezia image\n");
		return -ENOMEM;
	}
	pa = page_to_phys(vnz->image_pages);
	if (pa != VNZ_IMAGE_PA) {
		dev_err(vnz->dev, "Venezia CMA at %pa, expected %#x\n", &pa, VNZ_IMAGE_PA);
		cma_release(vnz->cma, vnz->image_pages, VNZ_IMAGE_SIZE >> PAGE_SHIFT);
		vnz->image_pages = NULL;
		return -EINVAL;
	}
	vnz->image = page_address(vnz->image_pages);
	return 0;
}

static void vnz_free_image(struct vita_venezia *vnz)
{
	if (vnz->cma && vnz->image_pages) {
		cma_release(vnz->cma, vnz->image_pages, VNZ_IMAGE_SIZE >> PAGE_SHIFT);
		vnz->image_pages = NULL;
		vnz->image = NULL;
	}
}

static int vnz_load(struct vita_venezia *vnz)
{
	const struct firmware *fw;
	unsigned int i, n;
	dma_addr_t pa;
	u32 *heaps;
	int ret;

	ret = vnz_alloc_image(vnz);
	if (ret)
		return ret;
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
static void vnz_stop(struct vita_venezia *vnz);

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
	if (ret) {
		vnz_free_image(vnz);
		return ret;
	}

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
		writel(readl(vnz->gate + GATE_VENEZIA) & ~1u, vnz->gate + GATE_VENEZIA);
		vnz_free_image(vnz);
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
		vnz_stop(vnz);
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
	if (!vnz->on) {
		vnz_free_image(vnz);
		return;
	}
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
	vnz_free_image(vnz);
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
	mutex_lock(&dec->vnz->lock);
	if (dec->codec) {
		mutex_unlock(&dec->vnz->lock);
		return -EBUSY;
	}
	dec->codec = &vnz_codecs[i];
	memcpy(dec->info, op.info, sizeof(dec->info));
	ret = vnz_dec_create(dec);
	if (ret)
		dec->codec = NULL;
	mutex_unlock(&dec->vnz->lock);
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

static void vnz_jpeg_buf_free(struct device *dev, struct vnz_jpeg_buf *b)
{
	if (b->va) {
		dma_free_coherent(dev, b->size, b->va, b->pa);
		b->va = NULL;
		b->pa = 0;
		b->size = 0;
	}
}

static int vnz_jpeg_buf_get(struct device *dev, struct vnz_jpeg_buf *slot,
			    u32 need, void **va, dma_addr_t *pa, bool *ephemeral)
{
	if (need <= VNZ_JPEG_POOL_MAX) {
		if (slot->size < need) {
			vnz_jpeg_buf_free(dev, slot);
			slot->va = dma_alloc_coherent(dev, need, &slot->pa, GFP_KERNEL);
			if (!slot->va)
				return -ENOMEM;
			slot->size = need;
		}
		*va = slot->va;
		*pa = slot->pa;
		*ephemeral = false;
		return 0;
	}
	*va = dma_alloc_coherent(dev, need, pa, GFP_KERNEL);
	if (!*va)
		return -ENOMEM;
	*ephemeral = true;
	return 0;
}

/* Venezia hardware JPEG decode (cmd 0x1c0: avcodec.c:11097-11109) */
static long vnz_jpeg_decode_ioctl(struct vnz_dec *dec, void __user *arg)
{
	struct vita_venezia *vnz = dec->vnz;
	struct vita_vnz_jpeg_decode req;
	void *in_va = NULL, *out_va = NULL;
	dma_addr_t in_pa = 0, out_pa = 0;
	bool in_eph = false, out_eph = false;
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

	mutex_lock(&dec->jpeg_lock);
	ret = vnz_jpeg_buf_get(vnz->dev, &dec->jpeg_in, in_alloc, &in_va, &in_pa, &in_eph);
	if (ret)
		goto err_free;
	ret = vnz_jpeg_buf_get(vnz->dev, &dec->jpeg_out, out_alloc, &out_va, &out_pa, &out_eph);
	if (ret)
		goto err_free;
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
	if (out_eph && out_va)
		dma_free_coherent(vnz->dev, out_alloc, out_va, out_pa);
	if (in_eph && in_va)
		dma_free_coherent(vnz->dev, in_alloc, in_va, in_pa);
	mutex_unlock(&dec->jpeg_lock);
	return ret;
}

/* Venezia hardware JPEG encode (cmd 0x1c5: avcodec.c:12524-12536, 12783-12841) */
static long vnz_jpeg_encode_ioctl(struct vnz_dec *dec, void __user *arg)
{
	struct vita_venezia *vnz = dec->vnz;
	struct vita_vnz_jpeg_encode req;
	void *in_va = NULL, *out_va = NULL;
	dma_addr_t in_pa = 0, out_pa = 0;
	bool in_eph = false, out_eph = false;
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

	mutex_lock(&dec->jpeg_lock);
	ret = vnz_jpeg_buf_get(vnz->dev, &dec->jpeg_in, in_alloc, &in_va, &in_pa, &in_eph);
	if (ret)
		goto err_free;
	ret = vnz_jpeg_buf_get(vnz->dev, &dec->jpeg_out, out_cap, &out_va, &out_pa, &out_eph);
	if (ret)
		goto err_free;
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
	if (out_eph && out_va)
		dma_free_coherent(vnz->dev, out_cap, out_va, out_pa);
	if (in_eph && in_va)
		dma_free_coherent(vnz->dev, in_alloc, in_va, in_pa);
	mutex_unlock(&dec->jpeg_lock);
	return ret;
}

static u8 vnz_avc_auto_level(u16 w, u16 h, u32 num_units, u32 time_scale)
{
	static const struct {
		u8 idc;
		u32 max_mb;
		u32 max_mbps;
	} levels[] = {
		{ 30, 1620,  40500 },
		{ 31, 3600, 108000 },
		{ 32, 5120, 216000 },
		{ 40, 8192, 245760 },
		{ 41, 8192, 245760 },
		{ 42, 8704, 522240 },
	};
	u32 mbs = DIV_ROUND_UP(w, 16) * DIV_ROUND_UP(h, 16);
	u64 mbps = div_u64((u64)mbs * time_scale, 2u * num_units);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(levels); i++)
		if (mbs <= levels[i].max_mb && mbps <= levels[i].max_mbps)
			return levels[i].idc;
	return 42;
}

static int vnz_cdram_alloc(struct vnz_cdram_buf *b, u32 size)
{
	u32 alloc_size = ALIGN(size, PAGE_SIZE);
	int ret;

	ret = psp2sgx_cdram_alloc_aligned(alloc_size, PAGE_SIZE, &b->node);
	if (ret)
		return ret;
	b->iomem = ioremap_wc(b->node.start, alloc_size);
	if (!b->iomem) {
		psp2sgx_cdram_free(&b->node);
		return -ENOMEM;
	}
	b->va = (void __force *)b->iomem;
	b->pa = (u32)b->node.start;
	b->size = alloc_size;
	return 0;
}

static void vnz_cdram_free(struct vnz_cdram_buf *b)
{
	if (b->iomem) {
		iounmap(b->iomem);
		b->iomem = NULL;
		b->va = NULL;
	}
	if (drm_mm_node_allocated(&b->node))
		psp2sgx_cdram_free(&b->node);
	b->pa = 0;
	b->size = 0;
}

static void *vnz_avc_pa_to_va(struct vnz_avcenc *avc, u32 pa, u32 len)
{
	if (!pa || !len)
		return NULL;
	/* Venezia may return either physical 0x20xxxxxx or public VA 0xC8xxxxxx */
	if (pa >= 0xc8000000u && pa < 0xd0000000u)
		pa -= 0xa8000000u;
	if (pa >= avc->sw_mem.pa &&
	    pa - avc->sw_mem.pa <= avc->sw_mem.size &&
	    len <= avc->sw_mem.size - (pa - avc->sw_mem.pa))
		return avc->sw_mem.va + (pa - avc->sw_mem.pa);
	if (pa >= avc->ctrl.pa &&
	    pa - avc->ctrl.pa <= VNZ_AVC_CTRL_SIZE &&
	    len <= VNZ_AVC_CTRL_SIZE - (pa - avc->ctrl.pa))
		return avc->ctrl.va + (pa - avc->ctrl.pa);
	return NULL;
}

/* Under vnz->lock */
static void vnz_avcenc_destroy(struct vnz_dec *dec)
{
	struct vita_venezia *vnz = dec->vnz;
	struct vnz_avcenc *avc = dec->avc;
	u32 result = 0;

	if (!avc)
		return;
	if (vnz->on && !vnz->dead && avc->generation == vnz->generation) {
		if (avc->enc_created) {
			if (!avc->stopped) {
				struct vnz_avcenc_ctrl *enc =
					avc->ctrl.va + VNZ_AVC_OFF_ENC;

				enc->slot[enc->cur_slot & 1u].encode_cmd =
					VNZ_AVC_CMD_FLUSH;
				enc->slot[enc->cur_slot & 1u].out_au_count = 0;
				enc->au_max_out = 1;
				wmb();
				vnz_call(vnz, CMD_AVCENC_STOP,
					 avc->ctrl.pa + VNZ_AVC_OFF_ENC, 0,
					 sizeof(struct vnz_avcenc_ctrl), 0,
					 &result);
				avc->stopped = true;
			}
			vnz_call(vnz, CMD_AVCENC_DELETE,
				 avc->ctrl.pa + VNZ_AVC_OFF_ENC,
				 avc->ctrl.pa + VNZ_AVC_OFF_ENG,
				 sizeof(struct vnz_avcenc_ctrl),
				 sizeof(struct vnz_vid_engine_ctrl), &result);
		}
		if (avc->engine_created)
			vnz_call(vnz, CMD_VID_ENG_DELETE,
				 avc->ctrl.pa + VNZ_AVC_OFF_ENG, 0,
				 sizeof(struct vnz_vid_engine_ctrl), 0, &result);
	}
	vnz_cdram_free(&avc->stage);
	vnz_cdram_free(&avc->yuv);
	vnz_cdram_free(&avc->hw_work);
	vnz_cdram_free(&avc->sw_mem);
	vnz_cdram_free(&avc->eng_work);
	vnz_cdram_free(&avc->ctrl);
	kfree(avc);
	dec->avc = NULL;
	vnz->avc_active = false;
}

static long vnz_avcenc_open_ioctl(struct vnz_dec *dec, void __user *arg)
{
	struct vita_venezia *vnz = dec->vnz;
	struct vita_vnz_avcenc_open req;
	struct vnz_avcenc *avc = NULL;
	struct vnz_vid_engine_ctrl *eng;
	struct vnz_avcenc_ctrl *enc;
	u32 result = 0;
	u32 slot_bytes;
	int ret;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;
	if (req.width < 64 || req.width > 1920 || (req.width & 1) ||
	    req.height < 64 || req.height > 1088 || (req.height & 1) ||
	    req.pixel_format > VITA_VNZ_AVC_FMT_RAW_VNZ)
		return -EINVAL;
	if (!req.profile_idc)
		req.profile_idc = VITA_VNZ_AVC_PROFILE_BASELINE;
	if (req.profile_idc != VITA_VNZ_AVC_PROFILE_BASELINE &&
	    req.profile_idc != VITA_VNZ_AVC_PROFILE_MAIN)
		return -EINVAL;
	if (req.profile_idc == VITA_VNZ_AVC_PROFILE_BASELINE)
		req.entropy_mode = 0;
	else if (req.entropy_mode > 1)
		return -EINVAL;
	if (!req.num_units_in_tick || !req.time_scale) {
		req.num_units_in_tick = 4000;
		req.time_scale = 240000;
	}
	if (req.time_scale < 2u * req.num_units_in_tick)
		return -EINVAL;
	if (!req.level_idc)
		req.level_idc = vnz_avc_auto_level(req.width, req.height,
						   req.num_units_in_tick, req.time_scale);
	/*
	 * CMD_AVCENC_CREATE generates SPS with log2_max_frame_num_minus4 = 4
	 * (8-bit frame_num, max 256) before SetParam runs; idr_interval > 255
	 * switches slice headers to 9-bit frame_num without updating SPS.
	 */
	if (!req.idr_interval)
		req.idr_interval = 30;
	if (req.idr_interval > 255)
		req.idr_interval = 255;
	if (req.pixel_format != VITA_VNZ_AVC_FMT_RAW_VNZ && !vnz->iftu)
		return -ENODEV;

	mutex_lock(&vnz->lock);
	if (dec->open || dec->avc || vnz->avc_active) {
		mutex_unlock(&vnz->lock);
		return -EBUSY;
	}
	if (!vnz->on) {
		ret = vnz_start(vnz);
		if (ret) {
			mutex_unlock(&vnz->lock);
			return ret;
		}
	}

	avc = kzalloc(sizeof(*avc), GFP_KERNEL);
	if (!avc) {
		mutex_unlock(&vnz->lock);
		return -ENOMEM;
	}
	avc->width = req.width;
	avc->height = req.height;
	avc->aligned_w = ALIGN(req.width, 16);
	avc->aligned_h = ALIGN(req.height, 16);
	avc->pixel_format = req.pixel_format;
	avc->generation = vnz->generation;
	dec->avc = avc;
	vnz->avc_active = true;

	ret = vnz_cdram_alloc(&avc->ctrl, VNZ_AVC_CTRL_SIZE);
	if (ret)
		goto err;
	memset(avc->ctrl.va, 0, VNZ_AVC_CTRL_SIZE);
	eng = avc->ctrl.va + VNZ_AVC_OFF_ENG;
	enc = avc->ctrl.va + VNZ_AVC_OFF_ENC;

	/* 1. DSP0 Video Engine QueryMem (0x060) */
	eng->num_dec_streams = 0;
	eng->num_enc_streams = 1;
	eng->max_mb_pool_param = max_t(u32, 0x100, ALIGN(avc->aligned_w >> 4, 0x20));
	eng->max_width = avc->aligned_w;
	wmb();
	ret = vnz_call(vnz, CMD_VID_ENG_QUERY_MEM, avc->ctrl.pa + VNZ_AVC_OFF_ENG, 0,
		       sizeof(*eng), 0, &result);
	rmb();
	if (ret || result || !eng->work_buf_size) {
		dev_err(vnz->dev, "avcenc engine query failed: ret=%d res=%#x size=%#x\n",
			ret, result, eng->work_buf_size);
		ret = ret ?: -EIO;
		goto err;
	}
	ret = vnz_cdram_alloc(&avc->eng_work, ALIGN(eng->work_buf_size, 256));
	if (ret)
		goto err;
	memset(avc->eng_work.va, 0, avc->eng_work.size);

	/* 2. DSP0 Video Engine Create (0x061) */
	eng->work_header_pa = avc->ctrl.pa + VNZ_AVC_OFF_WORK_HDR;
	eng->work_buf_pa = avc->eng_work.pa;
	eng->work_buf_size = avc->eng_work.size;
	wmb();
	ret = vnz_call(vnz, CMD_VID_ENG_CREATE, avc->ctrl.pa + VNZ_AVC_OFF_ENG, vnz->perf,
		       sizeof(*eng), 0, &result);
	rmb();
	if (ret || result || !eng->engine_handle) {
		dev_err(vnz->dev, "avcenc engine create failed: ret=%d res=%#x handle=%#x\n",
			ret, result, eng->engine_handle);
		ret = ret ?: -EIO;
		goto err;
	}
	avc->engine_created = true;

	/* 3. AVC Encoder QueryMem (0x010) */
	enc->profile_idc = req.profile_idc;
	enc->level_idc = req.level_idc;
	enc->width = req.width;
	enc->height = req.height;
	enc->num_slices = 1;
	enc->num_ref_frames = 1;
	enc->entropy_mode = req.entropy_mode;
	enc->deblock_mode = 0;
	enc->num_units_in_tick = req.num_units_in_tick;
	enc->time_scale = req.time_scale;
	enc->idr_enable = 1;
	wmb();
	ret = vnz_call(vnz, CMD_AVCENC_QUERY_MEM, avc->ctrl.pa + VNZ_AVC_OFF_ENC, 0,
		       sizeof(*enc), 0, &result);
	rmb();
	if (ret || result || !enc->sw_mem_size || !enc->hw_work_size) {
		dev_err(vnz->dev, "avcenc query failed: ret=%d res=%#x sw=%#x hw=%#x\n",
			ret, result, enc->sw_mem_size, enc->hw_work_size);
		ret = ret ?: -EIO;
		goto err;
	}

	slot_bytes = ALIGN((u32)avc->aligned_w * avc->aligned_h * 3u / 2u, 256);
	avc->yuv_slot_size = slot_bytes;

	ret = vnz_cdram_alloc(&avc->sw_mem, ALIGN(enc->sw_mem_size, 256));
	if (!ret)
		ret = vnz_cdram_alloc(&avc->hw_work, ALIGN(enc->hw_work_size, 256));
	if (!ret)
		ret = vnz_cdram_alloc(&avc->yuv, avc->yuv_slot_size * 2);
	if (ret)
		goto err;
	memset(avc->sw_mem.va, 0, avc->sw_mem.size);
	memset(avc->hw_work.va, 0, avc->hw_work.size);
	memset(avc->yuv.va, 0, avc->yuv.size);

	if (req.pixel_format != VITA_VNZ_AVC_FMT_RAW_VNZ) {
		u32 bpp_num = req.pixel_format == VITA_VNZ_AVC_FMT_RGBA ? 4 : 3;
		u32 bpp_den = req.pixel_format == VITA_VNZ_AVC_FMT_RGBA ? 1 : 2;
		u32 stage_bytes = ALIGN((u32)avc->aligned_w * avc->aligned_h * bpp_num / bpp_den,
					256);

		ret = vnz_cdram_alloc(&avc->stage, stage_bytes);
		if (ret)
			goto err;
	}

	/* 4. AVC Encoder Create (0x011: Create + GetSPS/PPS + SetParam) */
	enc->priv_state_pa = avc->ctrl.pa + VNZ_AVC_OFF_PRIV;
	enc->engine_handle = eng->engine_handle;
	enc->sw_mem_pa = avc->sw_mem.pa;
	enc->sw_mem_size = avc->sw_mem.size;
	enc->hw_work_pa = avc->hw_work.pa;
	enc->hw_work_size = avc->hw_work.size;
	enc->target_bitrate = req.target_bitrate;
	if (req.target_bitrate) {
		u32 max_br = req.max_bitrate ? req.max_bitrate :
			     min_t(u32, 20000000u, req.target_bitrate + req.target_bitrate / 5u);

		enc->rc_max_br_or_iqp = max(max_br, req.target_bitrate);
		enc->rc_vbv_or_pqp = 0; /* Venezia level default CPB */
	} else {
		enc->rc_max_br_or_iqp = req.i_qp ? req.i_qp : 26;
		enc->rc_vbv_or_pqp = req.p_qp ? req.p_qp : 28;
	}
	enc->idr_interval = req.idr_interval;
	enc->dyn_num_units = 0;
	enc->dyn_time_scale = 0;
	enc->au_info_pa = avc->ctrl.pa + VNZ_AVC_OFF_AU_INFO;
	enc->au_max_out = 1;
	enc->sps_scratch_pa = avc->ctrl.pa + VNZ_AVC_OFF_SPS_SCR;
	enc->pps_scratch_pa = avc->ctrl.pa + VNZ_AVC_OFF_PPS_SCR;
	enc->cur_slot = 0;
	for (result = 0; result < 2; result++) {
		enc->slot[result].y_buf_pa = avc->yuv.pa + result * avc->yuv_slot_size;
		enc->slot[result].width = avc->aligned_w;
		enc->slot[result].height = avc->aligned_h;
		enc->slot[result].pitch_y = avc->aligned_w;
		enc->slot[result].pitch_c = avc->aligned_w;
		enc->slot[result].encode_cmd = VNZ_AVC_CMD_NORMAL;
		enc->slot[result].out_au_count = 0;
	}
	wmb();
	ret = vnz_call(vnz, CMD_AVCENC_CREATE, avc->ctrl.pa + VNZ_AVC_OFF_ENC,
		       avc->ctrl.pa + VNZ_AVC_OFF_ENG, sizeof(*enc), sizeof(*eng), &result);
	rmb();
	if (ret || result || !enc->enc_handle) {
		dev_err(vnz->dev, "avcenc create failed: ret=%d res=%#x handle=%#x\n",
			ret, result, enc->enc_handle);
		ret = ret ?: -EIO;
		goto err;
	}
	avc->enc_created = true;
	avc->stopped = false;

	/* Copy SPS + PPS as Annex-B CSD if requested */
	if (req.csd_buf && req.csd_size) {
		static const u8 sc[4] = { 0, 0, 0, 1 };
		void *sps_va = vnz_avc_pa_to_va(avc, enc->sps.data_pa, enc->sps.size);
		void *pps_va = vnz_avc_pa_to_va(avc, enc->pps.data_pa, enc->pps.size);
		u32 need = 0;

		if (sps_va)
			need += 4 + enc->sps.size;
		if (pps_va)
			need += 4 + enc->pps.size;
		if (need > req.csd_size) {
			ret = -ENOSPC;
			goto err;
		}
		if (need) {
			u8 __user *dst = u64_to_user_ptr(req.csd_buf);
			u32 off = 0;

			if (sps_va) {
				if (copy_to_user(dst + off, sc, 4) ||
				    copy_to_user(dst + off + 4, sps_va, enc->sps.size)) {
					ret = -EFAULT;
					goto err;
				}
				off += 4 + enc->sps.size;
			}
			if (pps_va) {
				if (copy_to_user(dst + off, sc, 4) ||
				    copy_to_user(dst + off + 4, pps_va, enc->pps.size)) {
					ret = -EFAULT;
					goto err;
				}
				off += 4 + enc->pps.size;
			}
		}
		req.csd_size = need;
	} else {
		req.csd_size = 0;
	}
	req.es_max_size = enc->es_max_size;
	dev_info(vnz->dev, "avcenc %ux%u (aligned %ux%u) prof=%u lvl=%u br=%u sps=%uB pps=%uB\n",
		 req.width, req.height, avc->aligned_w, avc->aligned_h,
		 req.profile_idc, req.level_idc, req.target_bitrate,
		 enc->sps.size, enc->pps.size);
	mutex_unlock(&vnz->lock);
	return copy_to_user(arg, &req, sizeof(req)) ? -EFAULT : 0;

err:
	vnz_avcenc_destroy(dec);
	mutex_unlock(&vnz->lock);
	return ret;
}

static int vnz_avc_copy_plane(u8 *dst, u32 dst_stride, u32 dst_h,
			      const u8 __user *src, u32 src_w, u32 src_h)
{
	u32 y;

	for (y = 0; y < src_h; y++) {
		if (copy_from_user(dst + y * dst_stride, src + y * src_w, src_w))
			return -EFAULT;
		if (dst_stride > src_w)
			memset(dst + y * dst_stride + src_w,
			       dst[y * dst_stride + src_w - 1], dst_stride - src_w);
	}
	for (; y < dst_h; y++)
		memcpy(dst + y * dst_stride, dst + (src_h - 1) * dst_stride, dst_stride);
	return 0;
}

static int vnz_avc_load_input(struct vita_venezia *vnz, struct vnz_avcenc *avc,
			      u32 slot_idx, u64 user_buf, u32 user_size)
{
	const u8 __user *src = u64_to_user_ptr(user_buf);
	u32 w = avc->width, h = avc->height;
	u32 aw = avc->aligned_w, ah = avc->aligned_h;
	u32 need;
	u8 *dst;
	int ret;

	if (avc->pixel_format == VITA_VNZ_AVC_FMT_RAW_VNZ) {
		need = aw * ah * 3u / 2u;
		if (user_size < need)
			return -EINVAL;
		dst = avc->yuv.va + slot_idx * avc->yuv_slot_size;
		return copy_from_user(dst, src, need) ? -EFAULT : 0;
	}

	dst = avc->stage.va;
	if (avc->pixel_format == VITA_VNZ_AVC_FMT_RGBA) {
		need = w * h * 4u;
		if (user_size < need)
			return -EINVAL;
		if (w == aw && h == ah) {
			if (copy_from_user(dst, src, need))
				return -EFAULT;
		} else {
			ret = vnz_avc_copy_plane(dst, aw * 4u, ah, src, w * 4u, h);
			if (ret)
				return ret;
		}
	} else if (avc->pixel_format == VITA_VNZ_AVC_FMT_NV12) {
		need = w * h * 3u / 2u;
		if (user_size < need)
			return -EINVAL;
		if (w == aw && h == ah) {
			if (copy_from_user(dst, src, need))
				return -EFAULT;
		} else {
			ret = vnz_avc_copy_plane(dst, aw, ah, src, w, h);
			if (!ret)
				ret = vnz_avc_copy_plane(dst + aw * ah, aw, ah / 2,
							 src + w * h, w, h / 2);
			if (ret)
				return ret;
		}
	} else {
		/* VITA_VNZ_AVC_FMT_YUV420P (I420) */
		need = w * h * 3u / 2u;
		if (user_size < need)
			return -EINVAL;
		if (w == aw && h == ah) {
			if (copy_from_user(dst, src, need))
				return -EFAULT;
		} else {
			u32 cw = w / 2, ch = h / 2, caw = aw / 2, cah = ah / 2;

			ret = vnz_avc_copy_plane(dst, aw, ah, src, w, h);
			if (!ret)
				ret = vnz_avc_copy_plane(dst + aw * ah, caw, cah,
							 src + w * h, cw, ch);
			if (!ret)
				ret = vnz_avc_copy_plane(dst + aw * ah + caw * cah, caw, cah,
							 src + w * h + cw * ch, cw, ch);
			if (ret)
				return ret;
		}
	}

	{
		u32 slot_pa = avc->yuv.pa + slot_idx * avc->yuv_slot_size;
		struct vita_iftu2_job job = {
			.width = aw,
			.height = ah,
			.dst_format = VITA_IFTU2_FMT_VNZ_AVC,
			.dst = {
				slot_pa,
				slot_pa + aw * ah,
				slot_pa + aw * ah + (aw * ah) / 4,
			},
			.dst_pitch = aw,
		};

		if (avc->pixel_format == VITA_VNZ_AVC_FMT_RGBA) {
			job.src_format = VITA_IFTU2_FMT_RGBA;
			job.src[0] = avc->stage.pa;
		} else if (avc->pixel_format == VITA_VNZ_AVC_FMT_NV12) {
			job.src_format = VITA_IFTU2_FMT_NV12;
			job.src[0] = avc->stage.pa;
			job.src[1] = avc->stage.pa + aw * ah;
		} else {
			job.src_format = VITA_IFTU2_FMT_YCBCR420;
			job.src[0] = avc->stage.pa;
			job.src[1] = avc->stage.pa + aw * ah;
			job.src[2] = avc->stage.pa + aw * ah + (aw * ah) / 4;
		}
		wmb();
		return vita_iftu2_run(vnz->iftu, &job);
	}
}

static long vnz_avcenc_encode_ioctl(struct vnz_dec *dec, void __user *arg)
{
	struct vita_venezia *vnz = dec->vnz;
	struct vita_vnz_avcenc_frame req;
	struct vnz_avcenc *avc;
	struct vnz_avcenc_ctrl *enc;
	struct vnz_avcenc_au_info *au;
	u32 slot_idx, cmd, result = 0;
	bool flush;
	int ret;

	if (copy_from_user(&req, arg, sizeof(req)))
		return -EFAULT;

	mutex_lock(&vnz->lock);
	avc = dec->avc;
	if (!avc || !avc->enc_created) {
		ret = -EINVAL;
		goto out;
	}
	if (!vnz->on || vnz->dead || avc->generation != vnz->generation) {
		ret = -EPIPE;
		goto out;
	}

	enc = avc->ctrl.va + VNZ_AVC_OFF_ENC;
	au = avc->ctrl.va + VNZ_AVC_OFF_AU_INFO;
	slot_idx = enc->cur_slot & 1u;
	flush = !!(req.flags & VITA_VNZ_AVC_FLAG_FLUSH);

	if (!flush) {
		ret = vnz_avc_load_input(vnz, avc, slot_idx, req.in_buf, req.in_size);
		if (ret)
			goto out;
		if (req.flags & VITA_VNZ_AVC_FLAG_FORCE_IDR)
			enc->slot[slot_idx].encode_cmd = VNZ_AVC_CMD_FORCE_IDR;
		else if (req.flags & VITA_VNZ_AVC_FLAG_FORCE_I)
			enc->slot[slot_idx].encode_cmd = VNZ_AVC_CMD_FORCE_I;
		else
			enc->slot[slot_idx].encode_cmd = VNZ_AVC_CMD_NORMAL;
		if (req.target_bitrate) {
			u32 max_br = min_t(u32, 20000000u,
					   req.target_bitrate + req.target_bitrate / 5u);

			enc->target_bitrate = req.target_bitrate;
			enc->rc_max_br_or_iqp = max(max_br, req.target_bitrate);
		}
		cmd = CMD_AVCENC_ENCODE;
	} else {
		enc->slot[slot_idx].encode_cmd = VNZ_AVC_CMD_FLUSH;
		cmd = CMD_AVCENC_STOP;
	}

	enc->slot[slot_idx].out_au_count = 0;
	enc->au_max_out = 1;
	memset(au, 0, sizeof(*au));
	memset(enc->nals, 0, sizeof(enc->nals));
	wmb();

	ret = vnz_call(vnz, cmd, avc->ctrl.pa + VNZ_AVC_OFF_ENC, 0,
		       sizeof(*enc), 0, &result);
	rmb();
	if (ret || result) {
		dev_err(vnz->dev, "avcenc %s failed: ret=%d res=%#x au_status=%#x\n",
			flush ? "stop" : "encode", ret, result, au->status);
		ret = ret ?: -EIO;
		goto out;
	}
	avc->stopped = flush;

	req.out_flags = 0;
	req.num_nals = 0;
	if (au->es_size > 0 && au->es_data_pa) {
		void *es_va = vnz_avc_pa_to_va(avc, au->es_data_pa, au->es_size);
		u32 i, n = min_t(u32, au->num_nals, 12u);

		if (!es_va) {
			dev_err(vnz->dev, "avcenc bad es_data_pa=%#x size=%#x\n",
				au->es_data_pa, au->es_size);
			ret = -EIO;
			goto out;
		}
		if (au->es_size > req.out_size) {
			ret = -ENOSPC;
			goto out;
		}
		if (copy_to_user(u64_to_user_ptr(req.out_buf), es_va, au->es_size)) {
			ret = -EFAULT;
			goto out;
		}
		req.out_size = au->es_size;
		req.num_nals = au->num_nals;
		req.out_flags = VITA_VNZ_AVC_OUT_HAS_AU;
		for (i = 0; i < n; i++) {
			if (enc->nals[i].nal_type == 5) {
				req.out_flags |= VITA_VNZ_AVC_OUT_KEYFRAME;
				break;
			}
		}
	} else {
		req.out_size = 0;
	}
	ret = copy_to_user(arg, &req, sizeof(req)) ? -EFAULT : 0;
out:
	mutex_unlock(&vnz->lock);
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
	case VITA_VNZ_IOC_AVCENC_OPEN:
		return vnz_avcenc_open_ioctl(dec, (void __user *)arg);
	case VITA_VNZ_IOC_AVCENC_ENCODE:
		return vnz_avcenc_encode_ioctl(dec, (void __user *)arg);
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
	mutex_init(&dec->jpeg_lock);
	mutex_lock(&vnz->lock);
	vnz->open_fds++;
	mutex_unlock(&vnz->lock);
	file->private_data = dec;
	return 0;
}

static int vnz_release(struct inode *inode, struct file *file)
{
	struct vnz_dec *dec = file->private_data;
	struct vita_venezia *vnz = dec->vnz;

	mutex_lock(&vnz->lock);
	vnz_avcenc_destroy(dec);
	vnz_dec_delete(dec);
	if (vnz->open_fds && --vnz->open_fds == 0)
		vnz_stop(vnz);
	mutex_unlock(&vnz->lock);
	vnz_jpeg_buf_free(vnz->dev, &dec->jpeg_out);
	vnz_jpeg_buf_free(vnz->dev, &dec->jpeg_in);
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
	if (rmem->priv) {
		vnz->cma = rmem->priv;
		dev_info(dev, "Venezia image uses reusable 4 MiB CMA at %#x\n", VNZ_IMAGE_PA);
	} else {
		vnz->image = devm_memremap(dev, rmem->base, VNZ_IMAGE_SIZE, MEMREMAP_WB);
		if (IS_ERR(vnz->image))
			return PTR_ERR(vnz->image);
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	vnz->es = dmam_alloc_coherent(dev, VNZ_ES_BUF, &vnz->es_pa, GFP_KERNEL);
	vnz->pcm = devm_kmalloc(dev, SPRAM_PCM_MAX, GFP_KERNEL);
	if (!vnz->es || !vnz->pcm)
		return -ENOMEM;

	vnz->iftu = devm_vita_iftu2_get(dev);
	if (IS_ERR(vnz->iftu)) {
		if (PTR_ERR(vnz->iftu) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		vnz->iftu = NULL;
	}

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
