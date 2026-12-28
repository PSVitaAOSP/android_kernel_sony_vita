// SPDX-License-Identifier: GPL-2.0
/*
 * PlayStation Vita Memory Card (SceMsif) block driver
 *
 * The Vita memory card speaks the Memory Stick PRO TPC protocol plus an
 * authentication layer (card commands 0x48-0x4B, see wiki.henkaku.xyz
 * Memory_Card). Authentication needs keys and the F00D rmauth service, so
 * it is left to the boot loader, which authenticates the card (as
 * vita-libbaremetal's msif_setup() does) and hands over with the card
 * powered, in parallel-4 mode and unlocked. This driver never resets the
 * controller or the card.
 *
 * Data moves by DMA, as SceMsif moves it. One card command covers a run of
 * contiguous card sectors (up to a whole request within one extent). The
 * controller's micro-sequencer runs it with SceMsif's own program and
 * register sequence: the program issues EX_SET_CMD, then one READ_LONG_DATA
 * or WRITE_LONG_DATA of 512 bytes for each BREQ the card raises, and ends on
 * the card's CED after the last; the data goes between the TPC FIFO and
 * memory through port 1's chain of DMA descriptors. The CPU writes the
 * program and the chain, starts it and sleeps until the controller's
 * interrupt: nothing is copied or polled. A worker runs the commands one
 * after another, for every disk of the card.
 *
 * Only register reads at probe and the recovery after a failed command still
 * use the TPC FIFO directly, with the interrupt masked. Only the card's own
 * write protection makes it read-only.
 *
 * Register offsets: libbaremetal src/msif.c; the sequencer and the DMA
 * descriptors: the Vita hardware notes
 *
 * Without child nodes the whole card is one disk, msblk0, whose SCE master
 * block the "sce" partition parser reads. With child nodes, which the
 * Android boot chain adds, Linux sees only the files they describe:
 *
 *	emmc {
 *		label = "emmc";
 *		vita,extents = <start count>, ...;
 *	};
 *
 * Each child becomes the disk vita<label>, a child of the "vita,disks" device
 * (Android's /dev/block/platform/disks/by-name/ links, the same whichever card
 * holds the files: drivers/mmc/core/vita_sd_disks.c), the concatenation of its
 * extents (card sectors: first sector and sector count). The loader
 * resolved them from the files' exFAT allocation while the Vita OS still
 * ran, and no sector outside them is ever addressed. An extent that starts
 * at 0xffffffff has no card sectors: a sparse image's hole (the loader maps
 * boot, system and vendor images in place, holes and all). It reads as
 * zeros, which the CPU writes once the request's DMA is unmapped, and a
 * write to it fails.
 */

#include <linux/blk-mq.h>
#include <linux/blkdev.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/scatterlist.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

/* The micro-sequencer: control, program memory, the command's count and parameters */
#define MSIF_SEQ_CTRL_REG	0x00	/* 16 bits: bit 0 start, bit 2 done, bit 3 acknowledge */
#define MSIF_SEQ_ADDR_REG	0x02	/* program word to write next, and to start at */
#define MSIF_SEQ_RESULT_REG	0x08
#define MSIF_SEQ_MODE_REG	0x0C
#define MSIF_SEQ_COUNT_REG	0x10	/* sectors left in the command */
#define MSIF_SEQ_ERROR_REG	0x16
#define MSIF_SEQ_PROG_REG	0x20	/* program data port */
#define MSIF_SEQ_PARAM_REG	0x24	/* EX_SET_CMD's 7 bytes */
#define MSIF_DMA0_FLAGS_REG	0x88
#define MSIF_DMA1_ADDR_REG	0x90	/* port 1's first descriptor */
#define MSIF_DMA1_NEXT_REG	0x94
#define MSIF_DMA1_FLAGS_REG	0x98
#define MSIF_CONFIG_REG		0xA0	/* the loader sets it by SoC revision, as SceMsif */

#define MSIF_SEQ_START		0x0001
#define MSIF_SEQ_DONE		0x0004
#define MSIF_SEQ_ACK		0x0008
/* SceMsif's control words before a read and a write program */
#define MSIF_SEQ_CTRL_READ	0x00E0
#define MSIF_SEQ_CTRL_WRITE	0x0090
#define MSIF_SEQ_MODE_CLEAR	0x00300000
/*
 * The result as SceMsif reads it: bit 6, the program ended with the exit code
 * in bits 3:0; bit 5, another end, whose error is in +0x16 when +0x02 reads 2;
 * bit 7, a timeout.
 */
#define MSIF_SEQ_FAULT		0x0020
#define MSIF_SEQ_ENDED		0x0040
#define MSIF_SEQ_EXPIRED	0x0080
#define MSIF_SEQ_EXIT_CODE	0x000F
#define MS_EXIT_NO_INT		0x3
#define MS_EXIT_WP		0xA
#define MSIF_SEQ_TIMEOUT_MS	20000

/*
 * A DMA descriptor: a physical address, the next descriptor's address and a
 * word count (0 is 0x10000 words) with the burst size and a link bit. The
 * controller takes the first descriptor from its registers and the rest from
 * memory.
 */
struct ms_dma_desc {
	__le32 addr;
	__le32 next;
	__le32 flags;
};

#define MSIF_DMA_ON		0x80000000
#define MSIF_DMA_LINK		0x40000000
#define MSIF_DMA_BURST64	0x00070000
#define MSIF_DMA_BURST32	0x00050000
#define MSIF_DMA_BURST16	0x00030000
#define MSIF_DMA_MAX_BYTES	0x40000
#define MSIF_MAX_SEGS		128
#define MSIF_MAX_DESCS		(2 * MSIF_MAX_SEGS)
#define MSIF_MAX_SECTORS	256	/* a command, as SceMsif splits them */
#define MSIF_HOLE		U32_MAX	/* an extent with no card sectors */
#define MSIF_MAX_HOLES		32	/* in one request: holes are 4 KiB at least */

#define MSIF_COMMAND_REG	0x30
#define MSIF_DATA_REG		0x34
#define MSIF_STATUS_REG		0x38
#define MSIF_SYSTEM_REG		0x3C
#define MSIF_SYSTEM_SEQ		0x4000	/* SceMsif sets it after its reset; the FIFO helpers need it clear */

#define MSIF_STATUS_TIMEOUT	0x0100
#define MSIF_STATUS_CRC_ERROR	0x0200
#define MSIF_STATUS_READY	0x1000
#define MSIF_STATUS_UNK1	0x2000
#define MSIF_STATUS_FIFO_RW	0x4000

#define MS_TPC_READ_LONG_DATA	0x2000
#define MS_TPC_READ_REG		0x4000
#define MS_TPC_GET_INT		0x7000
#define MS_TPC_SET_RW_REG_ADRS	0x8000
#define MS_TPC_EX_SET_CMD	0x9000
#define MS_TPC_WRITE_LONG_DATA	0xD000
#define MS_TPC_SET_CMD		0xE000

#define MS_INT_REG_CMDNK	0x01
#define MS_INT_REG_BREQ		0x20
#define MS_INT_REG_ERR		0x40
#define MS_INT_REG_CED		0x80

#define MSPRO_CMD_READ_DATA	0x20
#define MSPRO_CMD_WRITE_DATA	0x21
#define MSPRO_CMD_READ_ATRB	0x24
#define MSPRO_CMD_STOP		0x25

#define MS_STATUS_REG_ADDR	0x02
#define MS_STATUS_WP		0x01

#define MS_SECTOR_SIZE		512
#define MSIF_TIMEOUT_US		(1000 * 1000)

/*
 * SceMsif's parallel-bus programs, word for word: msif.skprx 3.65, the read
 * at text offset 0x7BA0 (0x3B words; READ_ATRB's at 0x7CD0 is the same), the
 * write at 0x7A28 (0x34 words). Encodings: the Vita hardware notes "The
 * micro-sequencer"; a branch's low 7 bits are a signed displacement from
 * itself. Exit codes in r7: 1 CMDNK, 3 neither BREQ nor CED, 4 error,
 * 0xA write-protected, 0xB the card's error stopped with PRO STOP.
 */
static const u16 ms_read_program[] = {
	0xA282,				/* 0x00: to 0x02 */
	0x0301,				/* 0x01: end */
	0x2721, 0x9807,			/* 0x02: EX_SET_CMD with the bytes at +0x24 */
	0x0308,				/* 0x04: wait */
	0x89B8, 0xFFBE, 0xFFBE,		/* 0x05: CMDNK and ERR clear? */
	0xA194,				/* 0x08: no: 0x1C */
	0x8900, 0xFF5F, 0xFF5F,		/* 0x09: neither BREQ nor CED? */
	0xA0AC,				/* 0x0C: yes: 0x38 */
	0x27A2, 0x2A00,			/* 0x0D: READ_LONG_DATA, 512 bytes */
	0x0308,				/* 0x0F: wait */
	0x89B8, 0xFFBF, 0xFFBF,		/* 0x10: ERR clear? */
	0xA190,				/* 0x13: no: 0x23 */
	0x8900, 0xFF5F, 0xFF5F,		/* 0x14: neither BREQ nor CED? */
	0xA0A1,				/* 0x17: yes: 0x38 */
	0x8460, 0x0000,			/* 0x18: no sectors left? */
	0xA1F3,				/* 0x1A: no: 0x0D */
	0x0000,
	0x8900, 0x0000, 0xFFFE,		/* 0x1C: CMDNK clear? */
	0xA084,				/* 0x1F: yes: 0x23 */
	0x4700, 0x0001,			/* 0x20: r7 = 1 */
	0xA2DF,				/* 0x22: end */
	0x3421, 0x9007, 0x2500, 0x0000,	/* 0x23: SET_CMD PRO STOP */
	0x0000, 0x0000,
	0x0308,				/* 0x29: wait */
	0x89B8, 0x0080, 0xFF7E,		/* 0x2A: CED set, CMDNK clear? */
	0xA184,				/* 0x2D: no: 0x31 */
	0x4700, 0x000B,			/* 0x2E: r7 = 0xB */
	0xA2D1,				/* 0x30: end */
	0x8900, 0x0000, 0xFFFE,		/* 0x31: CMDNK clear? */
	0xA184,				/* 0x34: no: 0x38 */
	0x4700, 0x0004,			/* 0x35: r7 = 4 */
	0xA2CA,				/* 0x37: end */
	0x4700, 0x0003,			/* 0x38: r7 = 3 */
	0xA2C7,				/* 0x3A: end */
};

static const u16 ms_write_program[] = {
	0xA282,				/* 0x00: to 0x02 */
	0x0301,				/* 0x01: end */
	0x2721, 0x9807,			/* 0x02: EX_SET_CMD with the bytes at +0x24 */
	0x030B,				/* 0x04: wait */
	0x89B8, 0xFFBE, 0xFFBE,		/* 0x05: CMDNK and ERR clear? */
	0xA194,				/* 0x08: no: 0x1C */
	0x8900, 0xFF5F, 0xFF5F,		/* 0x09: neither BREQ nor CED? */
	0xA0A5,				/* 0x0C: yes: 0x31 */
	0x27A4, 0xDA00,			/* 0x0D: WRITE_LONG_DATA, 512 bytes */
	0x030B,				/* 0x0F: wait */
	0x8460, 0x0000,			/* 0x10: no sectors left? */
	0xA1F3,				/* 0x12: no: 0x05 */
	0x89B8, 0xFFBE, 0xFFBE,		/* 0x13: CMDNK and ERR clear? */
	0xA186,				/* 0x16: no: 0x1C */
	0x8900, 0xFF5F, 0xFF5F,		/* 0x17: neither BREQ nor CED? */
	0xA097,				/* 0x1A: yes: 0x31 */
	0x0000,
	0x8900, 0x0040, 0xFFBE,		/* 0x1C: ERR without CMDNK? */
	0xA184,				/* 0x1F: no: 0x23 */
	0x4700, 0x0003,			/* 0x20: r7 = 3 */
	0xA2DF,				/* 0x22: end */
	0x8900, 0x0041, 0xFFBE,		/* 0x23: ERR and CMDNK? */
	0xA184,				/* 0x26: no: 0x2A */
	0x4700, 0x000A,			/* 0x27: r7 = 0xA */
	0xA2D8,				/* 0x29: end */
	0x8900, 0x0000, 0xFFFE,		/* 0x2A: CMDNK clear? */
	0xA084,				/* 0x2D: yes: 0x31 */
	0x4700, 0x0001,			/* 0x2E: r7 = 1 */
	0xA2D1,				/* 0x30: end */
	0x4700, 0x0004,			/* 0x31: r7 = 4 */
	0xA2CE,				/* 0x33: end */
};

/* SCE master block (wiki.henkaku.xyz Partitions) */
#define SCE_MBR_MAGIC		"Sony Computer Entertainment Inc."
#define SCE_MBR_DEVICE_SIZE	0x24

struct vita_msif_extent {
	u32 start;
	u32 count;
};

struct vita_msif_disk {
	struct vita_msif *ms;
	struct blk_mq_tag_set tag_set;
	struct gendisk *disk;
	/* NULL for the whole card */
	struct vita_msif_extent *extents;
	sector_t *extent_end;
	unsigned int nr_extents;
};

struct vita_msif {
	struct device *dev;
	struct device *disks_dev;	/* the vita,disks device, the files' disks' parent */
	void __iomem *regs;
	struct mutex lock;	/* serialises card commands */
	struct vita_msif_disk *disks;
	unsigned int nr_disks;
	bool wp;
	int last_prog;			/* -1: none, 0: read, 1: write */
	int irq;			/* SMSHC: unmasked only while a program runs */
	struct completion done;
	struct ms_dma_desc *desc;	/* port 1's chain, coherent */
	dma_addr_t desc_dma;
	struct scatterlist sg[MSIF_MAX_SEGS];
	struct { u32 off, bytes; } holes[MSIF_MAX_HOLES];	/* the request's, in bytes */
	void *bounce;			/* one sector for probe's reads */
	dma_addr_t bounce_dma;
	/* Requests of every disk, run in order by @work */
	spinlock_t queue_lock;
	struct list_head queue;
	struct workqueue_struct *wq;
	struct work_struct work;
};

static inline void ms_tpc(struct vita_msif *ms, u32 tpc, u32 size)
{
	writew(tpc | (size & 0x7FF), ms->regs + MSIF_COMMAND_REG);
}

static int ms_wait_status(struct vita_msif *ms, u16 bits, u16 errbits)
{
	u16 val;
	int ret;

	ret = readw_poll_timeout(ms->regs + MSIF_STATUS_REG, val,
				 val & (bits | errbits), 1, MSIF_TIMEOUT_US);
	if (ret)
		return ret;

	return (val & errbits) ? -EIO : 0;
}

static int ms_wait_ready(struct vita_msif *ms)
{
	return ms_wait_status(ms, MSIF_STATUS_READY,
			      MSIF_STATUS_TIMEOUT | MSIF_STATUS_CRC_ERROR);
}

static int ms_fifo_read(struct vita_msif *ms, void *buf, u32 size)
{
	u32 data[2];
	u8 *p = buf;
	int ret;

	while (size) {
		u32 n = min_t(u32, size, sizeof(data));

		ret = ms_wait_status(ms, MSIF_STATUS_FIFO_RW, 0);
		if (ret)
			return ret;

		data[0] = readl(ms->regs + MSIF_DATA_REG);
		data[1] = readl(ms->regs + MSIF_DATA_REG);
		memcpy(p, data, n);
		p += n;
		size -= n;
	}

	return 0;
}

static int ms_fifo_write(struct vita_msif *ms, const void *buf, u32 size)
{
	const u8 *p = buf;
	u32 data[2];
	int ret;

	while (size) {
		u32 n = min_t(u32, size, sizeof(data));

		memset(data, 0, sizeof(data));
		memcpy(data, p, n);

		ret = ms_wait_status(ms, MSIF_STATUS_FIFO_RW, 0);
		if (ret)
			return ret;

		writel(data[0], ms->regs + MSIF_DATA_REG);
		writel(data[1], ms->regs + MSIF_DATA_REG);
		p += n;
		size -= n;
	}

	return 0;
}

static int ms_get_int(struct vita_msif *ms, u8 *reg_int)
{
	int ret;

	ms_tpc(ms, MS_TPC_GET_INT, 1);
	ret = ms_fifo_read(ms, reg_int, 1);
	if (ret)
		return ret;

	return ms_wait_ready(ms);
}

/* Poll the card's INT register until @want is set; ERR/CMDNK abort. */
static int ms_wait_int(struct vita_msif *ms, u8 want)
{
	ktime_t timeout = ktime_add_us(ktime_get(), MSIF_TIMEOUT_US);
	u8 reg_int;
	int ret;

	for (;;) {
		ret = ms_get_int(ms, &reg_int);
		if (!ret) {
			if (reg_int & (MS_INT_REG_ERR | MS_INT_REG_CMDNK))
				return -EIO;
			if (reg_int & want)
				return 0;
		}
		if (ktime_after(ktime_get(), timeout))
			return -ETIMEDOUT;
		cpu_relax();
	}
}

static int ms_read_reg(struct vita_msif *ms, u8 addr, void *buf, u8 size)
{
	u8 adrs[4] = { addr, size, 0, 0 };
	int ret;

	ms_tpc(ms, MS_TPC_SET_RW_REG_ADRS, sizeof(adrs));
	ret = ms_fifo_write(ms, adrs, sizeof(adrs));
	if (!ret)
		ret = ms_wait_ready(ms);
	if (ret)
		return ret;

	ms_tpc(ms, MS_TPC_READ_REG, size);
	ret = ms_fifo_read(ms, buf, size);
	if (ret)
		return ret;

	return ms_wait_ready(ms);
}

static void ms_stop(struct vita_msif *ms)
{
	u8 cmd = MSPRO_CMD_STOP;

	ms_tpc(ms, MS_TPC_SET_CMD, 1);
	if (!ms_fifo_write(ms, &cmd, 1) && !ms_wait_ready(ms))
		ms_wait_int(ms, MS_INT_REG_CED);
}

/* After a failed command, as SceMsif: a card still asking for data is stopped. */
static void ms_recover(struct vita_msif *ms)
{
	u8 reg_int;
	u16 sys;

	/* FIFO helpers require MSIF_SYSTEM_SEQ clear and IRQ masked. */
	disable_irq(ms->irq);
	sys = readw(ms->regs + MSIF_SYSTEM_REG);
	writew(sys & ~MSIF_SYSTEM_SEQ, ms->regs + MSIF_SYSTEM_REG);
	if (!ms_get_int(ms, &reg_int) && (reg_int & MS_INT_REG_BREQ))
		ms_stop(ms);
	writew(sys | MSIF_SYSTEM_SEQ, ms->regs + MSIF_SYSTEM_REG);
	enable_irq(ms->irq);
}

static u32 ms_dma_flags(u32 bytes)
{
	u32 burst = !(bytes & 0x3F) ? MSIF_DMA_BURST64 :
		    !(bytes & 0x1F) ? MSIF_DMA_BURST32 :
		    !(bytes & 0x0F) ? MSIF_DMA_BURST16 : 0;

	return MSIF_DMA_ON | burst | ((bytes >> 2) & 0xFFFF);
}

/*
 * Port 1's chain for the next @bytes of the mapped list from *@sg and *@off
 * on, which then point past them. Returns the descriptors used, 0 if the list
 * runs out.
 */
static unsigned int ms_dma_chain(struct vita_msif *ms, struct scatterlist **sg,
				 u32 *off, u32 bytes)
{
	unsigned int n = 0;

	while (bytes) {
		u32 len;

		if (!*sg || n == MSIF_MAX_DESCS)
			return 0;
		len = min3(sg_dma_len(*sg) - *off, bytes, (u32)MSIF_DMA_MAX_BYTES);
		ms->desc[n].addr = cpu_to_le32(sg_dma_address(*sg) + *off);
		ms->desc[n].next = cpu_to_le32(ms->desc_dma + (n + 1) * sizeof(*ms->desc));
		ms->desc[n].flags = cpu_to_le32(ms_dma_flags(len) | MSIF_DMA_LINK);
		n++;
		bytes -= len;
		*off += len;
		if (*off == sg_dma_len(*sg)) {
			*sg = sg_next(*sg);
			*off = 0;
		}
	}
	ms->desc[n - 1].next = 0;
	ms->desc[n - 1].flags &= cpu_to_le32(~MSIF_DMA_LINK);
	return n;
}

/* The end of a program, SceMsif's -3 as -ETIMEDOUT */
static int ms_result(struct vita_msif *ms, u16 result)
{
	if (result & MSIF_SEQ_ENDED) {
		switch (result & MSIF_SEQ_EXIT_CODE) {
		case 0:
			return 0;
		case MS_EXIT_NO_INT:
			return -ETIMEDOUT;
		case MS_EXIT_WP:
			return -EROFS;
		default:
			return -EIO;
		}
	}
	if (result & MSIF_SEQ_FAULT) {
		if ((readw(ms->regs + MSIF_SEQ_ADDR_REG) & 0xFF) == 2)
			return -EIO;
		return readw(ms->regs + MSIF_STATUS_REG) & MSIF_STATUS_READY ? -ETIMEDOUT : -EIO;
	}
	return result & MSIF_SEQ_EXPIRED ? -ETIMEDOUT : -EIO;
}

/*
 * Runs card command @cmd for @count sectors from @sector through the
 * sequencer, the data through the chain in ms->desc, and sleeps until the
 * program ends. SceMsif's sequence (msif.skprx 3.65 at 0xDDC read, 0x107C
 * write, 0x8CC start and wait, 0x8BC after): the program from word 0, the
 * count, the control word, +0x0C, the parameters, port 1's first
 * descriptor, then +0x02 = 0 and start; after the end both ports' flags are
 * cleared, and a failed command is followed by the recovery at 0xFCC.
 */
static int ms_run(struct vita_msif *ms, u8 cmd, u32 sector, u16 count)
{
	bool write = cmd == MSPRO_CMD_WRITE_DATA;
	const u16 *prog = write ? ms_write_program : ms_read_program;
	unsigned int words = write ? ARRAY_SIZE(ms_write_program) : ARRAY_SIZE(ms_read_program);
	const u8 param[7] = {
		cmd, count >> 8, count, sector >> 24, sector >> 16, sector >> 8, sector,
	};
	unsigned long done;
	unsigned int i;
	u16 result;
	int ret;

	if (ms->last_prog != (int)write) {
		writew_relaxed(0, ms->regs + MSIF_SEQ_ADDR_REG);
		for (i = 0; i < words; i++)
			writew_relaxed(prog[i], ms->regs + MSIF_SEQ_PROG_REG);
		ms->last_prog = (int)write;
	}
	writew_relaxed(count, ms->regs + MSIF_SEQ_COUNT_REG);
	writew_relaxed(write ? MSIF_SEQ_CTRL_WRITE : MSIF_SEQ_CTRL_READ, ms->regs + MSIF_SEQ_CTRL_REG);
	writel_relaxed(readl_relaxed(ms->regs + MSIF_SEQ_MODE_REG) & ~MSIF_SEQ_MODE_CLEAR,
		       ms->regs + MSIF_SEQ_MODE_REG);
	for (i = 0; i < sizeof(param); i++)
		writeb_relaxed(param[i], ms->regs + MSIF_SEQ_PARAM_REG);
	writel_relaxed(le32_to_cpu(ms->desc[0].addr), ms->regs + MSIF_DMA1_ADDR_REG);
	writel_relaxed(le32_to_cpu(ms->desc[0].next), ms->regs + MSIF_DMA1_NEXT_REG);
	writel_relaxed(le32_to_cpu(ms->desc[0].flags), ms->regs + MSIF_DMA1_FLAGS_REG);

	reinit_completion(&ms->done);
	writew_relaxed(0, ms->regs + MSIF_SEQ_ADDR_REG);
	/* Single barrier flushes DMA descriptors and sequencer setup before START. */
	writew(readw_relaxed(ms->regs + MSIF_SEQ_CTRL_REG) | MSIF_SEQ_START,
	       ms->regs + MSIF_SEQ_CTRL_REG);
	done = wait_for_completion_timeout(&ms->done, msecs_to_jiffies(MSIF_SEQ_TIMEOUT_MS));
	result = readw(ms->regs + MSIF_SEQ_RESULT_REG);
	ret = done ? ms_result(ms, result) : -ETIMEDOUT;
	if (ret) {
		ms->last_prog = -1;
		dev_err_ratelimited(ms->dev,
				    "cmd %#04x sector %u count %u: %d, +00 %#06x +02 %#06x +08 %#06x +0c %#010x +16 %#06x +38 %#06x +3c %#06x +a0 %#010x, port 1 %#010x %#010x %#010x\n",
				    cmd, sector, count, ret,
				    readw(ms->regs + MSIF_SEQ_CTRL_REG),
				    readw(ms->regs + MSIF_SEQ_ADDR_REG), result,
				    readl(ms->regs + MSIF_SEQ_MODE_REG),
				    readw(ms->regs + MSIF_SEQ_ERROR_REG),
				    readw(ms->regs + MSIF_STATUS_REG),
				    readw(ms->regs + MSIF_SYSTEM_REG),
				    readl(ms->regs + MSIF_CONFIG_REG),
				    readl(ms->regs + MSIF_DMA1_ADDR_REG),
				    readl(ms->regs + MSIF_DMA1_NEXT_REG),
				    readl(ms->regs + MSIF_DMA1_FLAGS_REG));
	}
	writel(0, ms->regs + MSIF_DMA0_FLAGS_REG);
	writel(0, ms->regs + MSIF_DMA1_FLAGS_REG);
	if (ret)
		ms_recover(ms);
	return ret;
}

/*
 * As SceMsif's handler (0x3564): the program's end is acknowledged, otherwise
 * the TPC status is.
 */
static irqreturn_t vita_msif_irq(int irq, void *data)
{
	struct vita_msif *ms = data;

	if (readw(ms->regs + MSIF_SEQ_CTRL_REG) & MSIF_SEQ_DONE) {
		writew(readw(ms->regs + MSIF_SEQ_CTRL_REG) | MSIF_SEQ_ACK,
		       ms->regs + MSIF_SEQ_CTRL_REG);
		complete(&ms->done);
	} else {
		writew(readw(ms->regs + MSIF_STATUS_REG), ms->regs + MSIF_STATUS_REG);
	}
	return IRQ_HANDLED;
}

/* One sector into ms->bounce, at probe. */
static int ms_read_sector(struct vita_msif *ms, u8 cmd, u32 sector)
{
	ms->desc[0].addr = cpu_to_le32(ms->bounce_dma);
	ms->desc[0].next = 0;
	ms->desc[0].flags = cpu_to_le32(ms_dma_flags(MS_SECTOR_SIZE));
	return ms_run(ms, cmd, sector, 1);
}

/*
 * The card sector behind @sector of @md, MSIF_HOLE in a hole, or U32_MAX with
 * *@run 0 past its end; *@run is how many sectors from there on are
 * contiguous on the card, or in the hole.
 */
static u32 vita_msif_map(struct vita_msif_disk *md, sector_t sector, u32 *run)
{
	unsigned int lo = 0, hi = md->nr_extents;
	sector_t prev;

	if (!md->extents) {
		*run = sector < U32_MAX ? U32_MAX - (u32)sector : 0;
		return sector < U32_MAX ? sector : U32_MAX;
	}
	while (lo < hi) {
		unsigned int mid = lo + (hi - lo) / 2;

		if (sector < md->extent_end[mid])
			hi = mid;
		else
			lo = mid + 1;
	}
	if (lo >= md->nr_extents) {
		*run = 0;
		return U32_MAX;
	}
	prev = lo ? md->extent_end[lo - 1] : 0;
	*run = md->extent_end[lo] - sector;
	if (md->extents[lo].start == MSIF_HOLE)
		return MSIF_HOLE;
	return md->extents[lo].start + (sector - prev);
}

/* Steps the chain position past @bytes of a hole. */
static bool ms_sg_skip(struct scatterlist **sg, u32 *off, u32 bytes)
{
	while (bytes) {
		u32 len;

		if (!*sg)
			return false;
		len = min(sg_dma_len(*sg) - *off, bytes);
		bytes -= len;
		*off += len;
		if (*off == sg_dma_len(*sg)) {
			*sg = sg_next(*sg);
			*off = 0;
		}
	}
	return true;
}

/* Zeros @bytes of @rq's data from byte @off: a hole, after the DMA unmap. */
static void ms_zero(struct request *rq, u32 off, u32 bytes)
{
	struct req_iterator iter;
	struct bio_vec bv;
	u32 pos = 0;

	rq_for_each_segment(bv, rq, iter) {
		u32 from = max(pos, off), to = min(pos + bv.bv_len, off + bytes);

		if (from < to) {
			void *p = bvec_kmap_local(&bv);

			memset(p + (from - pos), 0, to - from);
			kunmap_local(p);
			flush_dcache_page(bv.bv_page);
		}
		pos += bv.bv_len;
		if (pos >= off + bytes)
			break;
	}
}

/* A request: one card command for each run of contiguous card sectors it covers. */
static blk_status_t vita_msif_do_request(struct vita_msif *ms, struct request *rq)
{
	struct vita_msif_disk *md = rq->q->queuedata;
	bool write = rq_data_dir(rq) == WRITE;
	enum dma_data_direction dir = write ? DMA_TO_DEVICE : DMA_FROM_DEVICE;
	sector_t sector = blk_rq_pos(rq);
	u32 remaining = blk_rq_sectors(rq), off = 0, done = 0;
	blk_status_t status = BLK_STS_OK;
	unsigned int nholes = 0, i;
	struct scatterlist *sg;
	int nents, mapped;

	sg_init_table(ms->sg, MSIF_MAX_SEGS);
	nents = blk_rq_map_sg(rq, ms->sg);
	mapped = dma_map_sg(ms->dev, ms->sg, nents, dir);
	if (!mapped)
		return BLK_STS_RESOURCE;
	sg = ms->sg;

	while (remaining) {
		u32 run, card_sector = vita_msif_map(md, sector, &run);
		u32 count = min(run, remaining);
		int err;

		if (!count) {
			status = BLK_STS_IOERR;
			break;
		}
		if (card_sector == MSIF_HOLE) {
			if (write) {
				dev_err_ratelimited(ms->dev, "%s: write to sector %llu, a hole of a sparse image\n",
						    md->disk->disk_name, (unsigned long long)sector);
				status = BLK_STS_IOERR;
				break;
			}
			if (WARN_ON_ONCE(nholes == MSIF_MAX_HOLES) ||
			    !ms_sg_skip(&sg, &off, count * MS_SECTOR_SIZE)) {
				status = BLK_STS_IOERR;
				break;
			}
			ms->holes[nholes].off = done;
			ms->holes[nholes].bytes = count * MS_SECTOR_SIZE;
			nholes++;
			goto next;
		}
		if (!ms_dma_chain(ms, &sg, &off, count * MS_SECTOR_SIZE)) {
			status = BLK_STS_IOERR;
			break;
		}
		err = ms_run(ms, write ? MSPRO_CMD_WRITE_DATA : MSPRO_CMD_READ_DATA,
			     card_sector, count);
		if (err) {
			status = BLK_STS_IOERR;
			break;
		}
next:
		sector += count;
		remaining -= count;
		done += count * MS_SECTOR_SIZE;
	}

	dma_unmap_sg(ms->dev, ms->sg, nents, dir);
	if (status == BLK_STS_OK)
		for (i = 0; i < nholes; i++)
			ms_zero(rq, ms->holes[i].off, ms->holes[i].bytes);
	return status;
}

static void vita_msif_work(struct work_struct *work)
{
	struct vita_msif *ms = container_of(work, struct vita_msif, work);
	struct request *rq;

	for (;;) {
		spin_lock_irq(&ms->queue_lock);
		rq = list_first_entry_or_null(&ms->queue, struct request, queuelist);
		if (rq)
			list_del_init(&rq->queuelist);
		spin_unlock_irq(&ms->queue_lock);
		if (!rq)
			return;
		blk_mq_end_request(rq, vita_msif_do_request(ms, rq));
	}
}

static blk_status_t vita_msif_queue_rq(struct blk_mq_hw_ctx *hctx,
				       const struct blk_mq_queue_data *bd)
{
	struct vita_msif_disk *md = hctx->queue->queuedata;
	struct vita_msif *ms = md->ms;
	struct request *rq = bd->rq;

	blk_mq_start_request(rq);
	switch (req_op(rq)) {
	case REQ_OP_READ:
		break;
	case REQ_OP_WRITE:
		if (ms->wp) {
			blk_mq_end_request(rq, BLK_STS_PROTECTION);
			return BLK_STS_OK;
		}
		break;
	case REQ_OP_FLUSH:
		/* A write completes on the card's CED: nothing is held back */
		blk_mq_end_request(rq, BLK_STS_OK);
		return BLK_STS_OK;
	default:
		blk_mq_end_request(rq, BLK_STS_NOTSUPP);
		return BLK_STS_OK;
	}

	spin_lock_irq(&ms->queue_lock);
	list_add_tail(&rq->queuelist, &ms->queue);
	spin_unlock_irq(&ms->queue_lock);
	queue_work(ms->wq, &ms->work);
	return BLK_STS_OK;
}

static const struct blk_mq_ops vita_msif_mq_ops = {
	.queue_rq = vita_msif_queue_rq,
};

static const struct block_device_operations vita_msif_fops = {
	.owner = THIS_MODULE,
};

/*
 * Card size: the SCE master block at sector 0 records it (+0x24, in blocks).
 * Otherwise take the end of the last DOS partition, and failing that the
 * Memory Stick PRO attribute area.
 */
static sector_t vita_msif_capacity(struct vita_msif *ms)
{
	const u8 *buf = ms->bounce;
	sector_t end = 0;
	int i;

	if (ms_read_sector(ms, MSPRO_CMD_READ_DATA, 0))
		return 0;

	if (!memcmp(buf, SCE_MBR_MAGIC, strlen(SCE_MBR_MAGIC)))
		return get_unaligned_le32(buf + SCE_MBR_DEVICE_SIZE);

	if (get_unaligned_le16(buf + 0x1FE) == 0xAA55) {
		for (i = 0; i < 4; i++) {
			const u8 *p = buf + 0x1BE + 16 * i;
			sector_t e = (sector_t)get_unaligned_le32(p + 8) +
				     get_unaligned_le32(p + 12);

			end = max(end, e);
		}
		if (end)
			return end;
	}

	/*
	 * Attribute area: device information entries at +0x10, 12 bytes each.
	 * ID 0x10 is the MS PRO system information; for the Vita's class-3
	 * card (ID 0x13/0x14) SceMsif reads the unit count at +6 and sectors
	 * per unit at +0x20.
	 */
	if (ms_read_sector(ms, MSPRO_CMD_READ_ATRB, 0))
		return 0;
	if (get_unaligned_be16(buf) != 0xa5c3)
		return 0;

	for (i = 0; i < buf[4] && i < 12; i++) {
		const u8 *e = buf + 0x10 + 12 * i;
		u32 addr = get_unaligned_be32(e);
		u8 id = e[8];
		const u8 *info;

		if (addr + 0x30 > MS_SECTOR_SIZE)
			continue;
		info = buf + addr;
		if (id == 0x13 || id == 0x14)
			return (sector_t)get_unaligned_be32(info + 6) *
			       get_unaligned_be32(info + 0x20);
		if (id == 0x10)
			return (sector_t)get_unaligned_be16(info + 6) *
			       get_unaligned_be16(info + 2) *
			       (get_unaligned_be16(info + 8) >> 9);
	}

	return 0;
}

/*
 * What the card says of itself: the attribute area's device information
 * entries (12 bytes each from +0x10: address, size, ID). The MS PRO system
 * information (ID 0x10) has the class, the block size in units, the unit size
 * in bytes and the page size; the Vita card's (ID 0x13/0x14) the unit count at
 * +6 and the sectors of a unit at +0x20. Serial numbers are not printed.
 */
static void vita_msif_log_attributes(struct vita_msif *ms)
{
	const u8 *buf = ms->bounce;
	int i, err;

	err = ms_read_sector(ms, MSPRO_CMD_READ_ATRB, 0);
	if (err || get_unaligned_be16(buf) != 0xa5c3) {
		dev_info(ms->dev, "no attribute area (%d, signature %#06x)\n", err,
			 get_unaligned_be16(buf));
		return;
	}
	for (i = 0; i < buf[4] && i < 12; i++) {
		const u8 *e = buf + 0x10 + 12 * i;
		u32 addr = get_unaligned_be32(e), size = get_unaligned_be32(e + 4);
		u8 id = e[8];
		const u8 *info = buf + addr;

		if (addr + 0x30 > MS_SECTOR_SIZE) {
			dev_info(ms->dev, "attribute %#04x: %u bytes at %#x\n", id, size, addr);
			continue;
		}
		if (id == 0x13 || id == 0x14)
			dev_info(ms->dev,
				 "attribute %#04x (%u bytes): class %u, %u units of %u sectors; +0x0a %*ph, +0x24 %*ph\n",
				 id, size, info[0], get_unaligned_be32(info + 6),
				 get_unaligned_be32(info + 0x20), 6, info + 0x0a, 12, info + 0x24);
		else if (id == 0x10)
			dev_info(ms->dev,
				 "attribute 0x10 (%u bytes): class %u, %u blocks (%u for the user) of %u units of %u bytes, pages of %u bytes\n",
				 size, info[0], get_unaligned_be16(info + 4), get_unaligned_be16(info + 6),
				 get_unaligned_be16(info + 2), get_unaligned_be16(info + 0x2c),
				 get_unaligned_be16(info + 8));
		else
			dev_info(ms->dev, "attribute %#04x: %u bytes at %#x\n", id, size, addr);
	}
}

static void vita_msif_del_disk(struct vita_msif_disk *md)
{
	del_gendisk(md->disk);
	put_disk(md->disk);
	blk_mq_free_tag_set(&md->tag_set);
}

/*
 * A registered major with contiguous minors: a disk without one gets its
 * dev_t from the extended range, where the kernel refuses minors, and
 * Android's vold numbers partitions from the disk's own minor.
 */
#define VITA_MSIF_MINORS	16
static int vita_msif_major;

static int vita_msif_add_disk(struct vita_msif *ms, struct vita_msif_disk *md,
			      const char *name, sector_t capacity)
{
	struct queue_limits lim = {
		.logical_block_size	= MS_SECTOR_SIZE,
		.max_hw_sectors		= MSIF_MAX_SECTORS,
		.max_segments		= MSIF_MAX_SEGS,
		.max_segment_size	= MSIF_DMA_MAX_BYTES,
		/* SceMsif moves 64-byte aligned buffers only */
		.dma_alignment		= 63,
	};
	int ret;

	md->ms = ms;
	md->tag_set.ops = &vita_msif_mq_ops;
	md->tag_set.nr_hw_queues = 1;
	md->tag_set.queue_depth = 16;
	md->tag_set.numa_node = NUMA_NO_NODE;
	ret = blk_mq_alloc_tag_set(&md->tag_set);
	if (ret)
		return ret;

	md->disk = blk_mq_alloc_disk(&md->tag_set, &lim, md);
	if (IS_ERR(md->disk)) {
		ret = PTR_ERR(md->disk);
		goto err_tag_set;
	}

	md->disk->fops = &vita_msif_fops;
	md->disk->private_data = md;
	md->disk->major = vita_msif_major;
	md->disk->first_minor = (md - ms->disks) * VITA_MSIF_MINORS;
	md->disk->minors = VITA_MSIF_MINORS;
	strscpy(md->disk->disk_name, name, sizeof(md->disk->disk_name));
	set_capacity(md->disk, capacity);
	if (ms->wp)
		set_disk_ro(md->disk, true);

	/*
	 * A file's disk under the vita,disks device, so Android's init makes
	 * /dev/block/platform/disks/by-name/ links for the first-stage mount
	 */
	ret = device_add_disk(md->extents ? ms->disks_dev : ms->dev, md->disk, NULL);
	if (ret)
		goto err_disk;

	dev_info(ms->dev, "%s: %llu sectors (%llu MiB) in %u extent(s)%s\n",
		 name, (unsigned long long)capacity,
		 (unsigned long long)capacity >> 11, md->nr_extents ?: 1,
		 ms->wp ? ", write-protected" : "");
	return 0;

err_disk:
	put_disk(md->disk);
err_tag_set:
	blk_mq_free_tag_set(&md->tag_set);
	return ret;
}

static void vita_msif_put_device(void *dev)
{
	put_device(dev);
}

/* The vita,disks device, held until the driver detaches */
static struct device *vita_msif_disks_dev(struct device *dev)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "vita,disks");
	struct platform_device *pdev = np ? of_find_device_by_node(np) : NULL;

	of_node_put(np);
	if (!pdev || devm_add_action_or_reset(dev, vita_msif_put_device, &pdev->dev))
		return NULL;
	return &pdev->dev;
}

/* One disk per child node with vita,extents; msblk0 for the card without any. */
static int vita_msif_add_disks(struct vita_msif *ms, sector_t card_sectors)
{
	struct device_node *child;
	unsigned int n = 0, i;
	int ret;

	ms->nr_disks = of_get_available_child_count(ms->dev->of_node);
	ms->disks = devm_kcalloc(ms->dev, max(ms->nr_disks, 1u),
				 sizeof(*ms->disks), GFP_KERNEL);
	if (!ms->disks)
		return -ENOMEM;
	if (!ms->nr_disks) {
		ms->nr_disks = 1;
		return vita_msif_add_disk(ms, &ms->disks[0], "msblk0", card_sectors);
	}
	ms->disks_dev = vita_msif_disks_dev(ms->dev);
	if (!ms->disks_dev)
		return dev_err_probe(ms->dev, -ENODEV, "no vita,disks device\n");

	for_each_available_child_of_node(ms->dev->of_node, child) {
		struct vita_msif_disk *md = &ms->disks[n];
		char name[DISK_NAME_LEN];
		const char *label;
		sector_t capacity = 0, holes;
		int count;

		count = of_property_count_u32_elems(child, "vita,extents");
		if (of_property_read_string(child, "label", &label) || count <= 0 ||
		    count % 2) {
			ret = dev_err_probe(ms->dev, -EINVAL, "%pOF: needs label and vita,extents\n",
					    child);
			goto err;
		}
		md->nr_extents = count / 2;
		md->extents = devm_kcalloc(ms->dev, md->nr_extents,
					   sizeof(*md->extents), GFP_KERNEL);
		md->extent_end = devm_kcalloc(ms->dev, md->nr_extents,
					      sizeof(*md->extent_end), GFP_KERNEL);
		if (!md->extents || !md->extent_end) {
			ret = -ENOMEM;
			goto err;
		}
		of_property_read_u32_array(child, "vita,extents", (u32 *)md->extents,
					   count);
		holes = 0;
		for (i = 0; i < md->nr_extents; i++) {
			const struct vita_msif_extent *e = &md->extents[i];

			if (!e->count || (e->start != MSIF_HOLE &&
			    (e->start >= card_sectors || e->count > card_sectors - e->start))) {
				ret = dev_err_probe(ms->dev, -EINVAL,
						    "%s: extent %u+%u is off the card\n",
						    label, e->start, e->count);
				goto err;
			}
			capacity += e->count;
			md->extent_end[i] = capacity;
			if (e->start == MSIF_HOLE)
				holes += e->count;
		}

		snprintf(name, sizeof(name), "vita%s", label);
		ret = vita_msif_add_disk(ms, md, name, capacity);
		if (ret)
			goto err;
		if (holes)
			dev_info(ms->dev, "%s: %llu MiB of it in holes, on no card sectors\n",
				 name, (unsigned long long)holes >> 11);
		n++;
	}
	return 0;

err:
	of_node_put(child);
	while (n--)
		vita_msif_del_disk(&ms->disks[n]);
	return ret;
}

static void vita_msif_destroy_wq(void *wq)
{
	destroy_workqueue(wq);
}

static int vita_msif_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vita_msif *ms;
	sector_t capacity;
	u8 status[1];
	int ret;

	ms = devm_kzalloc(dev, sizeof(*ms), GFP_KERNEL);
	if (!ms)
		return -ENOMEM;
	ms->last_prog = -1;

	ms->dev = dev;
	mutex_init(&ms->lock);
	init_completion(&ms->done);
	spin_lock_init(&ms->queue_lock);
	INIT_LIST_HEAD(&ms->queue);
	INIT_WORK(&ms->work, vita_msif_work);

	ms->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ms->regs))
		return PTR_ERR(ms->regs);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ms->desc = dmam_alloc_coherent(dev, MSIF_MAX_DESCS * sizeof(*ms->desc),
				       &ms->desc_dma, GFP_KERNEL);
	ms->bounce = dmam_alloc_coherent(dev, MS_SECTOR_SIZE, &ms->bounce_dma, GFP_KERNEL);
	if (!ms->desc || !ms->bounce)
		return -ENOMEM;

	ms->wq = alloc_ordered_workqueue("vita-msif", WQ_MEM_RECLAIM | WQ_HIGHPRI);
	if (!ms->wq)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, vita_msif_destroy_wq, ms->wq);
	if (ret)
		return ret;

	/* Masked until a program runs: the FIFO helpers poll the status the handler clears */
	ms->irq = platform_get_irq_byname(pdev, "smshc");
	if (ms->irq < 0)
		return ms->irq;
	ret = devm_request_irq(dev, ms->irq, vita_msif_irq, IRQF_NO_AUTOEN, dev_name(dev), ms);
	if (ret)
		return ret;

	mutex_lock(&ms->lock);
	ret = ms_read_reg(ms, MS_STATUS_REG_ADDR, status, sizeof(status));
	if (!ret)
		ms->wp = status[0] & MS_STATUS_WP;
	/* Keep sequencer mode active and IRQ enabled after the probe FIFO read to
	 * avoid per-command GIC enable/disable overhead (~950/s under heavy paging). */
	writew(readw(ms->regs + MSIF_SYSTEM_REG) | MSIF_SYSTEM_SEQ,
	       ms->regs + MSIF_SYSTEM_REG);
	enable_irq(ms->irq);
	capacity = vita_msif_capacity(ms);
	if (capacity)
		vita_msif_log_attributes(ms);
	mutex_unlock(&ms->lock);

	if (!capacity) {
		disable_irq(ms->irq);
		writew(readw(ms->regs + MSIF_SYSTEM_REG) & ~MSIF_SYSTEM_SEQ,
		       ms->regs + MSIF_SYSTEM_REG);
		return dev_err_probe(dev, -ENODEV,
				     "no authenticated memory card (did the loader run msif_setup?)\n");
	}

	ret = vita_msif_add_disks(ms, capacity);
	if (ret) {
		disable_irq(ms->irq);
		writew(readw(ms->regs + MSIF_SYSTEM_REG) & ~MSIF_SYSTEM_SEQ,
		       ms->regs + MSIF_SYSTEM_REG);
		return ret;
	}

	platform_set_drvdata(pdev, ms);
	return 0;
}

static void vita_msif_remove(struct platform_device *pdev)
{
	struct vita_msif *ms = platform_get_drvdata(pdev);
	unsigned int i;

	for (i = 0; i < ms->nr_disks; i++)
		vita_msif_del_disk(&ms->disks[i]);
	flush_workqueue(ms->wq);
	disable_irq(ms->irq);
	writew(readw(ms->regs + MSIF_SYSTEM_REG) & ~MSIF_SYSTEM_SEQ,
	       ms->regs + MSIF_SYSTEM_REG);
}

static int vita_msif_suspend(struct device *dev)
{
	struct vita_msif *ms = dev_get_drvdata(dev);
	unsigned int i;

	for (i = 0; i < ms->nr_disks; i++)
		blk_mq_quiesce_queue(ms->disks[i].disk->queue);
	flush_workqueue(ms->wq);
	disable_irq(ms->irq);
	writew(readw(ms->regs + MSIF_SYSTEM_REG) & ~MSIF_SYSTEM_SEQ,
	       ms->regs + MSIF_SYSTEM_REG);
	return 0;
}

static int vita_msif_resume(struct device *dev)
{
	struct vita_msif *ms = dev_get_drvdata(dev);
	unsigned int i;

	mutex_lock(&ms->lock);
	ms->last_prog = -1;
	writew(readw(ms->regs + MSIF_SYSTEM_REG) | MSIF_SYSTEM_SEQ,
	       ms->regs + MSIF_SYSTEM_REG);
	enable_irq(ms->irq);
	mutex_unlock(&ms->lock);

	for (i = 0; i < ms->nr_disks; i++)
		blk_mq_unquiesce_queue(ms->disks[i].disk->queue);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vita_msif_pm_ops,
				vita_msif_suspend, vita_msif_resume);

static const struct of_device_id vita_msif_of_match[] = {
	{ .compatible = "vita,msif" },
	{ }
};
MODULE_DEVICE_TABLE(of, vita_msif_of_match);

static struct platform_driver vita_msif_driver = {
	.driver = {
		.name = "vita-msif",
		.of_match_table = vita_msif_of_match,
		.pm = pm_sleep_ptr(&vita_msif_pm_ops),
	},
	.probe = vita_msif_probe,
	.remove = vita_msif_remove,
};

static int __init vita_msif_init(void)
{
	int ret;

	vita_msif_major = register_blkdev(0, "vitamsif");
	if (vita_msif_major < 0)
		return vita_msif_major;
	ret = platform_driver_register(&vita_msif_driver);
	if (ret)
		unregister_blkdev(vita_msif_major, "vitamsif");
	return ret;
}
module_init(vita_msif_init);

static void __exit vita_msif_exit(void)
{
	platform_driver_unregister(&vita_msif_driver);
	unregister_blkdev(vita_msif_major, "vitamsif");
}
module_exit(vita_msif_exit);

MODULE_DESCRIPTION("PlayStation Vita Memory Card (SceMsif) block driver");
MODULE_LICENSE("GPL");
