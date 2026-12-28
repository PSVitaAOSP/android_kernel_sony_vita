// SPDX-License-Identifier: GPL-2.0
/*
 * The Android disks on the SD card in the PlayStation Vita's game card slot
 *
 * With an SD2Vita adapter in the game card slot (SceSdif1), the Vita OS's ux0
 * can be the microSD card's, and the Android disks are files there. The boot
 * loader then describes them as children of the slot's card, as it does for
 * the memory card (drivers/block/vita-msif.c):
 *
 *	card@0 {
 *		compatible = "vita,sd-disks";
 *		reg = <0>;
 *		emmc {
 *			label = "emmc";
 *			vita,extents = <start count>, ...;
 *		};
 *	};
 *
 * Each child becomes the disk vita<label>, the concatenation of its extents
 * (card sectors: first sector and count; a start of 0xffffffff is a sparse
 * image's hole, which reads as zeros and refuses writes). No other sector of
 * the card is ever addressed, so Linux sees none of the Vita's file systems
 * on it; mmc_blk, which would make the whole card a disk, refuses a card with
 * this node, even when this driver's probe fails. The disks are children of the "vita,disks" device,
 * as the memory card's are, so their /dev/block/platform/disks/by-name/ links
 * do not depend on the card.
 *
 * A request runs in the queue's context (BLK_MQ_F_BLOCKING): one card command
 * for each run of contiguous card sectors it covers (more where the host's
 * segments run out), with the host claimed.
 */

#include <linux/backing-dev.h>
#include <linux/blk-mq.h>
#include <linux/blkdev.h>
#include <linux/completion.h>
#include <linux/highmem.h>
#include <linux/mmc/card.h>
#include <linux/mmc/core.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "bus.h"
#include "card.h"
#include "core.h"
#include "host.h"
#include "mmc_ops.h"

#define SD_SECTOR		512
#define SD_HOLE			0xffffffffu
#define SD_MAX_SEGS		128
#define SD_WRITE_TIMEOUT_MS	10000
#define VITA_SD_MINORS		16
#define VITA_SD_READAHEAD_KB	256

struct vita_sd_extent {
	u32 start;
	u32 count;
};

struct vita_sd;
struct vita_sd_disk;

struct vita_sd_req {
	struct vita_sd *sd;
	struct vita_sd_disk *sdd;
	struct request *rq;
	struct mmc_request mrq;
	struct mmc_command cmd;
	struct mmc_command stop;
	struct mmc_data data;
	struct scatterlist sg[SD_MAX_SEGS];
};

struct vita_sd_disk {
	struct vita_sd *sd;
	struct blk_mq_tag_set tag_set;
	struct gendisk *disk;
	struct vita_sd_extent *extents;
	sector_t *extent_end;
	unsigned int nr_extents;
	struct scatterlist sg[SD_MAX_SEGS];	/* the run being transferred */
};

struct vita_sd {
	struct mmc_card *card;
	struct device *parent;		/* the vita,disks device */
	struct vita_sd_disk *disks;
	unsigned int nr_disks;
	unsigned int max_sectors;	/* a command's, the host's limits */
	unsigned int max_segs;
	struct mutex io_lock;
	struct workqueue_struct *wq;
	struct work_struct complete_work;
	struct vita_sd_req *inflight;
	struct completion inflight_done;
};

static int vita_sd_major;

/* The card sector of disk sector @sector and how many follow it there, or SD_HOLE */
static u32 vita_sd_map(struct vita_sd_disk *sdd, sector_t sector, u32 *run)
{
	unsigned int lo = 0, hi = sdd->nr_extents;
	sector_t prev;

	while (lo < hi) {
		unsigned int mid = lo + (hi - lo) / 2;

		if (sector < sdd->extent_end[mid])
			hi = mid;
		else
			lo = mid + 1;
	}
	if (lo >= sdd->nr_extents) {
		*run = 0;
		return U32_MAX;
	}
	prev = lo ? sdd->extent_end[lo - 1] : 0;
	sector -= prev;
	*run = sdd->extents[lo].count - sector;
	if (sdd->extents[lo].start == SD_HOLE)
		return SD_HOLE;
	return sdd->extents[lo].start + sector;
}

/*
 * The request's *@count sectors from byte @off as a scatterlist, or as many whole sectors as
 * the host's segments hold (*@count lowered to them); its entries, 0 when none fit
 */
static unsigned int vita_sd_sg_buf(struct vita_sd *sd, struct scatterlist *sg,
				   struct request *rq, u32 off, u32 *count)
{
	u32 end = off + *count * SD_SECTOR, pos = 0, bytes = 0;
	struct req_iterator iter;
	struct bio_vec bv;
	unsigned int n = 0;

	sg_init_table(sg, sd->max_segs);
	rq_for_each_segment(bv, rq, iter) {
		u32 from = max(pos, off), to = min(pos + bv.bv_len, end);

		if (from < to) {
			if (n == sd->max_segs)
				break;
			sg_set_page(&sg[n++], bv.bv_page, to - from,
				    bv.bv_offset + (from - pos));
			bytes += to - from;
		}
		pos += bv.bv_len;
		if (pos >= end)
			break;
	}
	/* whole sectors: the entries end on the last sector boundary */
	while (n && bytes % SD_SECTOR) {
		u32 cut = min(bytes % SD_SECTOR, sg[n - 1].length);

		sg[n - 1].length -= cut;
		bytes -= cut;
		if (!sg[n - 1].length)
			n--;
	}
	if (n)
		sg_mark_end(&sg[n - 1]);
	*count = bytes / SD_SECTOR;
	return n;
}

static unsigned int vita_sd_sg(struct vita_sd_disk *sdd, struct request *rq, u32 off,
			       u32 *count)
{
	return vita_sd_sg_buf(sdd->sd, sdd->sg, rq, off, count);
}

/* Zeros @bytes of @rq's data from byte @off: a hole */
static void vita_sd_zero(struct request *rq, u32 off, u32 bytes)
{
	struct req_iterator iter;
	struct bio_vec bv;
	u32 pos = 0;

	rq_for_each_segment(bv, rq, iter) {
		u32 from = max(pos, off), to = min(pos + bv.bv_len, off + bytes);

		if (from < to) {
			memzero_page(bv.bv_page, bv.bv_offset + (from - pos), to - from);
			flush_dcache_page(bv.bv_page);
		}
		pos += bv.bv_len;
		if (pos >= off + bytes)
			break;
	}
}

/* One card command for @count sectors from card sector @sector, the data in sdd->sg */
static int vita_sd_transfer(struct vita_sd_disk *sdd, bool write, u32 sector, u32 count,
			    unsigned int sg_len)
{
	struct mmc_card *card = sdd->sd->card;
	struct mmc_request mrq = {};
	struct mmc_command cmd = {}, stop = {}, sbc = {};
	struct mmc_data data = {};
	int err;

	cmd.opcode = write ? (count > 1 ? MMC_WRITE_MULTIPLE_BLOCK : MMC_WRITE_BLOCK)
			   : (count > 1 ? MMC_READ_MULTIPLE_BLOCK : MMC_READ_SINGLE_BLOCK);
	cmd.arg = mmc_card_blockaddr(card) ? sector : sector * SD_SECTOR;
	cmd.flags = MMC_RSP_R1 | MMC_CMD_ADTC;
	data.blksz = SD_SECTOR;
	data.blocks = count;
	data.flags = write ? MMC_DATA_WRITE : MMC_DATA_READ;
	data.sg = sdd->sg;
	data.sg_len = sg_len;
	mmc_set_data_timeout(&data, card);
	mrq.cmd = &cmd;
	mrq.data = &data;
	if (count > 1) {
		if (write && mmc_card_can_cmd23(card)) {
			sbc.opcode = MMC_SET_BLOCK_COUNT;
			sbc.arg = count;
			sbc.flags = MMC_RSP_R1 | MMC_CMD_AC;
			mrq.sbc = &sbc;
		} else {
			stop.opcode = MMC_STOP_TRANSMISSION;
			stop.flags = MMC_RSP_R1B | MMC_CMD_AC;
			mrq.stop = &stop;
		}
	}
	mmc_wait_for_req(card->host, &mrq);
	err = sbc.error ?: cmd.error ?: data.error ?: stop.error;
	if (!err && write)
		/* the card programs what it took: the next command waits for it */
		err = mmc_poll_for_busy(card, SD_WRITE_TIMEOUT_MS, false, MMC_BUSY_IO);
	if (err)
		dev_err_ratelimited(&card->dev, "%s: %s of %u sectors at %u: %d\n",
				    sdd->disk->disk_name, write ? "write" : "read", count, sector,
				    err);
	return err;
}

static blk_status_t vita_sd_do_request(struct vita_sd_disk *sdd, struct request *rq)
{
	bool write = rq_data_dir(rq) == WRITE;
	sector_t sector = blk_rq_pos(rq);
	u32 remaining = blk_rq_sectors(rq), done = 0;
	blk_status_t status = BLK_STS_OK;

	mmc_get_card(sdd->sd->card, NULL);
	while (remaining) {
		u32 run, card_sector = vita_sd_map(sdd, sector, &run);
		u32 count = min3(run, remaining, sdd->sd->max_sectors);
		unsigned int sg_len;

		if (count && card_sector == SD_HOLE && write)
			dev_err_ratelimited(&sdd->sd->card->dev,
					    "%s: write to sector %llu, a hole of a sparse image\n",
					    sdd->disk->disk_name, (unsigned long long)sector);
		if (!count || (card_sector == SD_HOLE && write)) {
			status = BLK_STS_IOERR;
			break;
		}
		if (card_sector == SD_HOLE) {
			vita_sd_zero(rq, done, count * SD_SECTOR);
		} else {
			sg_len = vita_sd_sg(sdd, rq, done, &count);
			if (!sg_len ||
			    vita_sd_transfer(sdd, write, card_sector, count, sg_len)) {
				status = BLK_STS_IOERR;
				break;
			}
		}
		sector += count;
		remaining -= count;
		done += count * SD_SECTOR;
	}
	mmc_put_card(sdd->sd->card, NULL);
	return status;
}

static void vita_sd_mrq_done(struct mmc_request *mrq)
{
	struct vita_sd_req *vrq = container_of(mrq, struct vita_sd_req, mrq);
	struct vita_sd *sd = vrq->sd;

	complete(&sd->inflight_done);
	queue_work(sd->wq, &sd->complete_work);
}

static void vita_sd_complete_work(struct work_struct *work)
{
	struct vita_sd *sd = container_of(work, struct vita_sd, complete_work);
	struct vita_sd_req *prev = NULL;
	int err = 0;

	mutex_lock(&sd->io_lock);
	if (sd->inflight && completion_done(&sd->inflight_done)) {
		prev = sd->inflight;
		sd->inflight = NULL;
		err = prev->cmd.error ?: prev->data.error ?: prev->stop.error;
		mmc_post_req(sd->card->host, &prev->mrq, err);
		mmc_retune_release(sd->card->host);
		mmc_put_card(sd->card, NULL);
	}
	mutex_unlock(&sd->io_lock);

	if (prev) {
		if (err)
			dev_err_ratelimited(&sd->card->dev, "%s: read of %u sectors: %d\n",
					    prev->sdd->disk->disk_name, prev->data.blocks, err);
		blk_mq_end_request(prev->rq, err ? BLK_STS_IOERR : BLK_STS_OK);
	}
}

static void vita_sd_drain(struct vita_sd *sd)
{
	struct vita_sd_req *prev = NULL;
	int err = 0;

	mutex_lock(&sd->io_lock);
	if (sd->inflight) {
		wait_for_completion(&sd->inflight_done);
		prev = sd->inflight;
		sd->inflight = NULL;
		err = prev->cmd.error ?: prev->data.error ?: prev->stop.error;
		mmc_post_req(sd->card->host, &prev->mrq, err);
		mmc_retune_release(sd->card->host);
		mmc_put_card(sd->card, NULL);
	}
	mutex_unlock(&sd->io_lock);

	if (prev) {
		if (err)
			dev_err_ratelimited(&sd->card->dev, "%s: read of %u sectors: %d\n",
					    prev->sdd->disk->disk_name, prev->data.blocks, err);
		blk_mq_end_request(prev->rq, err ? BLK_STS_IOERR : BLK_STS_OK);
	}
}

static bool vita_sd_try_async_read(struct vita_sd_disk *sdd, struct request *rq)
{
	struct vita_sd *sd = sdd->sd;
	struct mmc_card *card = sd->card;
	struct mmc_host *host = card->host;
	struct vita_sd_req *vrq = blk_mq_rq_to_pdu(rq);
	struct vita_sd_req *prev = NULL;
	u32 total = blk_rq_sectors(rq), count = total, run;
	u32 card_sector = vita_sd_map(sdd, blk_rq_pos(rq), &run);
	unsigned int sg_len;
	int err, prev_err = 0;

	if (!total || total > sd->max_sectors || run < total || card_sector == SD_HOLE)
		return false;

	sg_len = vita_sd_sg_buf(sd, vrq->sg, rq, 0, &count);
	if (!sg_len || count != total)
		return false;

	memset(&vrq->mrq, 0, sizeof(vrq->mrq));
	memset(&vrq->cmd, 0, sizeof(vrq->cmd));
	memset(&vrq->stop, 0, sizeof(vrq->stop));
	memset(&vrq->data, 0, sizeof(vrq->data));

	vrq->sd = sd;
	vrq->sdd = sdd;
	vrq->rq = rq;
	vrq->cmd.opcode = total > 1 ? MMC_READ_MULTIPLE_BLOCK : MMC_READ_SINGLE_BLOCK;
	vrq->cmd.arg = mmc_card_blockaddr(card) ? card_sector : card_sector * SD_SECTOR;
	vrq->cmd.flags = MMC_RSP_R1 | MMC_CMD_ADTC;
	vrq->data.blksz = SD_SECTOR;
	vrq->data.blocks = total;
	vrq->data.flags = MMC_DATA_READ;
	vrq->data.sg = vrq->sg;
	vrq->data.sg_len = sg_len;
	mmc_set_data_timeout(&vrq->data, card);
	vrq->mrq.cmd = &vrq->cmd;
	vrq->mrq.data = &vrq->data;
	if (total > 1) {
		vrq->stop.opcode = MMC_STOP_TRANSMISSION;
		vrq->stop.flags = MMC_RSP_R1B | MMC_CMD_AC;
		vrq->mrq.stop = &vrq->stop;
	}
	vrq->mrq.done = vita_sd_mrq_done;

	mutex_lock(&sd->io_lock);
	if (!sd->inflight) {
		mmc_get_card(card, NULL);
		mmc_pre_req(host, &vrq->mrq);
	} else {
		/* Overlap DMA mapping of the next request with the in-flight transfer */
		mmc_pre_req(host, &vrq->mrq);
		wait_for_completion(&sd->inflight_done);
		prev = sd->inflight;
		sd->inflight = NULL;
		prev_err = prev->cmd.error ?: prev->data.error ?: prev->stop.error;
		mmc_retune_release(host);
	}

	reinit_completion(&sd->inflight_done);
	sd->inflight = vrq;
	err = mmc_start_request(host, &vrq->mrq);
	if (err) {
		sd->inflight = NULL;
		mmc_retune_release(host);
		mmc_post_req(host, &vrq->mrq, err);
	}

	if (prev)
		mmc_post_req(host, &prev->mrq, prev_err);
	if (err)
		mmc_put_card(card, NULL);
	mutex_unlock(&sd->io_lock);

	if (prev) {
		if (prev_err)
			dev_err_ratelimited(&card->dev, "%s: read of %u sectors: %d\n",
					    prev->sdd->disk->disk_name, prev->data.blocks,
					    prev_err);
		blk_mq_end_request(prev->rq, prev_err ? BLK_STS_IOERR : BLK_STS_OK);
	}
	if (err)
		blk_mq_end_request(rq, BLK_STS_IOERR);

	return true;
}

static blk_status_t vita_sd_queue_rq(struct blk_mq_hw_ctx *hctx,
				     const struct blk_mq_queue_data *bd)
{
	struct vita_sd_disk *sdd = hctx->queue->queuedata;
	struct request *rq = bd->rq;
	blk_status_t status;

	blk_mq_start_request(rq);
	switch (req_op(rq)) {
	case REQ_OP_READ:
		if (vita_sd_try_async_read(sdd, rq))
			return BLK_STS_OK;
		vita_sd_drain(sdd->sd);
		status = vita_sd_do_request(sdd, rq);
		break;
	case REQ_OP_WRITE:
		vita_sd_drain(sdd->sd);
		status = vita_sd_do_request(sdd, rq);
		break;
	case REQ_OP_FLUSH:
		/* a write ends when the card has programmed it: nothing is held back */
		vita_sd_drain(sdd->sd);
		status = BLK_STS_OK;
		break;
	default:
		status = BLK_STS_NOTSUPP;
	}
	blk_mq_end_request(rq, status);
	return BLK_STS_OK;
}

static const struct blk_mq_ops vita_sd_mq_ops = {
	.queue_rq = vita_sd_queue_rq,
};

static const struct block_device_operations vita_sd_fops = {
	.owner = THIS_MODULE,
};

static void vita_sd_del_disk(struct vita_sd_disk *sdd)
{
	del_gendisk(sdd->disk);
	put_disk(sdd->disk);
	blk_mq_free_tag_set(&sdd->tag_set);
}

static int vita_sd_add_disk(struct vita_sd *sd, struct vita_sd_disk *sdd, const char *name,
			    sector_t capacity)
{
	struct mmc_host *host = sd->card->host;
	struct queue_limits lim = {
		.logical_block_size	= SD_SECTOR,
		.max_hw_sectors		= sd->max_sectors,
		.max_segments		= sd->max_segs,
		.max_segment_size	= round_down(host->max_seg_size, SD_SECTOR),
	};
	int ret;

	sdd->sd = sd;
	sdd->tag_set.ops = &vita_sd_mq_ops;
	sdd->tag_set.nr_hw_queues = 1;
	sdd->tag_set.queue_depth = 32;
	sdd->tag_set.cmd_size = sizeof(struct vita_sd_req);
	sdd->tag_set.numa_node = NUMA_NO_NODE;
	sdd->tag_set.flags = BLK_MQ_F_BLOCKING;
	ret = blk_mq_alloc_tag_set(&sdd->tag_set);
	if (ret)
		return ret;
	sdd->disk = blk_mq_alloc_disk(&sdd->tag_set, &lim, sdd);
	if (IS_ERR(sdd->disk)) {
		ret = PTR_ERR(sdd->disk);
		goto err_tag_set;
	}
	sdd->disk->fops = &vita_sd_fops;
	sdd->disk->private_data = sdd;
	sdd->disk->major = vita_sd_major;
	sdd->disk->first_minor = (sdd - sd->disks) * VITA_SD_MINORS;
	sdd->disk->minors = VITA_SD_MINORS;
	strscpy(sdd->disk->disk_name, name, sizeof(sdd->disk->disk_name));
	set_capacity(sdd->disk, capacity);
	sdd->disk->bdi->ra_pages = VITA_SD_READAHEAD_KB >> (PAGE_SHIFT - 10);
	ret = device_add_disk(sd->parent, sdd->disk, NULL);
	if (ret)
		goto err_disk;
	dev_info(&sd->card->dev, "%s: %llu sectors (%llu MiB) in %u extent(s)\n", name,
		 (unsigned long long)capacity, (unsigned long long)capacity >> 11,
		 sdd->nr_extents);
	return 0;

err_disk:
	put_disk(sdd->disk);
err_tag_set:
	blk_mq_free_tag_set(&sdd->tag_set);
	return ret;
}

static int vita_sd_add_disks(struct vita_sd *sd)
{
	struct device *dev = &sd->card->dev;
	struct device_node *child;
	/* in read_blkbits blocks, as mmc_blk takes it */
	sector_t card_sectors = (sector_t)sd->card->csd.capacity <<
				(sd->card->csd.read_blkbits - 9);
	unsigned int n = 0, i;
	int ret;

	sd->nr_disks = of_get_available_child_count(dev->of_node);
	if (!sd->nr_disks)
		return dev_err_probe(dev, -EINVAL, "%pOF: no disks\n", dev->of_node);
	sd->disks = devm_kcalloc(dev, sd->nr_disks, sizeof(*sd->disks), GFP_KERNEL);
	if (!sd->disks)
		return -ENOMEM;

	for_each_available_child_of_node(dev->of_node, child) {
		struct vita_sd_disk *sdd = &sd->disks[n];
		char name[DISK_NAME_LEN];
		const char *label;
		sector_t capacity = 0;
		int count;

		count = of_property_count_u32_elems(child, "vita,extents");
		if (of_property_read_string(child, "label", &label) || count <= 0 || count % 2) {
			ret = dev_err_probe(dev, -EINVAL, "%pOF: needs label and vita,extents\n",
					    child);
			goto err;
		}
		sdd->nr_extents = count / 2;
		sdd->extents = devm_kcalloc(dev, sdd->nr_extents, sizeof(*sdd->extents),
					    GFP_KERNEL);
		sdd->extent_end = devm_kcalloc(dev, sdd->nr_extents, sizeof(*sdd->extent_end),
					       GFP_KERNEL);
		if (!sdd->extents || !sdd->extent_end) {
			ret = -ENOMEM;
			goto err;
		}
		of_property_read_u32_array(child, "vita,extents", (u32 *)sdd->extents, count);
		for (i = 0; i < sdd->nr_extents; i++) {
			const struct vita_sd_extent *e = &sdd->extents[i];

			if (!e->count || (e->start != SD_HOLE &&
			    (e->start >= card_sectors || e->count > card_sectors - e->start))) {
				ret = dev_err_probe(dev, -EINVAL, "%s: extent %u+%u is off the card\n",
						    label, e->start, e->count);
				goto err;
			}
			capacity += e->count;
			sdd->extent_end[i] = capacity;
		}
		snprintf(name, sizeof(name), "vita%s", label);
		ret = vita_sd_add_disk(sd, sdd, name, capacity);
		if (ret)
			goto err;
		n++;
	}
	return 0;

err:
	of_node_put(child);
	while (n--)
		vita_sd_del_disk(&sd->disks[n]);
	return ret;
}

static int vita_sd_probe(struct mmc_card *card)
{
	struct mmc_host *host = card->host;
	struct device_node *np;
	struct platform_device *disks;
	struct vita_sd *sd;
	int ret;

	if (!of_device_is_compatible(card->dev.of_node, "vita,sd-disks"))
		return -ENODEV;
	if (!mmc_card_sd(card))
		return dev_err_probe(&card->dev, -ENODEV, "not an SD card\n");

	np = of_find_compatible_node(NULL, NULL, "vita,disks");
	disks = np ? of_find_device_by_node(np) : NULL;
	of_node_put(np);
	if (!disks)
		return dev_err_probe(&card->dev, -ENODEV, "no vita,disks device\n");

	sd = devm_kzalloc(&card->dev, sizeof(*sd), GFP_KERNEL);
	if (!sd) {
		put_device(&disks->dev);
		return -ENOMEM;
	}
	sd->card = card;
	sd->parent = &disks->dev;
	sd->max_sectors = min(host->max_blk_count, host->max_req_size / SD_SECTOR);
	sd->max_segs = min_t(unsigned int, host->max_segs, SD_MAX_SEGS);
	mutex_init(&sd->io_lock);
	init_completion(&sd->inflight_done);
	INIT_WORK(&sd->complete_work, vita_sd_complete_work);
	sd->wq = alloc_workqueue("vita-sd", WQ_HIGHPRI | WQ_MEM_RECLAIM, 1);
	if (!sd->wq) {
		put_device(&disks->dev);
		return -ENOMEM;
	}
	dev_set_drvdata(&card->dev, sd);

	ret = vita_sd_add_disks(sd);
	if (ret) {
		destroy_workqueue(sd->wq);
		put_device(&disks->dev);
		return ret;
	}
	pm_runtime_set_active(&card->dev);
	pm_runtime_enable(&card->dev);
	return 0;
}

static void vita_sd_remove(struct mmc_card *card)
{
	struct vita_sd *sd = dev_get_drvdata(&card->dev);
	unsigned int i;

	vita_sd_drain(sd);
	flush_work(&sd->complete_work);
	pm_runtime_disable(&card->dev);
	for (i = 0; i < sd->nr_disks; i++)
		vita_sd_del_disk(&sd->disks[i]);
	destroy_workqueue(sd->wq);
	put_device(sd->parent);
}

static int vita_sd_suspend(struct device *dev)
{
	struct vita_sd *sd = dev_get_drvdata(dev);

	vita_sd_drain(sd);
	flush_work(&sd->complete_work);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vita_sd_pm_ops, vita_sd_suspend, NULL);

static struct mmc_driver vita_sd_driver = {
	.drv = {
		.name = "vita-sd-disks",
		.pm = pm_sleep_ptr(&vita_sd_pm_ops),
	},
	.probe = vita_sd_probe,
	.remove = vita_sd_remove,
};

static int __init vita_sd_init(void)
{
	int ret;

	vita_sd_major = register_blkdev(0, "vita_sd");
	if (vita_sd_major < 0)
		return vita_sd_major;
	ret = mmc_register_driver(&vita_sd_driver);
	if (ret)
		unregister_blkdev(vita_sd_major, "vita_sd");
	return ret;
}
module_init(vita_sd_init);
