// SPDX-License-Identifier: GPL-2.0-only
/*
 * PlayStation Vita DMAC0-3 dmaengine driver (copy & fill).
 *
 * DMAC0/1 (0xE3000000, 0xE3010000) serve main LPDDR2; DMAC2/3 (0xE5000000,
 * 0xE5010000) serve CDRAM. Each controller has 2 channels (0x80 stride) and
 * 2 completion interrupts, executing 32-byte DMA tag chains (max 0xFFFFFF B
 * per tag) for op 0x00 (COPY) and op 0x0C (SET/fill).
 */
#include <linux/dmaengine.h>
#include <linux/dma-mapping.h>
#include <linux/dmapool.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/slab.h>

#include "dmaengine.h"
#include "virt-dma.h"

#define VITA_DMAC_CHANS		2
#define VITA_DMAC_CH_STRIDE	0x80

#define DMAC_SRC		0x00
#define DMAC_DST		0x04
#define DMAC_LEN		0x08
#define DMAC_CMD		0x0c
#define DMAC_SRC_KEYRING	0x10
#define DMAC_IV_ADDR		0x14
#define DMAC_BLK_SIZE		0x18
#define DMAC_CTRL		0x1c
#define DMAC_CHAIN_START	0x20
#define DMAC_STAT		0x24
#define DMAC_INTR_STATUS	0x28
#define DMAC_COH_MASK		0x2c
#define DMAC_SET_VAL		0x34

#define DMAC_STAT_BUSY		BIT(0)
#define DMAC_STAT_ERR_MASK	0x001f8002u

#define DMAC_OP_COPY		0x00u
#define DMAC_OP_SET		0x0cu
#define DMAC_CMD_INTR		BIT(12)
#define DMAC_CMD_FINAL		BIT(13)

#define DMAC_MAX_SEG		0x00ffff00u /* keep 256B aligned below 0xFFFFFF */
#define DMAC_MAX_TAGS		16

struct vita_dmac_tag {
	u32 src;
	u32 dst;
	u32 len;
	u32 cmd;
	u32 keyring;
	u32 iv;
	u32 blk;
	u32 next;
};

struct vita_dmac_desc {
	struct virt_dma_desc vd;
	struct vita_dmac_tag *tags;
	dma_addr_t tags_pa;
	unsigned int nr_tags;
	bool is_fill;
	u32 fill_val;
};

struct vita_dmac_chan {
	struct virt_dma_chan vc;
	struct vita_dmac *dmac;
	void __iomem *regs;
	int irq;
	struct vita_dmac_desc *active;
	bool suspended;
};

struct vita_dmac {
	struct dma_device dd;
	void __iomem *base;
	struct dma_pool *tag_pool;
	struct vita_dmac_chan chans[VITA_DMAC_CHANS];
};

static inline struct vita_dmac_chan *to_vita_chan(struct dma_chan *c)
{
	return container_of(c, struct vita_dmac_chan, vc.chan);
}

static inline struct vita_dmac_desc *to_vita_desc(struct virt_dma_desc *vd)
{
	return container_of(vd, struct vita_dmac_desc, vd);
}

static void vita_dmac_desc_free(struct virt_dma_desc *vd)
{
	struct vita_dmac_desc *d = to_vita_desc(vd);
	struct vita_dmac_chan *ch = to_vita_chan(vd->tx.chan);

	if (d->tags)
		dma_pool_free(ch->dmac->tag_pool, d->tags, d->tags_pa);
	kfree(d);
}

static void vita_dmac_start_next(struct vita_dmac_chan *ch)
{
	struct virt_dma_desc *vd;
	struct vita_dmac_desc *d;

	if (ch->suspended) {
		ch->active = NULL;
		return;
	}
	vd = vchan_next_desc(&ch->vc);

	if (!vd) {
		ch->active = NULL;
		return;
	}
	list_del(&vd->node);
	d = to_vita_desc(vd);
	ch->active = d;

	writel_relaxed(3, ch->regs + DMAC_INTR_STATUS);
	writel_relaxed(0x07fc0000u, ch->regs + DMAC_COH_MASK);
	writel_relaxed(0, ch->regs + DMAC_SRC_KEYRING);
	writel_relaxed(0, ch->regs + DMAC_IV_ADDR);
	writel_relaxed(0, ch->regs + DMAC_BLK_SIZE);
	writel_relaxed(d->is_fill ? d->fill_val : 0, ch->regs + DMAC_SET_VAL);
	if (d->nr_tags == 1) {
		struct vita_dmac_tag *t = &d->tags[0];

		writel_relaxed(t->src, ch->regs + DMAC_SRC);
		writel_relaxed(t->dst, ch->regs + DMAC_DST);
		writel_relaxed(t->len, ch->regs + DMAC_LEN);
		writel_relaxed(t->cmd & ~DMAC_CMD_FINAL, ch->regs + DMAC_CMD);
		writel_relaxed(0, ch->regs + DMAC_CHAIN_START);
		wmb();
		writel(1, ch->regs + DMAC_CTRL);
	} else {
		wmb();
		writel((u32)d->tags_pa | 1u, ch->regs + DMAC_CHAIN_START);
	}
}

static irqreturn_t vita_dmac_irq(int irq, void *data)
{
	struct vita_dmac_chan *ch = data;
	u32 is = readl(ch->regs + DMAC_INTR_STATUS);
	unsigned long flags;

	if (!is)
		return IRQ_NONE;
	writel(is, ch->regs + DMAC_INTR_STATUS);

	spin_lock_irqsave(&ch->vc.lock, flags);
	if (ch->active) {
		u32 stat = readl(ch->regs + DMAC_STAT);

		if (stat & DMAC_STAT_ERR_MASK) {
			dev_err(ch->dmac->dd.dev, "DMAC error stat=%#x intr=%#x\n",
				stat, is);
			writel(0, ch->regs + DMAC_CTRL);
			writel(3, ch->regs + DMAC_INTR_STATUS);
			ch->active->vd.tx_result.result = DMA_TRANS_WRITE_FAILED;
		}
		vchan_cookie_complete(&ch->active->vd);
		vita_dmac_start_next(ch);
	}
	spin_unlock_irqrestore(&ch->vc.lock, flags);
	return IRQ_HANDLED;
}

static struct vita_dmac_desc *vita_dmac_alloc_desc(struct vita_dmac_chan *ch,
						   dma_addr_t dst, dma_addr_t src,
						   size_t len, bool is_fill, u32 fill_val)
{
	unsigned int n = DIV_ROUND_UP(len, DMAC_MAX_SEG);
	struct vita_dmac_desc *d;
	unsigned int i;

	if (!len || n > DMAC_MAX_TAGS)
		return NULL;

	d = kzalloc(sizeof(*d), GFP_NOWAIT);
	if (!d)
		return NULL;
	d->tags = dma_pool_zalloc(ch->dmac->tag_pool, GFP_NOWAIT, &d->tags_pa);
	if (!d->tags) {
		kfree(d);
		return NULL;
	}
	d->nr_tags = n;
	d->is_fill = is_fill;
	d->fill_val = fill_val;

	for (i = 0; i < n; i++) {
		struct vita_dmac_tag *t = &d->tags[i];
		size_t seg = min_t(size_t, len, DMAC_MAX_SEG);
		bool last = (i == n - 1);

		t->src = is_fill ? 0 : (u32)src;
		t->dst = (u32)dst;
		t->len = (u32)seg;
		t->cmd = (is_fill ? DMAC_OP_SET : DMAC_OP_COPY) |
			 (last ? (DMAC_CMD_INTR | DMAC_CMD_FINAL) : 0);
		t->next = last ? 0xffffffffu :
			  ((u32)(d->tags_pa + (i + 1) * sizeof(*t)) | 1u);

		dst += seg;
		if (!is_fill)
			src += seg;
		len -= seg;
	}
	return d;
}

static struct dma_async_tx_descriptor *
vita_dmac_prep_memcpy(struct dma_chan *c, dma_addr_t dst, dma_addr_t src,
		      size_t len, unsigned long flags)
{
	struct vita_dmac_chan *ch = to_vita_chan(c);
	struct vita_dmac_desc *d;

	d = vita_dmac_alloc_desc(ch, dst, src, len, false, 0);
	if (!d)
		return NULL;
	return vchan_tx_prep(&ch->vc, &d->vd, flags);
}

static struct dma_async_tx_descriptor *
vita_dmac_prep_memset(struct dma_chan *c, dma_addr_t dst, int value,
		      size_t len, unsigned long flags)
{
	struct vita_dmac_chan *ch = to_vita_chan(c);
	u32 word = (u8)value * 0x01010101u;
	struct vita_dmac_desc *d;

	d = vita_dmac_alloc_desc(ch, dst, 0, len, true, word);
	if (!d)
		return NULL;
	return vchan_tx_prep(&ch->vc, &d->vd, flags);
}

static void vita_dmac_issue_pending(struct dma_chan *c)
{
	struct vita_dmac_chan *ch = to_vita_chan(c);
	unsigned long flags;

	spin_lock_irqsave(&ch->vc.lock, flags);
	if (vchan_issue_pending(&ch->vc) && !ch->active)
		vita_dmac_start_next(ch);
	spin_unlock_irqrestore(&ch->vc.lock, flags);
}

static int vita_dmac_terminate_all(struct dma_chan *c)
{
	struct vita_dmac_chan *ch = to_vita_chan(c);
	unsigned long flags;
	u32 stat;
	LIST_HEAD(head);

	spin_lock_irqsave(&ch->vc.lock, flags);
	if (ch->active) {
		writel(0, ch->regs + DMAC_CTRL);
		if (readl_poll_timeout_atomic(ch->regs + DMAC_STAT, stat,
					      !(stat & DMAC_STAT_BUSY), 1, 100))
			dev_warn_ratelimited(ch->dmac->dd.dev,
					     "DMAC terminate timed out stat=%#x\n", stat);
		writel(3, ch->regs + DMAC_INTR_STATUS);
		vchan_terminate_vdesc(&ch->active->vd);
		ch->active = NULL;
	}
	vchan_get_all_descriptors(&ch->vc, &head);
	spin_unlock_irqrestore(&ch->vc.lock, flags);
	vchan_dma_desc_free_list(&ch->vc, &head);
	return 0;
}

static void vita_dmac_synchronize(struct dma_chan *c)
{
	struct vita_dmac_chan *ch = to_vita_chan(c);

	vchan_synchronize(&ch->vc);
}

/* Quick hardware self-test via sysfs (tests IRQ-driven DMA_MEMSET & DMA_MEMCPY) */
static void selftest_cb(void *arg)
{
	complete(arg);
}

static ssize_t selftest_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct vita_dmac *dmac = dev_get_drvdata(dev);
	struct dma_chan *c = &dmac->chans[0].vc.chan;
	const size_t sz = 4096;
	dma_addr_t pa_a, pa_b;
	u8 *a, *b;
	struct dma_async_tx_descriptor *tx;
	DECLARE_COMPLETION_ONSTACK(done);
	int ok_fill = 0, ok_copy = 0, bad = -1;
	unsigned long wf = 0, wc = 0;
	size_t i;

	a = dma_alloc_coherent(dev, sz, &pa_a, GFP_KERNEL);
	b = dma_alloc_coherent(dev, sz, &pa_b, GFP_KERNEL);
	if (!a || !b) {
		if (a)
			dma_free_coherent(dev, sz, a, pa_a);
		if (b)
			dma_free_coherent(dev, sz, b, pa_b);
		return sysfs_emit(buf, "ENOMEM\n");
	}

	memset(a, 0x00, sz);
	memset(b, 0x00, sz);
	wmb();

	tx = vita_dmac_prep_memset(c, pa_a, 0x5a, sz, DMA_CTRL_ACK | DMA_PREP_INTERRUPT);
	if (tx) {
		tx->callback = selftest_cb;
		tx->callback_param = &done;
		dmaengine_submit(tx);
		dma_async_issue_pending(c);
		wf = wait_for_completion_timeout(&done, msecs_to_jiffies(1000));
		if (wf)
			ok_fill = (memchr_inv(a, 0x5a, sz) == NULL);
	}

	reinit_completion(&done);
	tx = vita_dmac_prep_memcpy(c, pa_b, pa_a, sz, DMA_CTRL_ACK | DMA_PREP_INTERRUPT);
	if (tx) {
		tx->callback = selftest_cb;
		tx->callback_param = &done;
		dmaengine_submit(tx);
		dma_async_issue_pending(c);
		wc = wait_for_completion_timeout(&done, msecs_to_jiffies(1000));
		if (wc) {
			for (i = 0; i < sz; i++) {
				if (a[i] != b[i]) {
					bad = (int)i;
					break;
				}
			}
			ok_copy = (bad < 0);
		}
	}

	if (!ok_copy)
		dev_warn(dev, "selftest copy fail: wf=%lu wc=%lu pa_a=%pad pa_b=%pad a0=%02x b0=%02x bN=%02x bad=%d\n",
			 wf, wc, &pa_a, &pa_b, a[0], b[0], b[sz - 1], bad);

	dma_free_coherent(dev, sz, a, pa_a);
	dma_free_coherent(dev, sz, b, pa_b);
	return sysfs_emit(buf, "fill=%s copy=%s\n",
			  ok_fill ? "PASS" : "FAIL", ok_copy ? "PASS" : "FAIL");
}
static DEVICE_ATTR_RO(selftest);

static int vita_dmac_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vita_dmac *dmac;
	int i, err;

	dmac = devm_kzalloc(dev, sizeof(*dmac), GFP_KERNEL);
	if (!dmac)
		return -ENOMEM;
	platform_set_drvdata(pdev, dmac);

	dmac->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dmac->base))
		return PTR_ERR(dmac->base);

	err = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (err)
		return err;

	dmac->tag_pool = dmam_pool_create(dev_name(dev), dev,
					  DMAC_MAX_TAGS * sizeof(struct vita_dmac_tag),
					  32, 0);
	if (!dmac->tag_pool)
		return -ENOMEM;

	INIT_LIST_HEAD(&dmac->dd.channels);
	dma_cap_set(DMA_MEMCPY, dmac->dd.cap_mask);
	dma_cap_set(DMA_MEMSET, dmac->dd.cap_mask);
	dmac->dd.dev = dev;
	dmac->dd.device_prep_dma_memcpy = vita_dmac_prep_memcpy;
	dmac->dd.device_prep_dma_memset = vita_dmac_prep_memset;
	dmac->dd.device_issue_pending = vita_dmac_issue_pending;
	dmac->dd.device_tx_status = dma_cookie_status;
	dmac->dd.device_terminate_all = vita_dmac_terminate_all;
	dmac->dd.device_synchronize = vita_dmac_synchronize;
	dmac->dd.copy_align = DMAENGINE_ALIGN_1_BYTE;
	dmac->dd.fill_align = DMAENGINE_ALIGN_4_BYTES;

	for (i = 0; i < VITA_DMAC_CHANS; i++) {
		struct vita_dmac_chan *ch = &dmac->chans[i];

		ch->dmac = dmac;
		ch->regs = dmac->base + i * VITA_DMAC_CH_STRIDE;
		ch->irq = platform_get_irq(pdev, i);
		if (ch->irq < 0)
			return ch->irq;

		writel(3, ch->regs + DMAC_INTR_STATUS);
		ch->vc.desc_free = vita_dmac_desc_free;
		vchan_init(&ch->vc, &dmac->dd);

		err = devm_request_irq(dev, ch->irq, vita_dmac_irq, 0,
				       dev_name(dev), ch);
		if (err)
			return err;
	}

	err = dmaenginem_async_device_register(&dmac->dd);
	if (err)
		return err;

	device_create_file(dev, &dev_attr_selftest);
	dev_info(dev, "PlayStation Vita DMAC (%d channels) ready\n", VITA_DMAC_CHANS);
	return 0;
}

static void vita_dmac_remove(struct platform_device *pdev)
{
	device_remove_file(&pdev->dev, &dev_attr_selftest);
}

static int vita_dmac_suspend(struct device *dev)
{
	struct vita_dmac *dmac = dev_get_drvdata(dev);
	int i, j, ret;

	for (i = 0; i < VITA_DMAC_CHANS; i++) {
		struct vita_dmac_chan *ch = &dmac->chans[i];
		unsigned long flags;
		u32 stat;

		spin_lock_irqsave(&ch->vc.lock, flags);
		ch->suspended = true;
		spin_unlock_irqrestore(&ch->vc.lock, flags);

		ret = readl_poll_timeout(ch->regs + DMAC_STAT, stat,
					 !READ_ONCE(ch->active) && !(stat & DMAC_STAT_BUSY),
					 10, 50000);
		if (ret) {
			dev_err(dev, "channel %d failed to idle on suspend (%d)\n", i, ret);
			for (j = i; j >= 0; j--) {
				struct vita_dmac_chan *r = &dmac->chans[j];

				spin_lock_irqsave(&r->vc.lock, flags);
				r->suspended = false;
				if (!r->active)
					vita_dmac_start_next(r);
				spin_unlock_irqrestore(&r->vc.lock, flags);
			}
			return -EBUSY;
		}
		synchronize_irq(ch->irq);
		vchan_synchronize(&ch->vc);
	}
	return 0;
}

static int vita_dmac_resume(struct device *dev)
{
	struct vita_dmac *dmac = dev_get_drvdata(dev);
	int i;

	for (i = 0; i < VITA_DMAC_CHANS; i++) {
		struct vita_dmac_chan *ch = &dmac->chans[i];
		unsigned long flags;

		writel(3, ch->regs + DMAC_INTR_STATUS);
		spin_lock_irqsave(&ch->vc.lock, flags);
		ch->suspended = false;
		if (!ch->active)
			vita_dmac_start_next(ch);
		spin_unlock_irqrestore(&ch->vc.lock, flags);
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vita_dmac_pm_ops,
				vita_dmac_suspend, vita_dmac_resume);

static const struct of_device_id vita_dmac_of_match[] = {
	{ .compatible = "sony,vita-dmac" },
	{ }
};
MODULE_DEVICE_TABLE(of, vita_dmac_of_match);

static struct platform_driver vita_dmac_driver = {
	.driver = {
		.name = "vita-dmac",
		.of_match_table = vita_dmac_of_match,
		.pm = pm_sleep_ptr(&vita_dmac_pm_ops),
	},
	.probe = vita_dmac_probe,
	.remove = vita_dmac_remove,
};
module_platform_driver(vita_dmac_driver);

MODULE_DESCRIPTION("PlayStation Vita DMAC0-3 dmaengine driver");
MODULE_LICENSE("GPL");
