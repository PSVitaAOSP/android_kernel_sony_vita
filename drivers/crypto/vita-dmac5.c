// SPDX-License-Identifier: GPL-2.0-only
/*
 * PlayStation Vita DMAC5 hardware crypto & TRNG driver (0xE0410000).
 *
 * Silicon-verified on PS Vita DevKit against SceSblSsMgr (3.65):
 *   - BaseClk +0x1F0 = 4 selects 166 MHz (Non-Secure R/W).
 *   - +0x3C returns a fresh 32-bit TRNG word on every read.
 *   - Channel 0 external key registers live at +0x200..+0x23C (64 B, LE words).
 *   - Operations (cmd[6:0]):
 *       0x01/0x02 AES-ECB enc/dec      0x09/0x0A AES-CBC enc/dec
 *       0x11/0x12 AES-OFB enc/dec      0x19/0x1A AES-CFB enc/dec
 *       0x21/0x22 AES-CTR (128-bit LE counter; byte-reverse IV for NIST BE CTR)
 *       0x03/0x0B/0x13 SHA-1/224/256   0x23/0x2B/0x33 HMAC-SHA-1/224/256
 *   - Hash modes (cmd[11:10]): 0x000 DIGEST, 0x400 INIT (64B mult),
 *       0xC00 UPDATE (64B mult), 0x800 RESULT (non-zero final chunk).
 */
#include <crypto/aes.h>
#include <crypto/engine.h>
#include <crypto/internal/hash.h>
#include <crypto/internal/skcipher.h>
#include <crypto/scatterwalk.h>
#include <crypto/sha1.h>
#include <crypto/sha2.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/hw_random.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/scatterlist.h>

#define DMAC5_CTRL		0x1c
#define DMAC5_CHAIN_START	0x20
#define DMAC5_STAT		0x24
#define DMAC5_INTR_STATUS	0x28
#define DMAC5_COH_MASK		0x2c
#define DMAC5_IV_COH_MASK	0x30
#define DMAC5_TRNG_VAL		0x3c
#define DMAC5_SRC_KEYRING	0x10
#define DMAC5_IV_ADDR		0x14
#define DMAC5_EXT_KEY(i)	(0x200 + (i) * 4)

#define DMAC5_STAT_BUSY		BIT(0)
#define DMAC5_STAT_ERR_MASK	0x001f8002u

#define DMAC5_CMD_EXT_KEY	BIT(7)
#define DMAC5_CMD_KEY_128	(1u << 8)
#define DMAC5_CMD_KEY_192	(2u << 8)
#define DMAC5_CMD_KEY_256	(3u << 8)
#define DMAC5_CMD_HASH_DIGEST	(0u << 10)
#define DMAC5_CMD_HASH_INIT	(1u << 10)
#define DMAC5_CMD_HASH_RESULT	(2u << 10)
#define DMAC5_CMD_HASH_UPDATE	(3u << 10)
#define DMAC5_CMD_INTR		BIT(12)
#define DMAC5_CMD_FINAL		BIT(13)

#define DMAC5_OP_AES_ECB_ENC	0x01u
#define DMAC5_OP_AES_ECB_DEC	0x02u
#define DMAC5_OP_AES_CBC_ENC	0x09u
#define DMAC5_OP_AES_CBC_DEC	0x0au
#define DMAC5_OP_AES_OFB_ENC	0x11u
#define DMAC5_OP_AES_OFB_DEC	0x12u
#define DMAC5_OP_AES_CFB_ENC	0x19u
#define DMAC5_OP_AES_CFB_DEC	0x1au
#define DMAC5_OP_AES_CTR_ENC	0x21u
#define DMAC5_OP_AES_CTR_DEC	0x22u

#define DMAC5_OP_SHA1		0x03u
#define DMAC5_OP_SHA224		0x0bu
#define DMAC5_OP_SHA256		0x13u
#define DMAC5_OP_HMAC_SHA1	0x23u
#define DMAC5_OP_HMAC_SHA224	0x2bu
#define DMAC5_OP_HMAC_SHA256	0x33u

#define DMAC5_BASECLK_OFF	0x1f0
#define DMAC5_BASECLK_166MHZ	4u

#define DMAC5_SHA_CTX_SIZE	40u
#define DMAC5_BLOCK_SIZE	64u
#define DMAC5_BOUNCE_SIZE	(64u * 1024u)

struct dmac5_tag {
	u32 src;
	u32 dst;
	u32 len;
	u32 cmd;
	u32 keyring;
	u32 iv;
	u32 blk;
	u32 next;
};

struct dmac5_dma_area {
	u8 src[DMAC5_BOUNCE_SIZE];
	u8 dst[DMAC5_BOUNCE_SIZE];
	u8 iv[64];
	struct dmac5_tag tag;
};

struct vita_dmac5 {
	struct device *dev;
	void __iomem *regs;
	void __iomem *baseclk;
	int irq;
	struct completion done;
	u32 last_intr;
	struct crypto_engine *engine;
	struct hwrng rng;
	struct dmac5_dma_area *dma;
	dma_addr_t dma_pa;
	bool suspended;
};

static struct vita_dmac5 *vita_dmac5_dev;

/* Empty-input digests (DMAC5 rejects len == 0 with zero-byte error 0x100000) */
static const u8 sha1_empty[SHA1_DIGEST_SIZE] = {
	0xda, 0x39, 0xa3, 0xee, 0x5e, 0x6b, 0x4b, 0x0d, 0x32, 0x55,
	0xbf, 0xef, 0x95, 0x60, 0x18, 0x90, 0xaf, 0xd8, 0x07, 0x09,
};
static const u8 sha224_empty[SHA224_DIGEST_SIZE] = {
	0xd1, 0x4a, 0x02, 0x8c, 0x2a, 0x3a, 0x2b, 0xc9, 0x47, 0x61,
	0x02, 0xbb, 0x28, 0x82, 0x34, 0xc4, 0x15, 0xa2, 0xb0, 0x1f,
	0x82, 0x8e, 0xa6, 0x2a, 0xc5, 0xb3, 0xe4, 0x2f,
};
static const u8 sha256_empty[SHA256_DIGEST_SIZE] = {
	0xe3, 0xb0, 0xc4, 0x42, 0x98, 0xfc, 0x1c, 0x14, 0x9a, 0xfb,
	0xf4, 0xc8, 0x99, 0x6f, 0xb9, 0x24, 0x27, 0xae, 0x41, 0xe4,
	0x64, 0x9b, 0x93, 0x4c, 0xa4, 0x95, 0x99, 0x1b, 0x78, 0x52,
	0xb8, 0x55,
};

static void dmac5_set_clock(struct vita_dmac5 *d)
{
	if (d->baseclk) {
		writel(DMAC5_BASECLK_166MHZ, d->baseclk + DMAC5_BASECLK_OFF);
		readl(d->baseclk + DMAC5_BASECLK_OFF);
	}
}

static irqreturn_t dmac5_irq(int irq, void *data)
{
	struct vita_dmac5 *d = data;
	u32 is = readl(d->regs + DMAC5_INTR_STATUS);

	if (!is)
		return IRQ_NONE;
	writel(is, d->regs + DMAC5_INTR_STATUS);
	d->last_intr = is;
	complete(&d->done);
	return IRQ_HANDLED;
}

static void dmac5_load_ext_key(struct vita_dmac5 *d, const u8 *key, unsigned int len)
{
	u32 words[16] = {};
	unsigned int i;

	memcpy(words, key, min_t(unsigned int, len, sizeof(words)));
	for (i = 0; i < 16; i++)
		writel_relaxed(words[i], d->regs + DMAC5_EXT_KEY(i));
}

static int dmac5_exec_tag(struct vita_dmac5 *d, u32 src_pa, u32 dst_pa,
			  u32 len, u32 cmd, u32 iv_pa)
{
	struct dmac5_tag *tag = &d->dma->tag;
	u32 stat;

	tag->src = src_pa;
	tag->dst = dst_pa;
	tag->len = len;
	tag->cmd = cmd | DMAC5_CMD_INTR | DMAC5_CMD_FINAL;
	tag->keyring = 0;
	tag->iv = iv_pa;
	tag->blk = 0;
	tag->next = 0xffffffffu;

	reinit_completion(&d->done);
	d->last_intr = 0;

	writel_relaxed(3, d->regs + DMAC5_INTR_STATUS);
	writel_relaxed(0x07fc0000u, d->regs + DMAC5_COH_MASK);
	writel_relaxed(0x00700070u, d->regs + DMAC5_IV_COH_MASK);
	writel_relaxed(0, d->regs + DMAC5_SRC_KEYRING);
	writel_relaxed(iv_pa, d->regs + DMAC5_IV_ADDR);
	/* Flush tag and coherent buffer writes before ringing chain_start */
	wmb();
	writel((u32)(d->dma_pa + offsetof(struct dmac5_dma_area, tag)) | 1u,
	       d->regs + DMAC5_CHAIN_START);

	if (!wait_for_completion_timeout(&d->done, msecs_to_jiffies(2000))) {
		dev_err(d->dev, "DMAC5 timeout cmd=%#x len=%u stat=%#x\n",
			cmd, len, readl(d->regs + DMAC5_STAT));
		writel(0, d->regs + DMAC5_CTRL);
		readl_poll_timeout_atomic(d->regs + DMAC5_STAT, stat,
					  !(stat & DMAC5_STAT_BUSY), 1, 5000);
		writel(3, d->regs + DMAC5_INTR_STATUS);
		synchronize_irq(d->irq);
		return -ETIMEDOUT;
	}

	stat = readl(d->regs + DMAC5_STAT);
	if ((d->last_intr & 2u) || (stat & DMAC5_STAT_ERR_MASK)) {
		dev_err(d->dev, "DMAC5 error cmd=%#x len=%u stat=%#x intr=%#x\n",
			cmd, len, stat, d->last_intr);
		writel(0, d->regs + DMAC5_CTRL);
		writel(3, d->regs + DMAC5_INTR_STATUS);
		return -EIO;
	}
	return 0;
}

/* ------------------------------------------------------------------- TRNG */

static int dmac5_rng_read(struct hwrng *rng, void *buf, size_t max, bool wait)
{
	struct vita_dmac5 *d = container_of(rng, struct vita_dmac5, rng);
	u8 *p = buf;
	size_t n = 0;

	if (READ_ONCE(d->suspended))
		return 0;

	while (n + 4 <= max) {
		u32 v = readl(d->regs + DMAC5_TRNG_VAL);

		memcpy(p + n, &v, 4);
		n += 4;
	}
	if (n < max) {
		u32 v = readl(d->regs + DMAC5_TRNG_VAL);

		memcpy(p + n, &v, max - n);
		n = max;
	}
	return n;
}

/* --------------------------------------------------------------- skcipher */

struct dmac5_aes_ctx {
	u8 key[AES_MAX_KEY_SIZE];
	unsigned int keylen;
	u32 key_bits_cmd;
};

struct dmac5_aes_reqctx {
	u32 op;
	bool ctr;
	bool has_iv;
	bool stream; /* CTR/OFB/CFB: allows arbitrary non-block-multiple length */
};

static int dmac5_aes_setkey(struct crypto_skcipher *tfm, const u8 *key,
			    unsigned int keylen)
{
	struct dmac5_aes_ctx *ctx = crypto_skcipher_ctx(tfm);

	switch (keylen) {
	case AES_KEYSIZE_128:
		ctx->key_bits_cmd = DMAC5_CMD_KEY_128;
		break;
	case AES_KEYSIZE_192:
		ctx->key_bits_cmd = DMAC5_CMD_KEY_192;
		break;
	case AES_KEYSIZE_256:
		ctx->key_bits_cmd = DMAC5_CMD_KEY_256;
		break;
	default:
		return -EINVAL;
	}
	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;
	return 0;
}

static void rev16(u8 dst[16], const u8 src[16])
{
	int i;

	for (i = 0; i < 16; i++)
		dst[i] = src[15 - i];
}

static int dmac5_aes_do_one(struct crypto_engine *engine, void *areq)
{
	struct skcipher_request *req = container_of(areq, struct skcipher_request, base);
	struct crypto_skcipher *tfm = crypto_skcipher_reqtfm(req);
	struct dmac5_aes_ctx *ctx = crypto_skcipher_ctx(tfm);
	struct dmac5_aes_reqctx *rctx = skcipher_request_ctx(req);
	struct vita_dmac5 *d = vita_dmac5_dev;
	unsigned int rem = req->cryptlen;
	unsigned int off = 0;
	u32 iv_pa = 0;
	u32 cmd;
	int err = 0;

	if (!rem)
		goto out;
	if (!rctx->stream && (rem % AES_BLOCK_SIZE)) {
		err = -EINVAL;
		goto out;
	}

	dmac5_load_ext_key(d, ctx->key, ctx->keylen);
	cmd = rctx->op | DMAC5_CMD_EXT_KEY | ctx->key_bits_cmd;

	if (rctx->has_iv) {
		iv_pa = (u32)(d->dma_pa + offsetof(struct dmac5_dma_area, iv));
		if (rctx->ctr)
			rev16(d->dma->iv, req->iv);
		else
			memcpy(d->dma->iv, req->iv, AES_BLOCK_SIZE);
	}

	while (rem) {
		unsigned int chunk = min_t(unsigned int, rem, DMAC5_BOUNCE_SIZE);
		unsigned int hw_len = round_up(chunk, AES_BLOCK_SIZE);

		scatterwalk_map_and_copy(d->dma->src, req->src, off, chunk, 0);
		if (hw_len > chunk)
			memset(d->dma->src + chunk, 0, hw_len - chunk);

		err = dmac5_exec_tag(d,
				     (u32)(d->dma_pa + offsetof(struct dmac5_dma_area, src)),
				     (u32)(d->dma_pa + offsetof(struct dmac5_dma_area, dst)),
				     hw_len, cmd, iv_pa);
		if (err)
			break;

		scatterwalk_map_and_copy(d->dma->dst, req->dst, off, chunk, 1);
		off += chunk;
		rem -= chunk;
	}

	if (!err && rctx->has_iv) {
		if (rctx->ctr)
			rev16(req->iv, d->dma->iv);
		else
			memcpy(req->iv, d->dma->iv, AES_BLOCK_SIZE);
	}
out:
	crypto_finalize_skcipher_request(engine, req, err);
	return 0;
}

static int dmac5_aes_queue(struct skcipher_request *req, u32 op,
			   bool has_iv, bool ctr, bool stream)
{
	struct dmac5_aes_reqctx *rctx = skcipher_request_ctx(req);

	if (!req->cryptlen)
		return 0;
	if (!stream && (req->cryptlen % AES_BLOCK_SIZE))
		return -EINVAL;

	rctx->op = op;
	rctx->has_iv = has_iv;
	rctx->ctr = ctr;
	rctx->stream = stream;
	return crypto_transfer_skcipher_request_to_engine(vita_dmac5_dev->engine, req);
}

static int dmac5_ecb_enc(struct skcipher_request *r)
{
	return dmac5_aes_queue(r, DMAC5_OP_AES_ECB_ENC, false, false, false);
}
static int dmac5_ecb_dec(struct skcipher_request *r)
{
	return dmac5_aes_queue(r, DMAC5_OP_AES_ECB_DEC, false, false, false);
}
static int dmac5_cbc_enc(struct skcipher_request *r)
{
	return dmac5_aes_queue(r, DMAC5_OP_AES_CBC_ENC, true, false, false);
}
static int dmac5_cbc_dec(struct skcipher_request *r)
{
	return dmac5_aes_queue(r, DMAC5_OP_AES_CBC_DEC, true, false, false);
}
static int dmac5_ctr_crypt(struct skcipher_request *r)
{
	return dmac5_aes_queue(r, DMAC5_OP_AES_CTR_ENC, true, true, true);
}
static int dmac5_ofb_crypt(struct skcipher_request *r)
{
	return dmac5_aes_queue(r, DMAC5_OP_AES_OFB_ENC, true, false, true);
}
static int dmac5_cfb_enc(struct skcipher_request *r)
{
	return dmac5_aes_queue(r, DMAC5_OP_AES_CFB_ENC, true, false, true);
}
static int dmac5_cfb_dec(struct skcipher_request *r)
{
	return dmac5_aes_queue(r, DMAC5_OP_AES_CFB_DEC, true, false, true);
}

static int dmac5_aes_init_tfm(struct crypto_skcipher *tfm)
{
	crypto_skcipher_set_reqsize(tfm, sizeof(struct dmac5_aes_reqctx));
	return 0;
}

static struct skcipher_engine_alg dmac5_skciphers[] = {
	{
		.base = {
			.base.cra_name		= "ecb(aes)",
			.base.cra_driver_name	= "vita-dmac5-ecb-aes",
			.base.cra_priority	= 300,
			.base.cra_flags		= CRYPTO_ALG_ASYNC | CRYPTO_ALG_KERN_DRIVER_ONLY,
			.base.cra_blocksize	= AES_BLOCK_SIZE,
			.base.cra_ctxsize	= sizeof(struct dmac5_aes_ctx),
			.base.cra_module	= THIS_MODULE,
			.min_keysize		= AES_MIN_KEY_SIZE,
			.max_keysize		= AES_MAX_KEY_SIZE,
			.setkey			= dmac5_aes_setkey,
			.encrypt		= dmac5_ecb_enc,
			.decrypt		= dmac5_ecb_dec,
			.init			= dmac5_aes_init_tfm,
		},
		.op.do_one_request = dmac5_aes_do_one,
	},
	{
		.base = {
			.base.cra_name		= "cbc(aes)",
			.base.cra_driver_name	= "vita-dmac5-cbc-aes",
			.base.cra_priority	= 300,
			.base.cra_flags		= CRYPTO_ALG_ASYNC | CRYPTO_ALG_KERN_DRIVER_ONLY,
			.base.cra_blocksize	= AES_BLOCK_SIZE,
			.base.cra_ctxsize	= sizeof(struct dmac5_aes_ctx),
			.base.cra_module	= THIS_MODULE,
			.min_keysize		= AES_MIN_KEY_SIZE,
			.max_keysize		= AES_MAX_KEY_SIZE,
			.ivsize			= AES_BLOCK_SIZE,
			.setkey			= dmac5_aes_setkey,
			.encrypt		= dmac5_cbc_enc,
			.decrypt		= dmac5_cbc_dec,
			.init			= dmac5_aes_init_tfm,
		},
		.op.do_one_request = dmac5_aes_do_one,
	},
	{
		.base = {
			.base.cra_name		= "ctr(aes)",
			.base.cra_driver_name	= "vita-dmac5-ctr-aes",
			.base.cra_priority	= 300,
			.base.cra_flags		= CRYPTO_ALG_ASYNC | CRYPTO_ALG_KERN_DRIVER_ONLY,
			.base.cra_blocksize	= 1,
			.base.cra_ctxsize	= sizeof(struct dmac5_aes_ctx),
			.base.cra_module	= THIS_MODULE,
			.min_keysize		= AES_MIN_KEY_SIZE,
			.max_keysize		= AES_MAX_KEY_SIZE,
			.ivsize			= AES_BLOCK_SIZE,
			.chunksize		= AES_BLOCK_SIZE,
			.setkey			= dmac5_aes_setkey,
			.encrypt		= dmac5_ctr_crypt,
			.decrypt		= dmac5_ctr_crypt,
			.init			= dmac5_aes_init_tfm,
		},
		.op.do_one_request = dmac5_aes_do_one,
	},
	{
		.base = {
			.base.cra_name		= "ofb(aes)",
			.base.cra_driver_name	= "vita-dmac5-ofb-aes",
			.base.cra_priority	= 300,
			.base.cra_flags		= CRYPTO_ALG_ASYNC | CRYPTO_ALG_KERN_DRIVER_ONLY,
			.base.cra_blocksize	= 1,
			.base.cra_ctxsize	= sizeof(struct dmac5_aes_ctx),
			.base.cra_module	= THIS_MODULE,
			.min_keysize		= AES_MIN_KEY_SIZE,
			.max_keysize		= AES_MAX_KEY_SIZE,
			.ivsize			= AES_BLOCK_SIZE,
			.chunksize		= AES_BLOCK_SIZE,
			.setkey			= dmac5_aes_setkey,
			.encrypt		= dmac5_ofb_crypt,
			.decrypt		= dmac5_ofb_crypt,
			.init			= dmac5_aes_init_tfm,
		},
		.op.do_one_request = dmac5_aes_do_one,
	},
	{
		.base = {
			.base.cra_name		= "cfb(aes)",
			.base.cra_driver_name	= "vita-dmac5-cfb-aes",
			.base.cra_priority	= 300,
			.base.cra_flags		= CRYPTO_ALG_ASYNC | CRYPTO_ALG_KERN_DRIVER_ONLY,
			.base.cra_blocksize	= 1,
			.base.cra_ctxsize	= sizeof(struct dmac5_aes_ctx),
			.base.cra_module	= THIS_MODULE,
			.min_keysize		= AES_MIN_KEY_SIZE,
			.max_keysize		= AES_MAX_KEY_SIZE,
			.ivsize			= AES_BLOCK_SIZE,
			.chunksize		= AES_BLOCK_SIZE,
			.setkey			= dmac5_aes_setkey,
			.encrypt		= dmac5_cfb_enc,
			.decrypt		= dmac5_cfb_dec,
			.init			= dmac5_aes_init_tfm,
		},
		.op.do_one_request = dmac5_aes_do_one,
	},
};

/* -------------------------------------------------------- ahash (SHA/HMAC) */

struct dmac5_hash_ctx {
	u32 sha_op;
	u32 hmac_op;
	unsigned int digestsize;
	bool is_hmac;
	u8 key[DMAC5_BLOCK_SIZE];
	u8 ipad[DMAC5_BLOCK_SIZE];
	u8 opad[DMAC5_BLOCK_SIZE];
	bool key_set;
};

struct dmac5_hash_state {
	u8 hw_ctx[DMAC5_SHA_CTX_SIZE];
	u8 buf[DMAC5_BLOCK_SIZE];
	u32 buf_len;
	u8 started;
	u8 is_hmac;
};

struct dmac5_hash_reqctx {
	struct dmac5_hash_state st;
	bool do_update;
	bool do_final;
	bool fast_digest;
};

static const u8 *dmac5_empty_digest(u32 sha_op)
{
	switch (sha_op) {
	case DMAC5_OP_SHA1:
		return sha1_empty;
	case DMAC5_OP_SHA224:
		return sha224_empty;
	default:
		return sha256_empty;
	}
}

/* Flush a 64-byte-multiple buffer in d->dma->src through SHA INIT/UPDATE. */
static int dmac5_sha_feed_blocks(struct vita_dmac5 *d, struct dmac5_hash_state *st,
				 u32 sha_op, unsigned int len)
{
	u32 iv_pa = (u32)(d->dma_pa + offsetof(struct dmac5_dma_area, iv));
	u32 cmd = sha_op | (st->started ? DMAC5_CMD_HASH_UPDATE : DMAC5_CMD_HASH_INIT);
	int err;

	if (st->started)
		memcpy(d->dma->iv, st->hw_ctx, DMAC5_SHA_CTX_SIZE);
	else
		memset(d->dma->iv, 0, DMAC5_SHA_CTX_SIZE);

	err = dmac5_exec_tag(d,
			     (u32)(d->dma_pa + offsetof(struct dmac5_dma_area, src)),
			     0, len, cmd, iv_pa);
	if (!err) {
		memcpy(st->hw_ctx, d->dma->iv, DMAC5_SHA_CTX_SIZE);
		st->started = 1;
	}
	return err;
}

static int dmac5_hash_do_one(struct crypto_engine *engine, void *areq)
{
	struct ahash_request *req = container_of(areq, struct ahash_request, base);
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct dmac5_hash_ctx *ctx = crypto_ahash_ctx(tfm);
	struct dmac5_hash_reqctx *rctx = ahash_request_ctx(req);
	struct dmac5_hash_state *st = &rctx->st;
	struct vita_dmac5 *d = vita_dmac5_dev;
	u32 src_pa = (u32)(d->dma_pa + offsetof(struct dmac5_dma_area, src));
	u32 dst_pa = (u32)(d->dma_pa + offsetof(struct dmac5_dma_area, dst));
	u32 iv_pa = (u32)(d->dma_pa + offsetof(struct dmac5_dma_area, iv));
	int err = 0;

	/* Fast path: one-shot digest fitting in bounce buffer */
	if (rctx->fast_digest && req->nbytes > 0 && req->nbytes <= DMAC5_BOUNCE_SIZE) {
		u32 cmd;

		scatterwalk_map_and_copy(d->dma->src, req->src, 0, req->nbytes, 0);
		memset(d->dma->iv, 0, DMAC5_SHA_CTX_SIZE);
		if (ctx->is_hmac) {
			dmac5_load_ext_key(d, ctx->key, DMAC5_BLOCK_SIZE);
			cmd = ctx->hmac_op | DMAC5_CMD_EXT_KEY | DMAC5_CMD_KEY_256 |
			      DMAC5_CMD_HASH_DIGEST;
		} else {
			cmd = ctx->sha_op | DMAC5_CMD_HASH_DIGEST;
		}
		err = dmac5_exec_tag(d, src_pa, dst_pa, req->nbytes, cmd, iv_pa);
		if (!err)
			memcpy(req->result, d->dma->dst, ctx->digestsize);
		goto done;
	}

	/* Stream update: always keep 1..64 bytes buffered if more or final may follow */
	if (rctx->do_update && req->nbytes > 0) {
		unsigned int rem = req->nbytes;
		unsigned int off = 0;

		while (rem > 0) {
			unsigned int space = DMAC5_BOUNCE_SIZE - st->buf_len;
			unsigned int take = min(rem, space);
			unsigned int total = st->buf_len + take;

			if (st->buf_len)
				memcpy(d->dma->src, st->buf, st->buf_len);
			scatterwalk_map_and_copy(d->dma->src + st->buf_len, req->src,
						 off, take, 0);
			off += take;
			rem -= take;

			if (total > DMAC5_BLOCK_SIZE) {
				/* Keep 1..64 bytes in st->buf so final RESULT always has len > 0 */
				unsigned int keep = ((total - 1) % DMAC5_BLOCK_SIZE) + 1;
				unsigned int flush = total - keep;

				err = dmac5_sha_feed_blocks(d, st, ctx->sha_op, flush);
				if (err)
					goto done;
				memcpy(st->buf, d->dma->src + flush, keep);
				st->buf_len = keep;
			} else {
				memcpy(st->buf, d->dma->src, total);
				st->buf_len = total;
			}
		}
	}

	if (rctx->do_final) {
		u8 inner[SHA256_DIGEST_SIZE];
		u8 *out_dst = ctx->is_hmac ? inner : req->result;

		if (!st->started && st->buf_len == 0) {
			memcpy(out_dst, dmac5_empty_digest(ctx->sha_op), ctx->digestsize);
		} else if (!st->started) {
			memcpy(d->dma->src, st->buf, st->buf_len);
			memset(d->dma->iv, 0, DMAC5_SHA_CTX_SIZE);
			err = dmac5_exec_tag(d, src_pa, dst_pa, st->buf_len,
					     ctx->sha_op | DMAC5_CMD_HASH_DIGEST, iv_pa);
			if (err)
				goto done;
			memcpy(out_dst, d->dma->dst, ctx->digestsize);
		} else {
			/* st->buf_len is guaranteed 1..64 */
			memcpy(d->dma->src, st->buf, st->buf_len);
			memcpy(d->dma->iv, st->hw_ctx, DMAC5_SHA_CTX_SIZE);
			err = dmac5_exec_tag(d, src_pa, dst_pa, st->buf_len,
					     ctx->sha_op | DMAC5_CMD_HASH_RESULT, iv_pa);
			if (err)
				goto done;
			memcpy(out_dst, d->dma->dst, ctx->digestsize);
		}

		if (ctx->is_hmac) {
			/* Outer hash: H(opad || inner) */
			memcpy(d->dma->src, ctx->opad, DMAC5_BLOCK_SIZE);
			memcpy(d->dma->src + DMAC5_BLOCK_SIZE, inner, ctx->digestsize);
			memset(d->dma->iv, 0, DMAC5_SHA_CTX_SIZE);
			err = dmac5_exec_tag(d, src_pa, dst_pa,
					     DMAC5_BLOCK_SIZE + ctx->digestsize,
					     ctx->sha_op | DMAC5_CMD_HASH_DIGEST, iv_pa);
			if (!err)
				memcpy(req->result, d->dma->dst, ctx->digestsize);
		}
	}

done:
	crypto_finalize_hash_request(engine, req, err);
	return 0;
}

static int dmac5_hash_init(struct ahash_request *req)
{
	struct crypto_ahash *tfm = crypto_ahash_reqtfm(req);
	struct dmac5_hash_ctx *ctx = crypto_ahash_ctx(tfm);
	struct dmac5_hash_reqctx *rctx = ahash_request_ctx(req);

	memset(rctx, 0, sizeof(*rctx));
	rctx->st.is_hmac = ctx->is_hmac;
	if (ctx->is_hmac) {
		memcpy(rctx->st.buf, ctx->ipad, DMAC5_BLOCK_SIZE);
		rctx->st.buf_len = DMAC5_BLOCK_SIZE;
	}
	return 0;
}

static int dmac5_hash_update(struct ahash_request *req)
{
	struct dmac5_hash_reqctx *rctx = ahash_request_ctx(req);

	if (!req->nbytes)
		return 0;
	rctx->do_update = true;
	rctx->do_final = false;
	rctx->fast_digest = false;
	return crypto_transfer_hash_request_to_engine(vita_dmac5_dev->engine, req);
}

static int dmac5_hash_final(struct ahash_request *req)
{
	struct dmac5_hash_reqctx *rctx = ahash_request_ctx(req);

	rctx->do_update = false;
	rctx->do_final = true;
	rctx->fast_digest = false;
	return crypto_transfer_hash_request_to_engine(vita_dmac5_dev->engine, req);
}

static int dmac5_hash_finup(struct ahash_request *req)
{
	struct dmac5_hash_reqctx *rctx = ahash_request_ctx(req);

	rctx->do_update = true;
	rctx->do_final = true;
	rctx->fast_digest = false;
	return crypto_transfer_hash_request_to_engine(vita_dmac5_dev->engine, req);
}

static int dmac5_hash_digest(struct ahash_request *req)
{
	struct dmac5_hash_reqctx *rctx = ahash_request_ctx(req);

	dmac5_hash_init(req);
	rctx->do_update = true;
	rctx->do_final = true;
	rctx->fast_digest = (req->nbytes > 0 && req->nbytes <= DMAC5_BOUNCE_SIZE);
	return crypto_transfer_hash_request_to_engine(vita_dmac5_dev->engine, req);
}

static int dmac5_hash_export(struct ahash_request *req, void *out)
{
	struct dmac5_hash_reqctx *rctx = ahash_request_ctx(req);

	memcpy(out, &rctx->st, sizeof(rctx->st));
	return 0;
}

static int dmac5_hash_import(struct ahash_request *req, const void *in)
{
	struct dmac5_hash_reqctx *rctx = ahash_request_ctx(req);

	memset(rctx, 0, sizeof(*rctx));
	memcpy(&rctx->st, in, sizeof(rctx->st));
	if (rctx->st.buf_len > DMAC5_BLOCK_SIZE) {
		memset(rctx, 0, sizeof(*rctx));
		return -EINVAL;
	}
	return 0;
}

static int dmac5_hmac_setkey(struct crypto_ahash *tfm, const u8 *key,
			     unsigned int keylen)
{
	struct dmac5_hash_ctx *ctx = crypto_ahash_ctx(tfm);
	unsigned int i;

	memset(ctx->key, 0, DMAC5_BLOCK_SIZE);
	if (keylen > DMAC5_BLOCK_SIZE) {
		const char *alg = (ctx->sha_op == DMAC5_OP_SHA1) ? "sha1" :
				  (ctx->sha_op == DMAC5_OP_SHA224) ? "sha224" : "sha256";
		struct crypto_shash *shash = crypto_alloc_shash(alg, 0, 0);
		int err;

		if (IS_ERR(shash))
			return PTR_ERR(shash);
		err = crypto_shash_tfm_digest(shash, key, keylen, ctx->key);
		crypto_free_shash(shash);
		if (err)
			return err;
	} else {
		memcpy(ctx->key, key, keylen);
	}

	for (i = 0; i < DMAC5_BLOCK_SIZE; i++) {
		ctx->ipad[i] = ctx->key[i] ^ 0x36;
		ctx->opad[i] = ctx->key[i] ^ 0x5c;
	}
	ctx->key_set = true;
	return 0;
}

static int dmac5_hash_init_tfm(struct crypto_ahash *tfm, u32 sha_op,
			       u32 hmac_op, unsigned int dsize, bool is_hmac)
{
	struct dmac5_hash_ctx *ctx = crypto_ahash_ctx(tfm);

	ctx->sha_op = sha_op;
	ctx->hmac_op = hmac_op;
	ctx->digestsize = dsize;
	ctx->is_hmac = is_hmac;
	crypto_ahash_set_reqsize(tfm, sizeof(struct dmac5_hash_reqctx));
	return 0;
}

static int dmac5_sha1_init_tfm(struct crypto_ahash *t)
{
	return dmac5_hash_init_tfm(t, DMAC5_OP_SHA1, 0, SHA1_DIGEST_SIZE, false);
}
static int dmac5_sha224_init_tfm(struct crypto_ahash *t)
{
	return dmac5_hash_init_tfm(t, DMAC5_OP_SHA224, 0, SHA224_DIGEST_SIZE, false);
}
static int dmac5_sha256_init_tfm(struct crypto_ahash *t)
{
	return dmac5_hash_init_tfm(t, DMAC5_OP_SHA256, 0, SHA256_DIGEST_SIZE, false);
}
static int dmac5_hmac_sha1_init_tfm(struct crypto_ahash *t)
{
	return dmac5_hash_init_tfm(t, DMAC5_OP_SHA1, DMAC5_OP_HMAC_SHA1,
				   SHA1_DIGEST_SIZE, true);
}
static int dmac5_hmac_sha224_init_tfm(struct crypto_ahash *t)
{
	return dmac5_hash_init_tfm(t, DMAC5_OP_SHA224, DMAC5_OP_HMAC_SHA224,
				   SHA224_DIGEST_SIZE, true);
}
static int dmac5_hmac_sha256_init_tfm(struct crypto_ahash *t)
{
	return dmac5_hash_init_tfm(t, DMAC5_OP_SHA256, DMAC5_OP_HMAC_SHA256,
				   SHA256_DIGEST_SIZE, true);
}

#define VITA_AHASH_ALG(_name, _drv, _dsize, _init_tfm, _setkey) \
	{ \
		.base = { \
			.init = dmac5_hash_init, \
			.update = dmac5_hash_update, \
			.final = dmac5_hash_final, \
			.finup = dmac5_hash_finup, \
			.digest = dmac5_hash_digest, \
			.export = dmac5_hash_export, \
			.import = dmac5_hash_import, \
			.setkey = _setkey, \
			.init_tfm = _init_tfm, \
			.halg = { \
				.digestsize = _dsize, \
				.statesize = sizeof(struct dmac5_hash_state), \
				.base = { \
					.cra_name = _name, \
					.cra_driver_name = _drv, \
					.cra_priority = 300, \
					.cra_flags = CRYPTO_ALG_ASYNC | CRYPTO_ALG_KERN_DRIVER_ONLY, \
					.cra_blocksize = DMAC5_BLOCK_SIZE, \
					.cra_ctxsize = sizeof(struct dmac5_hash_ctx), \
					.cra_module = THIS_MODULE, \
				}, \
			}, \
		}, \
		.op.do_one_request = dmac5_hash_do_one, \
	}

static struct ahash_engine_alg dmac5_ahashes[] = {
	VITA_AHASH_ALG("sha1", "vita-dmac5-sha1", SHA1_DIGEST_SIZE,
		       dmac5_sha1_init_tfm, NULL),
	VITA_AHASH_ALG("sha224", "vita-dmac5-sha224", SHA224_DIGEST_SIZE,
		       dmac5_sha224_init_tfm, NULL),
	VITA_AHASH_ALG("sha256", "vita-dmac5-sha256", SHA256_DIGEST_SIZE,
		       dmac5_sha256_init_tfm, NULL),
	VITA_AHASH_ALG("hmac(sha1)", "vita-dmac5-hmac-sha1", SHA1_DIGEST_SIZE,
		       dmac5_hmac_sha1_init_tfm, dmac5_hmac_setkey),
	VITA_AHASH_ALG("hmac(sha224)", "vita-dmac5-hmac-sha224", SHA224_DIGEST_SIZE,
		       dmac5_hmac_sha224_init_tfm, dmac5_hmac_setkey),
	VITA_AHASH_ALG("hmac(sha256)", "vita-dmac5-hmac-sha256", SHA256_DIGEST_SIZE,
		       dmac5_hmac_sha256_init_tfm, dmac5_hmac_setkey),
};

/* --------------------------------------------------------------- platform */

static int vita_dmac5_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct vita_dmac5 *d;
	int err;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = dev;
	init_completion(&d->done);
	platform_set_drvdata(pdev, d);

	d->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(d->regs))
		return PTR_ERR(d->regs);

	/* Shared BaseClk block (0xE3103000): ioremap without claiming exclusive resource */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res) {
		d->baseclk = devm_ioremap(dev, res->start, resource_size(res));
		if (!d->baseclk)
			return -ENOMEM;
	}

	d->irq = platform_get_irq(pdev, 0);
	if (d->irq < 0)
		return d->irq;

	err = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (err)
		return err;

	d->dma = dmam_alloc_coherent(dev, sizeof(*d->dma), &d->dma_pa, GFP_KERNEL);
	if (!d->dma)
		return -ENOMEM;

	dmac5_set_clock(d);
	writel(3, d->regs + DMAC5_INTR_STATUS);

	err = devm_request_irq(dev, d->irq, dmac5_irq, 0, dev_name(dev), d);
	if (err)
		return err;

	d->rng.name = "vita-dmac5-trng";
	d->rng.read = dmac5_rng_read;
	d->rng.quality = 1000;
	err = devm_hwrng_register(dev, &d->rng);
	if (err)
		dev_warn(dev, "hwrng registration failed: %d\n", err);

	d->engine = crypto_engine_alloc_init(dev, true);
	if (!d->engine)
		return -ENOMEM;
	err = crypto_engine_start(d->engine);
	if (err) {
		crypto_engine_exit(d->engine);
		return err;
	}

	vita_dmac5_dev = d;

	err = crypto_engine_register_skciphers(dmac5_skciphers,
					       ARRAY_SIZE(dmac5_skciphers));
	if (err) {
		dev_err(dev, "skcipher registration failed: %d\n", err);
		goto err_engine;
	}

	err = crypto_engine_register_ahashes(dmac5_ahashes,
					     ARRAY_SIZE(dmac5_ahashes));
	if (err) {
		dev_err(dev, "ahash registration failed: %d\n", err);
		goto err_sk;
	}

	dev_info(dev, "PlayStation Vita DMAC5 crypto & TRNG ready (166 MHz)\n");
	return 0;

err_sk:
	crypto_engine_unregister_skciphers(dmac5_skciphers,
					   ARRAY_SIZE(dmac5_skciphers));
err_engine:
	vita_dmac5_dev = NULL;
	crypto_engine_exit(d->engine);
	return err;
}

static void vita_dmac5_remove(struct platform_device *pdev)
{
	struct vita_dmac5 *d = platform_get_drvdata(pdev);

	crypto_engine_unregister_ahashes(dmac5_ahashes, ARRAY_SIZE(dmac5_ahashes));
	crypto_engine_unregister_skciphers(dmac5_skciphers, ARRAY_SIZE(dmac5_skciphers));
	crypto_engine_exit(d->engine);
	vita_dmac5_dev = NULL;
}

static int vita_dmac5_suspend(struct device *dev)
{
	struct vita_dmac5 *d = dev_get_drvdata(dev);
	int ret;

	ret = crypto_engine_stop(d->engine);
	if (!ret)
		WRITE_ONCE(d->suspended, true);
	return ret;
}

static int vita_dmac5_resume(struct device *dev)
{
	struct vita_dmac5 *d = dev_get_drvdata(dev);

	dmac5_set_clock(d);
	writel(3, d->regs + DMAC5_INTR_STATUS);
	WRITE_ONCE(d->suspended, false);
	return crypto_engine_start(d->engine);
}

static DEFINE_SIMPLE_DEV_PM_OPS(vita_dmac5_pm_ops, vita_dmac5_suspend, vita_dmac5_resume);

static const struct of_device_id vita_dmac5_of_match[] = {
	{ .compatible = "sony,vita-dmac5" },
	{ }
};
MODULE_DEVICE_TABLE(of, vita_dmac5_of_match);

static struct platform_driver vita_dmac5_driver = {
	.driver = {
		.name = "vita-dmac5",
		.of_match_table = vita_dmac5_of_match,
		.pm = pm_sleep_ptr(&vita_dmac5_pm_ops),
	},
	.probe = vita_dmac5_probe,
	.remove = vita_dmac5_remove,
};
module_platform_driver(vita_dmac5_driver);

MODULE_DESCRIPTION("PlayStation Vita DMAC5 hardware crypto & TRNG");
MODULE_LICENSE("GPL");
