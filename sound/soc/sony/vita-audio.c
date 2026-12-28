// SPDX-License-Identifier: GPL-2.0
/*
 * PlayStation Vita audio: I2S7 to the codec and I2S1 from it, and the SPDIF unit to the
 * DevKit's HDMI bridge, each moved by DMAC4 [the Vita hardware notes].
 *
 * - The Vita OS's suspend leaves the I2S units held in reset and gated off,
 *   and a unit touched in that state stops the core with an external abort.
 *   DMAC4's reset and gate are secure registers; DMAC4 itself runs.
 * - I2S7 feeds the codec, I2S1 takes its ADC's samples, and both slave to I2S3,
 *   which drives the bus clocks (the WM8962 is a consumer). They come up as
 *   SceAudio brings them up: Pervasive reset set, gate off and on, reset
 *   released, format 0x2810 (16-bit stereo), 0 to +0xF8, 0x100 to +0x04; a
 *   slave's set-up after I2S3's. BaseClk +0x70 = 0x10000, +0x210 = 1 and
 *   Pervasive Misc +0x190 = 1 go first.
 * - Samples pass the FIFOs only by DMAC4. Each direction runs a ring of tags,
 *   one per period, each raising the completion interrupt, between memory and
 *   the FIFO port (a 16-byte modulo window), paced by the unit's request in
 *   bursts of 0x80 bytes (a burst of 0x10 or 0x100 stalls it): I2S7 is
 *   destination request 0x14 (command bits 23:19, burst in tag +0x18 bits
 *   31:16), I2S1 source request 0x0E (bits 18:14, burst in bits 15:0), as
 *   SceAudio's own tags. +0x4C names the tag running and +0x48 the bytes it
 *   has left.
 * - SPDIF takes the same 16-bit stereo frames at its data port, destination
 *   request 0x1B in bursts of 0x100 (SceAudio's output mode 1, HDMI). It comes
 *   up as SceAudio sets it up at boot: Pervasive gate on, reset released, then
 *   its register script. The ADV7533 takes it as S/PDIF (the boot loader sets
 *   the bridge's audio up with its video).
 */

#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/input.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../codecs/wm8962.h"

#define DMAC_CH(n)		((n) * 0x80)
#define DMAC_SRC		0x00
#define DMAC_DST		0x04
#define DMAC_LEN		0x08
#define DMAC_CMD		0x0c
#define DMAC_CTRL		0x1c
#define DMAC_CHAIN		0x20
#define DMAC_STATUS		0x24
#define DMAC_INTSTAT		0x28
#define DMAC_LEFT		0x48
#define DMAC_TAG		0x4c
#define DMAC_GATE_SUM(g)	(0x900 + (g) * 8)
#define DMAC_GATE_MASK(g)	(0x904 + (g) * 8)
#define DMAC_CHANNELS		16

#define DMAC_STATUS_BUSY	BIT(0)
#define DMAC_INT_DONE		BIT(0)
#define DMAC_INT_ERROR		BIT(1)
#define DMAC_CMD_IRQ		BIT(12)
#define DMAC_CMD_DST_REQ(r)	((u32)(r) << 19)
#define DMAC_CMD_SRC_REQ(r)	((u32)(r) << 14)
#define DMAC_LEN_MASK		GENMASK(23, 0)
#define DMAC_LEN_SRC_MOD_16	(5u << 24)
#define DMAC_LEN_DST_MOD_16	(5u << 28)
#define DMAC_BLOCK_DST(b)	((u32)(b) << 16)
#define DMAC_BLOCK_SRC(b)	((u32)(b))
#define DMAC_TAG_LINK		BIT(0)

#define DMAC_REQ_I2S7		0x14
#define DMAC_REQ_I2S1		0x0e
#define DMAC_REQ_SPDIF		0x1b
#define I2S_BURST		0x80
#define SPDIF_BURST		0x100

/* SceAudio's channel into I2S7 and its capture-side one */
#define PLAYBACK_CH		5
#define CAPTURE_CH		8
#define SPDIF_CH		7
#define PCM_PERIODS_MAX		32
#define PCM_BUFFER_MAX		(64 * 1024)

#define I2S_MODE		0x04
#define I2S_FORMAT		0x10
#define I2S_STATUS		0x14
#define I2S_SLAVE_A		0x18
#define I2S_SLAVE_C		0x20
#define I2S_SLAVE_B		0x24
#define I2S_F8			0xf8
#define I2S_FIFO		0x100

#define PERV_I2S(n)		(0xc0 + (n) * 4)
#define PERV_SPDIF		0xf0
#define SPDIF_CTRL		0x3200
#define BASECLK_AUDIO_MCLK	0x70
#define BASECLK_AUDIO_210	0x210
#define MISC_AUDIO_190		0x190

struct vita_dma_tag {
	u32 src;
	u32 dst;
	u32 len;
	u32 cmd;
	u32 key;
	u32 iv;
	u32 block;
	u32 next;
};

/* The DAIs, by id */
enum { VITA_DAI_I2S, VITA_DAI_SPDIF };

/* The streams: I2S's playback and capture (by SNDRV_PCM_STREAM_*), then SPDIF's playback */
enum { VITA_I2S_OUT, VITA_I2S_IN, VITA_SPDIF_OUT, VITA_STREAMS };

/* One stream: its DMAC4 channel, the FIFO port its request paces, and its ring of tags */
struct vita_pcm_dir {
	unsigned int ch;
	phys_addr_t fifo;
	unsigned int req, burst;
	struct vita_dma_tag *tags;
	dma_addr_t tags_dma;
	/* The running stream, set and cleared by the trigger */
	struct snd_pcm_substream *substream;
	unsigned int periods, period_bytes;
};

struct vita_audio {
	struct device *dev;
	void __iomem *dmac, *i2s1, *i2s3, *i2s7, *spdif;
	void __iomem *misc, *reset, *gate, *baseclk;
	struct vita_pcm_dir dir[VITA_STREAMS];
	/*
	 * The jack's microphone, found as SceHpremote finds it: a plug reported by the Syscon
	 * buttons' SW_HEADPHONE_INSERT, then the codec's microphone detection
	 */
	struct snd_soc_component *codec;
	struct snd_soc_jack mic_jack;
	struct input_handler jack_handler;
	struct work_struct jack_work;
	bool plugged;
	spinlock_t lock;
	int irq;
};

static void __iomem *vita_dir_ch(struct vita_audio *va, struct vita_pcm_dir *d)
{
	return va->dmac + DMAC_CH(d->ch);
}

static irqreturn_t vita_audio_irq(int irq, void *data)
{
	struct vita_audio *va = data;
	u32 sum = readl(va->dmac + DMAC_GATE_SUM(0));
	irqreturn_t ret = IRQ_NONE;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(va->dir); i++) {
		struct vita_pcm_dir *d = &va->dir[i];
		struct snd_pcm_substream *substream;
		u32 st;

		if (!(sum & BIT(d->ch)))
			continue;
		ret = IRQ_HANDLED;
		st = readl(vita_dir_ch(va, d) + DMAC_INTSTAT);
		writel(st, vita_dir_ch(va, d) + DMAC_INTSTAT);

		spin_lock(&va->lock);
		substream = d->substream;
		spin_unlock(&va->lock);
		if (!substream)
			continue;
		if (st & DMAC_INT_ERROR) {
			dev_err(va->dev, "channel %u DMA error, status %08x\n", d->ch,
				readl(vita_dir_ch(va, d) + DMAC_STATUS));
			snd_pcm_stop_xrun(substream);
			continue;
		}
		snd_pcm_period_elapsed(substream);
	}
	return ret;
}

static void vita_audio_unit_on(struct vita_audio *va, unsigned int off)
{
	writel(1, va->reset + off);
	writel(0, va->gate + off);
	writel(1, va->gate + off);
	writel(0, va->reset + off);
	readl(va->reset + off);
}

static void vita_audio_slave_on(void __iomem *i2s)
{
	writel(1, i2s + I2S_SLAVE_A);
	writel(1, i2s + I2S_SLAVE_B);
	writel(2, i2s + I2S_SLAVE_C);
	writel(1, i2s + I2S_MODE);
	readl(i2s + I2S_SLAVE_B);
}

static void vita_audio_unit_start(struct vita_audio *va, unsigned int n, void __iomem *i2s)
{
	vita_audio_unit_on(va, PERV_I2S(n));
	writel(0x2810, i2s + I2S_FORMAT);
	writel(0, i2s + I2S_F8);
	writel(0x100, i2s + I2S_MODE);
}

/*
 * SceAudio's I2S7 enable, I2S3 brought up inside it, then I2S1's, which finds I2S3 up
 * (docs/audio.md, Enable sequence)
 */
static void vita_audio_i2s_on(struct vita_audio *va)
{
	writel(0x10000, va->baseclk + BASECLK_AUDIO_MCLK);
	writel(1, va->baseclk + BASECLK_AUDIO_210);
	writel(1, va->misc + MISC_AUDIO_190);

	vita_audio_unit_start(va, 7, va->i2s7);
	vita_audio_unit_start(va, 3, va->i2s3);
	readl(va->i2s3 + I2S_SLAVE_B);
	vita_audio_slave_on(va->i2s7);
	vita_audio_unit_start(va, 1, va->i2s1);
	vita_audio_slave_on(va->i2s1);
}

/* SceAudio's SPDIF set-up at boot (docs/audio.md, SPDIF); the zeroed words twice each */
static void vita_audio_spdif_on(struct vita_audio *va)
{
	unsigned int off;

	writel(1, va->gate + PERV_SPDIF);
	writel(0, va->reset + PERV_SPDIF);
	readl(va->reset + PERV_SPDIF);

	writel(1, va->spdif + SPDIF_CTRL);
	writel(0, va->spdif + 0x2000);
	writel(0, va->spdif + 0x3000);
	for (off = 0x3204; off <= 0x3230; off += 4) {
		writel(0, va->spdif + off);
		writel(0, va->spdif + off);
	}
	writel(0x1f0040, va->spdif + 0x3234);
	for (off = 0x3238; off <= 0x3248; off += 4) {
		writel(0, va->spdif + off);
		writel(0, va->spdif + off);
	}
	writel(0x400000, va->spdif + SPDIF_CTRL);
	writel(0, va->spdif + 0x0000);
	writel(0x80400000, va->spdif + SPDIF_CTRL);
	writel(1, va->spdif + 0x001c);
}

static const struct snd_pcm_hardware vita_pcm_hardware = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 2,
	.channels_max = 2,
	.buffer_bytes_max = PCM_BUFFER_MAX,
	.period_bytes_min = I2S_BURST * 2,
	.period_bytes_max = PCM_BUFFER_MAX / 2,
	.periods_min = 2,
	.periods_max = PCM_PERIODS_MAX,
};

static struct vita_pcm_dir *vita_substream_dir(struct vita_audio *va,
					       struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);

	if (snd_soc_rtd_to_cpu(rtd, 0)->id == VITA_DAI_SPDIF)
		return &va->dir[VITA_SPDIF_OUT];
	return &va->dir[substream->stream];
}

static int vita_pcm_open(struct snd_soc_component *component,
			 struct snd_pcm_substream *substream)
{
	struct vita_audio *va = snd_soc_component_get_drvdata(component);
	struct vita_pcm_dir *d = vita_substream_dir(va, substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	int ret;

	snd_soc_set_runtime_hwparams(substream, &vita_pcm_hardware);
	/* A tag's length is whole bursts */
	ret = snd_pcm_hw_constraint_step(runtime, 0, SNDRV_PCM_HW_PARAM_PERIOD_BYTES,
					 d->burst);
	if (ret)
		return ret;
	return snd_pcm_hw_constraint_integer(runtime, SNDRV_PCM_HW_PARAM_PERIODS);
}

static int vita_pcm_prepare(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	struct vita_audio *va = snd_soc_component_get_drvdata(component);
	struct vita_pcm_dir *d = vita_substream_dir(va, substream);
	struct snd_pcm_runtime *runtime = substream->runtime;
	unsigned int period_bytes = snd_pcm_lib_period_bytes(substream);
	bool capture = substream->stream == SNDRV_PCM_STREAM_CAPTURE;
	unsigned int i;

	if (WARN_ON(runtime->periods > PCM_PERIODS_MAX || period_bytes % d->burst))
		return -EINVAL;

	/*
	 * Stopping DMAC4 aborts an in-flight burst asynchronously, which can leave the I2S
	 * slave FIFO misaligned across subsequent streams. Reset the slave unit on prepare
	 * while I2S3 keeps driving the bus clocks.
	 */
	if (d == &va->dir[VITA_I2S_OUT]) {
		vita_audio_unit_start(va, 7, va->i2s7);
		vita_audio_slave_on(va->i2s7);
	} else if (d == &va->dir[VITA_I2S_IN]) {
		vita_audio_unit_start(va, 1, va->i2s1);
		vita_audio_slave_on(va->i2s1);
	}

	d->periods = runtime->periods;
	d->period_bytes = period_bytes;
	for (i = 0; i < d->periods; i++) {
		struct vita_dma_tag *t = &d->tags[i];
		u32 buf = runtime->dma_addr + i * period_bytes;

		if (capture) {
			t->src = d->fifo;
			t->dst = buf;
			t->len = period_bytes | DMAC_LEN_SRC_MOD_16;
			t->cmd = DMAC_CMD_SRC_REQ(d->req) | DMAC_CMD_IRQ;
			t->block = DMAC_BLOCK_SRC(d->burst);
		} else {
			t->src = buf;
			t->dst = d->fifo;
			t->len = period_bytes | DMAC_LEN_DST_MOD_16;
			t->cmd = DMAC_CMD_DST_REQ(d->req) | DMAC_CMD_IRQ;
			t->block = DMAC_BLOCK_DST(d->burst);
		}
		t->key = 0;
		t->iv = 0;
		t->next = (d->tags_dma + ((i + 1) % d->periods) * sizeof(*t)) | DMAC_TAG_LINK;
	}
	wmb();
	return 0;
}

static int vita_pcm_trigger(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream, int cmd)
{
	struct vita_audio *va = snd_soc_component_get_drvdata(component);
	struct vita_pcm_dir *d = vita_substream_dir(va, substream);
	void __iomem *c = vita_dir_ch(va, d);
	unsigned long flags;
	u32 st;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		spin_lock_irqsave(&va->lock, flags);
		writel(readl(c + DMAC_INTSTAT), c + DMAC_INTSTAT);
		d->substream = substream;
		writel(d->tags_dma | DMAC_TAG_LINK, c + DMAC_CHAIN);
		writel(readl(va->dmac + DMAC_GATE_MASK(0)) | BIT(d->ch),
		       va->dmac + DMAC_GATE_MASK(0));
		spin_unlock_irqrestore(&va->lock, flags);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		spin_lock_irqsave(&va->lock, flags);
		writel(0, c + DMAC_CTRL);
		writel(readl(va->dmac + DMAC_GATE_MASK(0)) & ~BIT(d->ch),
		       va->dmac + DMAC_GATE_MASK(0));
		d->substream = NULL;
		spin_unlock_irqrestore(&va->lock, flags);
		/* The next start reloads the chain from the first tag */
		return readl_poll_timeout_atomic(c + DMAC_STATUS, st, !(st & DMAC_STATUS_BUSY),
						 1, 1000);
	}
	return -EINVAL;
}

static int vita_pcm_sync_stop(struct snd_soc_component *component,
			      struct snd_pcm_substream *substream)
{
	struct vita_audio *va = snd_soc_component_get_drvdata(component);

	synchronize_irq(va->irq);
	return 0;
}

static snd_pcm_uframes_t vita_pcm_pointer(struct snd_soc_component *component,
					  struct snd_pcm_substream *substream)
{
	struct vita_audio *va = snd_soc_component_get_drvdata(component);
	struct vita_pcm_dir *d = vita_substream_dir(va, substream);
	void __iomem *c = vita_dir_ch(va, d);
	unsigned int idx;
	u32 tag, left;

	do {
		tag = readl(c + DMAC_TAG);
		left = readl(c + DMAC_LEFT) & DMAC_LEN_MASK;
	} while (tag != readl(c + DMAC_TAG));
	idx = ((tag & ~DMAC_TAG_LINK) - d->tags_dma) / sizeof(struct vita_dma_tag);
	if (idx >= d->periods || left > d->period_bytes)
		return 0;
	return bytes_to_frames(substream->runtime,
			       (idx * d->period_bytes + d->period_bytes - left) %
			       (d->periods * d->period_bytes));
}

/* Un-forces a DAPM pin: disabling clears the force, enabling connects it again */
static void vita_jack_release_pin(struct snd_soc_dapm_context *dapm, const char *pin)
{
	snd_soc_dapm_disable_pin(dapm, pin);
	snd_soc_dapm_enable_pin(dapm, pin);
}

static void vita_jack_work(struct work_struct *work)
{
	struct vita_audio *va = container_of(work, struct vita_audio, jack_work);
	struct snd_soc_dapm_context *dapm = snd_soc_component_to_dapm(va->codec);
	bool mic = false;

	if (READ_ONCE(va->plugged)) {
		snd_soc_dapm_force_enable_pin(dapm, "SYSCLK");
		snd_soc_dapm_force_enable_pin(dapm, "MICBIAS");
		snd_soc_dapm_sync(dapm);
		/* SceHpremote reads the status 4 ms after the bias comes up */
		usleep_range(4000, 5000);
		/*
		 * Under the threshold Sony sets (mic-cfg), a headphone plug shorts the
		 * microphone contact and sets MICDET_STS; a headset's microphone draws less
		 */
		mic = !(snd_soc_component_read(va->codec, WM8962_ADDITIONAL_CONTROL_4) &
			WM8962_MICDET_STS);
	}
	/* A microphone keeps its bias, as on the Vita OS */
	if (!mic) {
		vita_jack_release_pin(dapm, "MICBIAS");
		vita_jack_release_pin(dapm, "SYSCLK");
		snd_soc_dapm_sync(dapm);
	}
	snd_soc_jack_report(&va->mic_jack, mic ? SND_JACK_MICROPHONE : 0, SND_JACK_MICROPHONE);
}

static void vita_jack_event(struct input_handle *handle, unsigned int type, unsigned int code,
			    int value)
{
	struct vita_audio *va = handle->handler->private;

	if (type == EV_SW && code == SW_HEADPHONE_INSERT) {
		WRITE_ONCE(va->plugged, value);
		schedule_work(&va->jack_work);
	}
}

static int vita_jack_connect(struct input_handler *handler, struct input_dev *dev,
			     const struct input_device_id *id)
{
	struct vita_audio *va = handler->private;
	struct input_handle *handle;
	int ret;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;
	handle->dev = dev;
	handle->handler = handler;
	handle->name = "vita-jack";
	ret = input_register_handle(handle);
	if (ret)
		goto err_free;
	ret = input_open_device(handle);
	if (ret)
		goto err_unregister;
	WRITE_ONCE(va->plugged, test_bit(SW_HEADPHONE_INSERT, dev->sw));
	schedule_work(&va->jack_work);
	return 0;

err_unregister:
	input_unregister_handle(handle);
err_free:
	kfree(handle);
	return ret;
}

static void vita_jack_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

/* The jack's plug: an input device with SW_HEADPHONE_INSERT (vita-buttons) */
static const struct input_device_id vita_jack_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_SWBIT,
		.evbit = { BIT_MASK(EV_SW) },
		.swbit = { [BIT_WORD(SW_HEADPHONE_INSERT)] = BIT_MASK(SW_HEADPHONE_INSERT) },
	},
	{ },
};

static int vita_pcm_new(struct snd_soc_component *component,
			struct snd_soc_pcm_runtime *rtd)
{
	struct vita_audio *va = snd_soc_component_get_drvdata(component);
	int ret;

	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV, va->dev,
				       PCM_BUFFER_MAX, PCM_BUFFER_MAX);
	if (snd_soc_rtd_to_cpu(rtd, 0)->id != VITA_DAI_I2S)
		return 0;

	va->codec = snd_soc_rtd_to_codec(rtd, 0)->component;
	ret = snd_soc_card_jack_new(rtd->card, "Headset Mic", SND_JACK_MICROPHONE, &va->mic_jack);
	if (ret)
		return ret;
	INIT_WORK(&va->jack_work, vita_jack_work);
	va->jack_handler.event = vita_jack_event;
	va->jack_handler.connect = vita_jack_connect;
	va->jack_handler.disconnect = vita_jack_disconnect;
	va->jack_handler.name = "vita-jack";
	va->jack_handler.id_table = vita_jack_ids;
	va->jack_handler.private = va;
	return input_register_handler(&va->jack_handler);
}

static void vita_pcm_free(struct snd_soc_component *component, struct snd_pcm *pcm)
{
	struct vita_audio *va = snd_soc_component_get_drvdata(component);
	struct snd_soc_pcm_runtime *rtd = pcm->private_data;

	if (snd_soc_rtd_to_cpu(rtd, 0)->id != VITA_DAI_I2S || !va->codec)
		return;
	input_unregister_handler(&va->jack_handler);
	cancel_work_sync(&va->jack_work);
}

/* SceAudio's order: I2S, then SPDIF */
static int vita_audio_component_probe(struct snd_soc_component *component)
{
	struct vita_audio *va = snd_soc_component_get_drvdata(component);

	vita_audio_i2s_on(va);
	vita_audio_spdif_on(va);
	return 0;
}

/*
 * A suspend to RAM resets the I2S and SPDIF units and DMAC4's gate mask (the streams stopped
 * at their SUSPEND trigger and are prepared again): they come up again as at the probe.
 */
static int vita_audio_component_resume(struct snd_soc_component *component)
{
	struct vita_audio *va = snd_soc_component_get_drvdata(component);

	writel(0, va->dmac + DMAC_GATE_MASK(0));
	vita_audio_i2s_on(va);
	vita_audio_spdif_on(va);
	return 0;
}

static const struct snd_soc_component_driver vita_audio_component = {
	.name = "vita-audio",
	.probe = vita_audio_component_probe,
	.resume = vita_audio_component_resume,
	.open = vita_pcm_open,
	.prepare = vita_pcm_prepare,
	.trigger = vita_pcm_trigger,
	.sync_stop = vita_pcm_sync_stop,
	.pointer = vita_pcm_pointer,
	.pcm_new = vita_pcm_new,
	.pcm_free = vita_pcm_free,
	.legacy_dai_naming = 1,
};

static int vita_i2s_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	/* I2S3 drives the bus clocks; one frame layout */
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S ||
	    (fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF ||
	    (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_BP_FP)
		return -EINVAL;
	return 0;
}

static const struct snd_soc_dai_ops vita_i2s_dai_ops = {
	.set_fmt = vita_i2s_set_fmt,
};

static struct snd_soc_dai_driver vita_dais[] = {
	/* Playback through I2S7, capture through I2S1, on the one bus I2S3 clocks */
	[VITA_DAI_I2S] = {
		.name = "vita-i2s",
		.id = VITA_DAI_I2S,
		.playback = {
			.stream_name = "Playback",
			.channels_min = 2,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.capture = {
			.stream_name = "Capture",
			.channels_min = 2,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.ops = &vita_i2s_dai_ops,
	},
	/* SPDIF out, to the DevKit's and the PS TV's HDMI bridge */
	[VITA_DAI_SPDIF] = {
		.name = "vita-spdif",
		.id = VITA_DAI_SPDIF,
		.playback = {
			.stream_name = "SPDIF Playback",
			.channels_min = 2,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
	},
};


static void __iomem *vita_audio_map_shared(struct platform_device *pdev, const char *name)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!res)
		return IOMEM_ERR_PTR(-EINVAL);
	return devm_ioremap(&pdev->dev, res->start, resource_size(res)) ?:
	       IOMEM_ERR_PTR(-ENOMEM);
}

static int vita_audio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vita_audio *va;
	struct resource *res;
	unsigned int i;
	int ret;

	va = devm_kzalloc(dev, sizeof(*va), GFP_KERNEL);
	if (!va)
		return -ENOMEM;
	va->dev = dev;
	spin_lock_init(&va->lock);
	platform_set_drvdata(pdev, va);

	va->dmac = devm_platform_ioremap_resource_byname(pdev, "dmac4");
	if (IS_ERR(va->dmac))
		return PTR_ERR(va->dmac);
	va->i2s3 = devm_platform_ioremap_resource_byname(pdev, "i2s3");
	if (IS_ERR(va->i2s3))
		return PTR_ERR(va->i2s3);
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "i2s1");
	va->i2s1 = devm_ioremap_resource(dev, res);
	if (IS_ERR(va->i2s1))
		return PTR_ERR(va->i2s1);
	va->dir[VITA_I2S_IN].fifo = res->start + I2S_FIFO;
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "i2s7");
	va->i2s7 = devm_ioremap_resource(dev, res);
	if (IS_ERR(va->i2s7))
		return PTR_ERR(va->i2s7);
	va->dir[VITA_I2S_OUT].fifo = res->start + I2S_FIFO;
	va->spdif = devm_platform_ioremap_resource_byname(pdev, "spdif");
	if (IS_ERR(va->spdif))
		return PTR_ERR(va->spdif);
	/* Only ever a DMA destination: not mapped */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "spdif-port");
	if (!res)
		return -EINVAL;
	va->dir[VITA_SPDIF_OUT].fifo = res->start;
	va->misc = vita_audio_map_shared(pdev, "misc");
	if (IS_ERR(va->misc))
		return PTR_ERR(va->misc);
	va->reset = vita_audio_map_shared(pdev, "reset");
	if (IS_ERR(va->reset))
		return PTR_ERR(va->reset);
	va->gate = vita_audio_map_shared(pdev, "gate");
	if (IS_ERR(va->gate))
		return PTR_ERR(va->gate);
	va->baseclk = vita_audio_map_shared(pdev, "baseclk");
	if (IS_ERR(va->baseclk))
		return PTR_ERR(va->baseclk);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	va->dir[VITA_I2S_OUT].ch = PLAYBACK_CH;
	va->dir[VITA_I2S_OUT].req = DMAC_REQ_I2S7;
	va->dir[VITA_I2S_OUT].burst = I2S_BURST;
	va->dir[VITA_I2S_IN].ch = CAPTURE_CH;
	va->dir[VITA_I2S_IN].req = DMAC_REQ_I2S1;
	va->dir[VITA_I2S_IN].burst = I2S_BURST;
	va->dir[VITA_SPDIF_OUT].ch = SPDIF_CH;
	va->dir[VITA_SPDIF_OUT].req = DMAC_REQ_SPDIF;
	va->dir[VITA_SPDIF_OUT].burst = SPDIF_BURST;
	for (i = 0; i < ARRAY_SIZE(va->dir); i++) {
		struct vita_pcm_dir *d = &va->dir[i];

		d->tags = dmam_alloc_coherent(dev, PCM_PERIODS_MAX * sizeof(*d->tags),
					      &d->tags_dma, GFP_KERNEL);
		if (!d->tags)
			return -ENOMEM;
	}

	va->irq = platform_get_irq(pdev, 0);
	if (va->irq < 0)
		return va->irq;
	writel(0, va->dmac + DMAC_GATE_MASK(0));
	ret = devm_request_irq(dev, va->irq, vita_audio_irq, 0, dev_name(dev), va);
	if (ret)
		return ret;

	return devm_snd_soc_register_component(dev, &vita_audio_component, vita_dais,
					       ARRAY_SIZE(vita_dais));
}

static const struct of_device_id vita_audio_of_match[] = {
	{ .compatible = "sony,vita-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, vita_audio_of_match);

static struct platform_driver vita_audio_driver = {
	.probe = vita_audio_probe,
	.driver = {
		.name = "vita-audio",
		.of_match_table = vita_audio_of_match,
	},
};
module_platform_driver(vita_audio_driver);

MODULE_DESCRIPTION("PlayStation Vita audio (I2S7, I2S1 and SPDIF, DMAC4)");
MODULE_LICENSE("GPL");
