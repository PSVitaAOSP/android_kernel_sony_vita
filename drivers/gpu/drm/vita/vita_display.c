// SPDX-License-Identifier: GPL-2.0
/*
 * PlayStation Vita display: the internal panel's head (the OLED, or the PCH-2000's
 * LCD), the DevKit's HDMI head, and the PS TV's HDMI head, its only one.
 *
 * The LCD (PCH-2000, sony,panel = "lcd") is on the same DSI0 and IFTU0 with
 * SceDsi's mode for panel type 1, which replaces VIC 0 (lowio.elf 0x81008ce8:
 * 1120 x 585; 136, 4, 20; 4, 4, 33; its D-PHY table, PLL and sequencer words
 * follow from it as ksceDsiEnableHead and ksceDsiStartDisplay compute them).
 * SceLcd (lcd.skprx 3.60) commands it over SPI2 like the OLED, with its own DDB
 * answer and scripts; its supply is GPIO0 port 0 with GPIO1 port 7, and its
 * brightness a backlight on I2C bus 1 at 0x64 (sony,backlight). Not run on
 * hardware: the Vita QEMU emulator only.
 *
 * The OLED (PCH-1000 and the DevKit) is fed by DSI0 (0xE5050000, a TC358768-like
 * DSI host behind Sony's timing generator) from the IFTU0 compositor (planes a
 * and b at 0xE5020000/0xE5021000, control block 0xE5022000). The panel itself
 * (a Samsung AMS495QA0x) takes its commands as 9-bit DCS frames over SPI2
 * (0xE0A20000); its supply is GPIO0 port 0. The display clocks, resets and the
 * DSI PLL are in Pervasive. Everything here replays the Vita OS 3.65
 * sequences (SceDsi and SceIftu in lowio.skprx, SceDisplay, SceOled), as
 * the modules and register traces of the OS show them:
 *
 *   enable:  BaseClk DSI0 PLL, Pervasive gate +0x80 = 0xF, reset +0x80 &= ~7,
 *            Misc +0x140 = 0, EnableHead (link up in LP-11, the 19-word
 *            sequencer program), IFTU0 planes enabled blank, panel supply on,
 *            120 ms, the panel's configuration over SPI2, StartDisplay
 *            (video), then sleep out, 13 frames, display on, brightness.
 *   disable: display off and sleep in, IFTU disabled and blanked, a blanking
 *            packet, 42 ms, DisableHead, Misc +0x140 = 1, gate off, reset
 *            on, PLL off, panel supply off.
 *
 * Vblank is the DSI's frame interrupt (+0x050 bit 1, GIC ID 213); IFTU banks
 * latch on it. A cold head scans plane b over a blank plane a with merge
 * setting 2; handover scans the boot loader's active plane a. Flips write the
 * idle bank and select it. Dumb buffers are CDRAM from the GPU driver's allocator
 * (psp2sgx_cdram_alloc); the boot loader's framebuffer joins that allocator 100 ms
 * after the first flip away from it (or at bind when nothing was adopted).
 *
 * If the boot loader left the head running (gate +0x80 set), KMS adopts its
 * active plane without interrupting the DSI clock or reinitializing IFTU.
 *
 * The DevKit's HDMI port: the boot loader starts the second head, DSI1 at
 * 1280x720 into the ADV7533 bridge with IFTU1 plane a scaling its framebuffer,
 * and names the scaler steps in sony,hdmi-mirror. The bridge (adv7511's
 * driver, on port 1 of the OF graph) attaches to DSI1's mipi_dsi_host here;
 * the DRM device binds only then, as it needs the bridge. The HDMI CRTC shows
 * the scanout: while it is on, every scanout flip moves IFTU1 too. An
 * in-kernel client turns it on when the bridge sees a sink and off when the
 * sink goes, so the port is hot-pluggable without userspace taking part.
 *
 * The PS TV (sony,panel = "none") has no panel: its HDMI head is the display. The
 * boot loader starts it with its own 1280x720 framebuffer; the HDMI CRTC is then
 * the only one, IFTU1 plane a scans its framebuffer 1:1, and DSI1's frame
 * interrupt (SceDsi1, GIC ID 210) is its vblank. The take-over sets IFTU1 up as
 * the Vita OS leaves it at resume and keeps the boot loader's picture until the
 * first flip. DSI0, IFTU0, SPI2 and the panel supply are left alone.
 *
 * A standby takes both heads down (the boot loader does not run at resume):
 * vita-display then starts them itself as the Vita OS does at resume, DSI1 and
 * IFTU1 included.
 */

#include <linux/backlight.h>
#include <linux/bitrev.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/soc/sony/vita-iftu2.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/display/drm_hdmi_audio_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_uapi.h>
#include <drm/drm_blend.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_client.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_of.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_dumb_buffers.h>
#include <drm/drm_prime.h>
#include <drm/psp2sgx_cdram.h>
#include <linux/dma-buf.h>
#include <drm/drm_vblank.h>

/* Pervasive (Misc 0xE3100000, Reset +0x1000, Gate +0x2000, BaseClk +0x3000) */
#define MISC_SOC_REV		0x000
#define MISC_DSI0		0x140	/* 0 while the head runs; meaning unknown */
#define MISC_DSI1		0x148	/* the same for DSI1 */
#define PERV_DSI0		0x080	/* reset: 3 bits; gate: 4 bits */
#define PERV_DSI1		0x084
#define PERV_IFTU		0x088
#define PERV_SPI2		0x10c
#define BASECLK_DSI0		0x180	/* PLL block */
#define BASECLK_DSI1		0x100

/* DSI */
#define DSI_START		0x000
#define DSI_VTOTAL		0x00c
#define DSI_BUSY		0x048
#define DSI_LINE		0x04c
#define DSI_INT_STATUS		0x050
#define DSI_INT_ENABLE		0x054
#define DSI_INT_VBLANK		BIT(1)
#define DSI_SEQ_STATUS		0x414
#define DSI_SEQ_HS_DONE		BIT(24)
#define DSI_SEQ_FIFO		0x500
#define DSI_SEQ_MODE		0x504
#define DSI_SEQ_COMMIT		0x508
#define DSI_SEQ_ACK		0x50c
#define DSI_SEQ_CLEAR		0x514
#define DSI_SEQ_RESET		0x518
#define DSI_SEQ_RUN		0x51c
#define DSI_PHY_STARTCNTRL	0x804
#define DSI_PHY_TABLE		0x810	/* 9 words */
#define DSI_PHY_LANES		0x834
#define DSI_PHY_CLKCONT		0x838
#define DSI_PHY_83C		0x83c
#define DSI_LANE(n)		(0x940 + 4 * (n))

/* IFTU plane block */
#define IFTU_BANK_LIVE		0x004	/* bit 1: the bank being scanned; bit 0: settled */
#define IFTU_INT_STATUS		0x040
#define IFTU_KICK		0x050
#define IFTU_INT_ENABLE		0x058
#define IFTU_ALPHA		0x08c
#define IFTU_OPAQUE		0x0a0
#define IFTU_PERIOD		0x180
#define IFTU_BANK(n)		(0x200 + 0x100 * (n))
/* in a bank */
#define BANK_PADDR		0x00
#define BANK_FORMAT		0x40
#define BANK_WIDTH		0x44
#define BANK_HEIGHT		0x48
#define BANK_BLANK		0x4c
#define BANK_LEFTOVER		0x54	/* bytes past the width in each row */
#define BANK_OUT_FORMAT		0xa0
#define BANK_OUT_WIDTH		0xa4
#define BANK_OUT_HEIGHT		0xa8
#define BANK_SRC_W		0xc0
#define BANK_SRC_H		0xc4

/* IFTU control block */
#define IFTUC_START		0x00
#define IFTUC_CONTROL		0x04	/* bit 0: plane b merged */
#define IFTUC_SELECT(p)		(0x10 + 8 * (p))
#define IFTUC_MERGE		0x20

#define IFTU_FMT_RGBA		0x10	/* R,G,B,A bytes (the boot loader's A8B8G8R8) */
#define IFTU_FMT_BGRA		0x20	/* (inf.) the wiki's RGBX8888, 0x10's other order */
#define IFTU_FMT_YCBCR420	0x20000	/* planar I420 (Y, Cb, Cr), matching vita-iftu2 */
#define IFTU_OUT_FORMAT		0x2000	/* BGRX8888_MULT */
#define IFTU_MERGE_OFF		0x80

/* SPI2 */
#define SPI_RX			0x00
#define SPI_TX			0x04
#define SPI_MODE		0x08
#define SPI_CONFIG		0x0c
#define SPI_RUN			0x10
#define SPI_DIVIDER		0x14
#define SPI_IRQ_MASK		0x20
#define SPI_RX_LEVEL		0x28
#define SPI_TX_LEVEL		0x2c
#define SPI_TX_FULL		0x7f

#define OLED_WIDTH		960
#define OLED_HEIGHT		544
#define OLED_VTOTAL		594
#define OLED_FRAME_US		16683
#define LCD_VTOTAL		585

#define HDMI_WIDTH		1280
#define HDMI_HEIGHT		720
#define HDMI_HTOTAL		1650
#define HDMI_VTOTAL		750
#define HDMI_VIC		4	/* 720p: the timing DSI1 runs */
#define HDMI_DSI_LANES		3
#define HDMI_HPD_RESENSE_MS	5000

enum { PLANE_A, PLANE_B };

struct vita_scanout {
	u32 paddr[3];
	u32 format;
	u32 width, height;
	u32 dst_x, dst_y, dst_w, dst_h;
	u32 leftover, chroma_align;
};

struct vita_display;

struct vita_iftu_irq_ctx {
	struct vita_display *vd;
	void __iomem *base;
	void __iomem *ctl;
	void __iomem *dsi;
	spinlock_t *lock;
	const char *name;
	u32 err_streak;
	u32 err_total;
	unsigned long last_err_jiffies;
	bool is_hdmi;
	bool first_err_dumped;
	u32 last_err_status;
	u32 last_err_bank_live;
	u32 last_err_int_en;
	u32 last_err_period;
	u32 last_err_ctl;
	u32 last_err_merge;
	u32 last_err_sel0;
	u32 last_err_sel1;
	u32 last_err_dsi_sts;
	u32 last_err_dsi_line;
	u32 last_err_b0_blank;
	u32 last_err_b1_blank;
	u32 last_err_b0_paddr;
	u32 last_err_b1_paddr;
	u32 last_err_b0_out_wh;
	u32 last_err_b1_out_wh;
};

struct vita_display {
	struct drm_device drm;
	struct drm_crtc crtc;
	struct drm_plane plane;
	struct drm_plane overlay_plane;
	struct drm_encoder encoder;
	struct drm_connector connector;

	void __iomem *dsi, *iftu[2], *iftuc, *spi;
	void __iomem *misc, *reset, *gate, *baseclk;
	struct gpio_desc *power;
	struct backlight_device *backlight;

	/* the PCH-2000's LCD: its second supply and its backlight */
	bool lcd;
	struct gpio_desc *power2;
	struct i2c_client *lcd_bl;
	unsigned int lcd_bl_level;	/* the backlight register's value now */
	int irq;			/* DSI0's, or DSI1's on the PS TV */
	u32 soc_rev;
	u32 iftuc_merge;
	u32 alpha_b;

	spinlock_t perv_lock;		/* Pervasive read-modify-writes */
	spinlock_t iftu_lock;		/* IFTU0 planes, banks, merge and IRQs */
	struct mutex panel_lock;	/* SPI2 transfers and the panel state */
	int iftu_irq[2];
	bool iftu_irq_enabled[2];
	struct vita_iftu_irq_ctx iftu_irq_ctx[2];
	struct delayed_work iftu_recover_work;
	bool iftu_recover_oled;
	bool iftu_recover_hdmi;
	unsigned long iftu_last_recover_jiffies;
	u32 iftu_recover_streak;

	/* the 9-bit frame packer (SceOled's accumulator) */
	u32 spi_bits;
	unsigned int spi_nbits;

	/* panel: SceOled's DDB-dependent tables */
	u8 ddb[5];
	const u8 *gamma;		/* 17 rows of 21 bytes, brightest first */
	const u8 *elvss;		/* 17 B2 values, or NULL */
	const u8 *init2;		/* the second configuration script */
	bool panel_prepared, panel_on, first_brightness;
	unsigned int row;		/* current gamma row */

	int last_bank[2];		/* SceIftu's last written bank per plane */
	int scanout_plane;
	bool handover_pending;
	/*
	 * DSI0, the IFTU and the panel's supply run. A screen off keeps them, as
	 * SceDisplay's display off does (the panel in sleep, DSI0 streaming); only
	 * a system suspend takes the head down, as before Sony's standby.
	 */
	bool head_up;
	bool suspending;
	/* the boot loader's framebuffer is still scanned (or may be) */
	bool boot_fb_held;
	struct delayed_work boot_fb_work;

	/* the HDMI head (see the top): hdmi false without it */
	bool hdmi;
	bool tv;			/* the PS TV: the HDMI head alone */
	struct mipi_dsi_host hdmi_host;
	struct work_struct bind_work;	/* the DRM device, once the bridge attached */
	bool bound;
	struct drm_bridge *hdmi_bridge;
	struct drm_plane hdmi_plane;
	struct drm_crtc hdmi_crtc;
	struct drm_encoder hdmi_encoder;
	struct drm_connector *hdmi_connector;
	struct drm_client_dev hdmi_client;
	struct delayed_work hdmi_work;
	void __iomem *hdmi_iftu, *hdmi_iftuc, *hdmi_iftu_b, *hdmi_dsi;
	bool hdmi_head_up;		/* DSI1 and IFTU1 running (a standby takes them down) */
	u32 hdmi_step[2];		/* source step per output pixel, 16.16 */
	spinlock_t hdmi_lock;		/* the fields below and IFTU1's banks */
	int hdmi_iftu_irq[2];
	bool hdmi_iftu_irq_enabled[2];
	struct vita_iftu_irq_ctx hdmi_iftu_irq_ctx[2];
	bool hdmi_on;			/* the HDMI CRTC is enabled */
	int hdmi_last_bank;
	int hdmi_last_bank_b;
	u32 hdmi_alpha_b;
	u32 hdmi_merge_b;
	struct vita_scanout scan;	/* the scanout's last flip */
	struct vita_scanout scan_b;	/* plane B's last flip */
};

static inline struct vita_display *to_vd(struct drm_device *drm)
{
	return container_of(drm, struct vita_display, drm);
}

/* ------------------------------------------------------------------ */
/* Pervasive */

static void perv_rmw(struct vita_display *vd, void __iomem *reg, u32 clear, u32 set)
{
	unsigned long flags;

	spin_lock_irqsave(&vd->perv_lock, flags);
	writel((readl(reg) & ~clear) | set, reg);
	readl(reg);
	spin_unlock_irqrestore(&vd->perv_lock, flags);
}

/*
 * kscePervasiveDsiSetPixelClock(0, 2243100) (SceLowio):
 * the OLED's 224.31 MHz D-PHY HS clock.
 */
/*
 * The DSI0 PLL for the mode's HS clock: lowio.elf's clock table, 224.31 MHz
 * (0x81008828, its first stage 0x81008744) and 235.64 MHz (0x810084a8, first
 * stage 0x81008778), as SceDsi passes them to the secure world (and
 * vita-libbaremetal's pervasive_dsi_set_pixelclock writes them).
 */
static const u32 oled_pll[2][3] = { { 0x1a, 0xc01, 0x08100301 }, { 0x1001f, 0, 0x04180301 } };
static const u32 lcd_pll[2][3] = { { 0x20147, 0xa00, 0x10000301 }, { 0x9004f, 0, 0x08100301 } };

/* DSI1's 74.18 MHz for 720p at 59.94 Hz, as SceDsi sets it at resume (DevKit 3.65, emulator) */
static const u32 hdmi_pll[2][3] = { { 0x31, 0xc00, 0x04180301 }, { 0x6004f, 0, 0x08100301 } };

static void vita_pll_on(void __iomem *pll, const u32 (*p)[3], u32 mode)
{
	writel(1, pll + 0x08);
	writel(1, pll + 0x04);
	writel(0x10, pll + 0x24);
	writel(1, pll + 0x00);
	writel(p[0][0], pll + 0x30);
	writel(p[0][1], pll + 0x34);
	writel(p[0][2], pll + 0x38);
	writel(0, pll + 0x00);
	usleep_range(1000, 1100);
	writel(p[1][0], pll + 0x40);
	writel(p[1][1], pll + 0x44);
	writel(p[1][2], pll + 0x48);
	writel(mode, pll + 0x20);
	writel(0, pll + 0x04);
	usleep_range(1000, 1100);
	writel(0, pll + 0x08);
}

static void vita_pll_off(void __iomem *pll)
{
	writel(1, pll + 0x08);
	writel(1, pll + 0x04);
	writel(1, pll + 0x00);
}

static void vita_dsi_pll_on(struct vita_display *vd)
{
	vita_pll_on(vd->baseclk + BASECLK_DSI0, vd->lcd ? lcd_pll : oled_pll, 2);
}

static void vita_dsi_pll_off(struct vita_display *vd)
{
	vita_pll_off(vd->baseclk + BASECLK_DSI0);
}

/* ------------------------------------------------------------------ */
/* DSI0: SceDsi's head 0 with VIC 0, 2 lanes, 24 bpp, panel type 0 */

static const u32 oled_phy_rev0[9] = {
	0x2bcf, 0x0006, 0x0f05, 0x0001, 0x0806, 0x4906, 0x0016, 0x0003, 0x0020,
};

static const u32 oled_phy_rev1[9] = {
	0x2bcf, 0x0006, 0x1007, 0x0001, 0x0808, 0x4906, 0x0016, 0x0003, 0x0020,
};

/* The sequencer program ksceDsiEnableHead(0) writes */
static const u32 oled_program[19] = {
	0x0407ffff, 0xa3000082, 0x28000004, 0x10000001, 0x400b4019,
	0x0402002c, 0x28000001, 0x10000021, 0x400b4019, 0x0403021f,
	0x28000001, 0x10000021, 0x40000219, 0x400b403e, 0x04020003,
	0x28000001, 0x10000021, 0x400b4019, 0x0c000000,
};

/* SceDsi's LCD mode's D-PHY table (lowio.elf 0x81008da8), one for every SoC revision */
static const u32 lcd_phy[9] = {
	0x2bcf, 0x0006, 0x1108, 0x0001, 0x0809, 0x4906, 0x0065, 0x0003, 0x0020,
};

/* ksceDsiEnableHead(0) for panel type 1: the LCD's blanking word, its vsync + vbp, hbp */
static const u32 lcd_program[19] = {
	0x0407ffff, 0xa3000082, 0x28000004, 0x10000001, 0x400b7819,
	0x04020023, 0x28000001, 0x10000021, 0x400b7819, 0x0403021f,
	0x28000001, 0x10000021, 0x40003219, 0x400b403e, 0x04020003,
	0x28000001, 0x10000021, 0x400b7819, 0x0c000000,
};

struct vita_dsi_reg {
	u16 reg;
	u32 val;
};

/* ksceDsiStartDisplay(0, 0)'s timing registers, in its order (§5.2) */
static const struct vita_dsi_reg oled_timing[] = {
	{ 0x004, 0x00000000 }, { 0x008, 0x00000c4e }, { 0x00c, 0x00000252 },
	{ 0x010, 0x00010001 }, { 0x014, 0x00d20c13 }, { 0x01c, 0x002e024f },
	{ 0x024, 0x00c60001 }, { 0x02c, 0x00010001 }, { 0x030, 0x00040c4e },
	{ 0x03c, 0x00000001 }, { 0x040, 0x014f0026 }, { 0x05c, 0x00010001 },
	{ 0x060, 0x002e0001 }, { 0x06c, 0x41570001 }, { 0x070, 0x00000000 },
};

/* The same from the LCD's mode (6 bytes a clock on 2 lanes) */
static const struct vita_dsi_reg lcd_timing[] = {
	{ 0x004, 0x00000000 }, { 0x008, 0x00000d20 }, { 0x00c, 0x00000249 },
	{ 0x010, 0x00010001 }, { 0x014, 0x00480b89 }, { 0x01c, 0x00250246 },
	{ 0x024, 0x000c0001 }, { 0x02c, 0x00010001 }, { 0x030, 0x00040d20 },
	{ 0x03c, 0x00000001 }, { 0x040, 0x0142001d }, { 0x05c, 0x00010001 },
	{ 0x060, 0x00250001 }, { 0x06c, 0x41490001 }, { 0x070, 0x00000000 },
};

/*
 * DSI1 into the HDMI bridge: SceDsi's head 1 with VIC 0x8600 (720p at 59.94 Hz), 3 lanes,
 * 24 bpp, panel type 2, as the Vita OS writes it at resume (DevKit 3.65 traced in
 * the Vita QEMU emulator; the boot loader's vita-libbaremetal computes the same)
 */
static const u32 hdmi_phy[9] = {
	0x39f5, 0x0007, 0x1507, 0x0005, 0x0507, 0x4871, 0x000b, 0x0000, 0x0020,
};

static const u32 hdmi_program[33] = {
	0x040dffff, 0xa30000a4, 0x28000004, 0x10000001, 0x28000002, 0x10000031, 0x04030003,
	0x28000001, 0x10000021, 0x28000002, 0x10000031, 0x28000008, 0x10000011, 0x28000002,
	0x10000031, 0x04030012, 0x28000001, 0x10000021, 0x28000002, 0x10000031, 0x040502cf,
	0x28000001, 0x10000021, 0x28000002, 0x10000031, 0x28000010, 0x400f003e, 0x04030004,
	0x28000001, 0x10000021, 0x28000002, 0x10000031, 0x0c000000,
};

static const struct vita_dsi_reg hdmi_timing[] = {
	{ 0x004, 0x00000000 }, { 0x008, 0x00000ce4 }, { 0x00c, 0x000002ee },
	{ 0x010, 0x00010001 }, { 0x014, 0x02080c09 }, { 0x01c, 0x001902ea },
	{ 0x024, 0x00500001 }, { 0x02c, 0x00010001 }, { 0x030, 0x00050ce4 },
	{ 0x03c, 0x00000001 }, { 0x040, 0x01880011 }, { 0x05c, 0x00010001 },
	{ 0x060, 0x00190001 }, { 0x06c, 0x41900001 }, { 0x070, 0x00000000 },
};

/* ksceDsiEnableHead: the link comes up in LP-11; lanes data lanes and the clock lane */
static void vita_dsi_head_on(struct vita_display *vd, void __iomem *dsi, int lanes,
			     const u32 *phy, const u32 *program, int words)
{
	int i;

	writel(0, dsi + DSI_INT_ENABLE);
	writel(1, dsi + DSI_SEQ_RESET);
	if (vd->soc_rev & 0x1ff00)
		for (i = 0; i <= lanes; i++)
			writel((readl(dsi + 0x900 + 4 * i) & ~3) | 2, dsi + 0x900 + 4 * i);
	for (i = 0; i <= lanes; i++)
		writel(0x200, dsi + DSI_LANE(i));
	for (i = 0; i < 9; i++)
		writel(phy[i], dsi + DSI_PHY_TABLE + 4 * i);
	writel(phy[1] | phy[1] << 16, dsi + DSI_PHY_83C);
	writel(GENMASK(lanes, 0), dsi + DSI_PHY_LANES);
	writel(0, dsi + DSI_PHY_CLKCONT);
	writel(1, dsi + DSI_PHY_STARTCNTRL);
	writel(0xffffffff, dsi + DSI_SEQ_CLEAR);
	for (i = 0; i < words; i++)
		writel(program[i], dsi + DSI_SEQ_FIFO);
	writel(1, dsi + DSI_SEQ_RUN);
}

/* ksceDsiEnableHead(0) */
static void vita_dsi_enable_head(struct vita_display *vd)
{
	const u32 *phy = vd->lcd ? lcd_phy :
			 (vd->soc_rev & 0x1ff00) > 0xff ? oled_phy_rev1 : oled_phy_rev0;

	vita_dsi_head_on(vd, vd->dsi, 2, phy, vd->lcd ? lcd_program : oled_program,
			 ARRAY_SIZE(oled_program));
}

/*
 * ksceDsiStartDisplay: video on with the frame interrupt enabled. Head 1 runs its clock
 * lane continuously and starts in standalone mode (1), matching the boot loader and PS TV.
 */
static void vita_dsi_video_on(void __iomem *dsi, const struct vita_dsi_reg *timing, int n,
			      bool hdmi)
{
	int i;

	for (i = 0; i < n; i++)
		writel(timing[i].val, dsi + timing[i].reg);
	writel(readl(dsi + DSI_INT_STATUS), dsi + DSI_INT_STATUS);
	writel(DSI_INT_VBLANK, dsi + DSI_INT_ENABLE);
	writel(hdmi, dsi + DSI_PHY_CLKCONT);
	writel(0xffffffff, dsi + DSI_SEQ_COMMIT);
	writel(1, dsi + DSI_START);
}

/* ksceDsiStartDisplay(0, 0) */
static void vita_dsi_start_display(struct vita_display *vd)
{
	vita_dsi_video_on(vd->dsi, vd->lcd ? lcd_timing : oled_timing, ARRAY_SIZE(oled_timing),
			  false);
}

/*
 * ksceDsiSendBlankingPacket: ends video; the sequencer waits are bounded. The packet's
 * header words name the lanes (head 1: 3).
 */
static void vita_dsi_blank_video(struct vita_display *vd, void __iomem *dsi, int lanes)
{
	u32 v;

	writel(12, dsi + DSI_SEQ_MODE);
	readl(dsi + DSI_SEQ_MODE);
	writel(readl(dsi + DSI_SEQ_STATUS), dsi + DSI_SEQ_ACK);
	if (readl_poll_timeout(dsi + DSI_SEQ_STATUS, v, !(v & DSI_SEQ_HS_DONE), 10, 50000))
		drm_warn(&vd->drm, "DSI sequencer did not go idle (0x%08x)\n", v);
	writel(lanes == 3 ? 0xa30000a4 : 0xa30000a2, dsi + DSI_SEQ_FIFO);
	writel(0x40000019, dsi + DSI_SEQ_FIFO);
	writel(lanes == 3 ? 0x30000079 : 0x30000039, dsi + DSI_SEQ_FIFO);
	writel(0xa6002000, dsi + DSI_SEQ_FIFO);
	writel(0x18000001, dsi + DSI_SEQ_FIFO);
	writel(0xffffffff, dsi + DSI_SEQ_COMMIT);
	if (readl_poll_timeout(dsi + DSI_SEQ_STATUS, v, v & DSI_SEQ_HS_DONE, 10, 50000))
		drm_warn(&vd->drm, "DSI blanking packet not sent (0x%08x)\n", v);
	writel(0xffffffff, dsi + DSI_SEQ_CLEAR);
	writel(DSI_SEQ_HS_DONE, dsi + DSI_SEQ_ACK);
	writel(12, dsi + DSI_SEQ_MODE);
	readl(dsi + DSI_SEQ_MODE);
	writel(0, dsi + DSI_START);
	readl(dsi + DSI_START);
}

/* ksceDsiDisableHead after its blanking packet */
static void vita_dsi_head_off(struct vita_display *vd, void __iomem *dsi, int lanes)
{
	u32 v;
	int i;

	writel(0, dsi + DSI_INT_ENABLE);
	if (readl_poll_timeout(dsi + DSI_BUSY, v, !(v & 0xf), 10, 100000))
		drm_warn(&vd->drm, "DSI still busy (0x%x)\n", v);
	writel(0xffffffff, dsi + DSI_SEQ_CLEAR);
	for (i = 0; i <= lanes; i++)
		writel(1, dsi + DSI_LANE(i));
	writel(0, dsi + DSI_PHY_LANES);
	writel(1, dsi + DSI_PHY_STARTCNTRL);
	readl(dsi + 0x410);
}

/* ------------------------------------------------------------------ */
/* IFTU0 (SceLowio ksceIftuEnable, SetInputFrameBuffer, SetMergeSetting) */

/* SceDisplay's CSC tables for the OLED head (display.elf 0x810097d0, 0x810099ac) */
static const u32 oled_csc1[15] = {
	0, 0x202, 0x3ff, 0, 0, 0, 0x200, 0, 0x326, 0x200, 0xfa1, 0xf11, 0x200, 0x3b6, 0,
};

static const u32 oled_csc2[15] = {
	0, 0, 0x3ff, 0, 0x3ff, 0, 0x200, 0, 0, 0, 0x200, 0, 0, 0, 0x200,
};

/*
 * IFTU1's, as the Vita OS sets them at resume (DevKit 3.65, emulator): plane a scaled into
 * 16-235 without an offset, plane b (opaque, blank) adding the offset of 16, merge mode 2
 */
static const u32 hdmi_csc1[15] = {
	0x40, 0x202, 0, 0, 0, 0, 0x254, 0, 0x395, 0x254, 0xf93, 0xef0, 0x254, 0x439, 0,
};

static const u32 hdmi_csc2_a[15] = {
	0, 0, 0x3ac, 0, 0x3ac, 0, 0x1b7, 0, 0, 0, 0x1b7, 0, 0, 0, 0x1b7,
};

static const u32 hdmi_csc2_b[15] = {
	0x40, 0x40, 0x3ac, 0x40, 0x3ac, 0x40, 0x1b7, 0, 0, 0, 0x1b7, 0, 0, 0, 0x1b7,
};

static void vita_iftu_set_alpha(void __iomem *p, u32 alpha)
{
	if (alpha == 0x100) {
		writel(0, p + IFTU_ALPHA);
		writel(1, p + IFTU_OPAQUE);
	} else {
		writel(alpha, p + IFTU_ALPHA);
		writel(0, p + IFTU_OPAQUE);
	}
}

static void vita_iftu_blank_bank_sized(void __iomem *bank, u32 width, u32 height)
{
	writel(1, bank + BANK_BLANK);
	writel(IFTU_FMT_RGBA, bank + BANK_FORMAT);
	writel(width, bank + BANK_WIDTH);
	writel(height, bank + BANK_HEIGHT);
	writel(0, bank + 0x60);
	writel(0, bank + 0x64);
	writel(0, bank + 0x68);
	writel(0, bank + 0x6c);
	writel(0x10000, bank + BANK_SRC_W);
	writel(0x10000, bank + BANK_SRC_H);
}

/* A plane's two CSC matrices; csc2 (+0x130) carries the clamps */
static void vita_iftu_set_csc(void __iomem *p, const u32 *csc1, const u32 *csc2)
{
	int i;

	writel(csc1[0], p + 0x104);
	writel(csc1[1], p + 0x108);
	for (i = 0; i < 9; i++)
		writel(csc1[6 + i], p + 0x10c + 4 * i);
	writel(csc2[0], p + 0x130);
	writel(csc2[1], p + 0x134);
	for (i = 0; i < 9; i++)
		writel(csc2[6 + i], p + 0x138 + 4 * i);
	for (i = 0; i < 4; i++)
		writel(csc2[2 + i], p + 0x15c + 4 * i);
	/* Ensure CSC is enabled even after a cold bring-up or standby reset */
	writel(1, p + 0x100);
	mb();
}

/*
 * ksceIftuEnable's plane registers: interrupts, update period, both CSC matrices, no
 * background, the alpha, and both banks blank at the head's size
 */
static void vita_iftu_plane_regs_irq(void __iomem *p, const u32 *csc1, const u32 *csc2,
				     u32 alpha, u32 width, u32 height, bool enable_irq)
{
	int b;

	writel(enable_irq ? 0x108 : 0, p + IFTU_INT_ENABLE);
	writel(1, p + IFTU_PERIOD);
	vita_iftu_set_csc(p, csc1, csc2);
	writel(0, p + 0x80);
	writel(0, p + 0x84);
	writel(0, p + 0x88);
	vita_iftu_set_alpha(p, alpha);
	for (b = 0; b < 2; b++) {
		void __iomem *bank = p + IFTU_BANK(b);

		writel(IFTU_OUT_FORMAT, bank + BANK_OUT_FORMAT);
		writel(width, bank + BANK_OUT_WIDTH);
		writel(height, bank + BANK_OUT_HEIGHT);
		vita_iftu_blank_bank_sized(bank, width, height);
	}
}

static void vita_iftu_plane_regs(void __iomem *p, const u32 *csc1, const u32 *csc2,
				 u32 alpha, u32 width, u32 height)
{
	vita_iftu_plane_regs_irq(p, csc1, csc2, alpha, width, height, true);
}

static void vita_iftu_plane_off(void __iomem *p)
{
	writel(1, p + IFTU_BANK(0) + BANK_BLANK);
	writel(1, p + IFTU_BANK(1) + BANK_BLANK);
	writel(0, p + IFTU_KICK);
	writel(0, p + IFTU_INT_STATUS);
	readl(p + IFTU_INT_STATUS);
	mb();
}

static void vita_iftu_irqs_enable(struct vita_display *vd)
{
	int i;

	for (i = 0; i < 2; i++) {
		if (vd->iftu_irq[i] > 0 && !vd->iftu_irq_enabled[i]) {
			enable_irq(vd->iftu_irq[i]);
			vd->iftu_irq_enabled[i] = true;
		}
	}
}

static void vita_iftu_irqs_disable(struct vita_display *vd)
{
	int i;

	for (i = 0; i < 2; i++) {
		if (vd->iftu_irq[i] > 0 && vd->iftu_irq_enabled[i]) {
			disable_irq(vd->iftu_irq[i]);
			vd->iftu_irq_enabled[i] = false;
		}
	}
}

static void vita_hdmi_iftu_irqs_enable(struct vita_display *vd)
{
	int i;

	for (i = 0; i < 2; i++) {
		if (vd->hdmi_iftu_irq[i] > 0 && !vd->hdmi_iftu_irq_enabled[i]) {
			enable_irq(vd->hdmi_iftu_irq[i]);
			vd->hdmi_iftu_irq_enabled[i] = true;
		}
	}
}

static void vita_hdmi_iftu_irqs_disable(struct vita_display *vd)
{
	int i;

	for (i = 0; i < 2; i++) {
		if (vd->hdmi_iftu_irq[i] > 0 && vd->hdmi_iftu_irq_enabled[i]) {
			disable_irq(vd->hdmi_iftu_irq[i]);
			vd->hdmi_iftu_irq_enabled[i] = false;
		}
	}
}

/*
 * SceIftu's plane interrupt handler (lowio.skprx FUN_810057d4): acknowledge
 * +0x50 and +0x40 under the plane spinlock with a barrier.
 */
static irqreturn_t vita_iftu_irq(int irq, void *arg)
{
	struct vita_iftu_irq_ctx *ctx = arg;
	struct vita_display *vd = ctx->vd;
	unsigned long flags;
	u32 status;
	bool need_recover = false;
	bool dump_now = false;
	u32 d_status = 0, d_bank_live = 0, d_int_en = 0, d_period = 0;
	u32 d_ctl = 0, d_merge = 0, d_sel0 = 0, d_sel1 = 0;
	u32 d_dsi_sts = 0, d_dsi_line = 0;
	u32 d_b0_blank = 0, d_b1_blank = 0, d_b0_paddr = 0, d_b1_paddr = 0;
	u32 d_b0_out_wh = 0, d_b1_out_wh = 0;

	spin_lock_irqsave(ctx->lock, flags);
	status = readl(ctx->base + IFTU_INT_STATUS);
	if (status & ~0x108u) {
		ctx->err_total++;
		ctx->last_err_status = status;
		ctx->last_err_bank_live = readl(ctx->base + IFTU_BANK_LIVE);
		ctx->last_err_int_en = readl(ctx->base + IFTU_INT_ENABLE);
		ctx->last_err_period = readl(ctx->base + IFTU_PERIOD);
		ctx->last_err_b0_blank = readl(ctx->base + IFTU_BANK(0) + BANK_BLANK);
		ctx->last_err_b1_blank = readl(ctx->base + IFTU_BANK(1) + BANK_BLANK);
		ctx->last_err_b0_paddr = readl(ctx->base + IFTU_BANK(0) + BANK_PADDR);
		ctx->last_err_b1_paddr = readl(ctx->base + IFTU_BANK(1) + BANK_PADDR);
		ctx->last_err_b0_out_wh =
			(readl(ctx->base + IFTU_BANK(0) + BANK_OUT_WIDTH) << 16) |
			(readl(ctx->base + IFTU_BANK(0) + BANK_OUT_HEIGHT) & 0xffff);
		ctx->last_err_b1_out_wh =
			(readl(ctx->base + IFTU_BANK(1) + BANK_OUT_WIDTH) << 16) |
			(readl(ctx->base + IFTU_BANK(1) + BANK_OUT_HEIGHT) & 0xffff);
		if (ctx->ctl) {
			ctx->last_err_ctl = readl(ctx->ctl + IFTUC_CONTROL);
			ctx->last_err_merge = readl(ctx->ctl + IFTUC_MERGE);
			ctx->last_err_sel0 = readl(ctx->ctl + IFTUC_SELECT(PLANE_A));
			ctx->last_err_sel1 = readl(ctx->ctl + IFTUC_SELECT(PLANE_B));
		}
		if (ctx->dsi) {
			ctx->last_err_dsi_sts = readl(ctx->dsi + DSI_INT_STATUS);
			ctx->last_err_dsi_line = readl(ctx->dsi + DSI_LINE);
		}
		if (!ctx->first_err_dumped) {
			ctx->first_err_dumped = true;
			dump_now = true;
			d_status = ctx->last_err_status;
			d_bank_live = ctx->last_err_bank_live;
			d_int_en = ctx->last_err_int_en;
			d_period = ctx->last_err_period;
			d_ctl = ctx->last_err_ctl;
			d_merge = ctx->last_err_merge;
			d_sel0 = ctx->last_err_sel0;
			d_sel1 = ctx->last_err_sel1;
			d_dsi_sts = ctx->last_err_dsi_sts;
			d_dsi_line = ctx->last_err_dsi_line;
			d_b0_blank = ctx->last_err_b0_blank;
			d_b1_blank = ctx->last_err_b1_blank;
			d_b0_paddr = ctx->last_err_b0_paddr;
			d_b1_paddr = ctx->last_err_b1_paddr;
			d_b0_out_wh = ctx->last_err_b0_out_wh;
			d_b1_out_wh = ctx->last_err_b1_out_wh;
		}
	}
	writel(0, ctx->base + IFTU_KICK);
	writel(0, ctx->base + IFTU_INT_STATUS);
	readl(ctx->base + IFTU_INT_STATUS);
	mb();
	if (READ_ONCE(vd->suspending)) {
		ctx->err_streak = 0;
	} else if (status & ~0x108u) {
		unsigned long now = jiffies;

		if (ctx->last_err_jiffies &&
		    time_after(now, ctx->last_err_jiffies + msecs_to_jiffies(200)))
			ctx->err_streak = 0;
		ctx->last_err_jiffies = now;
		ctx->err_streak++;
		if (ctx->err_streak >= 3) {
			ctx->err_streak = 0;
			if (ctx->is_hdmi)
				WRITE_ONCE(vd->iftu_recover_hdmi, true);
			else
				WRITE_ONCE(vd->iftu_recover_oled, true);
			need_recover = true;
		}
	} else {
		ctx->err_streak = 0;
	}
	spin_unlock_irqrestore(ctx->lock, flags);

	if (dump_now)
		dev_warn(vd->drm.dev,
			 "%s: first err status=%#x live=%#x ie=%#x per=%#x ctl=%#x merge=%#x sel=%u/%u dsi_sts=%#x dsi_line=%u b0=%#x(bl=%u,%ux%u) b1=%#x(bl=%u,%ux%u)\n",
			 ctx->name, d_status, d_bank_live, d_int_en, d_period, d_ctl,
			 d_merge, d_sel0, d_sel1, d_dsi_sts,
			 ((d_dsi_line >> 16) & 0x1fff) - 1, d_b0_paddr, d_b0_blank,
			 d_b0_out_wh >> 16, d_b0_out_wh & 0xffff, d_b1_paddr, d_b1_blank,
			 d_b1_out_wh >> 16, d_b1_out_wh & 0xffff);
	else if (status & ~0x108u)
		dev_warn_ratelimited(vd->drm.dev, "%s: int status 0x%08x\n",
				     ctx->name, status);
	if (need_recover)
		schedule_delayed_work(&vd->iftu_recover_work, 0);
	return IRQ_HANDLED;
}

/*
 * ksceIftuSetInputFrameBuffer: fill the bank that is not being scanned and
 * select it; the plane switches at the next frame. NULL or paddr[0]==0 blanks the plane.
 * Must be called with the head's IFTU spinlock held (IRQs disabled).
 */
static void vita_iftu_flip_bank(void __iomem *p, void __iomem *ctl, int plane, int *last_bank,
				const struct vita_scanout *s, u32 blank_w, u32 blank_h,
				u32 step_x, u32 step_y)
{
	int live = (readl(p + IFTU_BANK_LIVE) & 3) >> 1, bank;
	void __iomem *b;

	if (*last_bank == live) {
		bank = live ^ 1;
	} else if (readl(p + IFTU_BANK_LIVE) & 1) {
		writel(live, ctl + IFTUC_SELECT(plane));
		*last_bank = live;
		bank = ((readl(p + IFTU_BANK_LIVE) & 3) >> 1) ^ 1;
	} else {
		bank = live;
	}
	b = p + IFTU_BANK(bank);

	if (!s || !s->paddr[0]) {
		writel(IFTU_OUT_FORMAT, b + BANK_OUT_FORMAT);
		vita_iftu_blank_bank_sized(b, blank_w, blank_h);
	} else {
		/*
		 * Silicon-verified on IFTU0: BGRX8888_MULT (0x2000) bypasses both
		 * CSC1 and CSC2 for planar YUV420 input, producing wrong colors.
		 * Non-MULT BGRX8888 (0x10) enables CSC1 (0x104..0x12c) for YUV420.
		 */
		writel(s->format == IFTU_FMT_YCBCR420 ? IFTU_FMT_RGBA : IFTU_OUT_FORMAT,
		       b + BANK_OUT_FORMAT);
		writel(s->format, b + BANK_FORMAT);
		writel(s->width, b + BANK_WIDTH);
		writel(s->height, b + BANK_HEIGHT);
		writel(s->leftover, b + BANK_LEFTOVER);
		writel(s->chroma_align, b + 0x58);
		writel(s->paddr[0], b + BANK_PADDR);
		writel(s->paddr[1], b + 0x04);
		writel(s->paddr[2], b + 0x08);
		writel(0, b + 0x20);
		writel(0, b + 0x24);
		writel(0, b + 0x28);
		writel(0, b + 0x60);
		writel(0, b + 0x64);
		writel(0, b + 0x68);
		writel(0, b + 0x6c);
		writel(step_x, b + BANK_SRC_W);
		writel(step_y, b + BANK_SRC_H);
		writel(s->dst_x, b + 0xc8);
		writel(s->dst_y, b + 0xcc);
		writel(0, b + 0xd0);
		writel(0, b + 0xd4);
		writel(0, b + BANK_BLANK);
	}
	writel(bank, ctl + IFTUC_SELECT(plane));
	*last_bank = bank;
	if (readl(p + IFTU_PERIOD) != 1)
		writel(3, p + IFTU_KICK);
	mb();
}

static u32 vita_iftu_step(u32 src, u32 dst)
{
	return src == dst ? 0x10000 : (src << 16) / dst;
}

/* IFTU1 plane a: the scanout's last frame scaled to 720p, or blank. Under hdmi_lock. */
static void vita_hdmi_show(struct vita_display *vd, bool on)
{
	struct vita_scanout scaled;
	const struct vita_scanout *s = on && vd->scan.paddr[0] ? &vd->scan : NULL;
	u32 step_x = vd->hdmi_step[0], step_y = vd->hdmi_step[1];

	if (s) {
		u32 dw = s->dst_w ? s->dst_w : OLED_WIDTH;
		u32 dh = s->dst_h ? s->dst_h : OLED_HEIGHT;
		u32 hdw = max_t(u32, 1, (dw * HDMI_WIDTH + OLED_WIDTH / 2) / OLED_WIDTH);
		u32 hdh = max_t(u32, 1, (dh * HDMI_HEIGHT + OLED_HEIGHT / 2) / OLED_HEIGHT);

		scaled = *s;
		scaled.dst_x = (s->dst_x * HDMI_WIDTH) / OLED_WIDTH;
		scaled.dst_y = (s->dst_y * HDMI_HEIGHT) / OLED_HEIGHT;
		if (scaled.dst_x + hdw > HDMI_WIDTH)
			hdw = HDMI_WIDTH - scaled.dst_x;
		if (scaled.dst_y + hdh > HDMI_HEIGHT)
			hdh = HDMI_HEIGHT - scaled.dst_y;
		scaled.dst_w = hdw;
		scaled.dst_h = hdh;
		step_x = vita_iftu_step(s->width, hdw);
		step_y = vita_iftu_step(s->height, hdh);
		s = &scaled;
	}

	vita_iftu_flip_bank(vd->hdmi_iftu, vd->hdmi_iftuc, PLANE_A, &vd->hdmi_last_bank,
			    s, HDMI_WIDTH, HDMI_HEIGHT, step_x, step_y);
}

static void vita_hdmi_show_b(struct vita_display *vd, bool on)
{
	struct vita_scanout scaled;
	const struct vita_scanout *s = on && vd->scan_b.paddr[0] ? &vd->scan_b : NULL;
	u32 step_x = vd->hdmi_step[0], step_y = vd->hdmi_step[1];
	u32 merge = s ? vd->hdmi_merge_b : 2;

	if (s) {
		u32 dw = s->dst_w ? s->dst_w : OLED_WIDTH;
		u32 dh = s->dst_h ? s->dst_h : OLED_HEIGHT;
		u32 hdw = max_t(u32, 1, (dw * HDMI_WIDTH + OLED_WIDTH / 2) / OLED_WIDTH);
		u32 hdh = max_t(u32, 1, (dh * HDMI_HEIGHT + OLED_HEIGHT / 2) / OLED_HEIGHT);

		scaled = *s;
		scaled.dst_x = (s->dst_x * HDMI_WIDTH) / OLED_WIDTH;
		scaled.dst_y = (s->dst_y * HDMI_HEIGHT) / OLED_HEIGHT;
		if (scaled.dst_x + hdw > HDMI_WIDTH)
			hdw = HDMI_WIDTH - scaled.dst_x;
		if (scaled.dst_y + hdh > HDMI_HEIGHT)
			hdh = HDMI_HEIGHT - scaled.dst_y;
		scaled.dst_w = hdw;
		scaled.dst_h = hdh;
		step_x = vita_iftu_step(s->width, hdw);
		step_y = vita_iftu_step(s->height, hdh);
		s = &scaled;
	}

	vita_iftu_set_alpha(vd->hdmi_iftu_b, s ? vd->hdmi_alpha_b : 0x100);
	writel(merge, vd->hdmi_iftuc + IFTUC_MERGE);
	writel(readl(vd->hdmi_iftuc + IFTUC_CONTROL) | BIT(0), vd->hdmi_iftuc + IFTUC_CONTROL);
	vita_iftu_flip_bank(vd->hdmi_iftu_b, vd->hdmi_iftuc, PLANE_B, &vd->hdmi_last_bank_b,
			    s, HDMI_WIDTH, HDMI_HEIGHT, step_x, step_y);
}

/*
 * The scanout plane, and while the HDMI CRTC is on IFTU1's plane a as well.
 * IFTU1 runs on DSI1's 720p timing, not the OLED's vblank: it takes the new
 * bank at its own next frame.
 */
static void vita_iftu_flip(struct vita_display *vd, int plane, const struct vita_scanout *s)
{
	unsigned long flags;
	u32 dw = s && s->dst_w ? s->dst_w : OLED_WIDTH;
	u32 dh = s && s->dst_h ? s->dst_h : OLED_HEIGHT;
	u32 step_x = s && s->paddr[0] ? vita_iftu_step(s->width, dw) : 0x10000;
	u32 step_y = s && s->paddr[0] ? vita_iftu_step(s->height, dh) : 0x10000;

	spin_lock_irqsave(&vd->iftu_lock, flags);
	vita_iftu_flip_bank(vd->iftu[plane], vd->iftuc, plane, &vd->last_bank[plane], s,
			    OLED_WIDTH, OLED_HEIGHT, step_x, step_y);
	spin_unlock_irqrestore(&vd->iftu_lock, flags);
	if (!vd->hdmi)
		return;
	if (plane == vd->scanout_plane) {
		spin_lock_irqsave(&vd->hdmi_lock, flags);
		if (s)
			vd->scan = *s;
		else
			memset(&vd->scan, 0, sizeof(vd->scan));
		if (vd->hdmi_on)
			vita_hdmi_show(vd, true);
		spin_unlock_irqrestore(&vd->hdmi_lock, flags);
	} else if (plane == PLANE_B) {
		spin_lock_irqsave(&vd->hdmi_lock, flags);
		if (s)
			vd->scan_b = *s;
		else
			memset(&vd->scan_b, 0, sizeof(vd->scan_b));
		if (vd->hdmi_on)
			vita_hdmi_show_b(vd, true);
		spin_unlock_irqrestore(&vd->hdmi_lock, flags);
	}
}

/* The PS TV's scanout: IFTU1 plane a, scaled to 1280x720, or blank */
static void vita_tv_flip(struct vita_display *vd, const struct vita_scanout *s)
{
	unsigned long flags;
	u32 dw = s && s->dst_w ? s->dst_w : HDMI_WIDTH;
	u32 dh = s && s->dst_h ? s->dst_h : HDMI_HEIGHT;
	u32 step_x = s && s->paddr[0] ? vita_iftu_step(s->width, dw) : 0x10000;
	u32 step_y = s && s->paddr[0] ? vita_iftu_step(s->height, dh) : 0x10000;

	spin_lock_irqsave(&vd->hdmi_lock, flags);
	if (s)
		vd->scan = *s;
	else
		memset(&vd->scan, 0, sizeof(vd->scan));
	vita_iftu_flip_bank(vd->hdmi_iftu, vd->hdmi_iftuc, PLANE_A, &vd->hdmi_last_bank, s,
			    HDMI_WIDTH, HDMI_HEIGHT, step_x, step_y);
	spin_unlock_irqrestore(&vd->hdmi_lock, flags);
}

/* The PS TV's overlay plane: IFTU1 plane b with partial rect, scaling, and alpha blend */
static void vita_tv_flip_b(struct vita_display *vd, const struct vita_scanout *s,
			   u32 alpha, u32 merge)
{
	unsigned long flags;
	u32 dw = s && s->dst_w ? s->dst_w : HDMI_WIDTH;
	u32 dh = s && s->dst_h ? s->dst_h : HDMI_HEIGHT;
	u32 step_x = s && s->paddr[0] ? vita_iftu_step(s->width, dw) : 0x10000;
	u32 step_y = s && s->paddr[0] ? vita_iftu_step(s->height, dh) : 0x10000;

	spin_lock_irqsave(&vd->hdmi_lock, flags);
	if (s)
		vd->scan_b = *s;
	else
		memset(&vd->scan_b, 0, sizeof(vd->scan_b));
	vd->hdmi_alpha_b = alpha;
	vd->hdmi_merge_b = merge;
	vita_iftu_set_alpha(vd->hdmi_iftu_b, alpha);
	writel(merge, vd->hdmi_iftuc + IFTUC_MERGE);
	writel(readl(vd->hdmi_iftuc + IFTUC_CONTROL) | BIT(0), vd->hdmi_iftuc + IFTUC_CONTROL);
	vita_iftu_flip_bank(vd->hdmi_iftu_b, vd->hdmi_iftuc, PLANE_B, &vd->hdmi_last_bank_b, s,
			    HDMI_WIDTH, HDMI_HEIGHT, step_x, step_y);
	spin_unlock_irqrestore(&vd->hdmi_lock, flags);
}

/* ------------------------------------------------------------------ */
/* The panel over SPI2 (oled.elf 3.65) */

static int vita_spi_wait(struct vita_display *vd, unsigned int reg, u32 *v, bool empty)
{
	int ret;

	if (empty)
		ret = readl_poll_timeout(vd->spi + reg, *v, !*v, 1, 20000);
	else
		ret = readl_poll_timeout(vd->spi + reg, *v, *v != SPI_TX_FULL, 1, 20000);
	if (ret)
		drm_warn_once(&vd->drm, "SPI2 +0x%02x stuck at 0x%x\n", reg, *v);
	return ret;
}

static void vita_spi_drain(struct vita_display *vd)
{
	int n = 256;

	while (readl(vd->spi + SPI_RX_LEVEL) && n--)
		readl(vd->spi + SPI_RX);
}

/* The start of an SPI2 transaction: gate on, RX drained, run */
static void vita_spi_begin(struct vita_display *vd)
{
	perv_rmw(vd, vd->gate + PERV_SPI2, 0, 1);
	vita_spi_drain(vd);
	writel(0x30001, vd->spi + SPI_MODE);
	writel(1, vd->spi + SPI_RUN);
	vd->spi_bits = 0;
	vd->spi_nbits = 0;
}

/* One frame of nbits, LSB first, into 16-bit TX words */
static void vita_spi_bits(struct vita_display *vd, u32 frame, unsigned int nbits)
{
	u32 v;

	vd->spi_bits |= frame << vd->spi_nbits;
	vd->spi_nbits += nbits;
	while (vd->spi_nbits >= 16) {
		vita_spi_wait(vd, SPI_TX_LEVEL, &v, false);
		writel(vd->spi_bits & 0xffff, vd->spi + SPI_TX);
		vd->spi_bits >>= 16;
		vd->spi_nbits -= 16;
	}
}

/* One 9-bit frame: D/CX and a byte */
static void vita_spi_frame(struct vita_display *vd, u32 frame)
{
	vita_spi_bits(vd, frame, 9);
}

/* Zero frames (DCS NOPs) up to a word boundary, and all of it sent */
static void vita_spi_flush(struct vita_display *vd)
{
	u32 v;

	while (vd->spi_nbits)
		vita_spi_frame(vd, 0);
	vita_spi_wait(vd, SPI_TX_LEVEL, &v, true);
}

static void vita_spi_stop(struct vita_display *vd)
{
	u32 v;

	writel(0, vd->spi + SPI_RUN);
	if (readl_poll_timeout(vd->spi + SPI_RUN, v, !(v & 1), 1, 20000))
		drm_warn_once(&vd->drm, "SPI2 did not stop\n");
}

/* SceOled's FUN_81000098: RX drained, stopped, gate off */
static void vita_spi_end(struct vita_display *vd)
{
	vita_spi_drain(vd);
	vita_spi_stop(vd);
	writel(0x30001, vd->spi + SPI_MODE);
	readl(vd->spi + SPI_MODE);
	perv_rmw(vd, vd->gate + PERV_SPI2, 1, 0);
}

/* SceOledForDriver_2F0C4B67: one DCS command and its parameters */
static void vita_oled_cmd(struct vita_display *vd, u8 cmd, const u8 *data, unsigned int len)
{
	vita_spi_begin(vd);
	vita_spi_frame(vd, bitrev8(cmd) << 1);
	while (len--)
		vita_spi_frame(vd, bitrev8(*data++) << 1 | 1);
	vita_spi_flush(vd);
	vita_spi_end(vd);
}

/*
 * SceOled's command scripts: {cmd, len, data...}; cmd 0x0D is "wait len
 * frames", 0xFF ends. SceOled waits frames on the vblank or 16 ms apart.
 */
#define OLED_DELAY	0x0d
#define OLED_END	0xff

static void vita_oled_script(struct vita_display *vd, const u8 *s)
{
	while (*s != OLED_END) {
		if (*s == OLED_DELAY)
			msleep(DIV_ROUND_UP(s[1] * OLED_FRAME_US, 1000));
		else
			vita_oled_cmd(vd, s[0], s + 2, s[1]);
		s += 2 + (*s == OLED_DELAY ? 0 : s[1]);
	}
}

/* oled.elf 0x81001dd0: the first configuration script */
static const u8 oled_init1[] = {
	0xf0, 2, 0x5a, 0x5a,
	0xf1, 2, 0x5a, 0x5a,
	0xb0, 1, 0x02,
	0xf3, 1, 0x3b,
	0xf4, 4, 0x33, 0x42, 0x00, 0x08,
	0xf5, 5, 0x00, 0x06, 0x26, 0x35, 0x03,
	0xf6, 1, 0x02,
	0xc6, 10, 0x0b, 0x00, 0x00, 0x3c, 0x00, 0x22, 0x00, 0x00, 0x00, 0x00,
	0xf7, 1, 0x20,
	OLED_END,
};

/* 0x81001a88: the second script for DDB ids other than 4 */
static const u8 oled_init2[] = {
	0xf5, 5, 0x00, 0x06, 0x27, 0x35, 0x03,
	0xb2, 4, 0x06, 0x06, 0x06, 0x06,
	0xb1, 3, 0x07, 0x00, 0x10,
	0xf8, 19, 0x7f, 0x7a, 0x89, 0x67, 0x26, 0x38, 0x00, 0x00, 0x09, 0x67,
		  0x70, 0x88, 0x7a, 0x76, 0x05, 0x09, 0x23, 0x23, 0x23,
	OLED_END,
};

/* 0x81001d88: the second script for DDB id 4 */
static const u8 oled_init2_id4[] = {
	0xb2, 4, 0x0b, 0x0b, 0x0b, 0x0b,
	0xb1, 3, 0x07, 0x00, 0x16,
	0xf8, 19, 0x7f, 0x7a, 0x89, 0x67, 0x26, 0x38, 0x00, 0x00, 0x09, 0x67,
		  0x70, 0x88, 0x7a, 0x76, 0x05, 0x09, 0x23, 0x23, 0x23,
	OLED_END,
};

/* ksceOledDisplayOn: 4 frames, sleep out, 13 frames, display on, 1 frame */
static const u8 oled_on[] = {
	OLED_DELAY, 4, 0x11, 0, OLED_DELAY, 13, 0x29, 0, OLED_DELAY, 1, OLED_END,
};

/* ksceOledDisplayOff (0x81001a70): display off, 1 frame, sleep in, 6 frames */
static const u8 oled_off[] = {
	0x28, 0, OLED_DELAY, 1, 0x10, 0, OLED_DELAY, 6, OLED_END,
};

/*
 * ksceLcdDisplayOn (lcd.elf FUN_81000b78): 0x81001b68 with the colour-space
 * (C9, 0x81001aa8) and B8 (0x81001b50) tables of mode 0 before display on
 */
static const u8 lcd_on[] = {
	OLED_DELAY, 4, 0x11, 0, OLED_DELAY, 13,
	0xb0, 1, 0x00,
	0xc0, 7, 0x03, 0x1f, 0x02, 0x23, 0x02, 0x07, 0x07,
	0xb0, 1, 0x03,
	0xb0, 1, 0x04, 0xc9, 1, 0x00, 0xb0, 1, 0x03,
	0xb0, 1, 0x00, 0xb8, 5, 0x00, 0x1a, 0x18, 0x02, 0x40, 0xb0, 1, 0x03,
	0x29, 0, OLED_DELAY, 1, OLED_END,
};

/* ksceLcdDisplayOff (0x81001b30): display off, 8 frames, sleep in, 6 frames */
static const u8 lcd_off[] = {
	0x28, 0, OLED_DELAY, 8, 0x10, 0, OLED_DELAY, 6, OLED_END,
};

/* ksceLcdSetBrightness's backlight levels (0x81001b00), as the OLED's 17 gamma rows */
static const u8 lcd_bl_levels[17] = {
	0x1f, 0x25, 0x2b, 0x32, 0x3a, 0x43, 0x4d, 0x58, 0x64,
	0x72, 0x81, 0x93, 0xa6, 0xb6, 0xcb, 0xe3, 0xff,
};

#define LCD_BL_LEVEL	0x05
#define LCD_BL_ON	0x0e

/*
 * Gamma rows for ksceOledSetBrightness, brightest first (0x81001e00; DDB id 5:
 * 0x81001c20; id 4: 0x81001ab8), and the ELVSS (B2) value per row
 * (0x81001f88, id 5 0x81001db0; id 4 has none).
 */
static const u8 oled_gamma[17][21] = {
	{ 0x9f, 0x9f, 0xbe, 0xcf, 0xd7, 0xc9, 0xc2, 0xcb, 0xbb, 0xe1, 0xe3, 0xde, 0xd6, 0xd0, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x9c, 0x9c, 0xba, 0xd0, 0xd8, 0xcb, 0xc3, 0xcb, 0xbb, 0xe2, 0xe4, 0xdf, 0xd6, 0xce, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x99, 0x99, 0xb6, 0xd1, 0xd9, 0xcc, 0xc3, 0xcb, 0xbc, 0xe2, 0xe4, 0xdf, 0xd6, 0xcc, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x95, 0x95, 0xb1, 0xd2, 0xd9, 0xcc, 0xc4, 0xcd, 0xbe, 0xe2, 0xe3, 0xdf, 0xd7, 0xcc, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x93, 0x93, 0xaf, 0xd3, 0xda, 0xcd, 0xc5, 0xcd, 0xbe, 0xe2, 0xe3, 0xdf, 0xd6, 0xca, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x91, 0x91, 0xac, 0xd3, 0xda, 0xce, 0xc5, 0xcd, 0xbe, 0xe3, 0xe3, 0xe0, 0xd7, 0xca, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x8f, 0x8f, 0xaa, 0xd4, 0xdb, 0xce, 0xc6, 0xcd, 0xbf, 0xe3, 0xe3, 0xe1, 0xd7, 0xca, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x8d, 0x8d, 0xa7, 0xd5, 0xdb, 0xcf, 0xc6, 0xce, 0xc0, 0xe4, 0xe4, 0xe1, 0xd7, 0xc8, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x8b, 0x8b, 0xa5, 0xd5, 0xdb, 0xcf, 0xc7, 0xce, 0xc0, 0xe3, 0xe3, 0xe1, 0xd8, 0xc7, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x89, 0x89, 0xa2, 0xd5, 0xdb, 0xcf, 0xc8, 0xcf, 0xc2, 0xe3, 0xe3, 0xe1, 0xd9, 0xc7, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x87, 0x86, 0x9f, 0xd6, 0xdd, 0xd1, 0xc7, 0xce, 0xc1, 0xe4, 0xe3, 0xe2, 0xd9, 0xc6, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x84, 0x83, 0x9b, 0xd7, 0xde, 0xd2, 0xc8, 0xce, 0xc2, 0xe4, 0xe3, 0xe2, 0xd9, 0xc3, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x82, 0x81, 0x99, 0xd6, 0xdd, 0xd1, 0xca, 0xcf, 0xc3, 0xe4, 0xe3, 0xe3, 0xda, 0xc2, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x7f, 0x7e, 0x95, 0xd7, 0xde, 0xd2, 0xcb, 0xcf, 0xc5, 0xe5, 0xe3, 0xe3, 0xda, 0xbf, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x7d, 0x7c, 0x92, 0xd7, 0xdd, 0xd2, 0xcb, 0xd0, 0xc6, 0xe5, 0xe1, 0xe3, 0xda, 0xbd, 0xd3, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x79, 0x78, 0x8d, 0xd9, 0xdf, 0xd5, 0xcb, 0xcf, 0xc5, 0xe5, 0xe0, 0xe4, 0xdc, 0xb8, 0xd4, 0xfa, 0xed, 0xe6, 0x2f, 0x00, 0x2f },
	{ 0x6a, 0x68, 0x7a, 0xdc, 0xe1, 0xd8, 0xd1, 0xcf, 0xcd, 0xe6, 0xd9, 0xe3, 0xcd, 0x8c, 0xcb, 0xf0, 0x9c, 0xf9, 0x2f, 0x00, 0x2f },
};

static const u8 oled_gamma_id5[17][21] = {
	{ 0x94, 0x93, 0xb6, 0xc9, 0xd2, 0xc5, 0xb8, 0xc2, 0xb1, 0xda, 0xdc, 0xd6, 0xd2, 0xcb, 0xce, 0xf4, 0xdf, 0xdf, 0x2f, 0x00, 0x2f },
	{ 0x91, 0x90, 0xb2, 0xcc, 0xd5, 0xc8, 0xb8, 0xc0, 0xb0, 0xdb, 0xdc, 0xd7, 0xd1, 0xca, 0xce, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x8e, 0x8d, 0xae, 0xcd, 0xd6, 0xc9, 0xb8, 0xc0, 0xb0, 0xdc, 0xdc, 0xd9, 0xd1, 0xc9, 0xcd, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x8a, 0x89, 0xa9, 0xcd, 0xd6, 0xc9, 0xba, 0xc1, 0xb2, 0xdd, 0xdc, 0xda, 0xd1, 0xc6, 0xcb, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x88, 0x87, 0xa6, 0xcd, 0xd6, 0xc9, 0xbc, 0xc2, 0xb4, 0xdb, 0xdb, 0xd9, 0xd1, 0xc6, 0xcb, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x86, 0x85, 0xa4, 0xce, 0xd7, 0xca, 0xbb, 0xc1, 0xb3, 0xdb, 0xdb, 0xd9, 0xd2, 0xc6, 0xcb, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x84, 0x83, 0xa1, 0xd0, 0xd8, 0xcc, 0xbb, 0xc1, 0xb4, 0xdc, 0xdb, 0xd9, 0xd2, 0xc4, 0xca, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x82, 0x81, 0x9f, 0xd0, 0xd8, 0xcc, 0xbb, 0xc1, 0xb3, 0xdc, 0xda, 0xda, 0xd2, 0xc2, 0xc9, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x80, 0x7f, 0x9c, 0xd0, 0xd8, 0xcc, 0xbd, 0xc2, 0xb6, 0xdd, 0xda, 0xda, 0xd2, 0xc1, 0xc9, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x7e, 0x7d, 0x9a, 0xd1, 0xd8, 0xcc, 0xbc, 0xc1, 0xb5, 0xdc, 0xd9, 0xda, 0xd2, 0xbc, 0xc7, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x7c, 0x7b, 0x97, 0xd0, 0xd8, 0xcc, 0xbe, 0xc2, 0xb7, 0xdd, 0xd9, 0xdb, 0xd2, 0xbd, 0xc7, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x78, 0x77, 0x93, 0xd2, 0xd8, 0xcc, 0xbf, 0xc1, 0xb8, 0xdc, 0xd8, 0xdb, 0xd2, 0xcf, 0xc7, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x75, 0x74, 0x8f, 0xd4, 0xd9, 0xce, 0xbe, 0xc0, 0xb8, 0xde, 0xd8, 0xdc, 0xd2, 0xcf, 0xc7, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x73, 0x71, 0x8c, 0xd4, 0xdb, 0xd0, 0xbe, 0xbf, 0xb7, 0xde, 0xd7, 0xdc, 0xd2, 0xcf, 0xc7, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x71, 0x6f, 0x8a, 0xd3, 0xda, 0xce, 0xbf, 0xbe, 0xb8, 0xde, 0xd7, 0xdc, 0xd3, 0xcf, 0xc8, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x6d, 0x6b, 0x85, 0xd5, 0xdb, 0xd0, 0xc0, 0xbf, 0xba, 0xdf, 0xd5, 0xdb, 0xd3, 0x95, 0xc8, 0xf4, 0xda, 0xd0, 0x2f, 0x00, 0x2f },
	{ 0x5c, 0x5e, 0x76, 0xdc, 0xe1, 0xda, 0xbc, 0xbe, 0xbd, 0xdd, 0xd6, 0xd5, 0xe3, 0x4a, 0xdc, 0xaf, 0xb1, 0xfc, 0x2f, 0x00, 0x2f },
};

static const u8 oled_gamma_id4[17][21] = {
	{ 0x66, 0x64, 0x8f, 0xc5, 0xc4, 0xb9, 0xae, 0xaa, 0x9f, 0xd2, 0xc8, 0xc8, 0xbc, 0x90, 0xb6, 0xef, 0x5a, 0xca, 0x07, 0x00, 0x1a },
	{ 0x63, 0x60, 0x8b, 0xc4, 0xc5, 0xb9, 0xaf, 0xab, 0xa0, 0xd3, 0xc7, 0xc9, 0xbc, 0x93, 0xb6, 0xef, 0x5e, 0xca, 0x07, 0x00, 0x1a },
	{ 0x5f, 0x5c, 0x86, 0xc5, 0xc6, 0xba, 0xb0, 0xab, 0xa1, 0xd3, 0xc7, 0xc9, 0xba, 0x8b, 0xb2, 0xef, 0x4e, 0xca, 0x07, 0x00, 0x1a },
	{ 0x5b, 0x58, 0x80, 0xc6, 0xc7, 0xbc, 0xb1, 0xac, 0xa2, 0xd3, 0xc5, 0xc9, 0xba, 0x84, 0xb2, 0xef, 0x2e, 0xca, 0x07, 0x00, 0x1a },
	{ 0x58, 0x56, 0x7d, 0xc7, 0xc7, 0xbc, 0xb2, 0xab, 0xa2, 0xd2, 0xc5, 0xc9, 0xbb, 0x7f, 0xb2, 0xef, 0x1e, 0xd0, 0x07, 0x00, 0x1a },
	{ 0x57, 0x54, 0x7b, 0xc7, 0xc7, 0xbc, 0xb1, 0xab, 0xa2, 0xd2, 0xc3, 0xc9, 0xbc, 0x7e, 0xb2, 0xef, 0x1e, 0xd5, 0x07, 0x00, 0x1a },
	{ 0x54, 0x51, 0x77, 0xc9, 0xc8, 0xbf, 0xb4, 0xab, 0xa5, 0xd5, 0xc4, 0xcd, 0xc1, 0x97, 0xc3, 0xaf, 0x10, 0xcf, 0x03, 0x00, 0x15 },
	{ 0x52, 0x4f, 0x74, 0xc9, 0xc8, 0xbf, 0xb4, 0xaa, 0xa6, 0xd4, 0xc2, 0xcc, 0xc1, 0x8d, 0xc1, 0xaf, 0x10, 0xcf, 0x03, 0x00, 0x15 },
	{ 0x4f, 0x4c, 0x71, 0xca, 0xc9, 0xc0, 0xb4, 0xa9, 0xa5, 0xd5, 0xc2, 0xcd, 0xc0, 0x8a, 0xc0, 0xaf, 0x10, 0xcf, 0x03, 0x00, 0x15 },
	{ 0x4d, 0x4a, 0x6e, 0xca, 0xc8, 0xc0, 0xb5, 0xaa, 0xa6, 0xd5, 0xc0, 0xce, 0xc0, 0x82, 0xbe, 0xaf, 0x10, 0xbf, 0x03, 0x00, 0x15 },
	{ 0x4a, 0x47, 0x6a, 0xcb, 0xc9, 0xc1, 0xb5, 0xa9, 0xa6, 0xd5, 0xbe, 0xce, 0xc0, 0x82, 0xbe, 0xaf, 0x10, 0xbf, 0x03, 0x00, 0x15 },
	{ 0x47, 0x44, 0x67, 0xcc, 0xca, 0xc1, 0xb6, 0xa9, 0xa7, 0xd6, 0xbe, 0xcf, 0xc1, 0x7e, 0xbe, 0xaf, 0x10, 0xbf, 0x03, 0x00, 0x15 },
	{ 0x45, 0x42, 0x64, 0xcc, 0xc9, 0xc1, 0xb6, 0xa8, 0xa7, 0xd5, 0xbb, 0xcf, 0xbd, 0x60, 0xb7, 0xaf, 0x10, 0xbf, 0x03, 0x00, 0x15 },
	{ 0x42, 0x3f, 0x60, 0xcc, 0xc9, 0xc1, 0xb6, 0xa6, 0xa7, 0xd5, 0xb7, 0xcf, 0xbf, 0x5a, 0xb7, 0xaf, 0x10, 0xbf, 0x03, 0x00, 0x15 },
	{ 0x3e, 0x3a, 0x5a, 0xcc, 0xca, 0xc3, 0xb9, 0xa8, 0xaa, 0xd5, 0xb6, 0xd0, 0xbf, 0x53, 0xb7, 0xb0, 0x10, 0xbf, 0x03, 0x00, 0x15 },
	{ 0x3b, 0x37, 0x56, 0xcd, 0xca, 0xc3, 0xb7, 0xa4, 0xa9, 0xd5, 0xb1, 0xd0, 0xbe, 0x10, 0xb1, 0xb0, 0x10, 0xbf, 0x03, 0x00, 0x15 },
	{ 0x2a, 0x24, 0x40, 0xcd, 0xca, 0xc3, 0xb7, 0xa4, 0xa9, 0xd5, 0xb1, 0xd0, 0xbe, 0x10, 0xb1, 0xb0, 0x10, 0xbf, 0x03, 0x00, 0x15 },
};

static const u8 oled_elvss[17] = {
	0x12, 0x13, 0x14, 0x14, 0x15, 0x15, 0x15, 0x15, 0x15,
	0x15, 0x15, 0x15, 0x15, 0x15, 0x15, 0x15, 0x15,
};

#define OLED_ROWS		17
#define OLED_DEFAULT_ROW	4	/* B2 15, as the resume trace shows */

/*
 * SceOled's module start (FUN_8100012c): read_DDB_start (0xA1) with the panel
 * powered, five bytes after a command and a dummy frame. A panel answers
 * {0, 0, id, id_hi, 0xFF}. Returns 0 if it did.
 */
static int vita_oled_read_ddb(struct vita_display *vd)
{
	u32 acc = 0, v;
	unsigned int nbits = 0, n = 0, skip = 2;
	int i;

	vita_spi_begin(vd);
	vita_spi_frame(vd, bitrev8(0xa1) << 1);
	for (i = 0; i < 6; i++)
		vita_spi_frame(vd, 1);
	vita_spi_flush(vd);
	vita_spi_stop(vd);
	while (n < 5) {
		if (readl_poll_timeout(vd->spi + SPI_RX_LEVEL, v, v, 1, 20000))
			break;
		acc |= readl(vd->spi + SPI_RX) << nbits;
		for (nbits += 16; nbits > 8; nbits -= 9, acc >>= 9) {
			if (skip)
				skip--;
			else if (n < 5)
				vd->ddb[n++] = bitrev8(acc >> 1);
		}
	}
	vita_spi_end(vd);
	return n == 5 && vd->ddb[4] == 0xff && !vd->ddb[0] && !vd->ddb[1] ? 0 : -ENODEV;
}

/*
 * SceLcd's module start (FUN_81000140): read_DDB_start as a 9-bit frame, six
 * 8-bit zero dummies, 9-bit zero frames to a word boundary; the answer is the
 * first nine bits dropped, then plain bytes, most significant bit first.
 */
static int vita_lcd_read_ddb(struct vita_display *vd)
{
	u32 acc = 0, v;
	unsigned int nbits = 0, n = 0, skip = 9;
	int i;

	vita_spi_begin(vd);
	vita_spi_frame(vd, bitrev8(0xa1) << 1);
	for (i = 0; i < 6; i++)
		vita_spi_bits(vd, 0, 8);
	vita_spi_flush(vd);
	vita_spi_stop(vd);
	while (n < 5) {
		if (readl_poll_timeout(vd->spi + SPI_RX_LEVEL, v, v, 1, 20000))
			break;
		acc |= readl(vd->spi + SPI_RX) << nbits;
		nbits += 16;
		if (skip) {
			acc >>= skip;
			nbits -= skip;
			skip = 0;
		}
		for (; nbits >= 8 && n < 5; nbits -= 8, acc >>= 8)
			vd->ddb[n++] = bitrev8(acc);
	}
	vita_spi_end(vd);
	return n == 5 && vd->ddb[4] == 0xff && !vd->ddb[0] && !vd->ddb[1] ? 0 : -ENODEV;
}

/*
 * SceLcdBlSetBrightness (FUN_81000cec): on before the first level, up in steps
 * of 0x40 16 ms apart, down at once, off after level 0
 */
static void vita_lcd_backlight(struct vita_display *vd, unsigned int target)
{
	unsigned int level = vd->lcd_bl_level;

	if (!target) {
		i2c_smbus_write_byte_data(vd->lcd_bl, LCD_BL_LEVEL, 0);
		if (level)
			i2c_smbus_write_byte_data(vd->lcd_bl, LCD_BL_ON, 0);
	} else {
		if (!level)
			i2c_smbus_write_byte_data(vd->lcd_bl, LCD_BL_ON, 1);
		for (; target - level > 0x40 && target > level; level += 0x40) {
			i2c_smbus_write_byte_data(vd->lcd_bl, LCD_BL_LEVEL, level + 0x40);
			msleep(16);
		}
		i2c_smbus_write_byte_data(vd->lcd_bl, LCD_BL_LEVEL, target);
	}
	vd->lcd_bl_level = target;
}

/* SceOled's resume event 0x10003 and module start: SPI2 out of reset, set up */
static void vita_oled_spi_setup(struct vita_display *vd)
{
	perv_rmw(vd, vd->reset + PERV_SPI2, 1, 0);
	perv_rmw(vd, vd->gate + PERV_SPI2, 0, 1);
	writel(0x30001, vd->spi + SPI_MODE);
	writel(0xf, vd->spi + SPI_DIVIDER);
	writel(3, vd->spi + SPI_CONFIG);
	writel(0, vd->spi + SPI_IRQ_MASK);
	readl(vd->spi + SPI_IRQ_MASK);
	perv_rmw(vd, vd->gate + PERV_SPI2, 1, 0);
}

/* SceOled's suspend event 0x4003 */
static void vita_oled_spi_shutdown(struct vita_display *vd)
{
	perv_rmw(vd, vd->gate + PERV_SPI2, 1, 0);
	perv_rmw(vd, vd->reset + PERV_SPI2, 0, 1);
}

static void vita_panel_identify(struct vita_display *vd)
{
	int id;

	if (vd->lcd) {
		if (vita_lcd_read_ddb(vd))
			drm_warn(&vd->drm, "LCD DDB %*ph not recognised\n", 5, vd->ddb);
		else
			drm_info(&vd->drm, "LCD panel DDB %*ph\n", 5, vd->ddb);
		return;
	}

	vd->gamma = &oled_gamma[0][0];
	vd->elvss = oled_elvss;
	vd->init2 = oled_init2;
	if (vita_oled_read_ddb(vd)) {
		drm_warn(&vd->drm, "panel DDB %*ph not recognised, using the default tables\n",
			 5, vd->ddb);
		return;
	}
	id = vd->ddb[2];
	if (id == 4) {
		vd->gamma = &oled_gamma_id4[0][0];
		vd->elvss = NULL;
		vd->init2 = oled_init2_id4;
	} else if (id == 5) {
		vd->gamma = &oled_gamma_id5[0][0];
	}
	drm_info(&vd->drm, "OLED panel DDB %*ph (id %d)\n", 5, vd->ddb, id);
}

/*
 * ksceOledSetBrightness: after the panel was off, B5/B4/B3 go first; the
 * gamma row, F9 00, 26 00 and the ELVSS level follow; after the panel was
 * off, sleep out and display on follow them, as SceOled does.
 */
static void vita_oled_brightness(struct vita_display *vd, unsigned int row)
{
	static const u8 b5[] = {
		0xff, 0xef, 0x35, 0x42, 0x0d, 0xd7, 0xff, 0x07, 0xff, 0xff, 0xfd,
		0x00, 0x01, 0xff, 0x05, 0x12, 0x0f, 0xff, 0xff, 0xff, 0xff,
	};
	static const u8 b4 = 0x15, b3 = 0x00, zero = 0;
	u8 f9[22];

	if (vd->first_brightness) {
		vita_oled_cmd(vd, 0xb5, b5, sizeof(b5));
		vita_oled_cmd(vd, 0xb4, &b4, 1);
		vita_oled_cmd(vd, 0xb3, &b3, 1);
	}
	f9[0] = 1;
	memcpy(f9 + 1, vd->gamma + row * 21, 21);
	vita_oled_cmd(vd, 0xf9, f9, sizeof(f9));
	vita_oled_cmd(vd, 0xf9, &zero, 1);
	vita_oled_cmd(vd, 0x26, &zero, 1);
	if (vd->elvss)
		vita_oled_cmd(vd, 0xb2, &vd->elvss[row], 1);
	if (vd->first_brightness)
		vita_oled_script(vd, oled_on);
	vd->first_brightness = false;
	vd->row = row;
}

/*
 * SceOledForDriver_DDB1412B: supply on, 120 ms, the configuration. SceLcd's
 * start: both supplies, 20 ms; its configuration is in the display-on script.
 */
static void vita_panel_prepare(struct vita_display *vd)
{
	gpiod_direction_output(vd->power, 1);
	if (vd->lcd) {
		gpiod_direction_output(vd->power2, 1);
		msleep(20);
	} else {
		msleep(120);
		vita_oled_script(vd, oled_init1);
		vita_oled_script(vd, vd->init2);
	}
	vd->panel_prepared = true;
}

static void vita_panel_unprepare(struct vita_display *vd)
{
	if (vd->lcd)
		gpiod_direction_output(vd->power2, 0);
	gpiod_direction_output(vd->power, 0);
	vd->panel_prepared = false;
}

static int vita_backlight_update(struct backlight_device *bl)
{
	struct vita_display *vd = bl_get_data(bl);
	unsigned int level = backlight_get_brightness(bl);

	mutex_lock(&vd->panel_lock);
	vd->row = OLED_ROWS - 1 - min(level, OLED_ROWS - 1U);
	if (vd->panel_on && vd->lcd)
		vita_lcd_backlight(vd, lcd_bl_levels[OLED_ROWS - 1 - vd->row]);
	else if (vd->panel_on)
		vita_oled_brightness(vd, vd->row);
	mutex_unlock(&vd->panel_lock);
	return 0;
}

static const struct backlight_ops vita_backlight_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = vita_backlight_update,
};

/* ------------------------------------------------------------------ */
/* The head */

/* SceDisplay's display_head_enable (display.c FUN_81000c2c) and SceOled's resume */
static void vita_head_enable(struct vita_display *vd)
{
	unsigned long flags;

	perv_rmw(vd, vd->gate + PERV_IFTU, 0, 1);
	perv_rmw(vd, vd->reset + PERV_IFTU, 1, 0);
	vita_dsi_pll_on(vd);
	perv_rmw(vd, vd->gate + PERV_DSI0, 0, 0xf);
	perv_rmw(vd, vd->reset + PERV_DSI0, 7, 0);
	writel(0, vd->misc + MISC_DSI0);
	vita_dsi_enable_head(vd);

	spin_lock_irqsave(&vd->iftu_lock, flags);
	/* RGB uses CSC2 only; Plane A CSC1 uses BT.709 limited-range (hdmi_csc1) for YUV420 */
	vita_iftu_plane_regs(vd->iftu[PLANE_A], hdmi_csc1, oled_csc2, 0xff, OLED_WIDTH,
			     OLED_HEIGHT);
	writel(0, vd->iftuc + IFTUC_SELECT(PLANE_A));
	writel(0, vd->iftuc + IFTUC_CONTROL);
	writel(1, vd->iftuc + IFTUC_START);
	mb();
	vita_iftu_plane_regs(vd->iftu[PLANE_B], oled_csc1, oled_csc2, 0x100, OLED_WIDTH,
			     OLED_HEIGHT);
	writel(2, vd->iftuc + IFTUC_MERGE);
	vd->iftuc_merge = 2;
	vd->alpha_b = 0x100;
	writel(0, vd->iftuc + IFTUC_SELECT(PLANE_B));
	writel(BIT(0), vd->iftuc + IFTUC_CONTROL);
	writel(1, vd->iftuc + IFTUC_START);
	readl(vd->iftuc + IFTUC_START);
	mb();
	vd->last_bank[PLANE_A] = 0;
	vd->last_bank[PLANE_B] = 0;
	spin_unlock_irqrestore(&vd->iftu_lock, flags);
	vita_iftu_irqs_enable(vd);

	mutex_lock(&vd->panel_lock);
	vita_oled_spi_setup(vd);
	vita_panel_prepare(vd);
	mutex_unlock(&vd->panel_lock);

	vita_dsi_start_display(vd);
}

/*
 * SceDisplay's head disable (display.c FUN_81001360) and SceOled's suspend:
 * the teardown the OS gives DSI1; DSI0 gets the same so that a later enable
 * starts from the state the OS resumes from.
 */
static void vita_head_disable(struct vita_display *vd)
{
	unsigned long flags;

	spin_lock_irqsave(&vd->iftu_lock, flags);
	vita_iftu_plane_off(vd->iftu[PLANE_A]);
	vita_iftu_plane_off(vd->iftu[PLANE_B]);
	spin_unlock_irqrestore(&vd->iftu_lock, flags);
	vita_iftu_irqs_disable(vd);
	vita_dsi_blank_video(vd, vd->dsi, 2);
	msleep(42);
	vita_dsi_head_off(vd, vd->dsi, 2);
	writel(1, vd->misc + MISC_DSI0);
	perv_rmw(vd, vd->gate + PERV_DSI0, 0xf, 0);
	perv_rmw(vd, vd->reset + PERV_DSI0, 0, 7);
	vita_dsi_pll_off(vd);

	mutex_lock(&vd->panel_lock);
	vita_panel_unprepare(vd);
	vita_oled_spi_shutdown(vd);
	mutex_unlock(&vd->panel_lock);
}

/*
 * The HDMI head as the Vita OS brings it back at resume (DevKit 3.65 traced in the Vita emulator's
 * emulator): IFTU clock/reset, DSI1's PLL, clock and reset, the head, IFTU1's planes (plane a for
 * the picture, plane b opaque and blank, merge mode 2), then video. The bridge follows as
 * its own driver enables it. The boot loader starts the same at boot.
 */
static void vita_hdmi_head_enable(struct vita_display *vd)
{
	unsigned long flags;

	perv_rmw(vd, vd->gate + PERV_IFTU, 0, 1);
	perv_rmw(vd, vd->reset + PERV_IFTU, 1, 0);
	vita_pll_on(vd->baseclk + BASECLK_DSI1, hdmi_pll, 0);
	perv_rmw(vd, vd->gate + PERV_DSI1, 0, 0xf);
	perv_rmw(vd, vd->reset + PERV_DSI1, 7, 0);
	writel(0, vd->misc + MISC_DSI1);
	vita_dsi_head_on(vd, vd->hdmi_dsi, HDMI_DSI_LANES, hdmi_phy, hdmi_program,
			 ARRAY_SIZE(hdmi_program));

	spin_lock_irqsave(&vd->hdmi_lock, flags);
	vita_iftu_plane_regs(vd->hdmi_iftu, hdmi_csc1, hdmi_csc2_a, 0xff, HDMI_WIDTH,
			     HDMI_HEIGHT);
	writel(0, vd->hdmi_iftuc + IFTUC_SELECT(PLANE_A));
	writel(0, vd->hdmi_iftuc + IFTUC_CONTROL);
	writel(1, vd->hdmi_iftuc + IFTUC_START);
	mb();
	vita_iftu_plane_regs(vd->hdmi_iftu_b, hdmi_csc1, hdmi_csc2_b, 0x100, HDMI_WIDTH,
			     HDMI_HEIGHT);
	writel(2, vd->hdmi_iftuc + IFTUC_MERGE);
	writel(0, vd->hdmi_iftuc + IFTUC_SELECT(PLANE_B));
	writel(BIT(0), vd->hdmi_iftuc + IFTUC_CONTROL);
	writel(1, vd->hdmi_iftuc + IFTUC_START);
	readl(vd->hdmi_iftuc + IFTUC_START);
	mb();
	vd->hdmi_last_bank = 0;
	vd->hdmi_last_bank_b = 0;
	vd->hdmi_alpha_b = 0x100;
	vd->hdmi_merge_b = 2;
	spin_unlock_irqrestore(&vd->hdmi_lock, flags);
	vita_hdmi_iftu_irqs_enable(vd);

	vita_dsi_video_on(vd->hdmi_dsi, hdmi_timing, ARRAY_SIZE(hdmi_timing), true);
}

/* The Vita OS's HDMI head at suspend: video ended, the head off, DSI1 gated, reset, PLL off */
static void vita_hdmi_head_disable(struct vita_display *vd)
{
	unsigned long flags;

	spin_lock_irqsave(&vd->hdmi_lock, flags);
	vita_iftu_plane_off(vd->hdmi_iftu);
	vita_iftu_plane_off(vd->hdmi_iftu_b);
	spin_unlock_irqrestore(&vd->hdmi_lock, flags);
	vita_hdmi_iftu_irqs_disable(vd);
	vita_dsi_blank_video(vd, vd->hdmi_dsi, HDMI_DSI_LANES);
	msleep(42);
	vita_dsi_head_off(vd, vd->hdmi_dsi, HDMI_DSI_LANES);
	writel(1, vd->misc + MISC_DSI1);
	perv_rmw(vd, vd->gate + PERV_DSI1, 0xf, 0);
	perv_rmw(vd, vd->reset + PERV_DSI1, 0, 7);
	vita_pll_off(vd->baseclk + BASECLK_DSI1);
}

static void vita_panel_on(struct vita_display *vd)
{
	mutex_lock(&vd->panel_lock);
	vd->panel_on = true;
	if (vd->lcd) {
		vita_oled_script(vd, lcd_on);
		vita_lcd_backlight(vd, lcd_bl_levels[OLED_ROWS - 1 - vd->row]);
	} else {
		/*
		 * SceDisplay's display on (DevKit 3.65): the brightness block with
		 * the panel still asleep, then sleep out and display on. Sleep out
		 * first and B5/B4/B3 on a lit panel left it dark (DevKit ga39-41).
		 */
		vd->first_brightness = true;
		vita_oled_brightness(vd, vd->row);
	}
	mutex_unlock(&vd->panel_lock);
}

static void vita_panel_off(struct vita_display *vd);

static void vita_oled_restore_planes(struct vita_display *vd, u32 alpha_b, u32 merge)
{
	unsigned long flags;

	spin_lock_irqsave(&vd->iftu_lock, flags);
	if (vd->scan.paddr[0]) {
		u32 dw = vd->scan.dst_w ? vd->scan.dst_w : OLED_WIDTH;
		u32 dh = vd->scan.dst_h ? vd->scan.dst_h : OLED_HEIGHT;
		vita_iftu_flip_bank(vd->iftu[PLANE_A], vd->iftuc, PLANE_A,
				    &vd->last_bank[PLANE_A], &vd->scan,
				    OLED_WIDTH, OLED_HEIGHT,
				    vita_iftu_step(vd->scan.width, dw),
				    vita_iftu_step(vd->scan.height, dh));
	}
	if (vd->scan_b.paddr[0]) {
		u32 dw = vd->scan_b.dst_w ? vd->scan_b.dst_w : OLED_WIDTH;
		u32 dh = vd->scan_b.dst_h ? vd->scan_b.dst_h : OLED_HEIGHT;
		vd->alpha_b = alpha_b;
		vd->iftuc_merge = merge;
		vita_iftu_set_alpha(vd->iftu[PLANE_B], alpha_b);
		writel(merge, vd->iftuc + IFTUC_MERGE);
		writel(readl(vd->iftuc + IFTUC_CONTROL) | BIT(0), vd->iftuc + IFTUC_CONTROL);
		vita_iftu_flip_bank(vd->iftu[PLANE_B], vd->iftuc, PLANE_B,
				    &vd->last_bank[PLANE_B], &vd->scan_b,
				    OLED_WIDTH, OLED_HEIGHT,
				    vita_iftu_step(vd->scan_b.width, dw),
				    vita_iftu_step(vd->scan_b.height, dh));
	}
	spin_unlock_irqrestore(&vd->iftu_lock, flags);
}

static void vita_hdmi_restore_planes(struct vita_display *vd, u32 alpha_b, u32 merge)
{
	unsigned long flags;

	spin_lock_irqsave(&vd->hdmi_lock, flags);
	vd->hdmi_alpha_b = alpha_b;
	vd->hdmi_merge_b = merge;
	if (!vd->tv) {
		vita_hdmi_show(vd, vd->hdmi_on);
		vita_hdmi_show_b(vd, vd->hdmi_on);
	} else {
		if (vd->scan.paddr[0]) {
			u32 dw = vd->scan.dst_w ? vd->scan.dst_w : HDMI_WIDTH;
			u32 dh = vd->scan.dst_h ? vd->scan.dst_h : HDMI_HEIGHT;
			vita_iftu_flip_bank(vd->hdmi_iftu, vd->hdmi_iftuc, PLANE_A,
					    &vd->hdmi_last_bank, &vd->scan,
					    HDMI_WIDTH, HDMI_HEIGHT,
					    vita_iftu_step(vd->scan.width, dw),
					    vita_iftu_step(vd->scan.height, dh));
		}
		if (vd->scan_b.paddr[0]) {
			u32 dw = vd->scan_b.dst_w ? vd->scan_b.dst_w : HDMI_WIDTH;
			u32 dh = vd->scan_b.dst_h ? vd->scan_b.dst_h : HDMI_HEIGHT;
			vita_iftu_set_alpha(vd->hdmi_iftu_b, alpha_b);
			writel(merge, vd->hdmi_iftuc + IFTUC_MERGE);
			writel(readl(vd->hdmi_iftuc + IFTUC_CONTROL) | BIT(0),
			       vd->hdmi_iftuc + IFTUC_CONTROL);
			vita_iftu_flip_bank(vd->hdmi_iftu_b, vd->hdmi_iftuc, PLANE_B,
					    &vd->hdmi_last_bank_b, &vd->scan_b,
					    HDMI_WIDTH, HDMI_HEIGHT,
					    vita_iftu_step(vd->scan_b.width, dw),
					    vita_iftu_step(vd->scan_b.height, dh));
		}
	}
	spin_unlock_irqrestore(&vd->hdmi_lock, flags);
}

static void vita_iftu_clear_err_state(struct vita_display *vd, bool oled, bool hdmi,
				      bool reset_dump)
{
	unsigned long flags;

	if (oled) {
		spin_lock_irqsave(&vd->iftu_lock, flags);
		vd->iftu_irq_ctx[PLANE_A].err_streak = 0;
		vd->iftu_irq_ctx[PLANE_B].err_streak = 0;
		if (reset_dump) {
			vd->iftu_irq_ctx[PLANE_A].first_err_dumped = false;
			vd->iftu_irq_ctx[PLANE_B].first_err_dumped = false;
		}
		WRITE_ONCE(vd->iftu_recover_oled, false);
		spin_unlock_irqrestore(&vd->iftu_lock, flags);
	}
	if (hdmi) {
		spin_lock_irqsave(&vd->hdmi_lock, flags);
		vd->hdmi_iftu_irq_ctx[PLANE_A].err_streak = 0;
		vd->hdmi_iftu_irq_ctx[PLANE_B].err_streak = 0;
		if (reset_dump) {
			vd->hdmi_iftu_irq_ctx[PLANE_A].first_err_dumped = false;
			vd->hdmi_iftu_irq_ctx[PLANE_B].first_err_dumped = false;
		}
		WRITE_ONCE(vd->iftu_recover_hdmi, false);
		spin_unlock_irqrestore(&vd->hdmi_lock, flags);
	}
}

static void vita_iftu_reset_pulse(struct vita_display *vd)
{
	vita_iftu2_quiesce();
	perv_rmw(vd, vd->gate + PERV_IFTU, 0, 1);
	perv_rmw(vd, vd->reset + PERV_IFTU, 0, 1);
	udelay(10);
	perv_rmw(vd, vd->reset + PERV_IFTU, 1, 0);
	udelay(10);
	vita_iftu2_resume();
}

/*
 * Soft recovery (disable/re-enable a single head) leaves internal IFTU DMA/FIFO
 * state wedged (e.g. the +0x800 read offset / cross-plane stall caught in r163b).
 * Escalate by quiescing IFTU2, taking down both display heads, pulsing the
 * shared PERV_RESET + PERV_IFTU bit 0 with the clock gate enabled, resuming
 * IFTU2 immediately, and bringing both heads back up with their saved state.
 */
static void vita_iftu_hard_reset(struct vita_display *vd)
{
	bool oled_up = vd->head_up && !vd->tv;
	bool hdmi_up = vd->hdmi_head_up;
	bool was_panel_on = oled_up && vd->panel_on;
	u32 oled_alpha_b = vd->alpha_b ? vd->alpha_b : 0x100;
	u32 oled_merge = vd->iftuc_merge;
	u32 hdmi_alpha_b = vd->hdmi_alpha_b ? vd->hdmi_alpha_b : 0x100;
	u32 hdmi_merge = vd->hdmi_merge_b;

	dev_err(vd->drm.dev,
		"escalating to PERV_IFTU hard reset (oled=%u hdmi=%u iftu0a=%#x iftu1a=%#x)\n",
		oled_up, hdmi_up, vd->iftu_irq_ctx[PLANE_A].last_err_status,
		vd->hdmi_iftu_irq_ctx[PLANE_A].last_err_status);

	if (oled_up) {
		vita_iftu_irqs_disable(vd);
		if (was_panel_on)
			vita_panel_off(vd);
		vita_head_disable(vd);
	}
	if (hdmi_up)
		vita_hdmi_head_disable(vd);

	vita_iftu_reset_pulse(vd);

	if (oled_up) {
		vita_head_enable(vd);
		vita_oled_restore_planes(vd, oled_alpha_b, oled_merge);
		if (was_panel_on)
			vita_panel_on(vd);
	}
	if (hdmi_up) {
		vita_hdmi_head_enable(vd);
		vita_hdmi_restore_planes(vd, hdmi_alpha_b, hdmi_merge);
	}
	vita_iftu_clear_err_state(vd, oled_up, hdmi_up, true);
}

static void vita_iftu_recover_work_fn(struct work_struct *work)
{
	struct vita_display *vd = container_of(to_delayed_work(work), struct vita_display,
					       iftu_recover_work);
	struct drm_device *drm = &vd->drm;
	struct drm_modeset_acquire_ctx ctx;
	unsigned long retry_delay = 0;
	bool do_oled = false, do_hdmi = false, do_hard = false;
	int ret;

	if (READ_ONCE(vd->suspending)) {
		WRITE_ONCE(vd->iftu_recover_oled, false);
		WRITE_ONCE(vd->iftu_recover_hdmi, false);
		return;
	}
	if (!vd->bound)
		return;

	/* Serialize head teardown/re-enable with atomic commits, HDMI hotplug, and suspend. */
	DRM_MODESET_LOCK_ALL_BEGIN(drm, ctx, 0, ret);
	do_oled = false;
	do_hdmi = false;
	do_hard = false;
	retry_delay = 0;
	if (READ_ONCE(vd->suspending)) {
		WRITE_ONCE(vd->iftu_recover_oled, false);
		WRITE_ONCE(vd->iftu_recover_hdmi, false);
	} else if (READ_ONCE(vd->iftu_recover_oled) || READ_ONCE(vd->iftu_recover_hdmi)) {
		unsigned long now = jiffies;
		unsigned long cooldown;

		/* Reset escalation streak after 30 s without needing recovery. */
		if (vd->iftu_last_recover_jiffies &&
		    time_after(now, vd->iftu_last_recover_jiffies + 30 * HZ))
			vd->iftu_recover_streak = 0;

		cooldown = vd->iftu_recover_streak >= 2 ? 10 * HZ : 2 * HZ;
		if (vd->iftu_last_recover_jiffies &&
		    time_before(now, vd->iftu_last_recover_jiffies + cooldown)) {
			retry_delay = (vd->iftu_last_recover_jiffies + cooldown) - now;
			if (!retry_delay)
				retry_delay = 1;
		} else {
			do_oled = xchg(&vd->iftu_recover_oled, false);
			do_hdmi = xchg(&vd->iftu_recover_hdmi, false);
			if (do_oled || do_hdmi) {
				vd->iftu_last_recover_jiffies = now;
				if (vd->iftu_recover_streak >= 1) {
					do_hard = true;
					vd->iftu_recover_streak = 2;
				} else {
					vd->iftu_recover_streak = 1;
				}
			}
		}
	}

	if (do_hard) {
		vita_iftu_hard_reset(vd);
	} else {
		if (do_oled && vd->head_up && !vd->tv) {
			bool was_on = vd->panel_on;
			u32 oled_alpha_b = vd->alpha_b ? vd->alpha_b : 0x100;
			u32 oled_merge = vd->iftuc_merge;

			dev_err(vd->drm.dev, "recovering wedged OLED IFTU head\n");
			vita_iftu_irqs_disable(vd);
			if (was_on)
				vita_panel_off(vd);
			vita_head_disable(vd);
			vita_head_enable(vd);
			vita_oled_restore_planes(vd, oled_alpha_b, oled_merge);
			if (was_on)
				vita_panel_on(vd);
			vita_iftu_clear_err_state(vd, true, false, false);
		}
		if (do_hdmi && vd->hdmi_head_up) {
			u32 hdmi_alpha_b = vd->hdmi_alpha_b ? vd->hdmi_alpha_b : 0x100;
			u32 hdmi_merge = vd->hdmi_merge_b;

			dev_err(vd->drm.dev, "recovering wedged HDMI IFTU head\n");
			/*
			 * adv7511_bridge_atomic_enable() requires a full drm_atomic_commit state;
			 * holding all modeset locks keeps bridge state changes serialized while
			 * DSI1 keeps the same 720p59.94 mode across head re-init.
			 */
			vita_hdmi_head_disable(vd);
			vita_hdmi_head_enable(vd);
			vita_hdmi_restore_planes(vd, hdmi_alpha_b, hdmi_merge);
			vita_iftu_clear_err_state(vd, false, true, false);
		}
	}
	DRM_MODESET_LOCK_ALL_END(drm, ctx, ret);

	if (retry_delay && !READ_ONCE(vd->suspending))
		schedule_delayed_work(&vd->iftu_recover_work, retry_delay);
}

/* SceLcd's display off: the script, then the backlight's work item to 0 */
static void vita_panel_off(struct vita_display *vd)
{
	mutex_lock(&vd->panel_lock);
	if (vd->panel_prepared)
		vita_oled_script(vd, vd->lcd ? lcd_off : oled_off);
	if (vd->lcd)
		vita_lcd_backlight(vd, 0);
	vd->panel_on = false;
	mutex_unlock(&vd->panel_lock);
}

static irqreturn_t vita_dsi_irq(int irq, void *arg)
{
	struct vita_display *vd = arg;
	u32 status = readl(vd->dsi + DSI_INT_STATUS);

	if (!status)
		return IRQ_NONE;
	writel(status, vd->dsi + DSI_INT_STATUS);
	readl(vd->dsi + DSI_INT_STATUS);
	if (!(status & DSI_INT_VBLANK))
		dev_info_ratelimited(vd->drm.dev, "dsi0 pure non-vblank irq status=%#x\n", status);
	if (status & DSI_INT_VBLANK) {
		writel(vd->lcd ? LCD_VTOTAL : OLED_VTOTAL, vd->dsi + DSI_VTOTAL);
		drm_crtc_handle_vblank(&vd->crtc);
	}
	return IRQ_HANDLED;
}

/* SceDsi1's interrupt on the PS TV, as DSI0's above */
static irqreturn_t vita_dsi1_irq(int irq, void *arg)
{
	struct vita_display *vd = arg;
	u32 status = readl(vd->hdmi_dsi + DSI_INT_STATUS);

	if (!status)
		return IRQ_NONE;
	writel(status, vd->hdmi_dsi + DSI_INT_STATUS);
	readl(vd->hdmi_dsi + DSI_INT_STATUS);
	if (status & DSI_INT_VBLANK) {
		writel(HDMI_VTOTAL, vd->hdmi_dsi + DSI_VTOTAL);
		drm_crtc_handle_vblank(&vd->hdmi_crtc);
	}
	return IRQ_HANDLED;
}

/* ------------------------------------------------------------------ */
/* KMS */

/* VIC 0: hfp 20, hsync 66, hbp 4, vfp 4, vsync 4, vbp 42 */
static const struct drm_display_mode vita_oled_mode = {
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	.clock = 37385,		/* 1050 x 594 at 59.94 Hz */
	.hdisplay = OLED_WIDTH,
	.hsync_start = OLED_WIDTH + 20,
	.hsync_end = OLED_WIDTH + 20 + 66,
	.htotal = 1050,
	.vdisplay = OLED_HEIGHT,
	.vsync_start = OLED_HEIGHT + 4,
	.vsync_end = OLED_HEIGHT + 4 + 4,
	.vtotal = OLED_VTOTAL,
	.width_mm = 111,	/* 5" 960x544 */
	.height_mm = 63,
};

/* SceDsi's LCD mode: hfp 136, hsync 4, hbp 20, vfp 4, vsync 4, vbp 33 */
static const struct drm_display_mode vita_lcd_mode = {
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	.clock = 39273,		/* 1120 x 585 at 59.94 Hz: 235.64 MHz, 6 per pixel */
	.hdisplay = OLED_WIDTH,
	.hsync_start = OLED_WIDTH + 136,
	.hsync_end = OLED_WIDTH + 136 + 4,
	.htotal = 1120,
	.vdisplay = OLED_HEIGHT,
	.vsync_start = OLED_HEIGHT + 4,
	.vsync_end = OLED_HEIGHT + 4 + 4,
	.vtotal = LCD_VTOTAL,
	.width_mm = 111,
	.height_mm = 63,
};

static const struct drm_display_mode *vita_panel_mode(struct vita_display *vd)
{
	return vd->lcd ? &vita_lcd_mode : &vita_oled_mode;
}

/*
 * The driver does not use per-pixel alpha: a cold head scans plane b with
 * merge setting 2, while handover scans the boot loader's already active
 * plane a. Only X formats are offered.
 */
static const u32 vita_plane_formats[] = {
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_YUV420,
};

static const u32 vita_overlay_formats[] = {
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_XRGB8888,
};

/* Primary plane: supports 1/4x..4x HW scaling, source crop (0,0,sw,sh), and partial dst rect */
static int vita_plane_check(struct drm_plane *plane, struct drm_atomic_commit *state,
			    u32 width, u32 height)
{
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state = NULL;
	bool yuv;
	u32 sw, sh, dw, dh;
	int ret;

	if (new->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state, new->crtc);
	yuv = new->fb && new->fb->format->format == DRM_FORMAT_YUV420;
	ret = drm_atomic_helper_check_plane_state(new, crtc_state,
						  0x4000, 0x40000,
						  true, true);
	if (ret || !new->visible)
		return ret;
	if (new->src_x || new->src_y || new->dst.x1 < 0 || new->dst.y1 < 0 ||
	    new->dst.x2 > (int)width || new->dst.y2 > (int)height)
		return -EINVAL;
	sw = new->src_w >> 16;
	sh = new->src_h >> 16;
	dw = drm_rect_width(&new->dst);
	dh = drm_rect_height(&new->dst);
	if (dw < 16 || dh < 8)
		return -EINVAL;
	if (yuv) {
		if ((sw & 15) || (sh & 1) || sw < 16 || sh < 16)
			return -EINVAL;
		if (new->fb->pitches[0] < sw || (new->fb->pitches[0] % 32) ||
		    new->fb->pitches[1] != new->fb->pitches[0] / 2 ||
		    new->fb->pitches[2] != new->fb->pitches[0] / 2)
			return -EINVAL;
		return 0;
	}
	if ((sw & 15) || (sh & 7) || sw < 16 || sh < 8)
		return -EINVAL;
	if (new->fb->pitches[0] < sw * 4 || new->fb->pitches[0] % 256)
		return -EINVAL;
	return 0;
}

static int vita_plane_atomic_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	return vita_plane_check(plane, state, OLED_WIDTH, OLED_HEIGHT);
}

static u32 vita_iftu_format(const struct drm_framebuffer *fb)
{
	switch (fb->format->format) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
		return IFTU_FMT_BGRA;
	case DRM_FORMAT_YUV420:
		return IFTU_FMT_YCBCR420;
	default:
		return IFTU_FMT_RGBA;
	}
}

static void vita_plane_scanout(struct drm_plane_state *new, u32 dst_w, u32 dst_h,
			       struct vita_scanout *s)
{
	struct drm_framebuffer *fb = new->fb;

	memset(s, 0, sizeof(*s));
	s->format = vita_iftu_format(fb);
	s->paddr[0] = drm_fb_dma_get_gem_addr(fb, new, 0);
	s->dst_x = new->dst.x1;
	s->dst_y = new->dst.y1;
	s->dst_w = drm_rect_width(&new->dst) ? drm_rect_width(&new->dst) : dst_w;
	s->dst_h = drm_rect_height(&new->dst) ? drm_rect_height(&new->dst) : dst_h;
	if (fb->format->format == DRM_FORMAT_YUV420) {
		s->paddr[1] = drm_fb_dma_get_gem_addr(fb, new, 1);
		s->paddr[2] = drm_fb_dma_get_gem_addr(fb, new, 2);
		s->width = new->src_w >> 16;
		s->height = new->src_h >> 16;
		s->leftover = fb->pitches[0] - s->width;
		s->chroma_align = s->leftover / 2;
	} else {
		s->width = new->src_w >> 16;
		s->height = new->src_h >> 16;
		if (!s->width)
			s->width = dst_w;
		if (!s->height)
			s->height = dst_h;
		s->leftover = fb->pitches[0] - s->width * 4;
	}
}

/*
 * A framebuffer object is never the boot loader's: once the heads have latched
 * it (frames of 17 ms), the boot framebuffer's CDRAM is free.
 */
static void vita_boot_fb_flipped(struct vita_display *vd)
{
	if (vd->boot_fb_held) {
		vd->boot_fb_held = false;
		schedule_delayed_work(&vd->boot_fb_work, msecs_to_jiffies(100));
	}
}

static void vita_plane_atomic_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct vita_display *vd = to_vd(plane->dev);
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new->fb;
	struct vita_scanout s;

	if (!new->visible || !fb) {
		vita_iftu_flip(vd, vd->scanout_plane, NULL);
		return;
	}
	vita_plane_scanout(new, OLED_WIDTH, OLED_HEIGHT, &s);
	vita_iftu_flip(vd, vd->scanout_plane, &s);
	vita_boot_fb_flipped(vd);
}

static void vita_plane_atomic_disable(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct vita_display *vd = to_vd(plane->dev);
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;

	if (!old->crtc)
		return;
	crtc_state = drm_atomic_get_new_crtc_state(state, old->crtc);
	if (crtc_state && crtc_state->active)
		vita_iftu_flip(vd, vd->scanout_plane, NULL);
}


static const struct drm_plane_helper_funcs vita_plane_helper_funcs = {
	.atomic_check = vita_plane_atomic_check,
	.atomic_update = vita_plane_atomic_update,
	.atomic_disable = vita_plane_atomic_disable,
};

/*
 * Overlay plane (Plane B): supports partial destination rectangles within
 * (0,0)..(out_w, out_h) and 1/4x..4x hardware scaling via +0xc0/+0xc4/+0xc8/+0xcc.
 * Pixels outside [dst_x, dst_x+dst_w) x [dst_y, dst_y+dst_h) are transparent.
 */
static int vita_overlay_check(struct drm_plane *plane, struct drm_atomic_commit *state,
			      u32 out_w, u32 out_h)
{
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state = NULL;
	u32 sw, sh, dw, dh;
	int ret;

	if (new->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state, new->crtc);
	ret = drm_atomic_helper_check_plane_state(new, crtc_state, 0x4000, 0x40000, true, true);
	if (ret || !new->visible)
		return ret;
	if (new->src_x || new->src_y || new->dst.x1 < 0 || new->dst.y1 < 0 ||
	    new->dst.x2 > (int)out_w || new->dst.y2 > (int)out_h)
		return -EINVAL;
	sw = new->src_w >> 16;
	sh = new->src_h >> 16;
	dw = drm_rect_width(&new->dst);
	dh = drm_rect_height(&new->dst);
	if (!dw || !dh || sw < 16 || sh < 8 || (sw & 15) || (sh & 7))
		return -EINVAL;
	if (new->fb->pitches[0] < sw * 4 || new->fb->pitches[0] % 256)
		return -EINVAL;
	return 0;
}

static int vita_overlay_plane_atomic_check(struct drm_plane *plane,
					   struct drm_atomic_commit *state)
{
	return vita_overlay_check(plane, state, OLED_WIDTH, OLED_HEIGHT);
}

static void vita_overlay_plane_set_blend(struct vita_display *vd, u32 alpha, u32 merge)
{
	unsigned long flags;

	spin_lock_irqsave(&vd->iftu_lock, flags);
	vd->alpha_b = alpha;
	vita_iftu_set_alpha(vd->iftu[PLANE_B], alpha);
	if (vd->iftuc_merge != merge) {
		writel(merge, vd->iftuc + IFTUC_MERGE);
		writel(readl(vd->iftuc + IFTUC_CONTROL) | BIT(0), vd->iftuc + IFTUC_CONTROL);
		vd->iftuc_merge = merge;
		mb();
	}
	spin_unlock_irqrestore(&vd->iftu_lock, flags);
	if (vd->hdmi) {
		spin_lock_irqsave(&vd->hdmi_lock, flags);
		vd->hdmi_alpha_b = alpha;
		vd->hdmi_merge_b = merge;
		spin_unlock_irqrestore(&vd->hdmi_lock, flags);
	}
}

static void vita_overlay_plane_atomic_update(struct drm_plane *plane,
					     struct drm_atomic_commit *state)
{
	struct vita_display *vd = to_vd(plane->dev);
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new->fb;
	struct vita_scanout s;
	u32 alpha, merge;

	if (!new->visible || !fb) {
		vita_overlay_plane_set_blend(vd, 0x100, 2);
		vita_iftu_flip(vd, PLANE_B, NULL);
		return;
	}
	/*
	 * Silicon-verified IFTU Plane B blending (probe_iftu_b on DevKit):
	 *   +0xa0 = 1 (alpha == 0x100): per-pixel alpha from framebuffer
	 *     merge = 2 -> premultiplied: B + A * (1 - Ba)
	 *     merge = 0 -> straight:      B * Ba + A * (1 - Ba)
	 *   +0xa0 = 0, +0x8c = 0..0xff: constant plane alpha (0xff = opaque)
	 */
	if (new->pixel_blend_mode == DRM_MODE_BLEND_PIXEL_NONE ||
	    fb->format->format == DRM_FORMAT_XBGR8888 ||
	    fb->format->format == DRM_FORMAT_XRGB8888) {
		alpha = new->alpha >> 8;
		merge = alpha == 0xff ? 2 : 0;
	} else if (new->pixel_blend_mode == DRM_MODE_BLEND_COVERAGE) {
		alpha = 0x100;
		merge = 0;
	} else {
		alpha = 0x100;
		merge = 2;
	}

	vita_overlay_plane_set_blend(vd, alpha, merge);
	vita_plane_scanout(new, OLED_WIDTH, OLED_HEIGHT, &s);
	vita_iftu_flip(vd, PLANE_B, &s);
}

static void vita_overlay_plane_atomic_disable(struct drm_plane *plane,
					      struct drm_atomic_commit *state)
{
	struct vita_display *vd = to_vd(plane->dev);
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;

	if (!old->crtc)
		return;
	crtc_state = drm_atomic_get_new_crtc_state(state, old->crtc);
	if (crtc_state && crtc_state->active) {
		vita_overlay_plane_set_blend(vd, 0x100, 2);
		vita_iftu_flip(vd, PLANE_B, NULL);
	}
}

static const struct drm_plane_helper_funcs vita_overlay_plane_helper_funcs = {
	.atomic_check = vita_overlay_plane_atomic_check,
	.atomic_update = vita_overlay_plane_atomic_update,
	.atomic_disable = vita_overlay_plane_atomic_disable,
};

static const struct drm_plane_funcs vita_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static enum drm_mode_status vita_crtc_mode_valid(struct drm_crtc *crtc,
						 const struct drm_display_mode *mode)
{
	const struct drm_display_mode *panel = vita_panel_mode(to_vd(crtc->dev));

	if (mode->hdisplay != panel->hdisplay || mode->vdisplay != panel->vdisplay ||
	    mode->htotal != panel->htotal || mode->vtotal != panel->vtotal)
		return MODE_BAD;
	return MODE_OK;
}

static void vita_crtc_atomic_enable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct vita_display *vd = to_vd(crtc->dev);

	if (vd->handover_pending) {
		vd->handover_pending = false;
		drm_info(&vd->drm, "adopting the boot loader's active IFTU plane\n");
	} else if (!vd->head_up) {
		vd->scanout_plane = PLANE_A;
		vita_head_enable(vd);
		vd->head_up = true;
	}
	drm_crtc_vblank_on(crtc);
}

static void vita_crtc_atomic_disable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct vita_display *vd = to_vd(crtc->dev);

	drm_crtc_vblank_off(crtc);
	if (vd->suspending) {
		vita_head_disable(vd);
		vd->head_up = false;
	} else {
		/* SceDisplay's display off: the panel asleep (the encoder), DSI0 on */
		vita_iftu_flip(vd, vd->scanout_plane, NULL);
	}

	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->event && !crtc->state->active) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

static void vita_crtc_atomic_flush(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct drm_pending_vblank_event *event = crtc->state->event;

	if (!event)
		return;
	crtc->state->event = NULL;
	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->active && drm_crtc_vblank_get(crtc) == 0)
		drm_crtc_arm_vblank_event(crtc, event);
	else
		drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irq(&crtc->dev->event_lock);
}

static int vita_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct vita_display *vd = to_vd(crtc->dev);

	writel(readl(vd->dsi + DSI_INT_STATUS), vd->dsi + DSI_INT_STATUS);
	readl(vd->dsi + DSI_INT_STATUS);
	writel(DSI_INT_VBLANK, vd->dsi + DSI_INT_ENABLE);
	return 0;
}

static void vita_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct vita_display *vd = to_vd(crtc->dev);

	writel(0, vd->dsi + DSI_INT_ENABLE);
}

static const struct drm_crtc_helper_funcs vita_crtc_helper_funcs = {
	.mode_valid = vita_crtc_mode_valid,
	.atomic_enable = vita_crtc_atomic_enable,
	.atomic_disable = vita_crtc_atomic_disable,
	.atomic_flush = vita_crtc_atomic_flush,
};

static const struct drm_crtc_funcs vita_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = vita_crtc_enable_vblank,
	.disable_vblank = vita_crtc_disable_vblank,
};

/* The encoder turns the panel on and off; the CRTC owns the link */
static void vita_encoder_atomic_enable(struct drm_encoder *encoder,
				       struct drm_atomic_commit *state)
{
	struct vita_display *vd = to_vd(encoder->dev);

	if (!vd->panel_on)
		vita_panel_on(vd);
}

static void vita_encoder_atomic_disable(struct drm_encoder *encoder,
					struct drm_atomic_commit *state)
{
	vita_panel_off(to_vd(encoder->dev));
}

static const struct drm_encoder_helper_funcs vita_encoder_helper_funcs = {
	.atomic_enable = vita_encoder_atomic_enable,
	.atomic_disable = vita_encoder_atomic_disable,
};

static int vita_connector_get_modes(struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, vita_panel_mode(to_vd(connector->dev)));
}

static const struct drm_connector_helper_funcs vita_connector_helper_funcs = {
	.get_modes = vita_connector_get_modes,
};

static const struct drm_connector_funcs vita_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs vita_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/* Enables before planes: a flip needs the IFTU running */
static const struct drm_mode_config_helper_funcs vita_mode_config_helpers = {
	.atomic_commit_tail = drm_atomic_helper_commit_tail_rpm,
};

/* The HDMI head's primary plane: the head shows the scanout whatever it is given */
static int vita_hdmi_plane_atomic_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	return 0;
}

static void vita_hdmi_plane_atomic_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
}

static const struct drm_plane_helper_funcs vita_hdmi_plane_helper_funcs = {
	.atomic_check = vita_hdmi_plane_atomic_check,
	.atomic_update = vita_hdmi_plane_atomic_update,
};

/* DSI1 runs the boot loader's 720p timing (at 60 or 59.94 Hz) */
static enum drm_mode_status vita_hdmi_crtc_mode_valid(struct drm_crtc *crtc,
						      const struct drm_display_mode *mode)
{
	if (mode->hdisplay != HDMI_WIDTH || mode->vdisplay != HDMI_HEIGHT ||
	    mode->htotal != HDMI_HTOTAL || mode->vtotal != HDMI_VTOTAL ||
	    (mode->flags & DRM_MODE_FLAG_INTERLACE))
		return MODE_BAD;
	return MODE_OK;
}

/* IFTU1 latches on DSI1's frames, which have no interrupt here: events go out at once */
static int vita_hdmi_crtc_atomic_check(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	drm_atomic_get_new_crtc_state(state, crtc)->no_vblank = true;
	return 0;
}

static void vita_hdmi_crtc_atomic_enable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct vita_display *vd = to_vd(crtc->dev);

	if (!vd->hdmi_head_up) {
		vita_hdmi_head_enable(vd);
		vd->hdmi_head_up = true;
	}
	spin_lock_irq(&vd->hdmi_lock);
	vd->hdmi_on = true;
	vita_hdmi_show(vd, true);
	vita_hdmi_show_b(vd, true);
	spin_unlock_irq(&vd->hdmi_lock);
}

static void vita_hdmi_crtc_atomic_disable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct vita_display *vd = to_vd(crtc->dev);

	spin_lock_irq(&vd->hdmi_lock);
	vd->hdmi_on = false;
	vita_hdmi_show(vd, false);
	vita_hdmi_show_b(vd, false);
	spin_unlock_irq(&vd->hdmi_lock);
}

static const struct drm_crtc_helper_funcs vita_hdmi_crtc_helper_funcs = {
	.mode_valid = vita_hdmi_crtc_mode_valid,
	.atomic_check = vita_hdmi_crtc_atomic_check,
	.atomic_enable = vita_hdmi_crtc_atomic_enable,
	.atomic_disable = vita_hdmi_crtc_atomic_disable,
};

static const struct drm_crtc_funcs vita_hdmi_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
};

/* The PS TV's primary plane: IFTU1 plane a */
static int vita_tv_plane_atomic_check(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	return vita_plane_check(plane, state, HDMI_WIDTH, HDMI_HEIGHT);
}

static void vita_tv_plane_atomic_update(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct vita_display *vd = to_vd(plane->dev);
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new->fb;
	struct vita_scanout s;

	if (!new->visible || !fb) {
		vita_tv_flip(vd, NULL);
		return;
	}
	vita_plane_scanout(new, HDMI_WIDTH, HDMI_HEIGHT, &s);
	vita_tv_flip(vd, &s);
	vita_boot_fb_flipped(vd);
}

static void vita_tv_plane_atomic_disable(struct drm_plane *plane, struct drm_atomic_commit *state)
{
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;

	if (!old->crtc)
		return;
	crtc_state = drm_atomic_get_new_crtc_state(state, old->crtc);
	if (crtc_state && crtc_state->active)
		vita_tv_flip(to_vd(plane->dev), NULL);
}

static const struct drm_plane_helper_funcs vita_tv_plane_helper_funcs = {
	.atomic_check = vita_tv_plane_atomic_check,
	.atomic_update = vita_tv_plane_atomic_update,
	.atomic_disable = vita_tv_plane_atomic_disable,
};

static int vita_tv_overlay_atomic_check(struct drm_plane *plane,
					struct drm_atomic_commit *state)
{
	return vita_overlay_check(plane, state, HDMI_WIDTH, HDMI_HEIGHT);
}

static void vita_tv_overlay_atomic_update(struct drm_plane *plane,
					  struct drm_atomic_commit *state)
{
	struct vita_display *vd = to_vd(plane->dev);
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new->fb;
	struct vita_scanout s;
	u32 alpha, merge;

	if (!new->visible || !fb) {
		vita_tv_flip_b(vd, NULL, 0x100, 2);
		return;
	}
	if (new->pixel_blend_mode == DRM_MODE_BLEND_PIXEL_NONE ||
	    fb->format->format == DRM_FORMAT_XBGR8888 ||
	    fb->format->format == DRM_FORMAT_XRGB8888) {
		alpha = new->alpha >> 8;
		merge = alpha == 0xff ? 2 : 0;
	} else if (new->pixel_blend_mode == DRM_MODE_BLEND_COVERAGE) {
		alpha = 0x100;
		merge = 0;
	} else {
		alpha = 0x100;
		merge = 2;
	}
	vita_plane_scanout(new, HDMI_WIDTH, HDMI_HEIGHT, &s);
	vita_tv_flip_b(vd, &s, alpha, merge);
}

static void vita_tv_overlay_atomic_disable(struct drm_plane *plane,
					   struct drm_atomic_commit *state)
{
	struct drm_plane_state *old = drm_atomic_get_old_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;

	if (!old->crtc)
		return;
	crtc_state = drm_atomic_get_new_crtc_state(state, old->crtc);
	if (crtc_state && crtc_state->active)
		vita_tv_flip_b(to_vd(plane->dev), NULL, 0x100, 2);
}

static const struct drm_plane_helper_funcs vita_tv_overlay_helper_funcs = {
	.atomic_check = vita_tv_overlay_atomic_check,
	.atomic_update = vita_tv_overlay_atomic_update,
	.atomic_disable = vita_tv_overlay_atomic_disable,
};

static void vita_tv_crtc_atomic_enable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct vita_display *vd = to_vd(crtc->dev);

	if (vd->handover_pending) {
		vd->handover_pending = false;
		drm_info(&vd->drm, "adopting the boot loader's HDMI head\n");
	} else if (!vd->hdmi_head_up) {
		vita_hdmi_head_enable(vd);
		vd->hdmi_head_up = true;
	}
	drm_crtc_vblank_on(crtc);
}

/* A display off blanks plane a with DSI1 streaming on; a suspend takes the head down */
static void vita_tv_crtc_atomic_disable(struct drm_crtc *crtc, struct drm_atomic_commit *state)
{
	struct vita_display *vd = to_vd(crtc->dev);

	drm_crtc_vblank_off(crtc);
	if (!vd->suspending)
		vita_tv_flip(vd, NULL);

	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->event && !crtc->state->active) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

static int vita_tv_enable_vblank(struct drm_crtc *crtc)
{
	struct vita_display *vd = to_vd(crtc->dev);

	writel(readl(vd->hdmi_dsi + DSI_INT_STATUS), vd->hdmi_dsi + DSI_INT_STATUS);
	readl(vd->hdmi_dsi + DSI_INT_STATUS);
	writel(DSI_INT_VBLANK, vd->hdmi_dsi + DSI_INT_ENABLE);
	return 0;
}

static void vita_tv_disable_vblank(struct drm_crtc *crtc)
{
	writel(0, to_vd(crtc->dev)->hdmi_dsi + DSI_INT_ENABLE);
}

static const struct drm_crtc_helper_funcs vita_tv_crtc_helper_funcs = {
	.mode_valid = vita_hdmi_crtc_mode_valid,
	.atomic_enable = vita_tv_crtc_atomic_enable,
	.atomic_disable = vita_tv_crtc_atomic_disable,
	.atomic_flush = vita_crtc_atomic_flush,
};

static const struct drm_crtc_funcs vita_tv_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = vita_tv_enable_vblank,
	.disable_vblank = vita_tv_disable_vblank,
};

/* The HDMI CRTC on in mode, or off without one. Under all modeset locks. */
static int vita_hdmi_commit(struct vita_display *vd, struct drm_modeset_acquire_ctx *ctx,
			    const struct drm_display_mode *mode, bool *changed)
{
	struct drm_atomic_commit *state;
	struct drm_crtc_state *crtc_state;
	struct drm_connector_state *conn_state;
	struct drm_plane_state *plane_state;
	struct drm_plane *plane;
	int ret, i;

	*changed = false;
	state = drm_atomic_commit_alloc(&vd->drm);
	if (!state)
		return -ENOMEM;
	state->acquire_ctx = ctx;
	crtc_state = drm_atomic_get_crtc_state(state, &vd->hdmi_crtc);
	ret = PTR_ERR_OR_ZERO(crtc_state);
	if (ret || crtc_state->active == !!mode)
		goto out;
	conn_state = drm_atomic_get_connector_state(state, vd->hdmi_connector);
	ret = PTR_ERR_OR_ZERO(conn_state);
	if (ret)
		goto out;
	ret = drm_atomic_set_mode_for_crtc(crtc_state, mode);
	if (ret)
		goto out;
	crtc_state->active = !!mode;
	ret = drm_atomic_set_crtc_for_connector(conn_state, mode ? &vd->hdmi_crtc : NULL);
	if (ret)
		goto out;
	if (!mode) {
		/* a plane the fbdev client gave the head goes with it */
		ret = drm_atomic_add_affected_planes(state, &vd->hdmi_crtc);
		if (ret)
			goto out;
		for_each_new_plane_in_state(state, plane, plane_state, i) {
			ret = drm_atomic_set_crtc_for_plane(plane_state, NULL);
			if (ret)
				goto out;
			drm_atomic_set_fb_for_plane(plane_state, NULL);
		}
	}
	ret = drm_atomic_commit(state);
	*changed = !ret;
out:
	drm_atomic_commit_put(state);
	return ret;
}

/*
 * The bridge's hot plug: the head on with a sink, off without one. A forced
 * connector (its sysfs status, video=HDMI-A-1:d) wins over the detection, as
 * in the probe helper, and the sound's jack follows the head.
 *
 * adv7511 ignores the HPD pin from its power-on until the next detect, so
 * that a sink pulsing HPD as it wakes does not reset it: the work runs once
 * more a few seconds after it turned the head on.
 */
static void vita_hdmi_work(struct work_struct *work)
{
	struct vita_display *vd = container_of(to_delayed_work(work), struct vita_display,
					       hdmi_work);
	struct drm_connector *connector = vd->hdmi_connector;
	struct drm_device *drm = &vd->drm;
	struct drm_modeset_acquire_ctx ctx;
	struct drm_display_mode *mode = NULL;
	bool sink, changed = false;
	int ret;

	if (READ_ONCE(connector->force))
		sink = READ_ONCE(connector->force) != DRM_FORCE_OFF;
	else
		sink = drm_helper_probe_detect(connector, NULL, false) == connector_status_connected;
	if (sink) {
		mode = drm_display_mode_from_cea_vic(drm, HDMI_VIC);
		if (!mode) {
			drm_err(drm, "HDMI: no mode for VIC %d\n", HDMI_VIC);
			return;
		}
	}
	DRM_MODESET_LOCK_ALL_BEGIN(drm, ctx, 0, ret);
	ret = vita_hdmi_commit(vd, &ctx, mode, &changed);
	DRM_MODESET_LOCK_ALL_END(drm, ctx, ret);
	if (ret)
		drm_err(drm, "HDMI: turning the head %s: %d\n", sink ? "on" : "off", ret);
	else
		drm_connector_hdmi_audio_plugged_notify(connector, sink);
	if (changed && sink)
		mod_delayed_work(system_percpu_wq, &vd->hdmi_work,
				 msecs_to_jiffies(HDMI_HPD_RESENSE_MS));
	if (mode)
		drm_mode_destroy(drm, mode);
}

static int vita_hdmi_client_hotplug(struct drm_client_dev *client)
{
	struct vita_display *vd = container_of(client, struct vita_display, hdmi_client);

	mod_delayed_work(system_percpu_wq, &vd->hdmi_work, 0);
	return 0;
}

static void vita_hdmi_client_unregister(struct drm_client_dev *client)
{
	struct vita_display *vd = container_of(client, struct vita_display, hdmi_client);

	cancel_delayed_work_sync(&vd->hdmi_work);
	drm_client_release(client);
}

static const struct drm_client_funcs vita_hdmi_client_funcs = {
	.owner = THIS_MODULE,
	.unregister = vita_hdmi_client_unregister,
	.hotplug = vita_hdmi_client_hotplug,
};

static int vita_hdmi_init(struct vita_display *vd)
{
	struct drm_device *drm = &vd->drm;
	int ret;

	vd->hdmi_bridge = drmm_of_get_bridge(drm, drm->dev->of_node, 1, 0);
	if (IS_ERR(vd->hdmi_bridge))
		return PTR_ERR(vd->hdmi_bridge);
	ret = drm_universal_plane_init(drm, &vd->hdmi_plane, 0, &vita_plane_funcs,
				       vita_plane_formats, ARRAY_SIZE(vita_plane_formats),
				       NULL, DRM_PLANE_TYPE_PRIMARY, "hdmi");
	if (ret)
		return ret;
	drm_plane_helper_add(&vd->hdmi_plane, vd->tv ? &vita_tv_plane_helper_funcs :
						       &vita_hdmi_plane_helper_funcs);
	if (vd->tv) {
		ret = drm_universal_plane_init(drm, &vd->overlay_plane, BIT(0), &vita_plane_funcs,
					       vita_overlay_formats,
					       ARRAY_SIZE(vita_overlay_formats),
					       NULL, DRM_PLANE_TYPE_OVERLAY, "hdmi-overlay");
		if (ret)
			return ret;
		drm_plane_helper_add(&vd->overlay_plane, &vita_tv_overlay_helper_funcs);
		drm_plane_create_blend_mode_property(&vd->overlay_plane,
						     BIT(DRM_MODE_BLEND_PIXEL_NONE) |
						     BIT(DRM_MODE_BLEND_PREMULTI) |
						     BIT(DRM_MODE_BLEND_COVERAGE));
		drm_plane_create_alpha_property(&vd->overlay_plane);
	}
	ret = drm_crtc_init_with_planes(drm, &vd->hdmi_crtc, &vd->hdmi_plane, NULL,
					vd->tv ? &vita_tv_crtc_funcs : &vita_hdmi_crtc_funcs,
					"hdmi");
	if (ret)
		return ret;
	drm_crtc_helper_add(&vd->hdmi_crtc, vd->tv ? &vita_tv_crtc_helper_funcs :
						     &vita_hdmi_crtc_helper_funcs);

	ret = drm_simple_encoder_init(drm, &vd->hdmi_encoder, DRM_MODE_ENCODER_DSI);
	if (ret)
		return ret;
	vd->hdmi_encoder.possible_crtcs = drm_crtc_mask(&vd->hdmi_crtc);
	ret = drm_bridge_attach(&vd->hdmi_encoder, vd->hdmi_bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return ret;
	vd->hdmi_connector = drm_bridge_connector_init(drm, &vd->hdmi_encoder);
	if (IS_ERR(vd->hdmi_connector))
		return PTR_ERR(vd->hdmi_connector);
	return drm_connector_attach_encoder(vd->hdmi_connector, &vd->hdmi_encoder);
}

/* The panel's plane, CRTC, encoder and connector */
static int vita_panel_kms_init(struct vita_display *vd)
{
	struct drm_device *drm = &vd->drm;
	int ret;

	ret = drm_universal_plane_init(drm, &vd->plane, 0, &vita_plane_funcs,
				       vita_plane_formats, ARRAY_SIZE(vita_plane_formats),
				       NULL, DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&vd->plane, &vita_plane_helper_funcs);

	ret = drm_universal_plane_init(drm, &vd->overlay_plane, BIT(0), &vita_plane_funcs,
				       vita_overlay_formats, ARRAY_SIZE(vita_overlay_formats),
				       NULL, DRM_PLANE_TYPE_OVERLAY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&vd->overlay_plane, &vita_overlay_plane_helper_funcs);
	drm_plane_create_blend_mode_property(&vd->overlay_plane,
					     BIT(DRM_MODE_BLEND_PIXEL_NONE) |
					     BIT(DRM_MODE_BLEND_PREMULTI) |
					     BIT(DRM_MODE_BLEND_COVERAGE));
	drm_plane_create_alpha_property(&vd->overlay_plane);

	ret = drm_crtc_init_with_planes(drm, &vd->crtc, &vd->plane, NULL,
					&vita_crtc_funcs, "oled");
	if (ret)
		return ret;
	drm_crtc_helper_add(&vd->crtc, &vita_crtc_helper_funcs);

	ret = drm_simple_encoder_init(drm, &vd->encoder, DRM_MODE_ENCODER_DSI);
	if (ret)
		return ret;
	vd->encoder.possible_crtcs = drm_crtc_mask(&vd->crtc);
	drm_encoder_helper_add(&vd->encoder, &vita_encoder_helper_funcs);

	ret = drm_connector_init(drm, &vd->connector, &vita_connector_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;
	drm_connector_helper_add(&vd->connector, &vita_connector_helper_funcs);
	vd->connector.display_info.width_mm = vita_panel_mode(vd)->width_mm;
	vd->connector.display_info.height_mm = vita_panel_mode(vd)->height_mm;
	return drm_connector_attach_encoder(&vd->connector, &vd->encoder);
}

static int vita_modeset_init(struct vita_display *vd)
{
	struct drm_device *drm = &vd->drm;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = 16;
	drm->mode_config.min_height = 8;
	drm->mode_config.max_width = 4096;
	drm->mode_config.max_height = 4096;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.funcs = &vita_mode_config_funcs;
	drm->mode_config.helper_private = &vita_mode_config_helpers;

	/* the panel first: the composer takes the first CRTC and connector */
	if (!vd->tv) {
		ret = vita_panel_kms_init(vd);
		if (ret)
			return ret;
	}
	if (vd->hdmi) {
		ret = vita_hdmi_init(vd);
		if (ret)
			return ret;
	}

	ret = drm_vblank_init(drm, drm->mode_config.num_crtc);
	if (ret)
		return ret;
	drm_mode_config_reset(drm);
	drmm_kms_helper_poll_init(drm);
	return 0;
}

DEFINE_DRM_GEM_DMA_FOPS(vita_display_fops);

static const struct dma_buf_attach_ops vita_p2p_attach_ops = {
	.allow_peer2peer = true,
};

/*
 * drm_gem_prime_import_dev with a peer-to-peer attachment: psp2sgx exports its
 * CDRAM objects, which have no struct pages, only to importers that take an
 * address range. The scanout needs nothing else (one contiguous range).
 */
static struct drm_gem_object *vita_gem_prime_import(struct drm_device *drm,
						    struct dma_buf *dma_buf)
{
	struct dma_buf_attachment *attach;
	struct drm_gem_object *obj;
	struct sg_table *sgt;
	int ret;

	if (drm_gem_is_prime_exported_dma_buf(drm, dma_buf)) {
		obj = dma_buf->priv;
		drm_gem_object_get(obj);
		return obj;
	}
	attach = dma_buf_dynamic_attach(dma_buf, drm->dev, &vita_p2p_attach_ops, NULL);
	if (IS_ERR(attach))
		return ERR_CAST(attach);
	get_dma_buf(dma_buf);
	sgt = dma_buf_map_attachment_unlocked(attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto err_detach;
	}
	obj = drm_gem_dma_prime_import_sg_table(drm, attach, sgt);
	if (IS_ERR(obj)) {
		ret = PTR_ERR(obj);
		goto err_unmap;
	}
	obj->import_attach = attach;
	obj->resv = dma_buf->resv;
	return obj;

err_unmap:
	dma_buf_unmap_attachment_unlocked(attach, sgt, DMA_BIDIRECTIONAL);
err_detach:
	dma_buf_detach(dma_buf, attach);
	dma_buf_put(dma_buf);
	return ERR_PTR(ret);
}

static void vita_boot_fb_release(struct work_struct *work)
{
	psp2sgx_cdram_release_boot_fb();
}

/*
 * A dumb buffer (hwcomposer's screens before SurfaceFlinger's first frame,
 * the fbdev console) in CDRAM from psp2sgx's allocator: a DMA GEM object
 * whose DMA address is the range's physical address (no IOMMU), mapped
 * write-combined for the CPU as the GPU's CDRAM objects are.
 */
struct vita_cdram_gem {
	struct drm_gem_dma_object dma;
	struct drm_mm_node node;
};

static void vita_cdram_gem_free(struct drm_gem_object *obj)
{
	struct drm_gem_dma_object *dma = to_drm_gem_dma_obj(obj);
	struct vita_cdram_gem *c = container_of(dma, struct vita_cdram_gem, dma);

	if (dma->vaddr)
		memunmap(dma->vaddr);
	drm_gem_object_release(obj);
	psp2sgx_cdram_free(&c->node);
	kfree(c);
}

static int vita_cdram_gem_mmap(struct drm_gem_object *obj, struct vm_area_struct *vma)
{
	const struct drm_gem_dma_object *dma = to_drm_gem_dma_obj(obj);
	const unsigned long size = vma->vm_end - vma->vm_start;

	if (vma_is_cow_mapping(vma))
		return -EINVAL;
	/* drm_gem_mmap() leaves the fake offset in */
	vma->vm_pgoff -= drm_vma_node_start(&obj->vma_node);
	if (vma->vm_pgoff >= obj->size >> PAGE_SHIFT ||
	    size > obj->size - (vma->vm_pgoff << PAGE_SHIFT))
		return -EINVAL;
	vm_flags_set(vma, VM_IO | VM_PFNMAP | VM_DONTEXPAND | VM_DONTDUMP);
	vma->vm_page_prot = pgprot_writecombine(vm_get_page_prot(vma->vm_flags));
	return io_remap_pfn_range(vma, vma->vm_start, PHYS_PFN(dma->dma_addr) + vma->vm_pgoff,
				  size, vma->vm_page_prot);
}

static int vita_cdram_gem_vmap(struct drm_gem_object *obj, struct iosys_map *map)
{
	iosys_map_set_vaddr(map, to_drm_gem_dma_obj(obj)->vaddr);
	return 0;
}

static const struct drm_gem_object_funcs vita_cdram_gem_funcs = {
	.free = vita_cdram_gem_free,
	.mmap = vita_cdram_gem_mmap,
	.vmap = vita_cdram_gem_vmap,
};

static int vita_dumb_create(struct drm_file *file, struct drm_device *drm,
			    struct drm_mode_create_dumb *args)
{
	struct vita_cdram_gem *c;
	struct drm_gem_object *obj;
	int ret;

	ret = drm_mode_size_dumb(drm, args, 0, 0);
	if (ret)
		return ret;
	c = kzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	ret = psp2sgx_cdram_alloc(PAGE_ALIGN(args->size), &c->node);
	if (ret) {
		kfree(c);
		return ret;
	}
	obj = &c->dma.base;
	obj->funcs = &vita_cdram_gem_funcs;
	drm_gem_private_object_init(drm, obj, c->node.size);
	c->dma.dma_addr = c->node.start;
	c->dma.vaddr = memremap(c->node.start, c->node.size, MEMREMAP_WC);
	ret = c->dma.vaddr ? drm_gem_create_mmap_offset(obj) : -ENOMEM;
	if (!ret)
		ret = drm_gem_handle_create(file, obj, &args->handle);
	drm_gem_object_put(obj);
	return ret;
}

static const struct drm_driver vita_display_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.fops = &vita_display_fops,
	.name = "vita-display",
	.desc = "PlayStation Vita display",
	.major = 1,
	.minor = 0,
	DRM_GEM_DMA_DRIVER_OPS_WITH_DUMB_CREATE(vita_dumb_create),
	.gem_prime_import = vita_gem_prime_import,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static void __iomem *vita_map_shared(struct platform_device *pdev, const char *name)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!res)
		return IOMEM_ERR_PTR(-EINVAL);
	/* Pervasive is shared with the reset, clock and USB drivers */
	return devm_ioremap(&pdev->dev, res->start, resource_size(res)) ?:
	       IOMEM_ERR_PTR(-ENOMEM);
}

static void vita_put_i2c(void *client)
{
	put_device(&((struct i2c_client *)client)->dev);
}

/*
 * sony,panel: "oled", "lcd" with its second supply and sony,backlight, or "none"
 * on the PS TV
 */
static int vita_panel_parse(struct device *dev, struct vita_display *vd)
{
	struct device_node *np;
	const char *panel;
	int ret;

	ret = of_property_read_string(dev->of_node, "sony,panel", &panel);
	if (ret)
		return dev_err_probe(dev, ret, "no sony,panel\n");
	if (!strcmp(panel, "none"))
		vd->tv = true;
	else if (!strcmp(panel, "lcd"))
		vd->lcd = true;
	else if (strcmp(panel, "oled"))
		return dev_err_probe(dev, -EINVAL, "sony,panel \"%s\": oled, lcd or none\n",
				     panel);
	if (!vd->lcd)
		return 0;

	vd->power2 = devm_gpiod_get_index(dev, "power", 1, GPIOD_ASIS);
	if (IS_ERR(vd->power2))
		return dev_err_probe(dev, PTR_ERR(vd->power2), "the LCD needs two supply GPIOs\n");
	np = of_parse_phandle(dev->of_node, "sony,backlight", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "the LCD needs sony,backlight\n");
	vd->lcd_bl = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!vd->lcd_bl)
		return dev_err_probe(dev, -EPROBE_DEFER, "no LCD backlight on I2C yet\n");
	return devm_add_action_or_reset(dev, vita_put_i2c, vd->lcd_bl);
}

static void vita_iftu_program_boot_fb(void __iomem *p, u32 fb_paddr, u32 in_w, u32 in_h,
				      u32 out_w, u32 out_h, u32 step_x, u32 step_y)
{
	int b;

	for (b = 0; b < 2; b++) {
		void __iomem *bank = p + IFTU_BANK(b);

		writel(fb_paddr, bank + BANK_PADDR);
		writel(0, bank + 0x04);
		writel(0, bank + 0x08);
		writel(0, bank + 0x20);
		writel(0, bank + 0x24);
		writel(0, bank + 0x28);
		writel(IFTU_FMT_RGBA, bank + BANK_FORMAT);
		writel(in_w, bank + BANK_WIDTH);
		writel(in_h, bank + BANK_HEIGHT);
		writel(0, bank + BANK_BLANK);
		writel(0, bank + BANK_LEFTOVER);
		writel(0, bank + 0x58);
		writel(0, bank + 0x60);
		writel(0, bank + 0x64);
		writel(0, bank + 0x68);
		writel(0, bank + 0x6c);
		writel(IFTU_OUT_FORMAT, bank + BANK_OUT_FORMAT);
		writel(out_w, bank + BANK_OUT_WIDTH);
		writel(out_h, bank + BANK_OUT_HEIGHT);
		writel(step_x, bank + BANK_SRC_W);
		writel(step_y, bank + BANK_SRC_H);
		writel(0, bank + 0xc8);
		writel(0, bank + 0xcc);
		writel(0, bank + 0xd0);
		writel(0, bank + 0xd4);
	}
}

static void vita_takeover_cold_restart_oled(struct vita_display *vd, u32 fb_paddr)
{
	unsigned long flags;

	perv_rmw(vd, vd->gate + PERV_IFTU, 0, 1);
	perv_rmw(vd, vd->reset + PERV_IFTU, 1, 0);
	vita_dsi_pll_on(vd);
	perv_rmw(vd, vd->gate + PERV_DSI0, 0, 0xf);
	perv_rmw(vd, vd->reset + PERV_DSI0, 7, 0);
	writel(0, vd->misc + MISC_DSI0);
	vita_dsi_enable_head(vd);

	spin_lock_irqsave(&vd->iftu_lock, flags);
	vita_iftu_plane_regs_irq(vd->iftu[PLANE_A], hdmi_csc1, oled_csc2, 0xff,
				 OLED_WIDTH, OLED_HEIGHT, false);
	vita_iftu_program_boot_fb(vd->iftu[PLANE_A], fb_paddr, OLED_WIDTH, OLED_HEIGHT,
				  OLED_WIDTH, OLED_HEIGHT, 0x10000, 0x10000);
	writel(0, vd->iftuc + IFTUC_SELECT(PLANE_A));
	writel(0, vd->iftuc + IFTUC_CONTROL);
	writel(1, vd->iftuc + IFTUC_START);
	mb();
	vita_iftu_plane_regs_irq(vd->iftu[PLANE_B], oled_csc1, oled_csc2, 0x100,
				 OLED_WIDTH, OLED_HEIGHT, false);
	writel(2, vd->iftuc + IFTUC_MERGE);
	writel(0, vd->iftuc + IFTUC_SELECT(PLANE_B));
	writel(BIT(0), vd->iftuc + IFTUC_CONTROL);
	writel(1, vd->iftuc + IFTUC_START);
	readl(vd->iftuc + IFTUC_START);
	writel(0, vd->iftu[PLANE_A] + IFTU_INT_STATUS);
	writel(0, vd->iftu[PLANE_B] + IFTU_INT_STATUS);
	mb();
	vd->last_bank[PLANE_A] = 0;
	vd->last_bank[PLANE_B] = 0;
	vd->iftuc_merge = 2;
	vd->alpha_b = 0x100;
	spin_unlock_irqrestore(&vd->iftu_lock, flags);

	vita_dsi_start_display(vd);
}

static void vita_takeover_cold_restart_hdmi(struct vita_display *vd, u32 fb_paddr,
					    u32 in_w, u32 in_h, u32 step_x, u32 step_y)
{
	unsigned long flags;

	perv_rmw(vd, vd->gate + PERV_IFTU, 0, 1);
	perv_rmw(vd, vd->reset + PERV_IFTU, 1, 0);
	vita_pll_on(vd->baseclk + BASECLK_DSI1, hdmi_pll, 0);
	perv_rmw(vd, vd->gate + PERV_DSI1, 0, 0xf);
	perv_rmw(vd, vd->reset + PERV_DSI1, 7, 0);
	writel(0, vd->misc + MISC_DSI1);
	vita_dsi_head_on(vd, vd->hdmi_dsi, HDMI_DSI_LANES, hdmi_phy, hdmi_program,
			 ARRAY_SIZE(hdmi_program));

	spin_lock_irqsave(&vd->hdmi_lock, flags);
	vita_iftu_plane_regs_irq(vd->hdmi_iftu, hdmi_csc1, hdmi_csc2_a, 0xff,
				 HDMI_WIDTH, HDMI_HEIGHT, false);
	vita_iftu_program_boot_fb(vd->hdmi_iftu, fb_paddr, in_w, in_h,
				  HDMI_WIDTH, HDMI_HEIGHT, step_x, step_y);
	writel(0, vd->hdmi_iftuc + IFTUC_SELECT(PLANE_A));
	writel(0, vd->hdmi_iftuc + IFTUC_CONTROL);
	writel(1, vd->hdmi_iftuc + IFTUC_START);
	mb();
	vita_iftu_plane_regs_irq(vd->hdmi_iftu_b, hdmi_csc1, hdmi_csc2_b, 0x100,
				 HDMI_WIDTH, HDMI_HEIGHT, false);
	writel(2, vd->hdmi_iftuc + IFTUC_MERGE);
	writel(0, vd->hdmi_iftuc + IFTUC_SELECT(PLANE_B));
	writel(BIT(0), vd->hdmi_iftuc + IFTUC_CONTROL);
	writel(1, vd->hdmi_iftuc + IFTUC_START);
	readl(vd->hdmi_iftuc + IFTUC_START);
	writel(0, vd->hdmi_iftu + IFTU_INT_STATUS);
	writel(0, vd->hdmi_iftu_b + IFTU_INT_STATUS);
	mb();
	vd->hdmi_last_bank = 0;
	vd->hdmi_last_bank_b = 0;
	vd->hdmi_alpha_b = 0x100;
	vd->hdmi_merge_b = 2;
	spin_unlock_irqrestore(&vd->hdmi_lock, flags);

	vita_dsi_video_on(vd->hdmi_dsi, hdmi_timing, ARRAY_SIZE(hdmi_timing), true);
}

static void vita_takeover_stop_dsi(struct vita_display *vd, void __iomem *dsi,
				   int lanes, u32 misc_off, u32 perv_off,
				   u32 baseclk_off)
{
	vita_dsi_blank_video(vd, dsi, lanes);
	msleep(42);
	vita_dsi_head_off(vd, dsi, lanes);
	writel(1, vd->misc + misc_off);
	perv_rmw(vd, vd->gate + perv_off, 0xf, 0);
	perv_rmw(vd, vd->reset + perv_off, 0, 7);
	vita_pll_off(vd->baseclk + baseclk_off);
}

/*
 * The panel's DDB, read as SceOled (SceLcd) does at module start, with its
 * supply on for the read only if it was off. Preserve a clean bootloader head
 * without live register mutation; if the bootloader did not mark sony,iftu-clean
 * or any IFTU error bit is already set, stop DSI, pulse PERV_RESET + PERV_IFTU,
 * and bring the head(s) up cleanly in SceDisplay's exact order.
 */
static int vita_display_take_over(struct vita_display *vd)
{
	bool running = readl(vd->gate + PERV_DSI0) & 0xf;
	bool powered = gpiod_get_value(vd->power) > 0;
	bool iftu_clean = of_property_present(vd->drm.dev->of_node, "sony,iftu-clean");
	int level = 0;

	mutex_lock(&vd->panel_lock);
	vita_oled_spi_setup(vd);
	if (!powered) {
		gpiod_direction_output(vd->power, 1);
		if (vd->lcd)
			gpiod_direction_output(vd->power2, 1);
		msleep(20);
	}
	vita_panel_identify(vd);
	if (!running) {
		if (!powered)
			vita_panel_unprepare(vd);
		vita_oled_spi_shutdown(vd);
	} else if (vd->lcd) {
		level = i2c_smbus_read_byte_data(vd->lcd_bl, LCD_BL_LEVEL);
		vd->lcd_bl_level = max(level, 0);
	}
	vd->panel_prepared = running;
	mutex_unlock(&vd->panel_lock);
	if (level < 0)
		return dev_err_probe(vd->drm.dev, level, "LCD backlight not answering\n");

	/* nothing scans the boot loader's framebuffer unless its head runs on */
	if (!running)
		psp2sgx_cdram_release_boot_fb();
	vd->boot_fb_held = running;
	if (running) {
		unsigned long flags;
		u32 s0a, s0b, s1a = 0, s1b = 0, err;

		perv_rmw(vd, vd->gate + PERV_IFTU, 0, 1);
		perv_rmw(vd, vd->reset + PERV_IFTU, 1, 0);
		s0a = readl(vd->iftu[PLANE_A] + IFTU_INT_STATUS);
		s0b = readl(vd->iftu[PLANE_B] + IFTU_INT_STATUS);
		if (vd->hdmi_head_up) {
			s1a = readl(vd->hdmi_iftu + IFTU_INT_STATUS);
			s1b = readl(vd->hdmi_iftu_b + IFTU_INT_STATUS);
		}
		err = (s0a | s0b | s1a | s1b) & ~0x108u;

		if (iftu_clean && !err) {
			/*
			 * Bootloader already pulsed PERV_RESET + PERV_IFTU and
			 * programmed Linux's exact CSC/alpha/merge before
			 * starting DSI video: adopt with zero live mutation.
			 */
			drm_info(&vd->drm, "preserving the clean head the boot loader started\n");
			spin_lock_irqsave(&vd->iftu_lock, flags);
			writel(0, vd->iftu[PLANE_A] + IFTU_INT_ENABLE);
			writel(0, vd->iftu[PLANE_A] + IFTU_KICK);
			writel(0, vd->iftu[PLANE_A] + IFTU_INT_STATUS);
			writel(0, vd->iftu[PLANE_B] + IFTU_INT_ENABLE);
			writel(0, vd->iftu[PLANE_B] + IFTU_KICK);
			writel(0, vd->iftu[PLANE_B] + IFTU_INT_STATUS);
			mb();
			vd->last_bank[PLANE_A] =
				(readl(vd->iftu[PLANE_A] + IFTU_BANK_LIVE) >> 1) & 1;
			vd->last_bank[PLANE_B] =
				(readl(vd->iftu[PLANE_B] + IFTU_BANK_LIVE) >> 1) & 1;
			vd->iftuc_merge = 2;
			vd->alpha_b = 0x100;
			spin_unlock_irqrestore(&vd->iftu_lock, flags);

			if (vd->hdmi_head_up) {
				spin_lock_irqsave(&vd->hdmi_lock, flags);
				writel(0, vd->hdmi_iftu + IFTU_INT_ENABLE);
				writel(0, vd->hdmi_iftu + IFTU_KICK);
				writel(0, vd->hdmi_iftu + IFTU_INT_STATUS);
				writel(0, vd->hdmi_iftu_b + IFTU_INT_ENABLE);
				writel(0, vd->hdmi_iftu_b + IFTU_KICK);
				writel(0, vd->hdmi_iftu_b + IFTU_INT_STATUS);
				mb();
				vd->hdmi_last_bank =
					(readl(vd->hdmi_iftu + IFTU_BANK_LIVE) >> 1) & 1;
				vd->hdmi_last_bank_b =
					(readl(vd->hdmi_iftu_b + IFTU_BANK_LIVE) >> 1) & 1;
				vd->hdmi_alpha_b = 0x100;
				vd->hdmi_merge_b = 2;
				spin_unlock_irqrestore(&vd->hdmi_lock, flags);
			}
		} else {
			int live = (readl(vd->iftu[PLANE_A] + IFTU_BANK_LIVE) >> 1) & 1;
			u32 fb_paddr = readl(vd->iftu[PLANE_A] + IFTU_BANK(live) + BANK_PADDR);

			if (!fb_paddr)
				fb_paddr = 0x20000000;
			drm_info(&vd->drm,
				 "resetting PERV_IFTU on handover (clean=%u status=%#x/%#x/%#x/%#x fb=%#x)\n",
				 iftu_clean, s0a, s0b, s1a, s1b, fb_paddr);
			vita_panel_off(vd);
			spin_lock_irqsave(&vd->iftu_lock, flags);
			vita_iftu_plane_off(vd->iftu[PLANE_A]);
			vita_iftu_plane_off(vd->iftu[PLANE_B]);
			spin_unlock_irqrestore(&vd->iftu_lock, flags);
			vita_takeover_stop_dsi(vd, vd->dsi, 2, MISC_DSI0, PERV_DSI0, BASECLK_DSI0);
			if (vd->hdmi_head_up) {
				spin_lock_irqsave(&vd->hdmi_lock, flags);
				vita_iftu_plane_off(vd->hdmi_iftu);
				vita_iftu_plane_off(vd->hdmi_iftu_b);
				spin_unlock_irqrestore(&vd->hdmi_lock, flags);
				vita_takeover_stop_dsi(vd, vd->hdmi_dsi, HDMI_DSI_LANES,
						       MISC_DSI1, PERV_DSI1, BASECLK_DSI1);
			}
			vita_iftu_reset_pulse(vd);
			vita_takeover_cold_restart_oled(vd, fb_paddr);
			if (vd->hdmi_head_up)
				vita_takeover_cold_restart_hdmi(vd, fb_paddr, OLED_WIDTH,
								OLED_HEIGHT, vd->hdmi_step[0],
								vd->hdmi_step[1]);
			vita_panel_on(vd);
		}
		vd->handover_pending = true;
		vd->head_up = true;
		vd->scanout_plane = PLANE_A;
		vd->panel_on = true;
	}
	return 0;
}

/*
 * The PS TV's head as the boot loader leaves it running (DSI1's gate +0x84 set):
 * adopt with zero live mutation when sony,iftu-clean is present and no error
 * bit is set, otherwise stop DSI1, pulse PERV_RESET + PERV_IFTU, and restart
 * IFTU1/DSI1 cleanly in SceDisplay's order.
 */
static void vita_tv_take_over(struct vita_display *vd)
{
	unsigned long flags;
	bool iftu_clean = of_property_present(vd->drm.dev->of_node, "sony,iftu-clean");
	u32 s1a, s1b, err;

	vd->hdmi_head_up = readl(vd->gate + PERV_DSI1) & 0xf;
	vd->boot_fb_held = vd->hdmi_head_up;
	if (!vd->hdmi_head_up) {
		psp2sgx_cdram_release_boot_fb();
		return;
	}
	perv_rmw(vd, vd->gate + PERV_IFTU, 0, 1);
	perv_rmw(vd, vd->reset + PERV_IFTU, 1, 0);
	writel(0, vd->hdmi_dsi + DSI_INT_ENABLE);
	writel(readl(vd->hdmi_dsi + DSI_INT_STATUS), vd->hdmi_dsi + DSI_INT_STATUS);
	readl(vd->hdmi_dsi + DSI_INT_STATUS);
	s1a = readl(vd->hdmi_iftu + IFTU_INT_STATUS);
	s1b = readl(vd->hdmi_iftu_b + IFTU_INT_STATUS);
	err = (s1a | s1b) & ~0x108u;

	if (iftu_clean && !err) {
		drm_info(&vd->drm, "preserving the clean HDMI head the boot loader started\n");
		spin_lock_irqsave(&vd->hdmi_lock, flags);
		writel(0, vd->hdmi_iftu + IFTU_INT_ENABLE);
		writel(0, vd->hdmi_iftu + IFTU_KICK);
		writel(0, vd->hdmi_iftu + IFTU_INT_STATUS);
		writel(0, vd->hdmi_iftu_b + IFTU_INT_ENABLE);
		writel(0, vd->hdmi_iftu_b + IFTU_KICK);
		writel(0, vd->hdmi_iftu_b + IFTU_INT_STATUS);
		mb();
		vd->hdmi_last_bank = (readl(vd->hdmi_iftu + IFTU_BANK_LIVE) >> 1) & 1;
		vd->hdmi_last_bank_b = (readl(vd->hdmi_iftu_b + IFTU_BANK_LIVE) >> 1) & 1;
		vd->hdmi_alpha_b = 0x100;
		vd->hdmi_merge_b = 2;
		spin_unlock_irqrestore(&vd->hdmi_lock, flags);
	} else {
		int live = (readl(vd->hdmi_iftu + IFTU_BANK_LIVE) >> 1) & 1;
		u32 fb_paddr = readl(vd->hdmi_iftu + IFTU_BANK(live) + BANK_PADDR);

		if (!fb_paddr)
			fb_paddr = 0x20000000;
		drm_info(&vd->drm,
			 "resetting PERV_IFTU on HDMI handover (clean=%u status=%#x/%#x fb=%#x)\n",
			 iftu_clean, s1a, s1b, fb_paddr);
		spin_lock_irqsave(&vd->hdmi_lock, flags);
		vita_iftu_plane_off(vd->hdmi_iftu);
		vita_iftu_plane_off(vd->hdmi_iftu_b);
		spin_unlock_irqrestore(&vd->hdmi_lock, flags);
		vita_takeover_stop_dsi(vd, vd->hdmi_dsi, HDMI_DSI_LANES,
				       MISC_DSI1, PERV_DSI1, BASECLK_DSI1);
		vita_iftu_reset_pulse(vd);
		vita_takeover_cold_restart_hdmi(vd, fb_paddr, HDMI_WIDTH, HDMI_HEIGHT,
						0x10000, 0x10000);
	}
	vd->handover_pending = true;
}

static int vita_iftu_request_irqs(struct vita_display *vd)
{
	struct device *dev = vd->drm.dev;
	static const char *const names[2] = { "vita-iftu0a", "vita-iftu0b" };
	static const char *const hdmi_names[2] = { "vita-iftu1a", "vita-iftu1b" };
	int i, ret;

	if (!vd->tv) {
		for (i = 0; i < 2; i++) {
			if (vd->iftu_irq[i] <= 0)
				continue;
			vd->iftu_irq_ctx[i].vd = vd;
			vd->iftu_irq_ctx[i].base = vd->iftu[i];
			vd->iftu_irq_ctx[i].ctl = vd->iftuc;
			vd->iftu_irq_ctx[i].dsi = vd->dsi;
			vd->iftu_irq_ctx[i].lock = &vd->iftu_lock;
			vd->iftu_irq_ctx[i].name = names[i];
			vd->iftu_irq_ctx[i].err_streak = 0;
			vd->iftu_irq_ctx[i].is_hdmi = false;
			ret = devm_request_irq(dev, vd->iftu_irq[i], vita_iftu_irq,
					       IRQF_NO_AUTOEN, names[i], &vd->iftu_irq_ctx[i]);
			if (ret)
				return ret;
		}
		if (vd->head_up) {
			unsigned long flags;

			spin_lock_irqsave(&vd->iftu_lock, flags);
			for (i = 0; i < 2; i++) {
				writel(0, vd->iftu[i] + IFTU_KICK);
				writel(0, vd->iftu[i] + IFTU_INT_STATUS);
				readl(vd->iftu[i] + IFTU_INT_STATUS);
				writel(0x108, vd->iftu[i] + IFTU_INT_ENABLE);
			}
			mb();
			spin_unlock_irqrestore(&vd->iftu_lock, flags);
			vita_iftu_irqs_enable(vd);
		}
	}
	if (vd->hdmi) {
		void __iomem *bases[2] = { vd->hdmi_iftu, vd->hdmi_iftu_b };

		for (i = 0; i < 2; i++) {
			if (vd->hdmi_iftu_irq[i] <= 0)
				continue;
			vd->hdmi_iftu_irq_ctx[i].vd = vd;
			vd->hdmi_iftu_irq_ctx[i].base = bases[i];
			vd->hdmi_iftu_irq_ctx[i].ctl = vd->hdmi_iftuc;
			vd->hdmi_iftu_irq_ctx[i].dsi = vd->hdmi_dsi;
			vd->hdmi_iftu_irq_ctx[i].lock = &vd->hdmi_lock;
			vd->hdmi_iftu_irq_ctx[i].name = hdmi_names[i];
			vd->hdmi_iftu_irq_ctx[i].err_streak = 0;
			vd->hdmi_iftu_irq_ctx[i].is_hdmi = true;
			ret = devm_request_irq(dev, vd->hdmi_iftu_irq[i], vita_iftu_irq,
					       IRQF_NO_AUTOEN, hdmi_names[i],
					       &vd->hdmi_iftu_irq_ctx[i]);
			if (ret)
				return ret;
		}
		if (vd->hdmi_head_up) {
			unsigned long flags;

			spin_lock_irqsave(&vd->hdmi_lock, flags);
			for (i = 0; i < 2; i++) {
				writel(0, bases[i] + IFTU_KICK);
				writel(0, bases[i] + IFTU_INT_STATUS);
				readl(bases[i] + IFTU_INT_STATUS);
				writel(0x108, bases[i] + IFTU_INT_ENABLE);
			}
			mb();
			spin_unlock_irqrestore(&vd->hdmi_lock, flags);
			vita_hdmi_iftu_irqs_enable(vd);
		}
	}
	return 0;
}

static int vita_display_bind(struct vita_display *vd)
{
	struct device *dev = vd->drm.dev;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = OLED_ROWS - 1,
		.brightness = OLED_ROWS - 1 - OLED_DEFAULT_ROW,
	};
	int ret;

	vd->soc_rev = readl(vd->misc + MISC_SOC_REV);
	if (vd->tv) {
		vita_tv_take_over(vd);
	} else {
		ret = vita_display_take_over(vd);
		if (ret)
			return ret;
		writel(0, vd->dsi + DSI_INT_ENABLE);
		writel(readl(vd->dsi + DSI_INT_STATUS), vd->dsi + DSI_INT_STATUS);
		readl(vd->dsi + DSI_INT_STATUS);

		vd->backlight = devm_backlight_device_register(dev, "vita-panel", dev, vd,
							       &vita_backlight_ops, &props);
		if (IS_ERR(vd->backlight))
			return PTR_ERR(vd->backlight);
	}

	ret = vita_modeset_init(vd);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, vd->irq, vd->tv ? vita_dsi1_irq : vita_dsi_irq, 0,
			       vd->tv ? "vita-dsi1" : "vita-dsi0", vd);
	if (ret)
		return ret;
	ret = vita_iftu_request_irqs(vd);
	if (ret)
		return ret;
	ret = drm_dev_register(&vd->drm, 0);
	if (ret)
		return ret;
	vd->bound = true;
	if (vd->tv)
		drm_info(&vd->drm, "HDMI head: DSI1, IFTU1, SoC revision 0x%x\n", vd->soc_rev);
	else
		drm_info(&vd->drm, "%s head: DSI0, IFTU0, SoC revision 0x%x\n",
			 vd->lcd ? "LCD" : "OLED", vd->soc_rev);
	drm_client_setup(&vd->drm, NULL);
	if (!vd->hdmi || vd->tv)
		return 0;
	ret = drm_client_init(&vd->drm, &vd->hdmi_client, "vita-hdmi", &vita_hdmi_client_funcs);
	if (ret)
		return ret;
	/* its first hotplug call sets the head as the port is now */
	drm_client_register(&vd->hdmi_client);
	drm_info(&vd->drm, "HDMI head: DSI1, IFTU1 (scaler steps %#x %#x)\n",
		 vd->hdmi_step[0], vd->hdmi_step[1]);
	return 0;
}

static void vita_display_bind_work(struct work_struct *work)
{
	struct vita_display *vd = container_of(work, struct vita_display, bind_work);
	int ret = vita_display_bind(vd);

	if (ret)
		dev_err(vd->drm.dev, "binding with the HDMI bridge: %d\n", ret);
}

/* DSI1 as the boot loader runs it: video, 3 lanes, 24 bits a pixel */
static int vita_hdmi_host_attach(struct mipi_dsi_host *host, struct mipi_dsi_device *dsi)
{
	struct vita_display *vd = container_of(host, struct vita_display, hdmi_host);

	if (dsi->lanes != HDMI_DSI_LANES || dsi->format != MIPI_DSI_FMT_RGB888 ||
	    !(dsi->mode_flags & MIPI_DSI_MODE_VIDEO)) {
		dev_err(host->dev, "HDMI: DSI1 runs 3 lanes of RGB888 video, not %u lanes of %d\n",
			dsi->lanes, dsi->format);
		return -EINVAL;
	}
	schedule_work(&vd->bind_work);
	return 0;
}

static int vita_hdmi_host_detach(struct mipi_dsi_host *host, struct mipi_dsi_device *dsi)
{
	dev_err(host->dev, "HDMI: the bridge cannot leave the bound display\n");
	return -EBUSY;
}

static const struct mipi_dsi_host_ops vita_hdmi_host_ops = {
	.attach = vita_hdmi_host_attach,
	.detach = vita_hdmi_host_detach,
};

static void vita_hdmi_host_unregister(void *data)
{
	struct vita_display *vd = data;

	mipi_dsi_host_unregister(&vd->hdmi_host);
	cancel_work_sync(&vd->bind_work);
}

static int vita_display_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vita_display *vd;
	int ret;

	vd = devm_drm_dev_alloc(dev, &vita_display_driver, struct vita_display, drm);
	if (IS_ERR(vd))
		return PTR_ERR(vd);
	platform_set_drvdata(pdev, vd);
	spin_lock_init(&vd->perv_lock);
	spin_lock_init(&vd->iftu_lock);
	ret = drmm_mutex_init(&vd->drm, &vd->panel_lock);
	if (ret)
		return ret;
	vd->row = OLED_DEFAULT_ROW;
	vd->scanout_plane = PLANE_A;
	vd->alpha_b = 0x100;

	vd->dsi = devm_platform_ioremap_resource_byname(pdev, "dsi");
	vd->iftu[PLANE_A] = devm_platform_ioremap_resource_byname(pdev, "iftu-a");
	vd->iftu[PLANE_B] = devm_platform_ioremap_resource_byname(pdev, "iftu-b");
	vd->iftuc = devm_platform_ioremap_resource_byname(pdev, "iftu-ctl");
	vd->spi = devm_platform_ioremap_resource_byname(pdev, "spi");
	vd->misc = vita_map_shared(pdev, "misc");
	vd->reset = vita_map_shared(pdev, "reset");
	vd->gate = vita_map_shared(pdev, "gate");
	vd->baseclk = vita_map_shared(pdev, "baseclk");
	if (IS_ERR(vd->dsi) || IS_ERR(vd->iftu[PLANE_A]) || IS_ERR(vd->iftu[PLANE_B]) ||
	    IS_ERR(vd->iftuc) || IS_ERR(vd->spi) || IS_ERR(vd->misc) || IS_ERR(vd->reset) ||
	    IS_ERR(vd->gate) || IS_ERR(vd->baseclk))
		return dev_err_probe(dev, -EINVAL, "missing registers\n");

	ret = vita_panel_parse(dev, vd);
	if (ret)
		return ret;

	/*
	 * Port 1 of the OF graph: the HDMI bridge on DSI1. On the DevKit the boot
	 * loader names the head's scaler steps in sony,hdmi-mirror when it started
	 * it (DSI1 and IFTU1 plane a at 1280x720, bank 0 selected); a bridge that
	 * did not answer it leaves the OLED alone. The PS TV's head is its only one.
	 */
	spin_lock_init(&vd->hdmi_lock);
	INIT_DELAYED_WORK(&vd->hdmi_work, vita_hdmi_work);
	INIT_WORK(&vd->bind_work, vita_display_bind_work);
	INIT_DELAYED_WORK(&vd->iftu_recover_work, vita_iftu_recover_work_fn);
	if (vd->tv && !of_graph_is_present(dev->of_node))
		return dev_err_probe(dev, -EINVAL, "the PS TV needs its HDMI bridge on port 1\n");
	if (!vd->tv && of_graph_is_present(dev->of_node) &&
	    !of_property_present(dev->of_node, "sony,hdmi-mirror")) {
		dev_warn(dev, "HDMI: the boot loader did not start the head\n");
	} else if (of_graph_is_present(dev->of_node)) {
		if (!vd->tv) {
			ret = of_property_read_u32_array(dev->of_node, "sony,hdmi-mirror",
							 vd->hdmi_step, 2);
			if (ret)
				return dev_err_probe(dev, ret,
						     "sony,hdmi-mirror needs two scaler steps\n");
			vd->hdmi_head_up = true;
		}
		vd->hdmi_iftu = devm_platform_ioremap_resource_byname(pdev, "iftu1-a");
		vd->hdmi_iftu_b = devm_platform_ioremap_resource_byname(pdev, "iftu1-b");
		vd->hdmi_iftuc = devm_platform_ioremap_resource_byname(pdev, "iftu1-ctl");
		vd->hdmi_dsi = devm_platform_ioremap_resource_byname(pdev, "dsi1");
		if (IS_ERR(vd->hdmi_iftu) || IS_ERR(vd->hdmi_iftu_b) || IS_ERR(vd->hdmi_iftuc) ||
		    IS_ERR(vd->hdmi_dsi))
			return dev_err_probe(dev, -EINVAL, "HDMI without DSI1's and IFTU1's registers\n");
		vd->hdmi = true;
	}

	if (!vd->tv) {
		vd->power = devm_gpiod_get(dev, "power", GPIOD_ASIS);
		if (IS_ERR(vd->power))
			return dev_err_probe(dev, PTR_ERR(vd->power), "no panel supply GPIO\n");
	}
	vd->irq = platform_get_irq_byname(pdev, vd->tv ? "dsi1" : "dsi0");
	if (vd->irq < 0)
		return vd->irq;
	vd->iftu_irq[PLANE_A] = platform_get_irq_byname_optional(pdev, "iftu0a");
	vd->iftu_irq[PLANE_B] = platform_get_irq_byname_optional(pdev, "iftu0b");
	vd->hdmi_iftu_irq[PLANE_A] = platform_get_irq_byname_optional(pdev, "iftu1a");
	vd->hdmi_iftu_irq[PLANE_B] = platform_get_irq_byname_optional(pdev, "iftu1b");

	/* dumb buffers come from the GPU driver's CDRAM */
	if (!psp2sgx_cdram_ready())
		return dev_err_probe(dev, -EPROBE_DEFER, "waiting for psp2sgx's CDRAM\n");
	ret = devm_delayed_work_autocancel(dev, &vd->boot_fb_work, vita_boot_fb_release);
	if (ret)
		return ret;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	if (!vd->hdmi)
		return vita_display_bind(vd);

	/* the bridge attaching to DSI1 binds the DRM device */
	vd->hdmi_host.dev = dev;
	vd->hdmi_host.ops = &vita_hdmi_host_ops;
	ret = mipi_dsi_host_register(&vd->hdmi_host);
	if (ret)
		return ret;
	return devm_add_action_or_reset(dev, vita_hdmi_host_unregister, vd);
}

static void vita_display_remove(struct platform_device *pdev)
{
	struct vita_display *vd = platform_get_drvdata(pdev);

	cancel_work_sync(&vd->bind_work);
	cancel_delayed_work_sync(&vd->iftu_recover_work);
	if (!vd->bound)
		return;
	drm_dev_unplug(&vd->drm);
	drm_atomic_helper_shutdown(&vd->drm);
}

/* Sony's standby takes the head down; a screen already off left it running */
static int vita_display_suspend(struct device *dev)
{
	struct vita_display *vd = dev_get_drvdata(dev);
	int ret;

	if (!vd->bound)
		return 0;
	vd->suspending = true;
	cancel_delayed_work_sync(&vd->iftu_recover_work);
	ret = drm_mode_config_helper_suspend(&vd->drm);
	if (ret) {
		vd->suspending = false;
		return ret;
	}
	vd->handover_pending = false;
	if (vd->head_up) {
		vita_head_disable(vd);
		vd->head_up = false;
	}
	if (vd->hdmi_head_up) {
		vita_hdmi_head_disable(vd);
		vd->hdmi_head_up = false;
	}
	return 0;
}

static int vita_display_resume(struct device *dev)
{
	struct vita_display *vd = dev_get_drvdata(dev);
	int ret;

	if (!vd->bound)
		return 0;
	vd->suspending = false;
	ret = drm_mode_config_helper_resume(&vd->drm);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vita_display_pm, vita_display_suspend, vita_display_resume);

static const struct of_device_id vita_display_of_match[] = {
	{ .compatible = "sony,vita-display" },
	{ }
};
MODULE_DEVICE_TABLE(of, vita_display_of_match);

/*
 * No shutdown: a restart and a power-off return to the boot loader
 * (mach-vita/restart.c), which takes the head over running, as the Vita OS
 * leaves it. Its display init does not power the panel up from off (the
 * power GPIO with no 120 ms before the first command, as vita_panel_prepare
 * waits), which the head disable would leave.
 */
static struct platform_driver vita_display_platform_driver = {
	.probe = vita_display_probe,
	.remove = vita_display_remove,
	.driver = {
		.name = "vita-display",
		.of_match_table = vita_display_of_match,
		.pm = pm_sleep_ptr(&vita_display_pm),
	},
};
module_platform_driver(vita_display_platform_driver);

MODULE_DESCRIPTION("PlayStation Vita display (OLED or LCD panel, DevKit and PS TV HDMI)");
MODULE_LICENSE("GPL");
