/* SPDX-License-Identifier: GPL-2.0 */
#ifndef VITA_IFTU2_H
#define VITA_IFTU2_H

#include <linux/types.h>

struct device;
struct vita_iftu2;

#define VITA_IFTU2_FMT_RGBA	0x10		/* bytes R, G, B, A (alpha 0xff) */
#define VITA_IFTU2_FMT_BGRA	0x20		/* bytes B, G, R, A */
#define VITA_IFTU2_FMT_NV12	0x10000		/* luma, then Cb/Cr pairs */
#define VITA_IFTU2_FMT_YCBCR420	0x20000		/* three planes */
#define VITA_IFTU2_FMT_YCBCR422	0x200000	/* three planes */
#define VITA_IFTU2_FMT_VNZ_AVC	0x80020000	/* Venezia H.264 encoder 2-plane YCbCr 4:2:0 */
#define VITA_IFTU2_FMT_VIP	0x80140000	/* the VIP's frames: one address, its own layout */

/*
 * A picture converted to another layout at 1:1, YCbCr through RGB (BT.601, limited range).
 * The width is a multiple of 16; dst_pitch the destination's bytes a line (0: the width's):
 * any for RGB, the width for NV12, the width rounded up to 32 for three planes (IFTU2 writes
 * their chroma rows, half a line, in multiples of 16 bytes).
 */
struct vita_iftu2_job {
	u32 src_format, width, height;
	u32 src[3];
	u32 dst_format;
	u32 dst[3];
	u32 dst_pitch;
};

struct vita_iftu2 *devm_vita_iftu2_get(struct device *dev);
int vita_iftu2_start(struct vita_iftu2 *iftu, const struct vita_iftu2_job *job,
		     void (*done)(void *ctx), void *ctx);
int vita_iftu2_run(struct vita_iftu2 *iftu, const struct vita_iftu2_job *job);
void vita_iftu2_abort(struct vita_iftu2 *iftu);

#endif
