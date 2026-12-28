/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * /dev/vita-venezia: audio decoding on the PlayStation Vita's Venezia codec engine. Each open
 * file is one decoder: VITA_VNZ_IOC_OPEN picks the codec and describes the stream, then each
 * VITA_VNZ_IOC_DECODE decodes one frame to interleaved 16-bit PCM.
 */
#ifndef _UAPI_LINUX_VITA_VENEZIA_H
#define _UAPI_LINUX_VITA_VENEZIA_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define VITA_VNZ_CODEC_MP3	0x1004	/* MPEG-1, 2 and 2.5 layer III */
#define VITA_VNZ_CODEC_AAC	0x1005	/* AAC-LC and HE-AAC, ADTS or raw frames */

/*
 * The stream, as Sony's SceAudiodecInfo words after its size:
 *   MP3: info[0] channels (1, 2), info[1] MPEG version (3 MPEG-1, 2 MPEG-2, 0 MPEG-2.5)
 *   AAC: info[0] 1 for ADTS frames, 0 for raw ones, info[1] channels (1, 2),
 *        info[2] the sample rate, info[3] 1 for SBR (HE-AAC)
 */
struct vita_vnz_open {
	__u32 codec;
	__u32 info[4];
};

struct vita_vnz_decode {
	__u64 es;		/* in: the frame */
	__u32 es_size;		/* in: its bytes; out: the bytes Venezia consumed */
	__u32 pcm_size;		/* in: the PCM buffer's bytes; out: the bytes decoded */
	__u64 pcm;		/* in: the PCM buffer */
	__u32 info[4];		/* out: the stream's words as Venezia leaves them */
};

#define VITA_VNZ_IOC_OPEN	_IOW(0xc7, 0x00, struct vita_vnz_open)
#define VITA_VNZ_IOC_DECODE	_IOWR(0xc7, 0x01, struct vita_vnz_decode)

/* Venezia hardware JPEG decode (0x1c0: JPEG -> YCbCr) */
struct vita_vnz_jpeg_decode {
	__u64 in_buf;		/* in: JPEG bitstream */
	__u32 in_size;		/* in: JPEG byte length */
	__u32 decode_mode;	/* in: 1 = normal */
	__u32 downscale;	/* in: 1, 2, 4, or 8 */
	__u32 sampling;		/* out: Venezia sampling/colorspace word */
	__u64 out_buf;		/* in: destination YCbCr buffer */
	__u32 out_size;		/* in: destination capacity */
	__u16 width;		/* out: decoded width */
	__u16 height;		/* out: decoded height */
};

/* Venezia hardware JPEG encode (0x1c5: YCbCr420/422 -> JPEG) */
#define VITA_VNZ_JPEG_FMT_YUV420	8
#define VITA_VNZ_JPEG_FMT_YUV422	9

struct vita_vnz_jpeg_encode {
	__u64 in_buf;		/* in: YCbCr420/422 planar input */
	__u32 in_size;		/* in: input bytes */
	__u16 valid_w;		/* in: active picture width */
	__u16 valid_h;		/* in: active picture height */
	__u16 frame_w;		/* in: 16-aligned width */
	__u16 frame_h;		/* in: 16-aligned (420) or 8-aligned (422) height */
	__u8  pixel_format;	/* in: VITA_VNZ_JPEG_FMT_YUV420 or _YUV422 */
	__u8  compression;	/* in: 1..255 (default 0x40; lower = higher quality) */
	__u8  header_mode;	/* in: 0 = JFIF, 1 = MJPEG */
	__u8  pad;
	__u64 out_buf;		/* in: destination JPEG buffer */
	__u32 out_size;		/* in: capacity (256B-aligned); out: encoded JPEG bytes */
	__u32 reserved;
};

#define VITA_VNZ_IOC_JPEG_DECODE _IOWR(0xc7, 0x02, struct vita_vnz_jpeg_decode)
#define VITA_VNZ_IOC_JPEG_ENCODE _IOWR(0xc7, 0x03, struct vita_vnz_jpeg_encode)

#endif
