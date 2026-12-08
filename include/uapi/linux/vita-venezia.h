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

#endif
