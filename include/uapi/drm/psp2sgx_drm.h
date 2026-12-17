/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * psp2sgx: the PowerVR SGX543MP4+ of the PlayStation Vita.
 *
 * None of Sony's firmware runs.  Userspace allocates buffer objects, which
 * the kernel maps into a GPU address space of their own per open file, and
 * submits jobs: a list of register operations that the kernel checks
 * against what a render may touch and runs in order through its own
 * microkernel on the GPU.  Shader and PDS programs, vertex control streams
 * and everything else the hardware reads come from buffer objects.
 *
 * The parameter buffer is the kernel's, one for every context as Sony's:
 * mapped at the scene requestor base in every address space, its free list
 * loaded once, every render's pages given back by its 3D.  A render's
 * region headers, tail pointer caches and background object records go in
 * PSP2SGX_BO_HEAP_SCENE, within the 256 MiB above that base.
 */
#ifndef __PSP2SGX_DRM_H__
#define __PSP2SGX_DRM_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define PSP2SGX_UAPI_VERSION	4

enum drm_psp2sgx_param {
	DRM_PSP2SGX_PARAM_UAPI_VERSION,
	DRM_PSP2SGX_PARAM_CORE_ID,		/* EUR_CR_CORE_ID */
	DRM_PSP2SGX_PARAM_CORE_REVISION,	/* EUR_CR_CORE_REVISION */
	DRM_PSP2SGX_PARAM_NUM_CORES,
	/* GPU virtual address ranges of the heaps (see PSP2SGX_BO_HEAP_*) */
	DRM_PSP2SGX_PARAM_GENERAL_HEAP_BASE,
	DRM_PSP2SGX_PARAM_GENERAL_HEAP_SIZE,
	/* USSE code windows: code base 0 (vertex) and 1 (fragment) */
	DRM_PSP2SGX_PARAM_CODE_VERTEX_BASE,
	DRM_PSP2SGX_PARAM_CODE_FRAGMENT_BASE,
	DRM_PSP2SGX_PARAM_CODE_WINDOW_SIZE,
	/* the PDS code heap: PDS programs and their data segments */
	DRM_PSP2SGX_PARAM_PDS_HEAP_BASE,
	DRM_PSP2SGX_PARAM_PDS_HEAP_SIZE,
	/* maximum register operations per job */
	DRM_PSP2SGX_PARAM_MAX_REG_OPS,
	/*
	 * bytes of CDRAM for buffer objects, 0 without a region; kernels that
	 * fail this with EINVAL know neither PSP2SGX_BO_CDRAM nor placement
	 */
	DRM_PSP2SGX_PARAM_CDRAM_SIZE,
	/*
	 * UAPI 3: the BIF requestor base of every render (the kernel writes
	 * it) and the scene heap's range above it
	 */
	DRM_PSP2SGX_PARAM_SCENE_REQ_BASE,
	DRM_PSP2SGX_PARAM_SCENE_HEAP_BASE,
	DRM_PSP2SGX_PARAM_SCENE_HEAP_SIZE,
};

struct drm_psp2sgx_get_param {
	__u32 param;		/* in: enum drm_psp2sgx_param */
	__u32 pad;		/* must be zero */
	__u64 value;		/* out */
};

/* Which GPU address range a buffer object is placed in */
#define PSP2SGX_BO_HEAP_GENERAL		0
#define PSP2SGX_BO_HEAP_CODE_VERTEX	1	/* USSE code, code base 0 */
#define PSP2SGX_BO_HEAP_CODE_FRAGMENT	2	/* USSE code, code base 1 */
#define PSP2SGX_BO_HEAP_PDS		3	/* PDS programs */
#define PSP2SGX_BO_HEAP_SCENE		4	/* what the tiling engine and the ISP address
						 * from the requestor base */
#define PSP2SGX_BO_HEAP_MASK		0xf

/*
 * Where a buffer object's memory is (see DRM_PSP2SGX_PARAM_CDRAM_SIZE).
 * PSP2SGX_BO_CDRAM asks for CDRAM, the GPU's own 128 MiB of wide-IO memory,
 * which the CPU maps write-combined like system memory but reaches across
 * the interconnect.  It is a preference: when CDRAM has no room (or the
 * device has none) the object is placed in system memory, and
 * bo_create.placement says where it went.  Placement does not change what
 * can be done with the object: CDRAM and system memory objects mmap,
 * export, import and go into jobs alike.
 */
#define PSP2SGX_BO_CDRAM		(1 << 4)

#define PSP2SGX_BO_PLACEMENT_SYSTEM	0
#define PSP2SGX_BO_PLACEMENT_CDRAM	1

struct drm_psp2sgx_bo_create {
	__u64 size;		/* in, bytes, rounded up to 4 KiB */
	__u32 flags;		/* in: PSP2SGX_BO_HEAP_* | PSP2SGX_BO_CDRAM */
	__u32 handle;		/* out */
	__u32 gpu_va;		/* out: address in this file's GPU address space */
	__u32 placement;	/* in: zero; out: PSP2SGX_BO_PLACEMENT_* */
};

struct drm_psp2sgx_bo_info {
	__u32 handle;		/* in */
	__u32 gpu_va;		/* out */
	__u64 mmap_offset;	/* out: for mmap() on the DRM fd (write-combined) */
	__u64 size;		/* out */
};

#define PSP2SGX_BO_WAIT_READ	(1 << 0)	/* wait for the GPU's writes */
#define PSP2SGX_BO_WAIT_WRITE	(1 << 1)	/* wait for all GPU use */

struct drm_psp2sgx_bo_wait {
	__u32 handle;
	__u32 op;		/* PSP2SGX_BO_WAIT_* */
	__s64 timeout_ns;	/* absolute, CLOCK_MONOTONIC */
};

/*
 * A register operation of a job.  Registers are byte offsets in the SGX
 * register block; the kernel accepts only those a render needs (the vertex
 * data master, tiling, ISP, TSP and pixel event registers, the DPM's scene
 * reset, and the event status bits a render waits on and clears) and
 * rejects the job otherwise.  The parameter buffer's registers (free lists,
 * thresholds, state slots, deallocation) and the requestor bases are the
 * kernel's: it adds them to every render.
 */
#define PSP2SGX_REG_WRITE	1	/* reg = value */
#define PSP2SGX_REG_WAIT	2	/* until (reg & mask) == value, bounded */
/*
 * When a render's binning runs out of the parameter buffer, the kernel renders what the scene
 * holds so far (a partial render: the render's 3D operations again), gives those pages back and
 * lets the binning go on.  PSP2SGX_REG_PARTIAL and PSP2SGX_REG_RELOAD name a register the
 * render's 3D writes (its last write before ISP_START_RENDER) and make that write
 * (written & ~mask) | value: _PARTIAL in a partial render, _RELOAD in every render of the scene
 * after one, both in a partial render after another.  Once of each a register, four registers.
 */
#define PSP2SGX_REG_PARTIAL	3
#define PSP2SGX_REG_RELOAD	4

struct drm_psp2sgx_reg_op {
	__u32 op;
	__u32 reg;
	__u32 value;
	__u32 mask;
};

#define PSP2SGX_JOB_RENDER	0	/* cmds: struct drm_psp2sgx_reg_op[] */
/*
 * cmds: __u32[] of the 2D unit's (PTLA's) command words, FLUSH left out:
 * blocks that read and write the job's address space (its BOs), run by the
 * microkernel in order with the render jobs, as Sony's 2D kick
 */
#define PSP2SGX_JOB_TRANSFER	1
#define PSP2SGX_MAX_TRANSFER_WORDS	256

#define PSP2SGX_SUBMIT_BO_WRITE		(1 << 0)
#define PSP2SGX_SUBMIT_BO_TA		(1 << 1)	/* read or written by the TA stage */

struct drm_psp2sgx_submit_bo {
	__u32 handle;
	__u32 flags;		/* PSP2SGX_SUBMIT_BO_* */
};

#define PSP2SGX_SUBMIT_FENCE_FD_IN	(1 << 0)	/* wait on fence_fd first */
#define PSP2SGX_SUBMIT_FENCE_FD_OUT	(1 << 1)	/* return a sync_file in fence_fd */
#define PSP2SGX_SUBMIT_WAIT_3D		(1 << 2)	/* wait for prior 3D before TA */

struct drm_psp2sgx_submit {
	__u64 bos;		/* struct drm_psp2sgx_submit_bo[] */
	__u64 cmds;
	__u32 nr_bos;
	__u32 nr_cmds;
	__u32 type;		/* PSP2SGX_JOB_* */
	__u32 flags;		/* PSP2SGX_SUBMIT_* */
	__u32 in_sync;		/* syncobj to wait on, or 0 */
	__u32 out_sync;		/* syncobj to signal, or 0 */
	__s32 fence_fd;
	__u32 pad;
};

#define DRM_PSP2SGX_GET_PARAM	0x00
#define DRM_PSP2SGX_BO_CREATE	0x01
#define DRM_PSP2SGX_BO_INFO	0x02
#define DRM_PSP2SGX_BO_WAIT	0x03
#define DRM_PSP2SGX_SUBMIT	0x04

#define DRM_IOCTL_PSP2SGX_GET_PARAM \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_PSP2SGX_GET_PARAM, struct drm_psp2sgx_get_param)
#define DRM_IOCTL_PSP2SGX_BO_CREATE \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_PSP2SGX_BO_CREATE, struct drm_psp2sgx_bo_create)
#define DRM_IOCTL_PSP2SGX_BO_INFO \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_PSP2SGX_BO_INFO, struct drm_psp2sgx_bo_info)
#define DRM_IOCTL_PSP2SGX_BO_WAIT \
	DRM_IOW(DRM_COMMAND_BASE + DRM_PSP2SGX_BO_WAIT, struct drm_psp2sgx_bo_wait)
#define DRM_IOCTL_PSP2SGX_SUBMIT \
	DRM_IOWR(DRM_COMMAND_BASE + DRM_PSP2SGX_SUBMIT, struct drm_psp2sgx_submit)

#if defined(__cplusplus)
}
#endif

#endif
