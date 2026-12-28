// SPDX-License-Identifier: GPL-2.0-only
/*
 * psp2sgx: jobs.
 *
 * A job is a render: a list of register operations.  At submit the kernel
 * checks every operation and turns the list into steps, and the steps into
 * operations of the microkernel (psp2sgx_mk.c), which runs the jobs on the
 * GPU: the CPU publishes a job and is interrupted when it is done.
 */
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-fence.h>
#include <linux/file.h>
#include <linux/hashtable.h>
#include <linux/jhash.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/pid.h>
#include <linux/sched/signal.h>
#include <linux/seq_file.h>
#include <linux/sync_file.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <drm/drm_debugfs.h>
#include <drm/drm_exec.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_syncobj.h>
#include <drm/psp2sgx_drm.h>

#include "psp2sgx_drv.h"
#include "psp2sgx_gem.h"

/* psp2sgx.stats=1: every 2000 jobs, their mean and longest time and the GPU's busy cycles */
static bool stats;
module_param(stats, bool, 0644);
MODULE_PARM_DESC(stats, "report job times and busy cycles every 2000 jobs");

/* Hardware BIF directory slots for client VMs (slot 1 = PTLA, slot 7 = kernel_vm/EDM) */
static const u8 vm_dir_slots[PSP2SGX_VM_SLOTS] = { 0, 2, 3, 4, 5, 6 };

/*
 * STEP_AFTER_TA and STEP_RENDER_END bound what a partial render repeats; STEP_HANDOFF is the
 * DPM's hand-over from the TA to the 3D (mk_handoff)
 */
enum { STEP_WRITE, STEP_WAIT, STEP_BEFORE_3D, STEP_AFTER_TA, STEP_HANDOFF, STEP_RENDER_END };
/* a render's steps at most; a transfer's (PSP2SGX_MAX_TRANSFER_WORDS + 8) are fewer */
#define BUILD_STEPS_MAX		(PSP2SGX_MAX_REG_OPS * 2 + 64 * (PSP2SGX_NUM_CORES + 2))
static_assert(PSP2SGX_MAX_TRANSFER_WORDS + 8 <= BUILD_STEPS_MAX);
enum { WAIT_TA, WAIT_3D, WAIT_OTHER };
/* 3D writes a render may give partial-render values (PSP2SGX_REG_PARTIAL, _RELOAD) */
#define PSP2SGX_VARIANTS	4

struct psp2sgx_step {
	u8 kind;
	u8 what;			/* STEP_WAIT: WAIT_*; STEP_WRITE: 1 + its variant, or 0 */
	u32 reg, mask, value;		/* write reg = value; wait (reg & mask) == value */
};

struct psp2sgx_job {
	struct drm_sched_job base;
	struct psp2sgx_device *sgx;
	struct psp2sgx_vm *vm;
	struct pid *pid;		/* the submitting process, signalled if the job stops the GPU */
	char comm[TASK_COMM_LEN];
	struct drm_gem_object **bos;
	u32 nr_bos;
	struct psp2sgx_step *steps;
	u32 nr_steps, max_steps;
	/* the 3D writes PSP2SGX_REG_PARTIAL and _RELOAD change */
	struct psp2sgx_variant {
		u32 base, partial, reload, partial_reload;
	} variants[PSP2SGX_VARIANTS];
	u32 nr_variants;
	bool transfer;			/* PSP2SGX_JOB_TRANSFER: no TA, no 3D */
	bool has_in_fence;
	bool ta_wait_3d;		/* TA reads/writes a BO with an unsignaled prior writer */
	u32 seqno;
	u32 trace_idx;
	ktime_t submitted;		/* when ioctl_submit accepted it */
	ktime_t started;		/* when run_job took it */
	struct dma_fence *done;		/* the hardware fence */
	/* the steps as microkernel operations */
	struct psp2sgx_mk_op *mk_ops;
	u32 mk_nops;
	struct psp2sgx_mk_op *mk_ta_ops;	/* complete split TA list (patched in mk_publish) */
	u32 mk_ta_nops, mk_ta_hash;
	struct psp2sgx_mk_op *mk_3d_ops;	/* complete split 3D list (patched in mk_publish) */
	u32 mk_3d_nops, mk_3d_hash;
	u16 mk_ta_wait3d_idx;
	u16 mk_ta_oom_wait_idx;
	u16 mk_ta_slot_idx[4];
	u8 mk_ta_nr_slots;
	u16 mk_3d_wait_ta_idx, mk_3d_slot_idx;
	u32 mk_dpm3d;			/* where the 3D's free-list load goes, the first time */
	u32 mk_wait_ta, mk_part_end;	/* the TA's wait, the op after its partial render */
	u32 mk_count;			/* DONE once the job is done (TA/serial ring) */
	u32 mk_count3;			/* 3D stream ring seqno (split jobs only, else 0) */
	struct list_head mk_link;	/* published, not signalled: fence_lock */
};

static inline struct psp2sgx_job *to_job(struct drm_sched_job *job)
{
	return container_of(job, struct psp2sgx_job, base);
}

/* ------------------------------------------------------------------ fences */

static const char *psp2sgx_fence_driver_name(struct dma_fence *fence)
{
	return "psp2sgx";
}

static const char *psp2sgx_fence_timeline_name(struct dma_fence *fence)
{
	return "psp2sgx";
}

static struct kmem_cache *psp2sgx_job_cache;
static struct kmem_cache *psp2sgx_fence_cache;
static struct kmem_cache *psp2sgx_mk_ops_cache;

#define MK_OPS_SLAB_COUNT	256u

static struct psp2sgx_mk_op *mk_ops_dup(const struct psp2sgx_mk_op *ops, u32 n)
{
	if (n <= MK_OPS_SLAB_COUNT) {
		struct psp2sgx_mk_op *buf = kmem_cache_alloc(psp2sgx_mk_ops_cache, GFP_KERNEL);

		if (buf)
			memcpy(buf, ops, n * sizeof(*ops));
		return buf;
	}
	return kmemdup_array(ops, n, sizeof(*ops), GFP_KERNEL);
}

static void mk_ops_free(struct psp2sgx_mk_op *ops, u32 n)
{
	if (!ops)
		return;
	if (n <= MK_OPS_SLAB_COUNT)
		kmem_cache_free(psp2sgx_mk_ops_cache, ops);
	else
		kfree(ops);
}

static void psp2sgx_fence_free_rcu(struct rcu_head *rcu)
{
	struct dma_fence *fence = container_of(rcu, struct dma_fence, rcu);

	kmem_cache_free(psp2sgx_fence_cache, fence);
}

static void psp2sgx_fence_release(struct dma_fence *fence)
{
	call_rcu(&fence->rcu, psp2sgx_fence_free_rcu);
}

static const struct dma_fence_ops psp2sgx_fence_ops = {
	.get_driver_name = psp2sgx_fence_driver_name,
	.get_timeline_name = psp2sgx_fence_timeline_name,
	.release = psp2sgx_fence_release,
};

/* ------------------------------------------------------------------ checks */

struct reg_range {
	u32 first, last;
};

/*
 * What a render may write: the vertex data master, tiling engine, MTE, ISP,
 * TPU and pixel event registers the DDK's microkernel programs for a TA/3D
 * kick, the DPM's scene reset (its values in check_write), and the event
 * clears for what a render waits on.  Not the BIF, code bases, event
 * enables or kicks, and not the parameter buffer's registers: the kernel's,
 * one buffer for every context (psp2sgx_pb.c).  Addresses are in the
 * broadcast bank unless noted; per-core copies are in core_write_ok.
 */
static const struct reg_range write_ok[] = {
	{ 0x0114, 0x0114 },	/* EVENT_HOST_CLEAR2 */
	{ 0x0134, 0x0134 },	/* EVENT_HOST_CLEAR */
	{ 0x0140, 0x0140 },	/* PDS_CACHE_HOST_CLEAR */
	{ 0x0148, 0x0148 },	/* DOUBLE_PIXEL_PARTITIONS */
	{ 0x0200, 0x025c },	/* VDM, TE, MTE */
	{ 0x0380, 0x038c },	/* TE_RGNHDR_INIT */
	{ 0x0400, 0x052c },	/* ISP */
	{ 0x0630, 0x0630 },	/* DPM_STATE_CONTEXT_ID */
	{ 0x0694, 0x0694 },	/* DPM_TASK_STATE */
	{ 0x0698, 0x0698 },	/* DPM_TASK_CONTROL */
	{ 0x0750, 0x0750 },	/* DPM_MTILE_ABORTED, cleared before each TA kick */
	{ 0x081c, 0x0848 },	/* TPU_YUV */
	{ 0x0a5c, 0x0a64 },	/* EVENT_PIXEL_PDS_EXEC/DATA/INFO */
	{ 0x0ae8, 0x0ae8 },	/* PDS_PP_INDEPENDANT_STATE */
	{ 0x4134, 0x4134 },	/* MASTER_EVENT_HOST_CLEAR */
	{ 0x4320, 0x4320 },	/* MASTER_VDM_BATCH_NUM */
	{ 0x435c, 0x435c },	/* MASTER_VDM_PIM */
	{ 0x4368, 0x4368 },	/* MASTER_DPM_TASK_DPLIST */
	{ 0x4370, 0x4370 },	/* MASTER_DPM_DPLIST_CLEAR_EVENT */
	{ 0x4510, 0x451c },	/* MASTER_ISP_RGN_BASE1..3, MASTER_ISP_RGN */
	{ 0x4800, 0x4800 },	/* MASTER_DPM_PROACTIVE_PIM_SPEC */
};

/*
 * Per-core bank offsets (SGX_CORE_BANK(n) + off): what the DDK programs per
 * core for a kick, the region and TPC bases and the TE state.
 */
static const u32 core_write_ok[] = {
	0x021c,			/* TE_PSGREGION_BASE */
	0x0220,			/* TE_TPC_BASE */
	0x0274,			/* TE_STATE */
	0x04c0,			/* ISP_VISREGBASE */
	0x050c,			/* ISP_ZLS_EXTZ_RGN_BASE */
	0x0ae8,			/* PDS_PP_INDEPENDANT_STATE */
};

/* What a render may wait on: status registers only. */
static const struct reg_range wait_ok[] = {
	{ 0x0118, 0x0118 },	/* EVENT_STATUS2 */
	{ 0x012c, 0x012c },	/* EVENT_STATUS */
	{ 0x0138, 0x0138 },	/* PDS_CACHE_STATUS */
	{ 0x0600, 0x0730 },	/* DPM state and status */
	{ 0x412c, 0x412c },	/* MASTER_EVENT_STATUS */
	{ 0x4360, 0x4360 },	/* MASTER_VDM_PIM_STATUS */
	{ 0x436c, 0x436c },	/* MASTER_DPM_DPLIST_EVENT_STATUS */
};

static bool core_reg_ok(u32 reg)
{
	unsigned int i;
	u32 off;

	if (reg < SGX_CORE_BANK(0) || reg >= SGX_CORE_BANK(PSP2SGX_NUM_CORES) ||
	    reg & 3)
		return false;
	off = (reg - SGX_CORE_BANK(0)) & 0x3fff;
	for (i = 0; i < ARRAY_SIZE(core_write_ok); i++)
		if (off == core_write_ok[i])
			return true;
	return false;
}

static bool reg_in(const struct reg_range *r, unsigned int n, u32 reg)
{
	unsigned int i;

	if (reg & 3)
		return false;
	for (i = 0; i < n; i++)
		if (reg >= r[i].first && reg <= r[i].last)
			return true;
	return false;
}

/*
 * The DPM's state slots with the shared buffer, Sony's: the TA allocates in
 * slot 1 and the 3D deallocates in slot 0 (DPM_STATE_CONTEXT_ID: LS bit 0,
 * DALLOC bit 1, ALLOC bit 2, NCOP bit 3).  A render's scene reset writes
 * 5 and 0xd and clears the TA's slot; nothing else of the DPM is its own.
 */
#define DPM_CONTEXT_TA		5
#define DPM_CONTEXT_TA_NCOP	0xd
#define DPM_CONTEXT_3D_LOAD	4

static int check_write(u32 reg, u32 value)
{
	if (!reg_in(write_ok, ARRAY_SIZE(write_ok), reg) && !core_reg_ok(reg))
		return -EPERM;
	switch (reg) {
	case SGX_DPM_STATE_CONTEXT_ID:
		return value == DPM_CONTEXT_TA || value == DPM_CONTEXT_TA_NCOP ? 0 : -EPERM;
	case SGX_DPM_TASK_STATE:
		return value == SGX_DPM_TASK_STATE_CLEAR ? 0 : -EPERM;
	case SGX_DPM_TASK_CONTROL:
		return value == SGX_DPM_TASK_CONTROL_CLEAR ? 0 : -EPERM;
	}
	return 0;
}

struct job_build {
	struct psp2sgx_job *job;
	int err;
	u32 handoff;			/* the STEP_HANDOFF step, or 0 */
	bool started_3d;		/* ISP_START_RENDER written */
	u32 pmask[PSP2SGX_VARIANTS], pvalue[PSP2SGX_VARIANTS];
	u32 rmask[PSP2SGX_VARIANTS], rvalue[PSP2SGX_VARIANTS];
	u8 given[PSP2SGX_VARIANTS];	/* 1 << PSP2SGX_REG_PARTIAL | 1 << _RELOAD */
};

static struct psp2sgx_step *add_step(struct job_build *b, u8 kind)
{
	struct psp2sgx_job *job = b->job;
	struct psp2sgx_step *s;

	if (job->nr_steps == job->max_steps) {
		b->err = -E2BIG;
		return NULL;
	}
	s = memset(&job->steps[job->nr_steps++], 0, sizeof(*s));
	s->kind = kind;
	return s;
}

static void write_reg(struct job_build *b, u32 reg, u32 value)
{
	struct psp2sgx_step *s = add_step(b, STEP_WRITE);

	if (s) {
		s->reg = reg;
		s->value = value;
	}
}

static void wait_reg(struct job_build *b, u32 reg, u32 mask, u32 value, u8 what)
{
	struct psp2sgx_step *s = add_step(b, STEP_WAIT);

	if (s) {
		s->what = what;
		s->reg = reg;
		s->mask = mask;
		s->value = value;
	}
}

/*
 * A bank 0 host clear does not reach the core banks: on the DevKit every
 * core still held OTPM_INV and DPM_CONTROL_CLEAR (0x04100200) after the
 * render cleared them in bank 0, and core 0 is one of the views a wait
 * accepts, so a stale bit there would end the next wait early.
 */
static void clear_cores(struct job_build *b, u32 reg, u32 value)
{
	unsigned int n;

	for (n = 0; n < PSP2SGX_NUM_CORES; n++)
		write_reg(b, SGX_CORE_BANK(n) + reg, value);
}

/* An event cleared in every view before the kick that raises it */
static void clear_event(struct job_build *b, u32 bits)
{
	write_reg(b, SGX_EVENT_HOST_CLEAR, bits);
	write_reg(b, SGX_MASTER_EVENT_HOST_CLEAR, bits);
	clear_cores(b, SGX_EVENT_HOST_CLEAR, bits);
}

/*
 * TA_FINISHED in bank 0 and the master does not mean every core is done
 * with the TA.  On the DevKit (2026-09-24) job 3's TA wait passed on the
 * master's bit while core 0 did not have it yet; cores 0 and 1 set it only
 * after the wait, and cores 2 and 3 never did: their TA, TE and VDM clocks
 * were still running when the 3D pass started over them, and they hung
 * there with every later job.  So a TA's end also waits for each core's
 * tiling units to go idle.  That holds for a core that got no batch too,
 * which a wait for each core's own TA_FINISHED would not.
 */
static void wait_ta_idle(struct job_build *b)
{
	unsigned int n;

	for (n = 0; n < PSP2SGX_NUM_CORES; n++)
		wait_reg(b, SGX_CORE_BANK(n) + SGX_CLKGATESTATUS,
			 SGX_CLKGATESTATUS_TA_UNITS, 0, WAIT_OTHER);
}

/*
 * The same for the 3D pass: PIXELBE_END_RENDER came while cores 2 and 3
 * were still shading (on the DevKit: before job 3 their ISP2, TSP, PDS and
 * PBE clocks ran, CLKGATESTATUS 0x01008987; cores 0 and 1 idle).  The job
 * then ended over them and they never finished.  So a render ends when
 * every core's pixel units are idle.
 */
static void wait_3d_idle(struct job_build *b)
{
	unsigned int n;

	/*
	 * Check only 3D-exclusive pixel pipeline units (ISP2 | TSP | PBE) on
	 * every core: PDS is shared with the microkernel event program on core 0
	 * and with an overlapped TA running on cores 0..3. Leaving PDS out avoids
	 * stalling or deadlocking while still confirming 3D pixel work drained.
	 */
	for (n = 0; n < PSP2SGX_NUM_CORES; n++)
		wait_reg(b, SGX_CORE_BANK(n) + SGX_CLKGATESTATUS,
			 SGX_CLKGATESTATUS_3D_UNITS & ~SGX_CLKGATESTATUS_PDS,
			 0, WAIT_OTHER);
}

/*
 * Each core's tiling engine initialises its own region headers and latches
 * its own completion.  A scene started on core 0's alone left headers with
 * the reset's sentinel, and its 3D faulted at page 0xeeee of the parameter
 * buffer (on another driver for this GPU, 11 runs of 13).
 */
static void wait_rgnhdr_init(struct job_build *b)
{
	unsigned int n;

	for (n = 1; n < PSP2SGX_NUM_CORES; n++)
		wait_reg(b, SGX_CORE_BANK(n) + SGX_EVENT_STATUS2,
			 SGX_EVENT2_TE_RGNHDR_INIT_COMPLETE,
			 SGX_EVENT2_TE_RGNHDR_INIT_COMPLETE, WAIT_OTHER);
}

/*
 * What Sony's microkernel does between a TA and the 3D pass that a render's
 * operations do not carry (a register trace of the shell, every kick): once
 * the TA is done, the VDM batch number loaded and set back to 0 in the
 * master and bank 0 (on the DevKit cores 2 and 3 read VDM_BATCH_NUM_STATUS
 * 0 and never got a batch); after the tail pointer cache flush, an ISP2
 * soft reset pulse.  The pulse comes from the CPU: bank 0's reaches every
 * core, where a USSE program's store to SOFT_RESET is dropped.
 */
static void ta_done(struct job_build *b)
{
	write_reg(b, SGX_MASTER_VDM_BATCH_NUM, 1);
	write_reg(b, SGX_MASTER_VDM_BATCH_NUM, 0);
	write_reg(b, SGX_VDM_BATCH_NUM, 1);
	write_reg(b, SGX_VDM_BATCH_NUM, 0);
}

/* Between a TA and its 3D: the DPM's hand-over, mk_handoff() at the list's build */
static void dpm_ta_to_3d(struct job_build *b)
{
	if (b->handoff) {
		b->err = -EINVAL;	/* one 3D a render */
		return;
	}
	b->handoff = b->job->nr_steps;
	add_step(b, STEP_HANDOFF);
}

/*
 * PSP2SGX_REG_PARTIAL or _RELOAD: the 3D's last write of op->reg (after the hand-over, before
 * ISP_START_RENDER) becomes a variant, once of each kind
 */
static int add_variant(struct job_build *b, const struct drm_psp2sgx_reg_op *op)
{
	struct psp2sgx_job *job = b->job;
	struct psp2sgx_step *s = NULL;
	u32 i, v;

	if (!b->handoff || b->started_3d)
		return -EINVAL;
	for (i = job->nr_steps; i-- > b->handoff;)
		if (job->steps[i].kind == STEP_WRITE && job->steps[i].reg == op->reg) {
			s = &job->steps[i];
			break;
		}
	if (!s || check_write(op->reg, (s->value & ~op->mask) | op->value))
		return -EINVAL;
	if (!s->what) {
		if (job->nr_variants == PSP2SGX_VARIANTS)
			return -E2BIG;
		v = job->nr_variants++;
		b->given[v] = 0;
		b->pmask[v] = b->pvalue[v] = b->rmask[v] = b->rvalue[v] = 0;
		job->variants[v].base = s->value;
		s->what = v + 1;
	}
	v = s->what - 1;
	if (b->given[v] & BIT(op->op))
		return -EINVAL;
	b->given[v] |= BIT(op->op);
	if (op->op == PSP2SGX_REG_PARTIAL) {
		b->pmask[v] = op->mask;
		b->pvalue[v] = op->value;
	} else {
		b->rmask[v] = op->mask;
		b->rvalue[v] = op->value;
	}
	return 0;
}

/* Each variant's values: in a partial render, after one, in a partial render after one */
static void variant_values(struct job_build *b)
{
	struct psp2sgx_job *job = b->job;
	u32 v;

	for (v = 0; v < job->nr_variants; v++) {
		struct psp2sgx_variant *x = &job->variants[v];

		x->partial = (x->base & ~b->pmask[v]) | b->pvalue[v];
		x->reload = (x->base & ~b->rmask[v]) | b->rvalue[v];
		x->partial_reload = (x->reload & ~b->pmask[v]) | b->pvalue[v];
	}
}

/*
 * A deallocating render's pages are back in the free list at
 * DPM_3D_MEM_FREE, after PIXELBE_END_RENDER: the next job's state store and
 * load must not meet the DPM still deallocating (on another driver for this
 * GPU the master then read page 0xeeee).
 */
static void dpm_freed(struct job_build *b)
{
	wait_reg(b, SGX_EVENT_STATUS, SGX_EVENT_DPM_3D_MEM_FREE, SGX_EVENT_DPM_3D_MEM_FREE,
		 WAIT_OTHER);
}

static int build_render(struct job_build *b,
			const struct drm_psp2sgx_reg_op *ops, u32 n)
{
	u32 i;

	for (i = 0; i < n; i++) {
		const struct drm_psp2sgx_reg_op *op = &ops[i];
		bool event = op->reg == SGX_EVENT_STATUS ||
			     op->reg == SGX_MASTER_EVENT_STATUS;
		u32 met = op->mask & op->value;

		switch (op->op) {
		case PSP2SGX_REG_WRITE:
			if (check_write(op->reg, op->value))
				return -EPERM;
			/* a stale bit in any view ends the wait at once */
			if (op->reg == SGX_VDM_START)
				clear_event(b, SGX_EVENT_TA_FINISHED);
			if (op->reg == SGX_TE_RGNHDR_INIT)
				clear_cores(b, SGX_EVENT_HOST_CLEAR2,
					    SGX_EVENT2_TE_RGNHDR_INIT_COMPLETE);
			if (op->reg == SGX_ISP_START_RENDER) {
				b->started_3d = true;
				add_step(b, STEP_BEFORE_3D);
				clear_event(b, SGX_EVENT_PIXELBE_END_RENDER |
					       SGX_EVENT_DPM_3D_MEM_FREE);
			}
			write_reg(b, op->reg, op->value);
			if (op->reg == SGX_EVENT_HOST_CLEAR || op->reg == SGX_EVENT_HOST_CLEAR2)
				clear_cores(b, op->reg, op->value);
			break;
		case PSP2SGX_REG_WAIT:
			if (!reg_in(wait_ok, ARRAY_SIZE(wait_ok), op->reg))
				return -EPERM;
			wait_reg(b, op->reg, op->mask, met,
				 event && met & SGX_EVENT_TA_FINISHED ? WAIT_TA :
				 event && met & SGX_EVENT_PIXELBE_END_RENDER ? WAIT_3D :
				 WAIT_OTHER);
			if (event && met & SGX_EVENT_TA_FINISHED) {
				wait_ta_idle(b);
				ta_done(b);
				add_step(b, STEP_AFTER_TA);
			}
			if (op->reg == SGX_EVENT_STATUS2 &&
			    met & SGX_EVENT2_TE_RGNHDR_INIT_COMPLETE)
				wait_rgnhdr_init(b);
			if (op->reg == SGX_EVENT_STATUS && met & SGX_EVENT_TPC_FLUSH) {
				write_reg(b, SGX_EVENT_HOST_CLEAR, SGX_EVENT_TPC_FLUSH);
				clear_cores(b, SGX_EVENT_HOST_CLEAR, SGX_EVENT_TPC_FLUSH);
				dpm_ta_to_3d(b);
			}
			if (event && met & SGX_EVENT_PIXELBE_END_RENDER) {
				wait_3d_idle(b);
				dpm_freed(b);
				add_step(b, STEP_RENDER_END);
			}
			break;
		case PSP2SGX_REG_PARTIAL:
		case PSP2SGX_REG_RELOAD:
			if (add_variant(b, op))
				return -EINVAL;
			break;
		default:
			return -EINVAL;
		}
		if (b->err)
			return b->err;
	}
	return 0;
}

/*
 * A transfer: Sony's 2D kick (the SGX hardware notes), its directory the
 * job's (directory 1, mk_prefix), the 2D unit's clock on, the stream and
 * FLUSH, TWOD_COMPLETE and then the unit's idle status polled, the clock
 * back to automatic.  The blocks' surfaces are addresses in the job's
 * address space: what the process has not mapped faults like a render's
 * access.
 */
static int build_transfer(struct psp2sgx_job *job, struct psp2sgx_step *steps,
			  const u32 *words, u32 nr_cmds)
{
	struct job_build b = { .job = job };
	u32 i;

	job->transfer = true;
	job->max_steps = nr_cmds + 8;
	job->steps = steps;
	/* a completion left set would end the wait at once (Sony clears it first) */
	write_reg(&b, SGX_MASTER_EVENT_HOST_CLEAR, SGX_EVENT_TWOD_COMPLETE);
	write_reg(&b, SGX_MASTER_CLKGATECTL2, SGX_MASTER_CLKGATECTL2_PTLA_ON);
	for (i = 0; i < nr_cmds; i++)
		write_reg(&b, SGX_MASTER_PTLA_SLAVE_CMD_0, words[i]);
	write_reg(&b, SGX_MASTER_PTLA_SLAVE_CMD_0, SGX_PTLA_FLUSH);
	/* polled: the event program does not start on it (psp2sgx_hw.c) */
	wait_reg(&b, SGX_MASTER_EVENT_STATUS, SGX_EVENT_TWOD_COMPLETE, SGX_EVENT_TWOD_COMPLETE,
		 WAIT_OTHER);
	wait_reg(&b, SGX_MASTER_PTLA_STATUS, ~0u, 0, WAIT_OTHER);
	write_reg(&b, SGX_MASTER_EVENT_HOST_CLEAR, SGX_EVENT_TWOD_COMPLETE);
	write_reg(&b, SGX_MASTER_CLKGATECTL2, SGX_MASTER_CLKGATECTL2_AUTO);
	return b.err;
}

static int build_steps(struct psp2sgx_job *job, struct psp2sgx_step *steps,
		       const struct drm_psp2sgx_submit *args, const void *cmds)
{
	struct job_build b = { .job = job };
	int err;

	if (args->type == PSP2SGX_JOB_TRANSFER)
		return build_transfer(job, steps, cmds, args->nr_cmds);
	/* room for a render's clears in every core and what the kernel adds; more fails */
	job->max_steps = args->nr_cmds * 2 + 64 * (PSP2SGX_NUM_CORES + 2);
	job->steps = steps;

	job->nr_variants = 0;
	err = build_render(&b, cmds, args->nr_cmds);
	if (err)
		return err;
	variant_values(&b);
	return b.err;
}

/* ---------------------------------------------------------- microkernel jobs */

/*
 * The microkernel runs the jobs.  A job's steps become a list of
 * microkernel operations: the set-up's polls run inside a run, the TA's and
 * the 3D's ends are event waits, and the SLC and cache requests around them
 * are the list's own.  The
 * list is compiled once per shape (its operations and registers) into the
 * microkernel's code space; a value that has differed between two jobs of a
 * shape comes from the job's data slot from then on.  run_job publishes the
 * job to the ring and kicks the GPU when it had run out of jobs; the
 * microkernel raises SW_EVENT when it has counted the oldest job not yet
 * signalled done.  A poll that runs out stops the microkernel: the CPU
 * reports where, and every later job fails.  Nothing restarts the GPU.
 */
struct psp2sgx_mk_shape {
	struct hlist_node node;
	u32 hash, nops;
	struct psp2sgx_mk_op *ops;	/* the values it was compiled with */
	u32 *key;			/* packed (op, reg, mask) triples for mk_same */
	unsigned long *var;		/* the ops whose values come from the data slot */
	u16 var_idx[SGX_MK_DATA_WORDS];	/* precomputed variable op indices (value_plan) */
	u16 *const_idx;			/* remaining non-var WRITE/SV_WRITE indices */
	u16 nvar, nconst;		/* nconst == U16_MAX: fallback full scan */
	u32 entry, generation;
	u8 stream;
	bool compiled;
};

#define MK_SCRATCH	16384u		/* instructions a list may compile to */
#define MK_CODE_GAP	128u		/* new code 1 KiB past what has run */
#define MK_SHAPES_MAX	1024u
#define MK_CREDITS	16u
#define MK_BANKS	(PSP2SGX_NUM_CORES + 2)
/* a job's ops (its 3D twice, with the partial render) and what run_job adds */
#define MK_BODY_MAX(steps)	((steps) * 3 + 256)
#define MK_LIST_MAX	(MK_BODY_MAX(BUILD_STEPS_MAX) + 512)

struct mk_build {
	struct psp2sgx_mk_op *ops;
	u32 n, max;
	int err;
};

static void mk_add(struct mk_build *m, u8 op, u32 reg, u32 mask, u32 value)
{
	if (m->n >= m->max) {
		m->err = -E2BIG;
		return;
	}
	m->ops[m->n++] = (struct psp2sgx_mk_op){ .op = op, .reg = reg, .mask = mask,
						 .value = value };
}

/* What an event task writes only through the supervisor vector */
static bool mk_supervised(u32 reg)
{
	u32 r = reg & 0x3fff;

	return r == SGX_SOFT_RESET ||
	       (r >= SGX_USE_CODE_BASE(0) && r <= SGX_USE_CODE_BASE(15)) ||
	       (r >= SGX_BIF_DIR_LIST_BASE(1) && r <= SGX_BIF_DIR_LIST_BASE(7)) ||
	       r == SGX_BIF_DIR_LIST_BASE(0) || r == SGX_BIF_BANK0;
}

/* One SLC request, as slc_request() makes it */
static void mk_slc(struct mk_build *m, u32 ctrl, u32 value, u32 event)
{
	mk_add(m, SGX_MK_OP_WRITE, SGX_MASTER_SLC_EVENT_CLEAR, 0, event);
	mk_add(m, SGX_MK_OP_WRITE, ctrl, 0, value);
	mk_add(m, SGX_MK_OP_POLL, SGX_MASTER_SLC_EVENT_STATUS, event, event);
	mk_add(m, SGX_MK_OP_WRITE, SGX_MASTER_SLC_EVENT_CLEAR, 0, event);
}

/*
 * Combined atomic SLC request (Sony program A 0x10C1 / Azahar sgxd_recipe.c):
 * writes FLUSH (and INVAL when low nibble is set), polls both events together,
 * and clears them.  0x22=vertex, 0x11=all, 0x44=pixel, 0x10/0x20/0x40=flush only.
 */
static void mk_slc_req(struct mk_build *m, u32 value)
{
	u32 events = (value & 0x0fu) ? (SGX_SLC_EVENT_FLUSH | SGX_SLC_EVENT_INVAL)
				     : SGX_SLC_EVENT_FLUSH;

	mk_add(m, SGX_MK_OP_WRITE, SGX_MASTER_SLC_EVENT_CLEAR, 0, events);
	mk_add(m, SGX_MK_OP_WRITE, SGX_MASTER_SLC_CTRL_FLUSH, 0, value);
	if (value & 0x0fu)
		mk_add(m, SGX_MK_OP_WRITE, SGX_MASTER_SLC_CTRL_INVAL, 0, value);
	mk_add(m, SGX_MK_OP_POLL, SGX_MASTER_SLC_EVENT_STATUS, events, events);
	mk_add(m, SGX_MK_OP_WRITE, SGX_MASTER_SLC_EVENT_CLEAR, 0, events);
}

static void mk_slc_flush(struct mk_build *m, bool inval)
{
	mk_slc(m, SGX_MASTER_SLC_CTRL_FLUSH, SGX_SLC_FLUSH_ALL, SGX_SLC_EVENT_FLUSH);
	if (inval)
		mk_slc(m, SGX_MASTER_SLC_CTRL_INVAL, SGX_SLC_INVAL_ALL, SGX_SLC_EVENT_INVAL);
}

/*
 * Drop the cores' own caches of what the CPU or another unit has rewritten:
 * the data and texture caches and the USSE code cache, the TSP's parameter
 * cache and the PDS caches (data cache 0 is the TA's, 1 the 3D's).  Bank 0's
 * requests reach every core; the data and texture caches say when they are
 * done (EVENT_STATUS2 bit 7, EVENT_STATUS bit 26), and Sony's microkernel
 * waits for both before it goes on, as for the PDS caches.
 */
static void mk_caches(struct mk_build *m, u32 pds)
{
	mk_add(m, SGX_MK_OP_WRITE, SGX_EVENT_HOST_CLEAR2, 0, SGX_EVENT2_DCU_INVALCOMPLETE);
	mk_add(m, SGX_MK_OP_WRITE, SGX_EVENT_HOST_CLEAR, 0, SGX_EVENT_TCU_INVALCOMPLETE);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DCU_ICTRL, 0, 1);
	mk_add(m, SGX_MK_OP_WRITE, SGX_TCU_ICTRL, 0, 1);
	mk_add(m, SGX_MK_OP_WRITE, SGX_USE_CACHE, 0, 1);
	mk_add(m, SGX_MK_OP_POLL, SGX_EVENT_STATUS2, SGX_EVENT2_DCU_INVALCOMPLETE,
	       SGX_EVENT2_DCU_INVALCOMPLETE);
	mk_add(m, SGX_MK_OP_POLL, SGX_EVENT_STATUS, SGX_EVENT_TCU_INVALCOMPLETE,
	       SGX_EVENT_TCU_INVALCOMPLETE);
	mk_add(m, SGX_MK_OP_WRITE, SGX_EVENT_HOST_CLEAR2, 0, SGX_EVENT2_DCU_INVALCOMPLETE);
	mk_add(m, SGX_MK_OP_WRITE, SGX_EVENT_HOST_CLEAR, 0, SGX_EVENT_TCU_INVALCOMPLETE);
	mk_add(m, SGX_MK_OP_WRITE, SGX_MASTER_EVENT_HOST_CLEAR, 0, SGX_EVENT_TCU_INVALCOMPLETE);
	/* TSP parameter cache is 3D-side only: never invalidate while a 3D is in flight */
	if (pds & SGX_PDS_CACHE_DSC_INV1)
		mk_add(m, SGX_MK_OP_WRITE, SGX_TSP_PARAMETER_CACHE, 0, 1);
	if (pds & SGX_PDS_CACHE_DSC_INV0)
		mk_add(m, SGX_MK_OP_WRITE, SGX_PDS_INV0, 0, 1);
	if (pds & SGX_PDS_CACHE_DSC_INV1)
		mk_add(m, SGX_MK_OP_WRITE, SGX_PDS_INV1, 0, 1);
	mk_add(m, SGX_MK_OP_WRITE, SGX_PDS_INV_CSC, 0, 1);
	mk_add(m, SGX_MK_OP_POLL, SGX_PDS_CACHE_STATUS, pds, pds);
	mk_add(m, SGX_MK_OP_WRITE, SGX_PDS_CACHE_HOST_CLEAR, 0, pds);
}

static u32 mk_bank(unsigned int n)
{
	return n == 0 ? 0 : n == 1 ? SGX_MASTER : SGX_CORE_BANK(n - 2);
}

/*
 * Before the job's own operations: every core idle; the job's page
 * directory as directory 0 in every bank when it is another one than the
 * last job's (the supervisor's write); the TLBs dropped in every bank
 * (plain stores, as the other driver's microkernel drops them); the SLC
 * written back and dropped, so the GPU reads what the CPU wrote for the
 * job and no line of the last one; the cores' caches.
 * Directory 7, which the event data master reads through, stays the
 * kernel's: the microkernel's own accesses never walk a process's tables.
 */
static void mk_prefix(struct mk_build *m, struct psp2sgx_vm *dir_vm, u8 hw_slot,
		      struct psp2sgx_vm *ptla_vm, bool set_bank, bool inval_tlb)
{
	unsigned int n;

	for (n = 0; n < PSP2SGX_NUM_CORES; n++)
		mk_add(m, SGX_MK_OP_POLL, SGX_CORE_BANK(n) + SGX_CLKGATESTATUS,
		       n ? SGX_CLKGATESTATUS_PIPELINE :
			   (SGX_CLKGATESTATUS_PIPELINE & ~SGX_CLKGATESTATUS_PDS), 0);
	for (n = 0; dir_vm && n < MK_BANKS; n++)
		mk_add(m, SGX_MK_OP_SV_WRITE, mk_bank(n) + SGX_BIF_DIR_LIST_BASE(hw_slot), 0,
		       dir_vm->pd_dma);
	/* the 2D unit's directory (BIF_BANK0's PTLA index = 1), Sony's register */
	if (ptla_vm)
		mk_add(m, SGX_MK_OP_SV_WRITE, SGX_BIF_DIR_LIST_BASE(1), 0, ptla_vm->pd_dma);
	if (set_bank)
		mk_add(m, SGX_MK_OP_BIF_SLOT, 0, 0x0000f0f0u,
		       ((u32)hw_slot << 12) | ((u32)hw_slot << 4));
	if (inval_tlb) {
		for (n = 0; n < MK_BANKS; n++) {
			mk_add(m, SGX_MK_OP_WRITE, mk_bank(n) + SGX_BIF_CTRL_INVAL, 0, 0);
			mk_add(m, SGX_MK_OP_WRITE, mk_bank(n) + SGX_BIF_CTRL_INVAL, 0,
			       SGX_BIF_CTRL_INVAL_ALL);
		}
	}
	mk_slc_flush(m, true);
	mk_caches(m, SGX_PDS_CACHE_CSC_INV | SGX_PDS_CACHE_DSC_INV0 | SGX_PDS_CACHE_DSC_INV1);
}

/*
 * Overlapped TA prefix (Sony's ta-overlap / Azahar sgxd_recipe_ta_kick):
 * broadcast cache invalidates (without polling DCU/TCU completion bits over an
 * active 3D), PDS_INV0 + PDS_INV_CSC only, Sony's combined atomic SLC requests
 * 0x22 then 0x11, clocks on, and BIF_TA_REQ_BASE.
 */
static void mk_ta_prefix(struct mk_build *m)
{
	unsigned int n;

	for (n = 0; n < PSP2SGX_NUM_CORES; n++)
		mk_add(m, SGX_MK_OP_POLL, SGX_CORE_BANK(n) + SGX_CLKGATESTATUS,
		       SGX_CLKGATESTATUS_TA_UNITS, 0);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DCU_ICTRL, 0, 1);
	mk_add(m, SGX_MK_OP_WRITE, SGX_TCU_ICTRL, 0, 1);
	mk_add(m, SGX_MK_OP_WRITE, SGX_USE_CACHE, 0, 1);
	mk_add(m, SGX_MK_OP_WRITE, SGX_PDS_INV0, 0, 1);
	mk_add(m, SGX_MK_OP_WRITE, SGX_PDS_INV_CSC, 0, 1);
	mk_add(m, SGX_MK_OP_POLL, SGX_PDS_CACHE_STATUS,
	       SGX_PDS_CACHE_CSC_INV | SGX_PDS_CACHE_DSC_INV0,
	       SGX_PDS_CACHE_CSC_INV | SGX_PDS_CACHE_DSC_INV0);
	mk_add(m, SGX_MK_OP_WRITE, SGX_PDS_CACHE_HOST_CLEAR, 0,
	       SGX_PDS_CACHE_CSC_INV | SGX_PDS_CACHE_DSC_INV0);
	mk_slc_req(m, 0x22);
	mk_slc_req(m, 0x11);
	mk_add(m, SGX_MK_OP_WRITE, SGX_CLKGATECTL2, 0, SGX_CLKGATECTL2_USE_ON);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DMS_CTRL, 0, SGX_DMS_CTRL_JOB);
	mk_add(m, SGX_MK_OP_WRITE, SGX_BIF_TA_REQ_BASE, 0, PSP2SGX_SCENE_BASE);
}

/*
 * Overlapped 3D cache invalidation: broadcast DCU/TCU/USE invalidates without
 * polling DCU/TCU completion over an active TA, invalidate TSP parameter cache
 * and 3D-only PDS_INV1 (skipping shared PDS_INV_CSC which TA already cleared
 * in mk_ta_prefix), and poll only DSC_INV1.
 */
static void mk_3d_caches(struct mk_build *m)
{
	mk_add(m, SGX_MK_OP_WRITE, SGX_DCU_ICTRL, 0, 1);
	mk_add(m, SGX_MK_OP_WRITE, SGX_TCU_ICTRL, 0, 1);
	mk_add(m, SGX_MK_OP_WRITE, SGX_USE_CACHE, 0, 1);
	mk_add(m, SGX_MK_OP_WRITE, SGX_TSP_PARAMETER_CACHE, 0, 1);
	mk_add(m, SGX_MK_OP_WRITE, SGX_PDS_INV1, 0, 1);
	mk_add(m, SGX_MK_OP_POLL, SGX_PDS_CACHE_STATUS,
	       SGX_PDS_CACHE_DSC_INV1, SGX_PDS_CACHE_DSC_INV1);
	mk_add(m, SGX_MK_OP_WRITE, SGX_PDS_CACHE_HOST_CLEAR, 0,
	       SGX_PDS_CACHE_DSC_INV1);
}

/* 3D prefix: clocks and 3D/ZLS requestor bases (safe alongside active TA) */
static void mk_3d_prefix(struct mk_build *m)
{
	mk_add(m, SGX_MK_OP_WRITE, SGX_CLKGATECTL2, 0, SGX_CLKGATECTL2_USE_ON);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DMS_CTRL, 0, SGX_DMS_CTRL_JOB);
	mk_add(m, SGX_MK_OP_WRITE, SGX_BIF_3D_REQ_BASE, 0, PSP2SGX_SCENE_BASE);
	mk_add(m, SGX_MK_OP_WRITE, SGX_BIF_ZLS_REQ_BASE, 0, PSP2SGX_SCENE_BASE);
}

/* A free-list load (DPM_TASK_TA_FREE or _3D_FREE) and its event, in every view */
static void mk_free_load(struct mk_build *m, u32 task, u32 event)
{
	unsigned int n;

	mk_add(m, SGX_MK_OP_WRITE, SGX_EVENT_HOST_CLEAR2, 0, event);
	for (n = 0; n < PSP2SGX_NUM_CORES; n++)
		mk_add(m, SGX_MK_OP_WRITE, SGX_CORE_BANK(n) + SGX_EVENT_HOST_CLEAR2, 0, event);
	mk_add(m, SGX_MK_OP_WRITE, task, 0, 1);
	mk_add(m, SGX_MK_OP_POLL, SGX_EVENT_STATUS2, event, event);
	mk_add(m, SGX_MK_OP_WRITE, SGX_EVENT_HOST_CLEAR2, 0, event);
	for (n = 0; n < PSP2SGX_NUM_CORES; n++)
		mk_add(m, SGX_MK_OP_WRITE, SGX_CORE_BANK(n) + SGX_EVENT_HOST_CLEAR2, 0, event);
}

/*
 * Before a render: the requestor bases, the scene window's.  The first job
 * also loads the TA's free list with Sony's thresholds for the buffer (they
 * take effect at the load), once: after that the list is the DPM's.
 */
static void mk_dpm_ta(struct mk_build *m, const struct psp2sgx_pb *pb, bool load)
{
	u32 last = pb->first + pb->pages - 1;

	mk_add(m, SGX_MK_OP_WRITE, SGX_BIF_TA_REQ_BASE, 0, PSP2SGX_SCENE_BASE);
	mk_add(m, SGX_MK_OP_WRITE, SGX_BIF_3D_REQ_BASE, 0, PSP2SGX_SCENE_BASE);
	mk_add(m, SGX_MK_OP_WRITE, SGX_BIF_ZLS_REQ_BASE, 0, PSP2SGX_SCENE_BASE);
	if (!load)
		return;
	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_STATE_CONTEXT_ID, 0, DPM_CONTEXT_TA_NCOP);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_TA_ALLOC_PAGE_TABLE_BASE, 0, pb->table_va);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_TA_ALLOC_FREE_LIST, 0, last << 16 | pb->first);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_TA_ALLOC, 0, (last - 1) << 16);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_START_OF_CONTEXT_PAGES, 0, 0);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_TA_PAGE_THRESHOLD, 0, pb->ta_threshold);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_PDS_PAGE_THRESHOLD, 0, pb->pds_threshold);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_ZLS_PAGE_THRESHOLD, 0, pb->pds_threshold);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_TA_GLOBAL_LIST, 0, pb->global_list);
	mk_add(m, SGX_MK_OP_WRITE, SGX_MASTER_DPM_DRAIN_HEAP, 0, 0xffffffff);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_CONTEXT_PB_BASE, 0, 3);
	mk_free_load(m, SGX_DPM_TASK_TA_FREE, SGX_EVENT2_DPM_TA_FREE_LOAD);
}

/* The first job's 3D loads the 3D's free list, the same list, once (Sony: at the first 3D kick) */
static void mk_dpm_3d(struct mk_build *m, const struct psp2sgx_pb *pb)
{
	u32 last = pb->first + pb->pages - 1;

	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_3D_PAGE_TABLE_BASE, 0, pb->table_va);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_3D_FREE_LIST, 0, last << 16 | pb->first);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_3D, 0, (last - 1) << 16);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_START_OF_3D_CONTEXT_PAGES, 0, 0);
	mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_CONTEXT_PB_BASE, 0, 5);
	mk_free_load(m, SGX_DPM_TASK_3D_FREE, SGX_EVENT2_DPM_3D_FREE_LOAD);
}

static void mk_write(struct mk_build *m, u32 reg, u32 value)
{
	mk_add(m, mk_supervised(reg) ? SGX_MK_OP_SV_WRITE : SGX_MK_OP_WRITE, reg, 0, value);
}

/* An event cleared in every view (clear_event) */
static void mk_clear_event(struct mk_build *m, u32 bits)
{
	unsigned int n;

	mk_write(m, SGX_EVENT_HOST_CLEAR, bits);
	mk_write(m, SGX_MASTER_EVENT_HOST_CLEAR, bits);
	for (n = 0; n < PSP2SGX_NUM_CORES; n++)
		mk_write(m, SGX_CORE_BANK(n) + SGX_EVENT_HOST_CLEAR, bits);
}

/* One DPM state request (dpm_state); var_slot puts TABLE_BASE in the data slot */
static void mk_dpm_state_slot(struct mk_build *m, const struct psp2sgx_pb *pb, bool var_slot,
			      u32 context, u32 task, u32 event)
{
	mk_write(m, SGX_DPM_STATE_CONTEXT_ID, context);
	if (var_slot)
		mk_add(m, SGX_MK_OP_WRITE, SGX_DPM_STATE_TABLE_BASE, SGX_MK_VAR, pb->slot_va);
	else
		mk_write(m, SGX_DPM_STATE_TABLE_BASE, pb->slot_va);
	mk_clear_event(m, event);
	mk_write(m, SGX_DPM_TASK_STATE, task);
	mk_add(m, SGX_MK_OP_POLL, SGX_EVENT_STATUS, event, event);
	mk_clear_event(m, event);
}

static void mk_dpm_state(struct mk_build *m, const struct psp2sgx_pb *pb, u32 context,
			 u32 task, u32 event)
{
	mk_dpm_state_slot(m, pb, false, context, task, event);
}

static void mk_isp2_reset(struct mk_build *m)
{
	mk_write(m, SGX_SOFT_RESET, SGX_SOFT_RESET_ISP2);
	mk_write(m, SGX_SOFT_RESET, 0);
}

/*
 * Between a TA and its 3D, as Sony's microkernel does per scene: the TA's slot stored into
 * the state slot and loaded into the 3D's, so the 3D frees exactly the scene's pages; the 3D's
 * free list (the first job's, mk_publish); a deallocating render.
 */
static void mk_handoff(struct mk_build *m, struct psp2sgx_job *job)
{
	const struct psp2sgx_pb *pb = &job->sgx->pb;

	mk_dpm_state(m, pb, DPM_CONTEXT_TA, SGX_DPM_TASK_STATE_STORE, SGX_EVENT_DPM_STATE_STORE);
	mk_isp2_reset(m);
	mk_dpm_state(m, pb, DPM_CONTEXT_3D_LOAD, SGX_DPM_TASK_STATE_LOAD, SGX_EVENT_DPM_STATE_LOAD);
	job->mk_dpm3d = m->n;
	mk_write(m, SGX_DPM_3D_DEALLOCATE, 3);		/* ENABLE | GLOBAL */
	mk_write(m, SGX_DPM_PARTIAL_RENDER, 0);
}

/*
 * A partial render's hand-over (Sony's 3D kick, program A 0x1421-0x1466): the TA's state
 * stored, cleared and loaded into the 3D's as a partial context, the binned pages freed, the
 * rendered tiles marked EMPTY (PARTIAL_RENDER, the SGX hardware notes)
 */
static void mk_handoff_partial(struct mk_build *m, struct psp2sgx_job *job, bool var_slot)
{
	const struct psp2sgx_pb *pb = &job->sgx->pb;

	/* after an abort Sony leaves DPM_LSS_PARTIAL_CONTEXT 0 (A 0x1421: sa9 bit 1) */
	mk_dpm_state_slot(m, pb, var_slot, DPM_CONTEXT_TA, SGX_DPM_TASK_STATE_STORE,
			  SGX_EVENT_DPM_STATE_STORE);
	mk_dpm_state_slot(m, pb, var_slot, DPM_CONTEXT_TA, SGX_DPM_TASK_STATE_CLEAR,
			  SGX_EVENT_DPM_STATE_CLEAR);
	mk_isp2_reset(m);
	mk_dpm_state_slot(m, pb, var_slot, DPM_CONTEXT_3D_LOAD, SGX_DPM_TASK_STATE_LOAD,
			  SGX_EVENT_DPM_STATE_LOAD);
	mk_write(m, SGX_DPM_3D_DEALLOCATE, 3);
	mk_write(m, SGX_DPM_PARTIAL_RENDER, 1);
}

/* One step; a variant write takes its value from the data slot, at[] its op */
static void mk_step(struct mk_build *m, struct psp2sgx_job *job, const struct psp2sgx_step *s,
		    bool partial, u32 *at)
{
	u32 event;

	switch (s->kind) {
	case STEP_WRITE:
		if (s->what) {
			const struct psp2sgx_variant *v = &job->variants[s->what - 1];

			if (mk_supervised(s->reg)) {
				m->err = -EINVAL;
				return;
			}
			if (at)
				at[s->what - 1] = m->n;
			mk_add(m, SGX_MK_OP_WRITE, s->reg, SGX_MK_VAR, partial ? v->partial : v->base);
		} else {
			mk_write(m, s->reg, s->value);
		}
		break;
	case STEP_WAIT:
		if (s->what == WAIT_OTHER) {
			mk_add(m, SGX_MK_OP_POLL, s->reg, s->mask, s->value);
			break;
		}
		/* the event ends the run's wait; anything else the wait asked, polled */
		event = s->what == WAIT_TA ? SGX_EVENT_TA_FINISHED : SGX_EVENT_PIXELBE_END_RENDER;
		mk_add(m, SGX_MK_OP_WAIT_EVENT, 0, event, 0);
		if (s->mask != event || s->value != event)
			mk_add(m, SGX_MK_OP_POLL, s->reg, s->mask, s->value);
		break;
	case STEP_BEFORE_3D:
		mk_slc_flush(m, true);
		mk_caches(m, SGX_PDS_CACHE_CSC_INV | SGX_PDS_CACHE_DSC_INV1);
		break;
	case STEP_HANDOFF:
		if (partial)
			mk_handoff_partial(m, job, false);
		else
			mk_handoff(m, job);
		break;
	}
}

#define SGX_EVENT_DPM_OUT_OF_MEMORY	(SGX_EVENT_DPM_OUT_OF_MEMORY_MT | \
					 SGX_EVENT_DPM_OUT_OF_MEMORY_GBL)

/*
 * The partial render a TA that ran out of the parameter buffer branches to (SGX_MK_OP_WAIT_TA):
 * steps from..to (the render after the TA: tail pointer flush, hand-over, 3D, its end) with the
 * partial values; then Sony's end of a partial render (program A 0x15bd-0x15d9): the aborted
 * macrotiles, the stalled core's DPM control cleared; the reload values for every later render
 * of the scene; RESTART to the stalled core and bank 0 (the SGX hardware notes); back to
 * the wait.  copy[] are the SLOT_COPYs whose targets, the final 3D's writes, come later.
 */
static void mk_partial(struct mk_build *m, struct psp2sgx_job *job, u32 from, u32 to, u32 wait,
		       u32 *copy)
{
	u32 at[PSP2SGX_VARIANTS], i, v;

	memset(at, 0xff, sizeof(at));
	mk_add(m, SGX_MK_OP_SAVE_STALLED, 0, 0, 0);
	mk_clear_event(m, SGX_EVENT_DPM_OUT_OF_MEMORY | SGX_EVENT_TA_TERMINATE);

	/*
	 * Sony's abort (program A 0x1343-0x1391): the stalled TA ends its macrotile's streams for
	 * the render.  A core keeps old completions (OTPM_INV, DPM_CONTROL_CLEAR at rest), so the
	 * stalled core's bit is cleared before each request it polls.
	 */
	mk_add(m, SGX_MK_OP_WRITE_STALLED, SGX_EVENT_HOST_CLEAR, 0, SGX_EVENT_OTPM_INV);
	mk_add(m, SGX_MK_OP_WRITE_STALLED, SGX_MTE_OTPM_OP, 0, SGX_MTE_OTPM_CSM_INV);
	mk_add(m, SGX_MK_OP_POLL_STALLED, SGX_EVENT_STATUS, SGX_EVENT_OTPM_INV, SGX_EVENT_OTPM_INV);
	mk_write(m, SGX_EVENT_HOST_CLEAR, SGX_EVENT_OTPM_INV);
	mk_add(m, SGX_MK_OP_WRITE_STALLED, SGX_DPM_ABORT_STATUS_MTILE, 0, 0x10);
	mk_add(m, SGX_MK_OP_WRITE_STALLED, SGX_DPM_OUTOFMEM, 0, SGX_DPM_OUTOFMEM_ABORT);
	mk_add(m, SGX_MK_OP_POLL_STALLED, SGX_MTE_260, 1, 1);
	mk_add(m, SGX_MK_OP_COPY_STALLED, SGX_MASTER + SGX_MTE_FIRST_PAGE, SGX_MTE_FIRST_PAGE, 0);
	mk_add(m, SGX_MK_OP_COPY_STALLED, SGX_MASTER + SGX_MTE_25C, SGX_MTE_25C, 0);
	mk_write(m, SGX_MASTER + SGX_DPM_OUTOFMEM, SGX_DPM_OUTOFMEM_ABORT);
	/* its end: TA_TERMINATE, the TA signature still (A 0x1217, 0x13c8-0x13e5) */
	mk_add(m, SGX_MK_OP_WAIT_EVENT, 0, SGX_EVENT_TA_TERMINATE, 0);
	mk_add(m, SGX_MK_OP_SETTLE, 0, 0, 2500);
	mk_add(m, SGX_MK_OP_WRITE_STALLED, SGX_EVENT_STATUS, 0, SGX_EVENT_TA_TERMINATE);
	mk_write(m, SGX_EVENT_HOST_CLEAR, SGX_EVENT_TA_TERMINATE);
	mk_add(m, SGX_MK_OP_DELAY, 0, 0, 250);

	/* the render after the TA, but no TPC flush: it never ends while the TA is stalled */
	for (i = from; i < to; i++) {
		const struct psp2sgx_step *s = &job->steps[i];

		if ((s->kind == STEP_WRITE && s->reg == SGX_TE_TPCCONTROL) ||
		    (s->kind == STEP_WAIT && s->reg == SGX_EVENT_STATUS &&
		     s->mask & SGX_EVENT_TPC_FLUSH))
			continue;
		/* the stalled TA's vertex work keeps a core's PDS clocked: the rest of the 3D */
		if (s->kind == STEP_WAIT && s->what == WAIT_OTHER &&
		    (s->reg & (SGX_CORE_BANK(1) - SGX_CORE_BANK(0) - 1)) == SGX_CLKGATESTATUS &&
		    s->reg >= SGX_CORE_BANK(0) && s->mask & SGX_CLKGATESTATUS_PDS) {
			mk_add(m, SGX_MK_OP_POLL, s->reg, s->mask & ~SGX_CLKGATESTATUS_PDS,
			       s->value & ~SGX_CLKGATESTATUS_PDS);
			continue;
		}
		if (s->kind == STEP_HANDOFF && !copy) {
			mk_handoff_partial(m, job, true);
			continue;
		}
		mk_step(m, job, s, true, at);
	}

	/* Sony's end of it (A 0x15bb-0x15e6), DPM_LSS_PARTIAL_CONTEXT 0 after an abort */
	mk_add(m, SGX_MK_OP_COPY, SGX_DPM_MTILE_ABORTED, SGX_MASTER_DPM_MTILE_ABORTED, 0);
	mk_add(m, SGX_MK_OP_WRITE_STALLED, SGX_EVENT_HOST_CLEAR, 0, SGX_EVENT_DPM_CONTROL_CLEAR);
	mk_add(m, SGX_MK_OP_WRITE_STALLED, SGX_DPM_TASK_CONTROL, 0, SGX_DPM_TASK_CONTROL_CLEAR);
	mk_write(m, SGX_DPM_PARTIAL_RENDER, 0);
	mk_add(m, SGX_MK_OP_POLL_STALLED, SGX_EVENT_STATUS, SGX_EVENT_DPM_CONTROL_CLEAR,
	       SGX_EVENT_DPM_CONTROL_CLEAR);
	mk_write(m, SGX_DPM_LSS_PARTIAL_CONTEXT, 0);
	mk_clear_event(m, SGX_EVENT_DPM_CONTROL_CLEAR);

	for (v = 0; v < job->nr_variants; v++) {
		u32 part = m->n, final = m->n + 1;

		if (at[v] == U32_MAX) {
			m->err = -EINVAL;
			return;
		}
		mk_add(m, SGX_MK_OP_VALUE, 0, 0, job->variants[v].partial_reload);
		if (copy) {
			mk_add(m, SGX_MK_OP_VALUE, 0, 0, job->variants[v].reload);
			mk_add(m, SGX_MK_OP_SLOT_COPY, at[v] - m->n, part - m->n, 0);
			copy[v] = m->n;
			mk_add(m, SGX_MK_OP_SLOT_COPY, 0, final - m->n, 0);
		} else {
			mk_add(m, SGX_MK_OP_SLOT_COPY, at[v] - m->n, part - m->n, 0);
		}
	}
	if (!copy)
		mk_add(m, SGX_MK_OP_COUNT, SGX_MK_RELOAD, 0, 0);

	mk_add(m, SGX_MK_OP_COUNT, SGX_MK_PARTIALS, 0, 0);
	mk_clear_event(m, SGX_EVENT_DPM_OUT_OF_MEMORY);
	mk_add(m, SGX_MK_OP_WRITE_STALLED, SGX_DPM_OUTOFMEM, 0, SGX_DPM_OUTOFMEM_RESTART);
	mk_write(m, SGX_DPM_OUTOFMEM, SGX_DPM_OUTOFMEM_RESTART);
	mk_add(m, SGX_MK_OP_JUMP, wait - m->n, 0, 0);
}

/*
 * The job's steps as microkernel operations, at submit.  A render's TA waits for its end or
 * for the DPM running out of pages; the partial render that follows it in the list runs for
 * the latter (mk_partial), and the TA's end goes on after it.
 */
static int mk_body(struct psp2sgx_job *job)
{
	struct mk_build m = { .ops = job->sgx->build_ops, .max = MK_BODY_MAX(job->nr_steps) };
	u32 after_ta = U32_MAX, end = U32_MAX, i, v;
	u32 final[PSP2SGX_VARIANTS], copy[PSP2SGX_VARIANTS];

	for (i = 0; i < job->nr_steps; i++) {
		if (job->steps[i].kind == STEP_AFTER_TA && after_ta == U32_MAX)
			after_ta = i;
		if (job->steps[i].kind == STEP_RENDER_END && end == U32_MAX)
			end = i;
	}
	memset(final, 0xff, sizeof(final));
	job->mk_dpm3d = U32_MAX;
	job->mk_wait_ta = U32_MAX;
	for (i = 0; i < job->nr_steps && !m.err; i++) {
		const struct psp2sgx_step *s = &job->steps[i];
		u32 wait = m.n;

		if (s->kind != STEP_WAIT || s->what != WAIT_TA) {
			mk_step(&m, job, s, false, final);
			continue;
		}
		/* one TA, then its render (build_render's order) */
		if (job->mk_wait_ta != U32_MAX || after_ta < i || end == U32_MAX || end < after_ta)
			return -EINVAL;
		job->mk_wait_ta = wait;
		mk_add(&m, SGX_MK_OP_WAIT_TA, 0, SGX_EVENT_TA_FINISHED, SGX_EVENT_DPM_OUT_OF_MEMORY);
		mk_partial(&m, job, after_ta + 1, end, wait, copy);
		m.ops[wait].reg = m.n - wait;
		job->mk_part_end = m.n;
		if (s->mask != SGX_EVENT_TA_FINISHED || s->value != SGX_EVENT_TA_FINISHED)
			mk_add(&m, SGX_MK_OP_POLL, s->reg, s->mask, s->value);
	}
	if (m.err)
		return m.err;
	if (job->mk_wait_ta != U32_MAX)
		for (v = 0; v < job->nr_variants; v++) {
			if (final[v] == U32_MAX)
				return -EINVAL;
			m.ops[copy[v]].reg = final[v] - copy[v];
		}
	job->mk_ops = kmemdup_array(m.ops, m.n, sizeof(*m.ops), GFP_KERNEL);
	if (!job->mk_ops)
		return -ENOMEM;
	job->mk_nops = m.n;
	return 0;
}

static u32 mk_hash(const struct psp2sgx_mk_op *ops, u32 n, u8 stream)
{
	u32 h = jhash_2words(n, stream, 0), i;

	for (i = 0; i < n; i++)
		h = jhash_3words(ops[i].op, ops[i].reg, ops[i].mask, h);
	return h;
}

/*
 * Split a render job into complete, pre-hashed TA-stream and 3D-stream lists
 * on the submit ioctl thread (outside hw_lock) so mk_publish() only patches
 * the ~6 per-sequence values in O(1).  Falls back gracefully (leaves
 * mk_ta_ops/mk_3d_ops NULL) if a job does not match the standard TA->3D form.
 */
static int mk_body_split(struct psp2sgx_job *job)
{
	const struct psp2sgx_pb *pb = &job->sgx->pb;
	u32 page_budget = pb->pds_threshold / 2;
	u32 after_ta = U32_MAX, handoff = U32_MAX, end = U32_MAX, i;

	if (job->transfer || job->mk_wait_ta == U32_MAX)
		return 0;
	for (i = 0; i < job->nr_steps; i++) {
		if (job->steps[i].kind == STEP_AFTER_TA && after_ta == U32_MAX)
			after_ta = i;
		if (job->steps[i].kind == STEP_HANDOFF && handoff == U32_MAX)
			handoff = i;
		if (job->steps[i].kind == STEP_RENDER_END && end == U32_MAX)
			end = i;
	}
	if (after_ta == U32_MAX || handoff == U32_MAX || end == U32_MAX ||
	    !(after_ta < handoff && handoff < end))
		return 0;

	job->mk_ta_oom_wait_idx = U16_MAX;
	job->mk_ta_nr_slots = 0;
	job->mk_3d_slot_idx = U16_MAX;

	/* 1. Complete TA list: prefix + steps 0..handoff-1 + DPM TA state store + suffix */
	{
		struct mk_build m = { .ops = job->sgx->build_ops,
				      .max = MK_BODY_MAX(job->nr_steps) };

		job->mk_ta_wait3d_idx = (u16)m.n;
		mk_add(&m, SGX_MK_OP_WAIT_STATE, SGX_MK_3D_DONE, 0, 0);
		mk_add(&m, SGX_MK_OP_WAIT_PAGES, 0, 0, page_budget);
		mk_ta_prefix(&m);
		for (i = 0; i < handoff && !m.err; i++) {
			const struct psp2sgx_step *s = &job->steps[i];
			u32 wait = m.n, skip, skip_pages, retry_wait, done_idx;

			if (s->kind != STEP_WAIT || s->what != WAIT_TA) {
				mk_step(&m, job, s, false, NULL);
				continue;
			}
			mk_add(&m, SGX_MK_OP_WAIT_TA, 0, SGX_EVENT_TA_FINISHED,
			       SGX_EVENT_DPM_OUT_OF_MEMORY);
			/* On rare DPM OOM: wait for any prior 3D to finish and free its
			 * pages, then re-check TA_FINISHED. If allocated pages dropped
			 * under pds_threshold, try one RESTART before aborting into a
			 * partial render (prevents unnecessary aborts on overlap OOM). */
			job->mk_ta_oom_wait_idx = (u16)m.n;
			mk_add(&m, SGX_MK_OP_WAIT_STATE, SGX_MK_3D_DONE, 0, 0);
			skip = m.n;
			mk_add(&m, SGX_MK_OP_SKIP_EVENT, 0, SGX_EVENT_TA_FINISHED,
			       SGX_EVENT_DPM_OUT_OF_MEMORY);
			skip_pages = m.n;
			mk_add(&m, SGX_MK_OP_SKIP_PAGES, 0, 0, pb->pds_threshold);
			mk_add(&m, SGX_MK_OP_SAVE_STALLED, 0, 0, 0);
			mk_clear_event(&m, SGX_EVENT_DPM_OUT_OF_MEMORY);
			mk_add(&m, SGX_MK_OP_WRITE_STALLED, SGX_DPM_OUTOFMEM, 0,
			       SGX_DPM_OUTOFMEM_RESTART);
			mk_write(&m, SGX_DPM_OUTOFMEM, SGX_DPM_OUTOFMEM_RESTART);
			retry_wait = m.n;
			mk_add(&m, SGX_MK_OP_WAIT_TA, 0, SGX_EVENT_TA_FINISHED,
			       SGX_EVENT_DPM_OUT_OF_MEMORY);
			m.ops[skip_pages].reg = m.n - skip_pages;
			mk_3d_prefix(&m);
			mk_partial(&m, job, after_ta + 1, end, wait, NULL);
			done_idx = m.n;
			m.ops[wait].reg = done_idx - wait;
			m.ops[skip].reg = done_idx - skip;
			m.ops[retry_wait].reg = done_idx - retry_wait;
			if (s->mask != SGX_EVENT_TA_FINISHED || s->value != SGX_EVENT_TA_FINISHED)
				mk_add(&m, SGX_MK_OP_POLL, s->reg, s->mask, s->value);
		}
		mk_dpm_state_slot(&m, pb, true, DPM_CONTEXT_TA, SGX_DPM_TASK_STATE_STORE,
				  SGX_EVENT_DPM_STATE_STORE);
		mk_slc_req(&m, 0x10);
		mk_add(&m, SGX_MK_OP_COUNT, SGX_MK_TA_SCENES, 0, 0);
		mk_add(&m, SGX_MK_OP_COUNT, SGX_MK_TA_DONE, 0, 0);
		if (m.err || m.n >= U16_MAX)
			return 0;
		for (i = 0; i < m.n; i++) {
			if (m.ops[i].op == SGX_MK_OP_WRITE &&
			    m.ops[i].reg == SGX_DPM_STATE_TABLE_BASE &&
			    (m.ops[i].mask & SGX_MK_VAR)) {
				if (job->mk_ta_nr_slots >= ARRAY_SIZE(job->mk_ta_slot_idx))
					return 0;
				job->mk_ta_slot_idx[job->mk_ta_nr_slots++] = (u16)i;
			}
		}
		job->mk_ta_ops = mk_ops_dup(m.ops, m.n);
		if (!job->mk_ta_ops)
			return -ENOMEM;
		job->mk_ta_nops = m.n;
		job->mk_ta_hash = mk_hash(job->mk_ta_ops, m.n, SGX_MK_STREAM_TA);
	}

	/* 2. Complete 3D list: prefix + ISP2 reset + DPM 3D state load + steps + suffix */
	{
		struct mk_build m = { .ops = job->sgx->build_ops,
				      .max = MK_BODY_MAX(job->nr_steps) };

		job->mk_3d_wait_ta_idx = (u16)m.n;
		mk_add(&m, SGX_MK_OP_WAIT_STATE, SGX_MK_TA_DONE, 0, 0);
		mk_add(&m, SGX_MK_OP_COUNT, SGX_MK_D3_KICKS, 0, 0);
		mk_3d_prefix(&m);
		mk_isp2_reset(&m);
		mk_dpm_state_slot(&m, pb, true, DPM_CONTEXT_3D_LOAD, SGX_DPM_TASK_STATE_LOAD,
				  SGX_EVENT_DPM_STATE_LOAD);
		mk_write(&m, SGX_DPM_3D_DEALLOCATE, 3);
		mk_write(&m, SGX_DPM_PARTIAL_RENDER, 0);
		for (i = handoff + 1; i < job->nr_steps && !m.err; i++) {
			const struct psp2sgx_step *s = &job->steps[i];

			if (s->kind == STEP_WRITE && s->what) {
				const struct psp2sgx_variant *v = &job->variants[s->what - 1];

				if (mk_supervised(s->reg)) {
					m.err = -EINVAL;
					break;
				}
				mk_add(&m, SGX_MK_OP_VALUE, 0, 0, v->reload);
				mk_add(&m, SGX_MK_OP_WRITE_RELOAD, s->reg, SGX_MK_VAR, v->base);
			} else if (s->kind == STEP_BEFORE_3D) {
				mk_add(&m, SGX_MK_OP_STORE_STATE, SGX_MK_RELOAD, 0, 0);
				mk_slc_req(&m, 0x44);
				mk_3d_caches(&m);
				mk_slc_req(&m, 0x44);
			} else {
				mk_step(&m, job, s, false, NULL);
			}
		}
		mk_slc_req(&m, 0x10);
		mk_add(&m, SGX_MK_OP_DONE, 0, 0, 0);
		mk_add(&m, SGX_MK_OP_COUNT, SGX_MK_3D_DONE, 0, 0);
		if (m.err || m.n >= U16_MAX) {
			mk_ops_free(job->mk_ta_ops, job->mk_ta_nops);
			job->mk_ta_ops = NULL;
			job->mk_ta_nops = 0;
			return 0;
		}
		for (i = 0; i < m.n; i++) {
			if (m.ops[i].op == SGX_MK_OP_WRITE &&
			    m.ops[i].reg == SGX_DPM_STATE_TABLE_BASE &&
			    (m.ops[i].mask & SGX_MK_VAR)) {
				job->mk_3d_slot_idx = (u16)i;
				break;
			}
		}
		job->mk_3d_ops = mk_ops_dup(m.ops, m.n);
		if (!job->mk_3d_ops) {
			mk_ops_free(job->mk_ta_ops, job->mk_ta_nops);
			job->mk_ta_ops = NULL;
			job->mk_ta_nops = 0;
			return -ENOMEM;
		}
		job->mk_3d_nops = m.n;
		job->mk_3d_hash = mk_hash(job->mk_3d_ops, m.n, SGX_MK_STREAM_3D);
	}
	return 0;
}

static bool mk_same(const struct psp2sgx_mk_shape *s, const struct psp2sgx_mk_op *ops,
		    u32 n, u8 stream)
{
	u32 i;

	if (s->nops != n || s->stream != stream)
		return false;
	if (s->key) {
		const u32 *k = s->key;

		for (i = 0; i < n; i++, k += 3)
			if (k[0] != ops[i].op || k[1] != ops[i].reg || k[2] != ops[i].mask)
				return false;
		return true;
	}
	for (i = 0; i < n; i++)
		if (s->ops[i].op != ops[i].op || s->ops[i].reg != ops[i].reg ||
		    s->ops[i].mask != ops[i].mask)
			return false;
	return true;
}

static void mk_shapes_free(struct psp2sgx_device *sgx)
{
	struct psp2sgx_mk_shape *s;
	struct hlist_node *tmp;
	unsigned int bkt;

	hash_for_each_safe(sgx->mk_shapes, bkt, tmp, s, node) {
		hash_del(&s->node);
		kvfree(s->ops);
		kvfree(s->key);
		kfree(s->const_idx);
		bitmap_free(s->var);
		kfree(s);
	}
	sgx->mk_nshapes = 0;
	sgx->last_ta_shape = NULL;
	sgx->last_3d_shape = NULL;
	memset(sgx->mk_slot_shape, 0, sizeof(sgx->mk_slot_shape));
	memset(sgx->mk_slot_shape3, 0, sizeof(sgx->mk_slot_shape3));
}

static void mk_shape_build_const_idx(struct psp2sgx_mk_shape *s)
{
	u32 i, cnt = 0;
	u16 *buf;

	kfree(s->const_idx);
	s->const_idx = NULL;
	for (i = 0; i < s->nops; i++)
		if ((s->ops[i].op == SGX_MK_OP_WRITE || s->ops[i].op == SGX_MK_OP_SV_WRITE) &&
		    !test_bit(i, s->var))
			cnt++;
	if (!cnt) {
		s->nconst = 0;
		return;
	}
	if (cnt >= U16_MAX) {
		s->nconst = U16_MAX;
		return;
	}
	buf = kmalloc_array(cnt, sizeof(*buf), GFP_KERNEL);
	if (!buf) {
		s->nconst = U16_MAX;
		return;
	}
	cnt = 0;
	for (i = 0; i < s->nops; i++)
		if ((s->ops[i].op == SGX_MK_OP_WRITE || s->ops[i].op == SGX_MK_OP_SV_WRITE) &&
		    !test_bit(i, s->var))
			buf[cnt++] = (u16)i;
	s->const_idx = buf;
	s->nconst = (u16)cnt;
}

/*
 * The list's shape, made when new; a value that differs from the one the
 * shape was compiled with becomes variable.  *compile: the shape needs
 * (new) code.
 */
static struct psp2sgx_mk_shape *mk_shape_hit(struct psp2sgx_device *sgx,
					    struct psp2sgx_mk_shape *s,
					    const struct psp2sgx_mk_op *ops, u32 n,
					    bool *compile)
{
	bool promoted = false;
	u32 i;

	if (s->nconst != U16_MAX) {
		for (i = 0; i < s->nconst; i++) {
			u32 idx = s->const_idx[i];

			if (ops[idx].value != s->ops[idx].value) {
				set_bit(idx, s->var);
				s->compiled = false;
				promoted = true;
				*compile = true;
			}
		}
	} else {
		for (i = 0; i < n; i++)
			if ((ops[i].op == SGX_MK_OP_WRITE ||
			     ops[i].op == SGX_MK_OP_SV_WRITE) &&
			    !test_bit(i, s->var) && ops[i].value != s->ops[i].value) {
				set_bit(i, s->var);
				s->compiled = false;
				promoted = true;
				*compile = true;
			}
	}
	if (promoted)
		mk_shape_build_const_idx(s);
	if (!s->compiled || s->generation != sgx->mk_generation)
		*compile = true;
	return s;
}

static struct psp2sgx_mk_shape *mk_shape_hashed(struct psp2sgx_device *sgx,
						const struct psp2sgx_mk_op *ops, u32 n,
						u8 stream, u32 h, bool *compile)
{
	struct psp2sgx_mk_shape **last = (stream == SGX_MK_STREAM_3D) ?
		&sgx->last_3d_shape : &sgx->last_ta_shape;
	struct psp2sgx_mk_shape *s = *last;
	u32 i;

	if (s && s->hash == h && mk_same(s, ops, n, stream))
		return mk_shape_hit(sgx, s, ops, n, compile);

	hash_for_each_possible(sgx->mk_shapes, s, node, h) {
		if (s->hash != h || !mk_same(s, ops, n, stream))
			continue;
		*last = s;
		return mk_shape_hit(sgx, s, ops, n, compile);
	}
	if (sgx->mk_nshapes >= MK_SHAPES_MAX)
		mk_shapes_free(sgx);
	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return NULL;
	s->ops = kvmemdup(ops, n * sizeof(*ops), GFP_KERNEL);
	s->key = kvmalloc_array(n * 3, sizeof(u32), GFP_KERNEL);
	s->var = bitmap_zalloc(n, GFP_KERNEL);
	if (!s->ops || !s->var) {
		kvfree(s->ops);
		kvfree(s->key);
		bitmap_free(s->var);
		kfree(s);
		return NULL;
	}
	if (s->key) {
		for (i = 0; i < n; i++) {
			s->key[i * 3 + 0] = ops[i].op;
			s->key[i * 3 + 1] = ops[i].reg;
			s->key[i * 3 + 2] = ops[i].mask;
		}
	}
	s->hash = h;
	s->nops = n;
	s->stream = stream;
	mk_shape_build_const_idx(s);
	hash_add(sgx->mk_shapes, &s->node, h);
	sgx->mk_nshapes++;
	*last = s;
	*compile = true;
	return s;
}

static struct psp2sgx_mk_shape *mk_shape(struct psp2sgx_device *sgx,
					 const struct psp2sgx_mk_op *ops, u32 n,
					 u8 stream, bool *compile)
{
	return mk_shape_hashed(sgx, ops, n, stream, mk_hash(ops, n, stream), compile);
}

/*
 * A full code space starts again after the runtime, with the GPU idle: the
 * USE's code cache and the SLC dropped, every shape compiled anew.
 */
static int mk_flip(struct psp2sgx_device *sgx)
{
	struct psp2sgx_job *last = NULL;
	struct dma_fence *fence = NULL;
	unsigned long flags;
	ktime_t t0;

	spin_lock_irqsave(&sgx->fence_lock, flags);
	if (!list_empty(&sgx->mk_jobs)) {
		last = list_last_entry(&sgx->mk_jobs, struct psp2sgx_job, mk_link);
		fence = dma_fence_get(last->done);
	}
	spin_unlock_irqrestore(&sgx->fence_lock, flags);
	if (fence) {
		long left = dma_fence_wait_timeout(fence, false, HZ);

		dma_fence_put(fence);
		if (left <= 0)
			return -ETIMEDOUT;
	}
	t0 = ktime_get();
	while (READ_ONCE(sgx->mk.state[SGX_MK_BUSY])) {
		if (ktime_us_delta(ktime_get(), t0) > 1000)
			return -ETIMEDOUT;
		udelay(2);
	}
	sgx_write(sgx, SGX_USE_CACHE, 1);
	psp2sgx_hw_slc_flush(sgx);
	sgx->mk_code_used = sgx->mk.runtime_len + MK_CODE_GAP;
	sgx->mk_generation++;
	sgx->mk_flips++;
	return 0;
}

static void mk_shape_plan(struct psp2sgx_mk_shape *s)
{
	u32 n;
	u16 k = 0;

	for (n = 0; n < s->nops && k < SGX_MK_DATA_WORDS; n++)
		if (psp2sgx_mk_is_var(&s->ops[n], s->var, n))
			s->var_idx[k++] = (u16)n;
	s->nvar = k;
}

static void mk_fill_slot(u32 *slot, const struct psp2sgx_mk_op *ops,
			 const struct psp2sgx_mk_shape *s)
{
	u16 k;

	for (k = 0; k < s->nvar; k++)
		slot[k] = ops[s->var_idx[k]].value;
}

static int mk_compile_shape(struct psp2sgx_device *sgx, struct psp2sgx_mk_shape *s)
{
	bool flipped = false;
	u32 base;
	int len;

	for (;;) {
		base = sgx->mk_code_used;
		if (base >= SGX_MK_CODE_MAX) {
			len = -ENOSPC;
		} else {
			len = psp2sgx_mk_compile(sgx->mk_scratch,
						 min(MK_SCRATCH, SGX_MK_CODE_MAX - base), base,
						 &sgx->mk.rt, s->ops, s->nops, s->var,
						 s->stream);
		}
		if (len != -ENOSPC || flipped)
			break;
		len = mk_flip(sgx);
		if (len)
			return len;
		flipped = true;
	}
	if (len < 0)
		return len;
	psp2sgx_mk_put_code(sgx, base, sgx->mk_scratch, len);
	mk_shape_plan(s);
	s->entry = base;
	s->generation = sgx->mk_generation;
	s->compiled = true;
	sgx->mk_code_used = base + len + MK_CODE_GAP;
	sgx->mk_compiles++;
	return 0;
}

/*
 * A run for jobs published and not taken, unless one is running; fence_lock
 * held, so the CPU kicks once for each time the GPU cleared BUSY, and also
 * when a new TA-stream job arrives while the 3D stream is waiting on a render
 * and the TA stream is idle (RESUME == 0), so TA(N+1) immediately overlaps 3D(N)
 * (Azahar sgxd_mkq.c).
 */
static bool mk_kick_locked(struct psp2sgx_device *sgx, bool ta_wakeup)
{
	u32 *st = sgx->mk.state;
	bool idle;

	mb();
	if (READ_ONCE(st[SGX_MK_POS]) == READ_ONCE(st[SGX_MK_END]) &&
	    READ_ONCE(st[SGX_MK_POS3]) == READ_ONCE(st[SGX_MK_END3]))
		return false;
	idle = !READ_ONCE(st[SGX_MK_BUSY]);
	if (!idle && !(ta_wakeup && READ_ONCE(st[SGX_MK_RESUME]) == 0 &&
		       READ_ONCE(st[SGX_MK_POS]) != READ_ONCE(st[SGX_MK_END])))
		return false;
	if (idle) {
		WRITE_ONCE(st[SGX_MK_BUSY], 1);
		wmb();
	} else {
		sgx->mk_ta_wakes++;
	}
	psp2sgx_mk_kick(sgx);
	return true;
}

/* Arms the wake for the oldest job not signalled; fence_lock held */
static void mk_arm(struct psp2sgx_device *sgx)
{
	u32 *st = sgx->mk.state;
	struct psp2sgx_job *job;

	job = list_first_entry_or_null(&sgx->mk_jobs, struct psp2sgx_job, mk_link);
	if (!job)
		return;
	WRITE_ONCE(st[SGX_MK_WAKE_DONE], job->mk_count);
	wmb();
	WRITE_ONCE(st[SGX_MK_WAKE_ARMED], 1);
	mb();
}

static void mk_report(struct psp2sgx_device *sgx)
{
	u32 *st = sgx->mk.state;
	u32 jobs = sgx->job_time.jobs;
	u32 ta = sgx_read(sgx, SGX_MASTER_CORE + SGX_EMU_TA_CYCLE);
	u32 td = sgx_read(sgx, SGX_MASTER_CORE + SGX_EMU_3D_CYCLE);
	u32 either = sgx_read(sgx, SGX_MASTER_CORE + SGX_EMU_TA_OR_3D_CYCLE);
	ktime_t now = ktime_get();

	dev_info(sgx->dev, "microkernel: %u jobs, published to done mean %llu us max %u us; runs %u, wakes %u, %u shapes, %u compiles, %u flips\n",
		 jobs, jobs ? div_u64(sgx->job_time.sum_us, jobs) : 0, sgx->job_time.max_us,
		 READ_ONCE(st[SGX_MK_RUNS]), READ_ONCE(st[SGX_MK_WAKES]), sgx->mk_nshapes,
		 sgx->mk_compiles, sgx->mk_flips);
	/* busy cycles since the last report, the GPU's whole: binning, shading, either */
	if (sgx->busy.at)
		dev_info(sgx->dev, "GPU busy over %lld ms: TA %u, 3D %u, either %u kcycles\n",
			 ktime_ms_delta(now, sgx->busy.at), (ta - sgx->busy.ta) / 1000,
			 (td - sgx->busy.td) / 1000, (either - sgx->busy.either) / 1000);
	sgx->busy.ta = ta;
	sgx->busy.td = td;
	sgx->busy.either = either;
	sgx->busy.at = now;
	memset(&sgx->job_time, 0, sizeof(sgx->job_time));
}

/*
 * The job the GPU stopped at: the one a poll that ran out names, else the active
 * stalled stream (under concurrent TA + 3D), else the oldest not done; fence_lock held.
 */
static struct psp2sgx_job *mk_stopped_job(struct psp2sgx_device *sgx, bool *is_3d)
{
	u32 *st = sgx->mk.state, fault = READ_ONCE(st[SGX_MK_FAULT]);
	u32 pos = READ_ONCE(st[SGX_MK_POS]), pos3 = READ_ONCE(st[SGX_MK_POS3]);
	u32 ta_done = READ_ONCE(st[SGX_MK_TA_DONE]), d3_done = READ_ONCE(st[SGX_MK_3D_DONE]);
	u32 resume = READ_ONCE(st[SGX_MK_RESUME]), resume3 = READ_ONCE(st[SGX_MK_RESUME3]);
	struct psp2sgx_job *job, *job_ta = NULL, *job_3d = NULL;
	bool ta_active, d3_active;

	if (is_3d)
		*is_3d = !!(fault & BIT(31));
	if (fault & BIT(31)) {
		list_for_each_entry(job, &sgx->mk_jobs, mk_link)
			if (job->mk_count3 && job->mk_count3 == pos3)
				return job;
	} else if (fault) {
		list_for_each_entry(job, &sgx->mk_jobs, mk_link)
			if (job->mk_count == pos)
				return job;
	} else {
		list_for_each_entry(job, &sgx->mk_jobs, mk_link) {
			if (!job_ta && pos && job->mk_count == pos)
				job_ta = job;
			if (!job_3d && pos3 && job->mk_count3 && job->mk_count3 == pos3)
				job_3d = job;
		}
		ta_active = pos && ((s32)(pos - ta_done) > 0 || resume != 0);
		d3_active = pos3 && ((s32)(pos3 - d3_done) > 0 || resume3 != 0);
		if (ta_active && !d3_active && job_ta) {
			if (is_3d)
				*is_3d = false;
			return job_ta;
		}
		if (d3_active && !ta_active && job_3d) {
			if (is_3d)
				*is_3d = true;
			return job_3d;
		}
		if (ta_active && d3_active) {
			if (job_3d && job_3d != job_ta) {
				if (is_3d)
					*is_3d = true;
				return job_3d;
			}
			if (job_ta) {
				if (is_3d)
					*is_3d = false;
				return job_ta;
			}
		}
	}
	return list_first_entry_or_null(&sgx->mk_jobs, struct psp2sgx_job, mk_link);
}

/*
 * The microkernel stopped or a job timed out: where it stood, and the core dump with the
 * stopped job's address space (the GPU's directory then, not the last job published's)
 */
static void mk_stopped(struct psp2sgx_device *sgx, const char *why)
{
	u32 *st = sgx->mk.state;
	u32 raw_fault = READ_ONCE(st[SGX_MK_FAULT]);
	bool fault_3d = !!(raw_fault & BIT(31));
	u32 fault = raw_fault & 0x7fffffffu;
	u32 pos = READ_ONCE(st[SGX_MK_POS]), pos3 = READ_ONCE(st[SGX_MK_POS3]);
	u32 fpos;
	const struct psp2sgx_mk_shape *s;
	struct psp2sgx_dump_extra x = { };
	struct psp2sgx_vm *prev;
	struct psp2sgx_job *job;
	char prev_comm[TASK_COMM_LEN];
	u32 prev_seqno;
	pid_t prev_pid;
	unsigned long flags;
	u32 *jobs;

	spin_lock_irqsave(&sgx->fence_lock, flags);
	job = mk_stopped_job(sgx, &fault_3d);
	x.vm = job ? job->vm : sgx->current_vm;
	if (x.vm)
		psp2sgx_vm_get(x.vm);
	prev = sgx->mk_prev.vm ? psp2sgx_vm_get(sgx->mk_prev.vm) : NULL;
	prev_seqno = sgx->mk_prev.seqno;
	prev_pid = sgx->mk_prev.pid;
	memcpy(prev_comm, sgx->mk_prev.comm, sizeof(prev_comm));
	spin_unlock_irqrestore(&sgx->fence_lock, flags);
	fpos = fault_3d ? pos3 : pos;
	s = fpos ? (fault_3d ? sgx->mk_slot_shape3[(fpos - 1) % SGX_MK_JOBS_MAX] :
			       sgx->mk_slot_shape[(fpos - 1) % SGX_MK_JOBS_MAX]) :
		   NULL;

	dev_err(sgx->dev, "microkernel stopped (%s): job %u of %u, done %u, resume %#x, 3d %u of %u resume3 %#x, ta_done %u 3d_done %u, fault %s%u, value %#x, runs %u, event %#x\n",
		why, pos, READ_ONCE(st[SGX_MK_END]), READ_ONCE(st[SGX_MK_DONE]),
		READ_ONCE(st[SGX_MK_RESUME]), pos3,
		READ_ONCE(st[SGX_MK_END3]), READ_ONCE(st[SGX_MK_RESUME3]),
		READ_ONCE(st[SGX_MK_TA_DONE]), READ_ONCE(st[SGX_MK_3D_DONE]),
		fault_3d ? "3D:" : "", fault, READ_ONCE(st[SGX_MK_VALUE]),
		READ_ONCE(st[SGX_MK_RUNS]), READ_ONCE(st[SGX_MK_EVENT]));
	dev_err(sgx->dev, "microkernel: DPM page_status %#x abort_mtile %#x stalled %#x cores_260 %#x %#x %#x %#x cores_720 %#x %#x %#x %#x\n",
		sgx_read(sgx, SGX_DPM_PAGE_STATUS),
		sgx_read(sgx, SGX_DPM_ABORT_STATUS_MTILE),
		READ_ONCE(st[SGX_MK_STALLED]),
		sgx_read(sgx, SGX_CORE_BANK(0) + SGX_MTE_260),
		sgx_read(sgx, SGX_CORE_BANK(1) + SGX_MTE_260),
		sgx_read(sgx, SGX_CORE_BANK(2) + SGX_MTE_260),
		sgx_read(sgx, SGX_CORE_BANK(3) + SGX_MTE_260),
		sgx_read(sgx, SGX_CORE_BANK(0) + SGX_DPM_ABORT_STATUS_MTILE),
		sgx_read(sgx, SGX_CORE_BANK(1) + SGX_DPM_ABORT_STATUS_MTILE),
		sgx_read(sgx, SGX_CORE_BANK(2) + SGX_DPM_ABORT_STATUS_MTILE),
		sgx_read(sgx, SGX_CORE_BANK(3) + SGX_DPM_ABORT_STATUS_MTILE));
	if (sgx_read(sgx, SGX_MASTER_EVENT_STATUS) &
	    (SGX_EVENT_DPM_OUT_OF_MEMORY_MT | SGX_EVENT_DPM_OUT_OF_MEMORY_GBL))
		dev_err(sgx->dev, "microkernel: the parameter buffer ran out: a render binned more than its %u pages hold (DPM_PAGE_STATUS %#x)\n",
			sgx->pb.pages, sgx_read(sgx, SGX_DPM_PAGE_STATUS));
	if (prev)
		dev_err(sgx->dev, "microkernel: the job counted done before it: %u of %s (pid %d)\n",
			prev_seqno, prev_comm, prev_pid);
	if (fault && s && fault <= s->nops)
		dev_err(sgx->dev, "microkernel: the poll of op %u: (%#x & %#x) == %#x\n",
			fault - 1, s->ops[fault - 1].reg, s->ops[fault - 1].mask,
			s->ops[fault - 1].value);
	if (s) {
		u32 at = READ_ONCE(st[SGX_MK_AT]), i, *slot = sgx->mk.region +
			(fault_3d ? SGX_MK_SLOTS3 : SGX_MK_SLOTS) +
			((fpos - 1) % SGX_MK_JOBS_MAX) * SGX_MK_DATA_WORDS * 4;

		dev_err(sgx->dev, "microkernel: its list: %u ops, %u variable, entry %u; at op %u: %u %#x %#x %#x; code used %u\n",
			s->nops, bitmap_weight(s->var, s->nops), s->entry, at,
			at < s->nops ? s->ops[at].op : 0, at < s->nops ? s->ops[at].reg : 0,
			at < s->nops ? s->ops[at].mask : 0, at < s->nops ? s->ops[at].value : 0,
			sgx->mk_code_used);
		for (i = 0; i < s->nops; i++)
			if (test_bit(i, s->var))
				dev_err(sgx->dev, "microkernel: variable op %u: %u %#x = %#x\n", i,
					s->ops[i].op, s->ops[i].reg, s->ops[i].value);
		dev_err(sgx->dev, "microkernel: data slot %08x %08x %08x %08x %08x %08x %08x %08x\n",
			slot[0], slot[1], slot[2], slot[3], slot[4], slot[5], slot[6], slot[7]);
	}
	dev_err(sgx->dev, "microkernel: directories master %08x %08x core 0 %08x %08x\n",
		sgx_read(sgx, SGX_MASTER + SGX_BIF_DIR_LIST_BASE(0)),
		sgx_read(sgx, SGX_MASTER + SGX_BIF_DIR_LIST_BASE(7)),
		sgx_read(sgx, SGX_CORE_BANK(0) + SGX_BIF_DIR_LIST_BASE(0)),
		sgx_read(sgx, SGX_CORE_BANK(0) + SGX_BIF_DIR_LIST_BASE(7)));
	psp2sgx_diag_dump(sgx, why, x.vm, prev);
	psp2sgx_vm_put(prev);

	/* the core dump: the jobs in flight, then the stopped job's list */
	spin_lock_irqsave(&sgx->fence_lock, flags);
	list_for_each_entry(job, &sgx->mk_jobs, mk_link)
		x.njobs++;
	jobs = kmalloc_array(max(x.njobs, 1u), 8, GFP_ATOMIC);
	if (jobs) {
		u32 n = 0;

		list_for_each_entry(job, &sgx->mk_jobs, mk_link) {
			jobs[n++] = job->seqno;
			jobs[n++] = job->mk_count;
		}
		x.jobs = jobs;
	} else {
		x.njobs = 0;
	}
	spin_unlock_irqrestore(&sgx->fence_lock, flags);
	if (s) {
		x.ops = s->ops;
		x.nops = s->nops;
		x.var = s->var;
		x.entry = s->entry;
	}
	if (pos >= 2) {
		const struct psp2sgx_mk_shape *ps = sgx->mk_slot_shape[(pos - 2) % SGX_MK_JOBS_MAX];

		if (ps) {
			x.prev_ops = ps->ops;
			x.prev_nops = ps->nops;
			x.prev_var = ps->var;
			x.prev_entry = ps->entry;
		}
	}
	psp2sgx_coredump(sgx, why, &x);
	kfree(jobs);
	psp2sgx_vm_put(x.vm);
}

/* Hardirq fast path: signal completed fences immediately; wake thread only for slow work. */
static bool mk_irq_hard(struct psp2sgx_device *sgx)
{
	u32 *st = sgx->mk.state;
	struct psp2sgx_job *job;
	unsigned long flags;
	bool wake = false;

	spin_lock_irqsave(&sgx->fence_lock, flags);
	for (;;) {
		u32 done = READ_ONCE(st[SGX_MK_DONE]);

		while ((job = list_first_entry_or_null(&sgx->mk_jobs, struct psp2sgx_job,
						       mk_link)) &&
		       (s32)(done - job->mk_count) >= 0) {
			if (unlikely(stats)) {
				ktime_t now = ktime_get();
				u32 us = ktime_us_delta(now, job->started);
				struct psp2sgx_trace_entry *te =
					&sgx->trace[job->trace_idx & (PSP2SGX_TRACE_SIZE - 1)];

				sgx->job_time.jobs++;
				sgx->job_time.sum_us += us;
				sgx->job_time.max_us = max(sgx->job_time.max_us, us);
				if (te->mk_count == job->mk_count)
					te->done_kt = now;
			}
			/* Update mk_prev and unlink before signaling: drm_sched may free job immediately. */
			if (job->vm == sgx->mk_prev.vm) {
				sgx->mk_prev.seqno = job->seqno;
				sgx->mk_prev.pid = pid_nr(job->pid);
				memcpy(sgx->mk_prev.comm, job->comm, sizeof(sgx->mk_prev.comm));
			} else if (!sgx->mk_prev.drop) {
				sgx->mk_prev.drop = sgx->mk_prev.vm;
				sgx->mk_prev.vm = psp2sgx_vm_get(job->vm);
				sgx->mk_prev.seqno = job->seqno;
				sgx->mk_prev.pid = pid_nr(job->pid);
				memcpy(sgx->mk_prev.comm, job->comm, sizeof(sgx->mk_prev.comm));
				if (sgx->mk_prev.drop)
					wake = true;
			} else {
				wake = true;
			}
			list_del_init(&job->mk_link);
			dma_fence_signal_locked(job->done);
		}
		if (!job)
			break;
		mk_arm(sgx);
		/* counted before the arm reached the GPU: no wake comes for it */
		if ((s32)(READ_ONCE(st[SGX_MK_DONE]) - job->mk_count) < 0)
			break;
	}
	if (sgx->job_time.jobs >= 2000)
		wake = true;
	/* a run that found a job after it cleared BUSY ended for this */
	if (mk_kick_locked(sgx, false))
		sgx->mk_late_kicks++;
	spin_unlock_irqrestore(&sgx->fence_lock, flags);
	if (READ_ONCE(st[SGX_MK_FAULT]))
		wake = true;
	return wake;
}

/* SW_EVENT's thread: deferred VM put, fault handling, and periodic stats report */
static void mk_irq(struct psp2sgx_device *sgx)
{
	u32 *st = sgx->mk.state;
	struct psp2sgx_vm *old;
	unsigned long flags;
	bool report;

	spin_lock_irqsave(&sgx->fence_lock, flags);
	old = sgx->mk_prev.drop;
	sgx->mk_prev.drop = NULL;
	report = sgx->job_time.jobs >= 2000;
	spin_unlock_irqrestore(&sgx->fence_lock, flags);

	psp2sgx_vm_put(old);
	/* the microkernel stopped: the reset runs in the timeout handler */
	if (READ_ONCE(st[SGX_MK_FAULT]))
		drm_sched_fault(&sgx->sched);
	if (report)
		mk_report(sgx);
}

/*
 * The job's list on the ring after the jobs published before it; hw_lock held.  FENCE is
 * the job's new hardware fence, or NULL for a job published again after a reset, which
 * keeps its own.
 */
static int mk_publish(struct psp2sgx_job *job, struct dma_fence *fence)
{
	struct psp2sgx_device *sgx = job->sgx;
	struct mk_build m = { .ops = sgx->mk_list, .max = MK_LIST_MAX };
	struct psp2sgx_vm *vm = job->vm;
	u32 *st = sgx->mk.state, idx, idx3, i;
	u32 tlb_gen = (u32)atomic_read(&vm->tlb_gen);
	bool vm_changed = vm != sgx->current_vm;
	bool ptla_changed = job->transfer && vm != sgx->ptla_vm;
	int slot_idx = -1;
	u8 hw_slot = 0;
	bool need_dir_load, inval_tlb, can_split;
	bool first, load = false;
	u32 prev_3d_done = READ_ONCE(st[SGX_MK_3D_DONE]);
	u32 in_flight = sgx->mk_end - prev_3d_done;
	bool was_busy = READ_ONCE(st[SGX_MK_BUSY]) != 0;
	unsigned long flags;
	int err;

	for (i = 0; i < PSP2SGX_VM_SLOTS; i++) {
		if (sgx->dir_slots[i].vm == vm) {
			slot_idx = (int)i;
			break;
		}
	}
	if (slot_idx >= 0) {
		hw_slot = vm_dir_slots[slot_idx];
		need_dir_load = false;
		inval_tlb = tlb_gen != sgx->dir_slots[slot_idx].tlb_gen || ptla_changed;
	} else {
		/* Pick an empty slot or LRU slot by last_seq */
		slot_idx = 0;
		for (i = 0; i < PSP2SGX_VM_SLOTS; i++) {
			if (!sgx->dir_slots[i].vm) {
				slot_idx = (int)i;
				break;
			}
			if ((s32)(sgx->dir_slots[i].last_seq -
				  sgx->dir_slots[slot_idx].last_seq) < 0)
				slot_idx = (int)i;
		}
		hw_slot = vm_dir_slots[slot_idx];
		need_dir_load = true;
		inval_tlb = true;
	}
	/*
	 * Per-core DCU/TCU/USE/PDS caches are virtually tagged without an ASID
	 * and all processes share the same GPU VA heap bases, so concurrent
	 * TA+3D overlap is only safe within the same VM.  Warm VM switches
	 * still reuse cached BIF directory slots in dir_slots[] with no
	 * BIF_DIR_LIST_BASE reload and no BIF_CTRL_INVAL_ALL.
	 */
	can_split = sgx->pb.loaded && !job->transfer &&
		    !vm_changed && !need_dir_load && !inval_tlb &&
		    job->mk_ta_ops && job->mk_3d_ops;

	if (can_split) {
		sgx->mk_split++;
		if (in_flight)
			sgx->mk_split_busy++;
	} else if (job->transfer) {
		sgx->mk_ser_xfer++;
	} else if (need_dir_load || vm_changed) {
		sgx->mk_ser_vm++;
	} else if (inval_tlb) {
		sgx->mk_ser_tlb++;
	} else {
		sgx->mk_ser_other++;
	}

	if (sgx->mk_nshapes + 2 > MK_SHAPES_MAX)
		mk_shapes_free(sgx);

	if (can_split) {
		struct psp2sgx_mk_shape *s_ta, *s_3d;
		bool compile_ta = false, compile_3d = false;
		u32 seq = sgx->mk_end + 1;
		u32 slot_va = sgx->pb.slot_va + (seq & 3) * 512;
		u32 wait_3d = job->ta_wait_3d ? (seq - 1) : (seq >= 3 ? seq - 3 : 0);

		/* 1. Patch pre-built, pre-hashed TA-stream list in O(1) */
		job->mk_ta_ops[job->mk_ta_wait3d_idx].value = wait_3d;
		if (job->mk_ta_oom_wait_idx != U16_MAX)
			job->mk_ta_ops[job->mk_ta_oom_wait_idx].value = seq - 1;
		for (i = 0; i < job->mk_ta_nr_slots; i++)
			job->mk_ta_ops[job->mk_ta_slot_idx[i]].value = slot_va;

		s_ta = mk_shape_hashed(sgx, job->mk_ta_ops, job->mk_ta_nops,
				       SGX_MK_STREAM_TA, job->mk_ta_hash, &compile_ta);
		if (!s_ta)
			return -ENOMEM;
		if (compile_ta) {
			err = mk_compile_shape(sgx, s_ta);
			if (err) {
				dev_err_ratelimited(sgx->dev, "microkernel: TA list of %u ops does not compile (%d)\n",
						    job->mk_ta_nops, err);
				return err;
			}
		}
		idx = sgx->mk_end % SGX_MK_JOBS_MAX;
		mk_fill_slot(sgx->mk.region + SGX_MK_SLOTS + idx * SGX_MK_DATA_WORDS * 4,
			     job->mk_ta_ops, s_ta);

		/* 2. Patch pre-built, pre-hashed 3D-stream list in O(1) */
		job->mk_3d_ops[job->mk_3d_wait_ta_idx].value = seq;
		if (job->mk_3d_slot_idx != U16_MAX)
			job->mk_3d_ops[job->mk_3d_slot_idx].value = slot_va;

		s_3d = mk_shape_hashed(sgx, job->mk_3d_ops, job->mk_3d_nops,
				       SGX_MK_STREAM_3D, job->mk_3d_hash, &compile_3d);
		if (!s_3d)
			return -ENOMEM;
		if (compile_3d) {
			err = mk_compile_shape(sgx, s_3d);
			if (err) {
				dev_err_ratelimited(sgx->dev, "microkernel: 3D list of %u ops does not compile (%d)\n",
						    job->mk_3d_nops, err);
				return err;
			}
			/* If compiling s_3d triggered mk_flip(), recompile s_ta into the new space */
			if (s_ta->generation != sgx->mk_generation) {
				err = mk_compile_shape(sgx, s_ta);
				if (err)
					return err;
			}
		}
		idx3 = sgx->mk_end3 % SGX_MK_JOBS_MAX;
		mk_fill_slot(sgx->mk.region + SGX_MK_SLOTS3 + idx3 * SGX_MK_DATA_WORDS * 4,
			     job->mk_3d_ops, s_3d);
		((u32 *)(sgx->mk.region + SGX_MK_JOBS))[idx] = s_ta->entry;
		((u32 *)(sgx->mk.region + SGX_MK_JOBS3))[idx3] = s_3d->entry;
		sgx->mk_slot_shape[idx] = s_ta;
		sgx->mk_slot_shape3[idx3] = s_3d;
		sgx->dir_slots[slot_idx].last_seq = seq;
		sgx->current_tlb_gen = tlb_gen;

		spin_lock_irqsave(&sgx->fence_lock, flags);
		if (fence) {
			dma_fence_init(fence, &psp2sgx_fence_ops, &sgx->fence_lock,
				       sgx->fence_context, ++sgx->emit_seqno);
			job->seqno = lower_32_bits(sgx->emit_seqno);
			dma_fence_put(job->done);
			job->done = dma_fence_get(fence);
		}
		job->mk_count = ++sgx->mk_end;
		job->mk_count3 = ++sgx->mk_end3;
		job->started = ktime_get();
		if (unlikely(stats)) {
			u32 tidx = sgx->trace_head++;
			struct psp2sgx_trace_entry *te = &sgx->trace[tidx & (PSP2SGX_TRACE_SIZE - 1)];

			job->trace_idx = tidx;
			te->seqno = job->seqno;
			te->mk_count = job->mk_count;
			te->vm_tag = (u32)(uintptr_t)vm & 0xffffu;
			te->tlb_gen = tlb_gen;
			te->nr_bos = (u16)job->nr_bos;
			te->nr_steps = (u16)job->nr_steps;
			te->in_flight = (u8)min(in_flight, 255u);
			te->flags = (1u << 3) | (was_busy ? (1u << 4) : 0) |
				    (job->ta_wait_3d ? (1u << 5) : 0) |
				    (job->has_in_fence ? (1u << 7) : 0);
			memcpy(te->comm, job->comm, sizeof(te->comm));
			te->sub_kt = job->submitted;
			te->pub_kt = job->started;
			te->done_kt = 0;
		}
		first = list_empty(&sgx->mk_jobs);
		list_add_tail(&job->mk_link, &sgx->mk_jobs);
		if (first)
			mk_arm(sgx);
		wmb();
		WRITE_ONCE(st[SGX_MK_END3], sgx->mk_end3);
		WRITE_ONCE(st[SGX_MK_END], sgx->mk_end);
		if (mk_kick_locked(sgx, true) && was_busy && unlikely(stats))
			sgx->trace[job->trace_idx & (PSP2SGX_TRACE_SIZE - 1)].flags |= (1u << 6);
		spin_unlock_irqrestore(&sgx->fence_lock, flags);
		return 0;
	}

	/* Serial path: first PB load, directory eviction, TLB invalidate, or transfer */
	{
		struct psp2sgx_mk_shape *s;
		bool compile = false;

		mk_add(&m, SGX_MK_OP_WAIT_STATE, SGX_MK_3D_DONE, 0, sgx->mk_end);
		mk_prefix(&m, need_dir_load ? vm : NULL, hw_slot,
			  ptla_changed ? vm : NULL, true, inval_tlb);
		if (!job->transfer) {
			mk_add(&m, SGX_MK_OP_WRITE, SGX_CLKGATECTL2, 0, SGX_CLKGATECTL2_USE_ON);
			mk_add(&m, SGX_MK_OP_WRITE, SGX_DMS_CTRL, 0, SGX_DMS_CTRL_JOB);
		}
		/* in the GPU's order: the first job to run loads the free lists */
		load = !sgx->pb.loaded && job->mk_dpm3d <= job->mk_nops;
		if (!job->transfer)
			mk_dpm_ta(&m, &sgx->pb, load);
		for (i = 0; i <= job->mk_nops; i++) {
			if (load && i == job->mk_dpm3d)
				mk_dpm_3d(&m, &sgx->pb);
			/*
			 * The first job loads the 3D's free list at its hand-over, which no partial
			 * render may come before (no list load completes after one): it waits for its
			 * TA alone, and running out of pages stops it (mk_stopped names that)
			 */
			if (load && i == job->mk_wait_ta) {
				mk_add(&m, SGX_MK_OP_WAIT_EVENT, 0, SGX_EVENT_TA_FINISHED, 0);
				i = job->mk_part_end - 1;
				continue;
			}
			if (i < job->mk_nops)
				mk_add(&m, job->mk_ops[i].op, job->mk_ops[i].reg,
				       job->mk_ops[i].mask, job->mk_ops[i].value);
		}
		/* the render's pixels and the TA's stores in memory, then done */
		mk_slc_flush(&m, false);
		mk_add(&m, SGX_MK_OP_DONE, 0, 0, 0);
		mk_add(&m, SGX_MK_OP_COUNT, SGX_MK_TA_DONE, 0, 0);
		mk_add(&m, SGX_MK_OP_COUNT, SGX_MK_3D_DONE, 0, 0);
		if (m.err)
			return m.err;
		s = mk_shape(sgx, m.ops, m.n, SGX_MK_STREAM_TA, &compile);
		if (!s)
			return -ENOMEM;
		if (compile) {
			err = mk_compile_shape(sgx, s);
			if (err) {
				dev_err_ratelimited(sgx->dev, "microkernel: a list of %u ops does not compile (%d)\n",
						    m.n, err);
				return err;
			}
		}

		idx = sgx->mk_end % SGX_MK_JOBS_MAX;
		mk_fill_slot(sgx->mk.region + SGX_MK_SLOTS + idx * SGX_MK_DATA_WORDS * 4,
			     m.ops, s);
		((u32 *)(sgx->mk.region + SGX_MK_JOBS))[idx] = s->entry;
		sgx->mk_slot_shape[idx] = s;
		if (sgx->dir_slots[slot_idx].vm != vm) {
			psp2sgx_vm_put(sgx->dir_slots[slot_idx].vm);
			sgx->dir_slots[slot_idx].vm = psp2sgx_vm_get(vm);
		}
		sgx->dir_slots[slot_idx].tlb_gen = tlb_gen;
		sgx->dir_slots[slot_idx].last_seq = sgx->mk_end + 1;
		if (ptla_changed) {
			psp2sgx_vm_put(sgx->ptla_vm);
			sgx->ptla_vm = psp2sgx_vm_get(vm);
		}
		if (vm != sgx->current_vm) {
			psp2sgx_vm_put(sgx->current_vm);
			sgx->current_vm = psp2sgx_vm_get(vm);
		}
		sgx->current_tlb_gen = tlb_gen;

		spin_lock_irqsave(&sgx->fence_lock, flags);
		if (fence) {
			dma_fence_init(fence, &psp2sgx_fence_ops, &sgx->fence_lock,
				       sgx->fence_context, ++sgx->emit_seqno);
			job->seqno = lower_32_bits(sgx->emit_seqno);
			dma_fence_put(job->done);
			job->done = dma_fence_get(fence);
		}
		job->mk_count = ++sgx->mk_end;
		job->mk_count3 = 0;
		job->started = ktime_get();
		if (unlikely(stats)) {
			u32 tidx = sgx->trace_head++;
			struct psp2sgx_trace_entry *te = &sgx->trace[tidx & (PSP2SGX_TRACE_SIZE - 1)];

			job->trace_idx = tidx;
			te->seqno = job->seqno;
			te->mk_count = job->mk_count;
			te->vm_tag = (u32)(uintptr_t)vm & 0xffffu;
			te->tlb_gen = tlb_gen;
			te->nr_bos = (u16)job->nr_bos;
			te->nr_steps = (u16)job->nr_steps;
			te->in_flight = (u8)min(in_flight, 255u);
			te->flags = (job->transfer ? 1u : 0) |
				    (vm_changed ? (1u << 1) : 0) |
				    (inval_tlb ? (1u << 2) : 0) |
				    (was_busy ? (1u << 4) : 0) |
				    (in_flight ? (1u << 5) : 0) |
				    (job->has_in_fence ? (1u << 7) : 0);
			memcpy(te->comm, job->comm, sizeof(te->comm));
			te->sub_kt = job->submitted;
			te->pub_kt = job->started;
			te->done_kt = 0;
		}
		first = list_empty(&sgx->mk_jobs);
		list_add_tail(&job->mk_link, &sgx->mk_jobs);
		if (first)
			mk_arm(sgx);
		wmb();
		WRITE_ONCE(st[SGX_MK_END], sgx->mk_end);
		mk_kick_locked(sgx, true);
		spin_unlock_irqrestore(&sgx->fence_lock, flags);
		if (load)
			sgx->pb.loaded = true;
		return 0;
	}
}

static struct dma_fence *mk_run_job(struct psp2sgx_job *job, struct dma_fence *fence)
{
	struct psp2sgx_device *sgx = job->sgx;
	int err;

	mutex_lock(&sgx->hw_lock);
	if (sgx->mk_dead)
		err = -EIO;
	else if (job->vm->lost)
		err = -ECANCELED;
	else
		err = mk_publish(job, fence);
	mutex_unlock(&sgx->hw_lock);
	if (err) {
		kmem_cache_free(psp2sgx_fence_cache, fence);
		return ERR_PTR(err);
	}
	return fence;
}

/*
 * The GPU from its start sequence, as Sony's lockup thread restarts it, the power domain
 * left on (with a power cycle through the monitor instead, the whole DevKit hung at a stop
 * once, gs2; cause not established): the microkernel's state words and ring from 0, its
 * code and the compiled lists kept, the parameter buffer linked anew and loaded again by
 * the next render.  hw_lock held, no job on the ring.
 */
static int mk_reset(struct psp2sgx_device *sgx)
{
	int err;

	disable_irq(sgx->irq);
	psp2sgx_hw_restart(sgx);
	sgx->pb.loaded = false;
	err = psp2sgx_pb_link(sgx);
	if (!err) {
		psp2sgx_mk_reset_state(sgx);
		sgx->mk_end = 0;
		sgx->mk_end3 = 0;
		psp2sgx_dir_slots_reset(sgx);
		psp2sgx_vm_put(sgx->current_vm);
		sgx->current_vm = NULL;
		sgx->current_tlb_gen = 0;
		err = psp2sgx_hw_init(sgx);
	}
	enable_irq(sgx->irq);
	return err;
}

/* fence_lock held */
static void mk_fail(struct psp2sgx_job *job, int err)
{
	dma_fence_set_error(job->done, err);
	dma_fence_signal_locked(job->done);
}

/*
 * After a stop: the job the GPU stopped at fails with -EIO, and its process gets SIGBUS
 * (a crash, with the GPU's core dump beside it); that process's other jobs are cancelled.
 * The GPU is reset and every other process's jobs run again from their start, in their
 * order, on their own fences: the ring runs in order, so none of them got past the stopped
 * job.  hw_lock held, the scheduler stopped.
 */
static int mk_recover(struct psp2sgx_device *sgx)
{
	struct psp2sgx_job *job, *tmp, *bad;
	unsigned long flags;
	LIST_HEAD(again);
	int err;

	spin_lock_irqsave(&sgx->fence_lock, flags);
	bad = mk_stopped_job(sgx, NULL);
	if (bad) {
		bad->vm->lost = true;
		dev_err(sgx->dev, "GPU stop: job %u of %s (pid %d) failed; SIGBUS to the process, its other jobs cancelled, the GPU reset\n",
			bad->seqno, bad->comm, pid_nr(bad->pid));
		kill_pid(bad->pid, SIGBUS, 1);
	}
	list_for_each_entry_safe(job, tmp, &sgx->mk_jobs, mk_link) {
		list_del_init(&job->mk_link);
		if (job->vm->lost)
			mk_fail(job, job == bad ? -EIO : -ECANCELED);
		else
			list_add_tail(&job->mk_link, &again);
	}
	spin_unlock_irqrestore(&sgx->fence_lock, flags);

	err = mk_reset(sgx);
	if (err) {
		dev_err(sgx->dev, "the GPU did not come back from its reset (%d): every job fails\n",
			err);
		sgx->mk_dead = true;
		spin_lock_irqsave(&sgx->fence_lock, flags);
		list_for_each_entry_safe(job, tmp, &again, mk_link) {
			list_del_init(&job->mk_link);
			mk_fail(job, -EIO);
		}
		spin_unlock_irqrestore(&sgx->fence_lock, flags);
		return err;
	}
	list_for_each_entry_safe(job, tmp, &again, mk_link) {
		list_del_init(&job->mk_link);
		err = mk_publish(job, NULL);
		if (err) {
			spin_lock_irqsave(&sgx->fence_lock, flags);
			mk_fail(job, err);
			spin_unlock_irqrestore(&sgx->fence_lock, flags);
		}
	}
	return 0;
}

/*
 * A job past its time, or the microkernel stopped (a poll ran out: mk_irq faults the
 * scheduler).  The scheduler stops; the jobs published again keep their hardware fences,
 * which become the scheduler's parents again before it starts.
 */
static enum drm_gpu_sched_stat mk_timedout_job(struct psp2sgx_job *job)
{
	struct psp2sgx_device *sgx = job->sgx;
	bool fault = READ_ONCE(sgx->mk.state[SGX_MK_FAULT]);
	struct drm_sched_job *s_job;

	synchronize_irq(sgx->irq);
	/* a fault that came before a reset, or a job published again since */
	if (!fault && (!job->done || dma_fence_is_signaled(job->done) ||
		       ktime_ms_delta(ktime_get(), job->started) < PSP2SGX_JOB_TIMEOUT_MS))
		return DRM_GPU_SCHED_STAT_NO_HANG;

	drm_sched_stop(&sgx->sched, &job->base);
	mutex_lock(&sgx->hw_lock);
	mk_stopped(sgx, fault ? "a poll ran out" : "job timeout");
	mk_recover(sgx);
	mutex_unlock(&sgx->hw_lock);
	drm_sched_for_each_pending_job(s_job, &sgx->sched, NULL) {
		struct psp2sgx_job *j = to_job(s_job);

		if (!s_job->s_fence->parent && j->done)
			s_job->s_fence->parent = dma_fence_get(j->done);
	}
	drm_sched_start(&sgx->sched, 0);
	return DRM_GPU_SCHED_STAT_RESET;
}

static void mk_jobs_fini(struct psp2sgx_device *sgx)
{
	psp2sgx_vm_put(sgx->mk_prev.vm);
	sgx->mk_prev.vm = NULL;
	psp2sgx_vm_put(sgx->mk_prev.drop);
	sgx->mk_prev.drop = NULL;
	mk_shapes_free(sgx);
	kvfree(sgx->mk_scratch);
	kvfree(sgx->mk_list);
	kvfree(sgx->build_ops);
	sgx->mk_scratch = NULL;
	sgx->mk_list = NULL;
	sgx->build_ops = NULL;
}

static int mk_jobs_init(struct psp2sgx_device *sgx)
{
	INIT_LIST_HEAD(&sgx->mk_jobs);
	hash_init(sgx->mk_shapes);
	sgx->mk_code_used = sgx->mk.runtime_len + MK_CODE_GAP;
	sgx->mk_scratch = kvmalloc_array(MK_SCRATCH, sizeof(u64), GFP_KERNEL);
	sgx->mk_list = kvmalloc_array(MK_LIST_MAX, sizeof(*sgx->mk_list), GFP_KERNEL);
	mutex_init(&sgx->build_lock);
	sgx->build_ops = kvmalloc_array(MK_BODY_MAX(BUILD_STEPS_MAX), sizeof(*sgx->build_ops),
					GFP_KERNEL);
	if (!sgx->mk_scratch || !sgx->mk_list || !sgx->build_ops) {
		mk_jobs_fini(sgx);
		return -ENOMEM;
	}
	return 0;
}

/* ------------------------------------------------------------------ scheduler */

bool psp2sgx_job_irq_hard(struct psp2sgx_device *sgx)
{
	return mk_irq_hard(sgx);
}

/* The interrupt's thread: deferred VM release, fault, or stats. */
void psp2sgx_job_irq(struct psp2sgx_device *sgx)
{
	mk_irq(sgx);
}

static struct dma_fence *psp2sgx_run_job(struct drm_sched_job *sched_job)
{
	struct dma_fence *fence;

	if (unlikely(sched_job->s_fence->finished.error))
		return NULL;

	fence = kmem_cache_zalloc(psp2sgx_fence_cache, GFP_KERNEL);
	if (!fence)
		return ERR_PTR(-ENOMEM);
	return mk_run_job(to_job(sched_job), fence);
}

static enum drm_gpu_sched_stat psp2sgx_timedout_job(struct drm_sched_job *sched_job)
{
	return mk_timedout_job(to_job(sched_job));
}

static void psp2sgx_job_put_bos(struct psp2sgx_job *job)
{
	u32 i;

	for (i = 0; i < job->nr_bos; i++) {
		if (!job->bos[i])
			break;
		psp2sgx_bo_map_put(to_psp2sgx_bo(job->bos[i]), job->vm);
		drm_gem_object_put(job->bos[i]);
	}
	kvfree(job->bos);
}

static void psp2sgx_job_free(struct psp2sgx_job *job)
{
	psp2sgx_job_put_bos(job);
	dma_fence_put(job->done);
	kfree(job->mk_ops);
	mk_ops_free(job->mk_ta_ops, job->mk_ta_nops);
	mk_ops_free(job->mk_3d_ops, job->mk_3d_nops);
	psp2sgx_vm_put(job->vm);
	put_pid(job->pid);
	kmem_cache_free(psp2sgx_job_cache, job);
}

static void psp2sgx_free_job(struct drm_sched_job *sched_job)
{
	struct psp2sgx_job *job = to_job(sched_job);

	drm_sched_job_cleanup(sched_job);
	psp2sgx_job_free(job);
}

static const struct drm_sched_backend_ops psp2sgx_sched_ops = {
	.run_job = psp2sgx_run_job,
	.timedout_job = psp2sgx_timedout_job,
	.free_job = psp2sgx_free_job,
};

/*
 * debugfs busy: the jobs the microkernel has done and the master's EMU
 * counters as they stand (32 bits each), for the cycles of a workload from
 * two reads, and the core clock's rate
 */
static int busy_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct psp2sgx_device *sgx = to_psp2sgx(entry->dev);

	/* tools read the fields up to hz in this order (gpucounters, gpubench) */
	seq_printf(m, "jobs %u ta %u 3d %u either %u hz %lu partial renders %u late runs %u kicks %u split %u busy %u wakes %u ser_vm %u ser_tlb %u ser_xfer %u ser_oth %u\n",
		   READ_ONCE(sgx->mk.state[SGX_MK_DONE]),
		   sgx_read(sgx, SGX_MASTER_CORE + SGX_EMU_TA_CYCLE),
		   sgx_read(sgx, SGX_MASTER_CORE + SGX_EMU_3D_CYCLE),
		   sgx_read(sgx, SGX_MASTER_CORE + SGX_EMU_TA_OR_3D_CYCLE),
		   clk_get_rate(sgx->clk), READ_ONCE(sgx->mk.state[SGX_MK_PARTIALS]),
		   READ_ONCE(sgx->mk.state[SGX_MK_LATE]), READ_ONCE(sgx->mk_late_kicks),
		   READ_ONCE(sgx->mk_split), READ_ONCE(sgx->mk_split_busy),
		   READ_ONCE(sgx->mk_ta_wakes), READ_ONCE(sgx->mk_ser_vm),
		   READ_ONCE(sgx->mk_ser_tlb), READ_ONCE(sgx->mk_ser_xfer),
		   READ_ONCE(sgx->mk_ser_other));
	return 0;
}

static int trace_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct psp2sgx_device *sgx = to_psp2sgx(entry->dev);
	struct psp2sgx_trace_entry *snap;
	unsigned long flags;
	u32 head, count, i;
	ktime_t base = 0;

	snap = kmalloc_array(PSP2SGX_TRACE_SIZE, sizeof(*snap), GFP_KERNEL);
	if (!snap)
		return -ENOMEM;
	spin_lock_irqsave(&sgx->fence_lock, flags);
	head = sgx->trace_head;
	count = min(head, PSP2SGX_TRACE_SIZE);
	for (i = 0; i < count; i++)
		snap[i] = sgx->trace[(head - count + i) & (PSP2SGX_TRACE_SIZE - 1)];
	spin_unlock_irqrestore(&sgx->fence_lock, flags);

	if (count)
		base = snap[0].sub_kt;
	seq_puts(m, "seq  mk   vm   tlb  bos stp flt flags  sub_ms   pub_ms  done_ms  q_us  run_us comm\n");
	for (i = 0; i < count; i++) {
		const struct psp2sgx_trace_entry *e = &snap[i];
		s64 sub_us = ktime_us_delta(e->sub_kt, base);
		s64 pub_us = ktime_us_delta(e->pub_kt, base);
		s64 done_us = e->done_kt ? ktime_us_delta(e->done_kt, base) : -1;
		s64 q_us = ktime_us_delta(e->pub_kt, e->sub_kt);
		s64 run_us = e->done_kt ? ktime_us_delta(e->done_kt, e->pub_kt) : -1;
		s32 sub_rem, pub_rem, done_rem = 0;
		s64 sub_ms = div_s64_rem(sub_us, 1000, &sub_rem);
		s64 pub_ms = div_s64_rem(pub_us, 1000, &pub_rem);
		s64 done_ms = done_us >= 0 ? div_s64_rem(done_us, 1000, &done_rem) : -1;
		u8 f = e->flags;

		seq_printf(m, "%4u %4u %04x %4u %3u %3u %3u %c%c%c%c%c%c%c%c %7lld.%01d %7lld.%01d %7lld.%01d %5lld %7lld %s\n",
			   e->seqno, e->mk_count, e->vm_tag, e->tlb_gen, e->nr_bos, e->nr_steps,
			   e->in_flight,
			   (f & (1u << 3)) ? 'S' : '-',
			   (f & (1u << 0)) ? 'X' : '-',
			   (f & (1u << 1)) ? 'V' : '-',
			   (f & (1u << 2)) ? 'T' : '-',
			   (f & (1u << 4)) ? 'B' : '-',
			   (f & (1u << 6)) ? 'W' : '-',
			   (f & (1u << 7)) ? 'F' : '-',
			   ((f & (1u << 3)) && (f & (1u << 5))) ? 'H' : '-',
			   sub_ms, abs(sub_rem) / 100,
			   pub_ms, abs(pub_rem) / 100,
			   done_ms, abs(done_rem) / 100,
			   q_us, run_us, e->comm);
	}
	kfree(snap);
	return 0;
}

static const struct drm_debugfs_info job_debugfs[] = {
	{ "busy", busy_show },
	{ "trace", trace_show },
};

/*
 * debugfs perf: the performance counters.  Writing eight "group:signal"
 * pairs (hex) selects them on every core, enables and clears them; reading
 * gives the selects, then each core's eight counts as they stand (32 bits
 * each, for deltas around a workload).  Which signals mean what is in
 * the SGX hardware notes
 */
static int perf_show(struct seq_file *m, void *data)
{
	struct psp2sgx_device *sgx = m->private;
	unsigned int c, n;

	seq_puts(m, "selects");
	for (n = 0; n < 8; n++)
		seq_printf(m, " %x:%x", sgx->perf_select[n] >> 8, sgx->perf_select[n] & 0xff);
	seq_putc(m, '\n');
	for (c = 0; c < PSP2SGX_NUM_CORES; c++) {
		seq_printf(m, "core%u", c);
		for (n = 0; n < 8; n++)
			seq_printf(m, " %u", sgx_read(sgx, SGX_CORE_BANK(c) + SGX_PERF_COUNTER(n)));
		seq_putc(m, '\n');
	}
	return 0;
}

static int perf_open(struct inode *inode, struct file *file)
{
	return single_open(file, perf_show, inode->i_private);
}

static ssize_t perf_write(struct file *file, const char __user *ubuf, size_t len, loff_t *pos)
{
	struct psp2sgx_device *sgx = file_inode(file)->i_private;
	unsigned int g[8], s[8], c, n;
	u16 sel[8];
	char buf[96];

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	if (sscanf(buf, "%x:%x %x:%x %x:%x %x:%x %x:%x %x:%x %x:%x %x:%x",
		   &g[0], &s[0], &g[1], &s[1], &g[2], &s[2], &g[3], &s[3],
		   &g[4], &s[4], &g[5], &s[5], &g[6], &s[6], &g[7], &s[7]) != 16)
		return -EINVAL;
	for (n = 0; n < 8; n++) {
		if (g[n] > 0x7f || s[n] > 0x1f)
			return -EINVAL;
		sel[n] = g[n] << 8 | s[n];
	}
	sgx_write(sgx, SGX_PERF_DEBUG_CTRL, 1);
	for (c = 0; c < PSP2SGX_NUM_CORES; c++)
		for (n = 0; n < 4; n++)
			sgx_write(sgx, SGX_CORE_BANK(c) + SGX_PERF_SELECT(n),
				  g[2 * n] | s[2 * n] << 8 | g[2 * n + 1] << 16 | s[2 * n + 1] << 24);
	sgx_write(sgx, SGX_PERF, 0xff);
	sgx_write(sgx, SGX_PERF, 0);
	memcpy(sgx->perf_select, sel, sizeof(sel));
	return len;
}

static const struct file_operations perf_fops = {
	.owner = THIS_MODULE,
	.open = perf_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = perf_write,
};

int psp2sgx_sched_init(struct psp2sgx_device *sgx)
{
	const struct drm_sched_init_args args = {
		.ops = &psp2sgx_sched_ops,
		.num_rqs = DRM_SCHED_PRIORITY_COUNT,
		/* the jobs the microkernel's ring may hold at a time */
		.credit_limit = MK_CREDITS,
		.hang_limit = 0,
		.timeout = msecs_to_jiffies(PSP2SGX_JOB_TIMEOUT_MS),
		.name = "psp2sgx",
		.dev = sgx->dev,
	};

	int err;

	psp2sgx_job_cache = kmem_cache_create("psp2sgx_job", sizeof(struct psp2sgx_job),
					      0, SLAB_HWCACHE_ALIGN, NULL);
	if (!psp2sgx_job_cache)
		return -ENOMEM;
	psp2sgx_fence_cache = kmem_cache_create("psp2sgx_fence", sizeof(struct dma_fence),
						0, SLAB_HWCACHE_ALIGN, NULL);
	if (!psp2sgx_fence_cache) {
		kmem_cache_destroy(psp2sgx_job_cache);
		psp2sgx_job_cache = NULL;
		return -ENOMEM;
	}
	psp2sgx_mk_ops_cache = kmem_cache_create("psp2sgx_mk_ops",
						 MK_OPS_SLAB_COUNT * sizeof(struct psp2sgx_mk_op),
						 0, SLAB_HWCACHE_ALIGN, NULL);
	if (!psp2sgx_mk_ops_cache) {
		kmem_cache_destroy(psp2sgx_fence_cache);
		kmem_cache_destroy(psp2sgx_job_cache);
		psp2sgx_fence_cache = NULL;
		psp2sgx_job_cache = NULL;
		return -ENOMEM;
	}

	sgx->fence_context = dma_fence_context_alloc(1);
	spin_lock_init(&sgx->fence_lock);
	err = mk_jobs_init(sgx);
	if (err) {
		kmem_cache_destroy(psp2sgx_mk_ops_cache);
		kmem_cache_destroy(psp2sgx_fence_cache);
		kmem_cache_destroy(psp2sgx_job_cache);
		psp2sgx_mk_ops_cache = NULL;
		psp2sgx_fence_cache = NULL;
		psp2sgx_job_cache = NULL;
		return err;
	}
	err = drm_sched_init(&sgx->sched, &args);
	if (err) {
		mk_jobs_fini(sgx);
		kmem_cache_destroy(psp2sgx_mk_ops_cache);
		kmem_cache_destroy(psp2sgx_fence_cache);
		kmem_cache_destroy(psp2sgx_job_cache);
		psp2sgx_mk_ops_cache = NULL;
		psp2sgx_fence_cache = NULL;
		psp2sgx_job_cache = NULL;
		return err;
	}
	/* before drm_dev_register() */
	drm_debugfs_add_files(&sgx->drm, job_debugfs, ARRAY_SIZE(job_debugfs));
	debugfs_create_file("perf", 0644, sgx->drm.debugfs_root, sgx, &perf_fops);
	return 0;
}

void psp2sgx_sched_fini(struct psp2sgx_device *sgx)
{
	drm_sched_fini(&sgx->sched);
	mk_jobs_fini(sgx);
	rcu_barrier();
	kmem_cache_destroy(psp2sgx_mk_ops_cache);
	kmem_cache_destroy(psp2sgx_fence_cache);
	kmem_cache_destroy(psp2sgx_job_cache);
	psp2sgx_mk_ops_cache = NULL;
	psp2sgx_fence_cache = NULL;
	psp2sgx_job_cache = NULL;
}

void psp2sgx_vm_evict(struct psp2sgx_device *sgx, struct psp2sgx_vm *vm)
{
	unsigned int i, drops = 0;

	if (!vm)
		return;
	mutex_lock(&sgx->hw_lock);
	for (;;) {
		struct dma_fence *fence = NULL;
		struct psp2sgx_job *j;
		unsigned long flags;

		spin_lock_irqsave(&sgx->fence_lock, flags);
		list_for_each_entry_reverse(j, &sgx->mk_jobs, mk_link) {
			if (j->vm == vm && j->done) {
				fence = dma_fence_get(j->done);
				break;
			}
		}
		spin_unlock_irqrestore(&sgx->fence_lock, flags);
		if (!fence)
			break;
		mutex_unlock(&sgx->hw_lock);
		dma_fence_wait(fence, false);
		dma_fence_put(fence);
		mutex_lock(&sgx->hw_lock);
	}
	for (i = 0; i < PSP2SGX_VM_SLOTS; i++) {
		if (sgx->dir_slots[i].vm == vm) {
			sgx->dir_slots[i].vm = NULL;
			sgx->dir_slots[i].tlb_gen = 0;
			sgx->dir_slots[i].last_seq = 0;
			drops++;
		}
	}
	if (sgx->ptla_vm == vm) {
		sgx->ptla_vm = NULL;
		drops++;
	}
	if (sgx->current_vm == vm) {
		sgx->current_vm = NULL;
		sgx->current_tlb_gen = 0;
		drops++;
	}
	mutex_unlock(&sgx->hw_lock);
	while (drops--)
		psp2sgx_vm_put(vm);
}

/* ------------------------------------------------------------------ submit */

static int lookup_bos(struct drm_file *file, struct psp2sgx_job *job,
		      const struct drm_psp2sgx_submit *args,
		      struct drm_psp2sgx_submit_bo **out)
{
	struct drm_psp2sgx_submit_bo *sbos;
	u32 i;
	int err;

	if (!args->nr_bos)
		return 0;
	if (args->nr_bos > 4096)
		return -EINVAL;
	sbos = memdup_array_user(u64_to_user_ptr(args->bos), args->nr_bos,
				 sizeof(*sbos));
	if (IS_ERR(sbos))
		return PTR_ERR(sbos);
	job->bos = kvcalloc(args->nr_bos, sizeof(*job->bos), GFP_KERNEL);
	if (!job->bos) {
		kfree(sbos);
		return -ENOMEM;
	}
	job->nr_bos = args->nr_bos;
	for (i = 0; i < args->nr_bos; i++) {
		struct drm_gem_object *obj;
		u32 va;

		if (sbos[i].flags & ~(PSP2SGX_SUBMIT_BO_WRITE | PSP2SGX_SUBMIT_BO_TA)) {
			err = -EINVAL;
			goto err;
		}
		obj = drm_gem_object_lookup(file, sbos[i].handle);
		if (!obj) {
			err = -ENOENT;
			goto err;
		}
		/* keeps the mapping while the job runs, even if the handle goes */
		err = psp2sgx_bo_map_get(to_psp2sgx_bo(obj), job->vm, &va);
		if (err) {
			drm_gem_object_put(obj);
			goto err;
		}
		job->bos[i] = obj;
	}
	*out = sbos;
	return 0;
err:
	kfree(sbos);
	return err;
}

int psp2sgx_ioctl_submit(struct drm_device *drm, void *data,
			 struct drm_file *file)
{
	struct psp2sgx_device *sgx = to_psp2sgx(drm);
	struct psp2sgx_file *pf = file->driver_priv;
	struct drm_psp2sgx_submit *args = data;
	struct drm_psp2sgx_submit_bo *sbos = NULL;
	struct drm_syncobj *out_sync = NULL;
	struct sync_file *sync_file = NULL;
	struct dma_fence *fence;
	struct psp2sgx_job *job;
	struct drm_exec exec;
	int out_fd = -1;
	u32 i;
	int err;

	void *cmds;

	if (args->pad ||
	    args->flags & ~(PSP2SGX_SUBMIT_FENCE_FD_IN | PSP2SGX_SUBMIT_FENCE_FD_OUT |
			    PSP2SGX_SUBMIT_WAIT_3D))
		return -EINVAL;
	if (args->type == PSP2SGX_JOB_TRANSFER) {
		if (!args->nr_cmds || args->nr_cmds > PSP2SGX_MAX_TRANSFER_WORDS)
			return -EINVAL;
		cmds = memdup_array_user(u64_to_user_ptr(args->cmds), args->nr_cmds,
					 sizeof(u32));
	} else if (args->type == PSP2SGX_JOB_RENDER) {
		if (!args->nr_cmds || args->nr_cmds > PSP2SGX_MAX_REG_OPS)
			return -EINVAL;
		cmds = memdup_array_user(u64_to_user_ptr(args->cmds), args->nr_cmds,
					 sizeof(struct drm_psp2sgx_reg_op));
	} else {
		return -EINVAL;
	}
	if (IS_ERR(cmds))
		return PTR_ERR(cmds);

	job = kmem_cache_zalloc(psp2sgx_job_cache, GFP_KERNEL);
	if (!job) {
		kfree(cmds);
		return -ENOMEM;
	}
	job->sgx = sgx;
	job->vm = psp2sgx_vm_get(pf->vm);
	job->pid = get_task_pid(current, PIDTYPE_TGID);
	get_task_comm(job->comm, current->group_leader);
	if (unlikely(stats))
		job->submitted = ktime_get();
	job->has_in_fence = (args->flags & PSP2SGX_SUBMIT_FENCE_FD_IN) != 0;
	job->ta_wait_3d = (args->flags & PSP2SGX_SUBMIT_WAIT_3D) != 0;

	INIT_LIST_HEAD(&job->mk_link);
	mutex_lock(&pf->build_lock);
	if (!pf->build_steps) {
		pf->build_steps = kvmalloc_array(BUILD_STEPS_MAX,
						 sizeof(*pf->build_steps),
						 GFP_KERNEL);
		if (!pf->build_steps) {
			mutex_unlock(&pf->build_lock);
			kfree(cmds);
			err = -ENOMEM;
			goto err_free;
		}
	}
	err = build_steps(job, pf->build_steps, args, cmds);
	if (!err) {
		mutex_lock(&sgx->build_lock);
		err = mk_body(job);
		if (!err)
			err = mk_body_split(job);
		mutex_unlock(&sgx->build_lock);
	}
	job->steps = NULL;		/* pf's scratch, until the next submit */
	mutex_unlock(&pf->build_lock);
	kfree(cmds);
	if (err)
		goto err_free;
	err = lookup_bos(file, job, args, &sbos);
	if (err)
		goto err_free;

	if (args->out_sync) {
		out_sync = drm_syncobj_find(file, args->out_sync);
		if (!out_sync) {
			err = -ENOENT;
			goto err_free;
		}
	}
	if (args->flags & PSP2SGX_SUBMIT_FENCE_FD_OUT) {
		out_fd = get_unused_fd_flags(O_CLOEXEC);
		if (out_fd < 0) {
			err = out_fd;
			goto err_free;
		}
	}

	err = drm_sched_job_init(&job->base, &pf->entity, 1, NULL, file->client_id);
	if (err)
		goto err_free;

	if (args->in_sync) {
		err = drm_sched_job_add_syncobj_dependency(&job->base, file,
							   args->in_sync, 0);
		if (err)
			goto err_job;
	}
	if (args->flags & PSP2SGX_SUBMIT_FENCE_FD_IN) {
		struct dma_fence *in = sync_file_get_fence(args->fence_fd);

		if (!in) {
			err = -EINVAL;
			goto err_job;
		}
		err = drm_sched_job_add_dependency(&job->base, in);
		if (err)
			goto err_job;
	}

	drm_exec_init(&exec, DRM_EXEC_INTERRUPTIBLE_WAIT, job->nr_bos);
	drm_exec_until_all_locked(&exec) {
		err = drm_exec_prepare_array(&exec, job->bos, job->nr_bos, 1);
		drm_exec_retry_on_contention(&exec);
		if (err)
			goto err_exec;
	}
	for (i = 0; i < job->nr_bos; i++) {
		enum dma_resv_usage usage = (sbos[i].flags & PSP2SGX_SUBMIT_BO_WRITE) ?
			DMA_RESV_USAGE_READ : DMA_RESV_USAGE_WRITE;

		if ((sbos[i].flags & PSP2SGX_SUBMIT_BO_TA) &&
		    !dma_resv_test_signaled(job->bos[i]->resv, usage))
			job->ta_wait_3d = true;
		err = drm_sched_job_add_implicit_dependencies(&job->base, job->bos[i],
							      sbos[i].flags & PSP2SGX_SUBMIT_BO_WRITE);
		if (err)
			goto err_exec;
	}

	drm_sched_job_arm(&job->base);
	fence = dma_fence_get(&job->base.s_fence->finished);
	for (i = 0; i < job->nr_bos; i++)
		dma_resv_add_fence(job->bos[i]->resv, fence,
				   sbos[i].flags & PSP2SGX_SUBMIT_BO_WRITE ?
				   DMA_RESV_USAGE_WRITE : DMA_RESV_USAGE_READ);
	drm_sched_entity_push_job(&job->base);
	drm_exec_fini(&exec);
	kfree(sbos);

	if (out_sync) {
		drm_syncobj_replace_fence(out_sync, fence);
		drm_syncobj_put(out_sync);
	}
	if (out_fd >= 0) {
		sync_file = sync_file_create(fence);
		if (sync_file) {
			fd_install(out_fd, sync_file->file);
			args->fence_fd = out_fd;
		} else {
			put_unused_fd(out_fd);
			args->fence_fd = -1;
		}
	}
	dma_fence_put(fence);
	return 0;

err_exec:
	drm_exec_fini(&exec);
err_job:
	drm_sched_job_cleanup(&job->base);
err_free:
	if (out_fd >= 0)
		put_unused_fd(out_fd);
	if (out_sync)
		drm_syncobj_put(out_sync);
	kfree(sbos);
	psp2sgx_job_free(job);
	return err;
}
