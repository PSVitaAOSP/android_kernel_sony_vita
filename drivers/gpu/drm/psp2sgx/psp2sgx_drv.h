/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * psp2sgx: DRM driver for the PowerVR SGX543MP4+ of the PlayStation Vita.
 */
#ifndef PSP2SGX_DRV_H
#define PSP2SGX_DRV_H

#include <linux/atomic.h>
#include <linux/devfreq.h>
#include <linux/hashtable.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/pgtable.h>
#include <linux/sched.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <drm/drm_device.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_mm.h>
#include <drm/gpu_scheduler.h>

#include "psp2sgx_mk.h"
#include "psp2sgx_regs.h"

#define PSP2SGX_NUM_CORES		4

/* GPU virtual address layout of every file's address space */
#define PSP2SGX_GENERAL_BASE		0x01000000u
#define PSP2SGX_GENERAL_END		0xc0000000u
/*
 * The scene window: 256 MiB above the requestor base, which page numbers,
 * the background object's tag and the region headers count from.  Its
 * first 32 MiB hold the parameter buffer, the same in every address space
 * (psp2sgx_pb.c); the scene heap is the rest.
 */
#define PSP2SGX_SCENE_BASE		0xc0000000u
#define PSP2SGX_PB_WINDOW		0x02000000u
#define PSP2SGX_SCENE_HEAP_BASE		(PSP2SGX_SCENE_BASE + PSP2SGX_PB_WINDOW)
#define PSP2SGX_SCENE_END		0xd0000000u
#define PSP2SGX_PDS_BASE		0xd0000000u
#define PSP2SGX_PDS_END			0xe0000000u
#define PSP2SGX_CODE_WINDOW		0x00800000u	/* 2^20 instructions */
#define PSP2SGX_CODE_VERTEX_BASE	0xe0000000u	/* USSE code base 0 */
#define PSP2SGX_CODE_FRAGMENT_BASE	0xe0800000u	/* USSE code base 1 */
#define PSP2SGX_CODE_END		0xe1000000u

#define PSP2SGX_JOB_TIMEOUT_MS		5000
#define PSP2SGX_MAX_REG_OPS		1024
struct psp2sgx_vm;
struct psp2sgx_job;
struct psp2sgx_step;
struct psp2sgx_mk_op;
struct psp2sgx_mk_shape;

/*
 * CDRAM for buffer objects: the part of the GPU's 128 MiB of wide-IO memory
 * the device tree gives the GPU (memory-region), allocated in physically
 * contiguous ranges (psp2sgx_cdram.c).
 */
struct psp2sgx_cdram {
	phys_addr_t base;
	resource_size_t size;		/* 0: no region (system memory) */
	struct mutex lock;		/* mm and the counters */
	struct drm_mm mm;
	u64 used, peak;
	unsigned int objects;
	u64 full;			/* objects refused for want of room */
	/* the boot loader's framebuffer, held until the display lets it go */
	struct drm_mm_node boot_fb;
};

/*
 * The parameter buffer (psp2sgx_pb.c): its CDRAM, the page tables every
 * directory maps it through, and the page numbers of its pages.
 */
#define PSP2SGX_PB_PDES		(PSP2SGX_PB_WINDOW >> SGX_MMU_PDE_SHIFT)
struct psp2sgx_pb {
	struct drm_mm_node node;
	u32 *pt[PSP2SGX_PB_PDES];
	dma_addr_t pt_dma[PSP2SGX_PB_PDES];
	u32 *pt4m;
	dma_addr_t pt4m_dma;
	u32 pd[PSP2SGX_PB_PDES];
	u32 npde;
	u32 pages, first;		/* first page number from PSP2SGX_SCENE_BASE */
	u32 table_va, slot_va;		/* the DPM's page table, the state slot */
	u32 ta_threshold, pds_threshold, global_list;
	bool loaded;			/* the free lists in the DPM (hw_lock) */
};

/* The microkernel's region and runtime (psp2sgx_mk.c) */
struct psp2sgx_mk {
	struct page *region_pages;
	void *region;			/* write-combined, non-shareable */
	dma_addr_t region_dma;
	u32 *pt;			/* its page table, in every directory */
	dma_addr_t pt_dma;
	u32 *state;			/* the state words */
	struct psp2sgx_mk_runtime rt;
	u32 runtime_len;
};

struct psp2sgx_device {
	struct drm_device drm;
	struct device *dev;
	void __iomem *regs;
	int irq;
	struct clk *clk;		/* the core clock (BaseClk's, read-only) */
	struct psp2sgx_vm *current_vm;	/* the GPU's page directory, referenced */
	struct psp2sgx_vm *ptla_vm;	/* directory 1 (PTLA), referenced */
	u32 current_tlb_gen;		/* vm->tlb_gen at last BIF TLB invalidation */
#define PSP2SGX_VM_SLOTS		6u
	struct psp2sgx_dir_slot {
		struct psp2sgx_vm *vm;	/* referenced, or NULL */
		u32 tlb_gen;		/* vm->tlb_gen when loaded into this slot */
		u32 last_seq;		/* mk_end of last job using this slot */
	} dir_slots[PSP2SGX_VM_SLOTS];
	/* the last job the microkernel counted done (fence_lock): a stop's wait on the
	 * primitive pipeline may be that job's, whatever process owns it */
	struct {
		struct psp2sgx_vm *vm;	/* referenced */
		struct psp2sgx_vm *drop; /* old vm deferred to IRQ thread for put */
		u32 seqno;
		pid_t pid;
		char comm[TASK_COMM_LEN];
	} mk_prev;

	/* SMC service switching the GPU power domain, or -1 */
	int power_smc;
	u32 power_smc_bus;

	u32 core_id;
	u32 core_revision;
	/* the performance counters' selects, group << 8 | signal (debugfs perf) */
	u16 perf_select[8];

	/* an address space with only the microkernel, the GPU's before the first job */
	struct psp2sgx_vm *kernel_vm;
	struct psp2sgx_mk mk;
	/* the published jobs and the compiled lists (hw_lock) */
	bool mk_dead;			/* no reset brought the GPU back: every later job fails */
	u32 mk_end;			/* TA-stream / total jobs published */
	u32 mk_end3;			/* 3D-stream entries published */
	struct list_head mk_jobs;	/* published, not signalled: fence_lock */
	u32 mk_late_kicks;		/* runs kicked for a job a run found after BUSY 0 */
	u32 mk_split;			/* jobs published on dual-stream path */
	u32 mk_split_busy;		/* split jobs published while prior 3D in flight */
	u32 mk_ta_wakes;		/* TA wakeup kicks issued while BUSY == 1 */
	u32 mk_ser_vm;			/* serial fallback: VM switch */
	u32 mk_ser_tlb;			/* serial fallback: same VM, TLB gen changed */
	u32 mk_ser_xfer;		/* serial fallback: PTLA transfer */
	u32 mk_ser_other;		/* serial fallback: PB unload / no split / overlap=0 */
#define PSP2SGX_TRACE_SIZE		64u
	struct psp2sgx_trace_entry {
		u32 seqno;
		u32 mk_count;
		u32 vm_tag;
		u32 tlb_gen;
		u16 nr_bos;
		u16 nr_steps;
		u8 flags;
		u8 in_flight;
		char comm[TASK_COMM_LEN];
		ktime_t sub_kt;
		ktime_t pub_kt;
		ktime_t done_kt;
	} trace[PSP2SGX_TRACE_SIZE];
	u32 trace_head;
	DECLARE_HASHTABLE(mk_shapes, 8);
	u32 mk_nshapes, mk_generation, mk_code_used, mk_compiles, mk_flips;
	u64 *mk_scratch;		/* a list's code before it is copied in */
	struct psp2sgx_mk_op *mk_list;	/* the list run_job puts together */
	/*
	 * A submit's ops while mk_body builds them (build_lock), at their
	 * largest: steps are built per-fd under pf->build_lock, and a job keeps
	 * a copy of its ops alone, so no submit asks for high-order/vmalloc'd
	 * scratch arrays that went into direct reclaim.
	 */
	struct mutex build_lock;
	struct psp2sgx_mk_op *build_ops;
	struct psp2sgx_mk_shape *mk_slot_shape[SGX_MK_JOBS_MAX];	/* diagnostics */
	struct psp2sgx_mk_shape *mk_slot_shape3[SGX_MK_JOBS_MAX];	/* diagnostics */
	struct psp2sgx_mk_shape *last_ta_shape;
	struct psp2sgx_mk_shape *last_3d_shape;

	struct drm_gpu_scheduler sched;
	u64 fence_context;
	u64 emit_seqno;
	spinlock_t fence_lock;
	spinlock_t slc_lock;		/* one SLC flush or invalidate at a time */
	/* finished jobs' time from published to done, since the last report */
	struct {
		u32 jobs, max_us;
		u64 sum_us;
	} job_time;
	/* the GPU clock's scaling: the busy counter at the last sample, and when */
	struct psp2sgx_devfreq {
		struct devfreq *devfreq;
		struct devfreq_simple_ondemand_data ondemand;
		u32 cycles;
		ktime_t at;
	} devfreq;
	/* the master's EMU counters at the last report, and when */
	struct {
		u32 ta, td, either;
		ktime_t at;
	} busy;

	struct mutex hw_lock;		/* register programming outside IRQs */

	struct psp2sgx_cdram cdram;
	struct psp2sgx_pb pb;
	/* buffer objects in system memory, imports excluded */
	atomic64_t shmem_bytes;
	atomic_t shmem_objects;
};

static inline struct psp2sgx_device *to_psp2sgx(struct drm_device *drm)
{
	return container_of(drm, struct psp2sgx_device, drm);
}

static inline u32 sgx_read(struct psp2sgx_device *sgx, u32 reg)
{
	return readl(sgx->regs + reg);
}

static inline void sgx_write(struct psp2sgx_device *sgx, u32 reg, u32 value)
{
	writel(value, sgx->regs + reg);
}

/* A GPU address space: one page directory, page tables on demand */
struct psp2sgx_vm {
	struct kref ref;
	struct psp2sgx_device *sgx;
	struct mutex lock;
	struct drm_mm mm;
	struct list_head free_va_list;	/* quarantined unmapped VA nodes awaiting TLB inval */
	u32 free_va_count;
	u32 *pd;
	dma_addr_t pd_dma;
	u32 *pt[SGX_MMU_ENTRIES];
	dma_addr_t pt_dma[SGX_MMU_ENTRIES];
	u32 *pt4m;			/* 16-byte 1-entry tables for 4 MiB PDEs */
	dma_addr_t pt4m_dma;
	DECLARE_BITMAP(pt4m_map, 256);
	atomic_t tlb_gen;		/* bumped on map/unmap to skip redundant BIF TLB inval */
	bool lost;			/* a job of it stopped the GPU: the rest are cancelled (hw_lock) */
};

struct psp2sgx_file {
	struct psp2sgx_vm *vm;
	struct drm_sched_entity entity;
	struct mutex build_lock;
	struct psp2sgx_step *build_steps;
};

/* psp2sgx_hw.c */
int psp2sgx_hw_power_on(struct psp2sgx_device *sgx);
void psp2sgx_hw_power_off(struct psp2sgx_device *sgx);
void psp2sgx_hw_restart(struct psp2sgx_device *sgx);
int psp2sgx_hw_init(struct psp2sgx_device *sgx);
int psp2sgx_devfreq_init(struct psp2sgx_device *sgx);
int psp2sgx_devfreq_start(struct psp2sgx_device *sgx);
void psp2sgx_devfreq_resume(struct psp2sgx_device *sgx);
int psp2sgx_hw_slc_flush(struct psp2sgx_device *sgx);
int psp2sgx_hw_slc_writeback(struct psp2sgx_device *sgx);
void psp2sgx_hw_set_vm(struct psp2sgx_device *sgx, struct psp2sgx_vm *vm);
void psp2sgx_dir_slots_reset(struct psp2sgx_device *sgx);

void psp2sgx_diag_dump(struct psp2sgx_device *sgx, const char *why, struct psp2sgx_vm *vm,
		       struct psp2sgx_vm *prev);

/* psp2sgx_cdram.c: CDRAM for the kernel's own use */
int psp2sgx_cdram_reserve(struct psp2sgx_device *sgx, size_t size, size_t align,
			  struct drm_mm_node *node);
void psp2sgx_cdram_unreserve(struct psp2sgx_device *sgx, struct drm_mm_node *node);

/* psp2sgx_pb.c */
int psp2sgx_pb_init(struct psp2sgx_device *sgx);
bool psp2sgx_pb_pde(u32 va);

/* psp2sgx_coredump.c: what a core dump adds about the jobs, all optional */
struct psp2sgx_dump_extra {
	struct psp2sgx_vm *vm;			/* the stopped job's address space */
	const struct psp2sgx_mk_op *ops;	/* the stopped job's list */
	u32 nops, entry;
	const unsigned long *var;
	/* the list of the job counted done before it (its slot's shape), whose primitives a
	 * stop at the next TA's PIM clear waits on */
	const struct psp2sgx_mk_op *prev_ops;
	u32 prev_nops, prev_entry;
	const unsigned long *prev_var;
	const u32 *jobs;			/* {seqno, done count} pairs */
	u32 njobs;
};
void psp2sgx_coredump(struct psp2sgx_device *sgx, const char *why,
		      const struct psp2sgx_dump_extra *x);

/* psp2sgx_mk.c */
int psp2sgx_mk_init(struct psp2sgx_device *sgx);
void psp2sgx_mk_fini(struct psp2sgx_device *sgx);
void psp2sgx_mk_reset_state(struct psp2sgx_device *sgx);
void psp2sgx_mk_kick(struct psp2sgx_device *sgx);
void psp2sgx_mk_put_code(struct psp2sgx_device *sgx, u32 index, const u64 *code, u32 n);
int psp2sgx_mk_selftest(struct psp2sgx_device *sgx);

/* psp2sgx_mmu.c */
struct psp2sgx_vm *psp2sgx_vm_create(struct psp2sgx_device *sgx);
void psp2sgx_vm_put(struct psp2sgx_vm *vm);
static inline struct psp2sgx_vm *psp2sgx_vm_get(struct psp2sgx_vm *vm)
{
	kref_get(&vm->ref);
	return vm;
}
int psp2sgx_vm_map_sgt(struct psp2sgx_vm *vm, u32 va, struct sg_table *sgt,
		       size_t size, u32 flags);
int psp2sgx_vm_map_contig(struct psp2sgx_vm *vm, u32 va, phys_addr_t pa,
			  size_t size, u32 flags);
void psp2sgx_vm_unmap_no_inval(struct psp2sgx_vm *vm, u32 va, size_t size);
void psp2sgx_vm_unmap(struct psp2sgx_vm *vm, u32 va, size_t size);
void psp2sgx_vm_flush_quarantine(struct psp2sgx_vm *vm);
/* The PTE at va, 0 when there is no page table (diagnostics) */
u32 psp2sgx_vm_pte_read(struct psp2sgx_vm *vm, u32 va);
bool psp2sgx_vm_node_at(struct psp2sgx_vm *vm, u32 va, u32 *start, u32 *size);

/* psp2sgx_job.c */
int psp2sgx_pb_link(struct psp2sgx_device *sgx);
int psp2sgx_sched_init(struct psp2sgx_device *sgx);
void psp2sgx_sched_fini(struct psp2sgx_device *sgx);
void psp2sgx_vm_evict(struct psp2sgx_device *sgx, struct psp2sgx_vm *vm);
bool psp2sgx_job_irq_hard(struct psp2sgx_device *sgx);
void psp2sgx_job_irq(struct psp2sgx_device *sgx);
int psp2sgx_ioctl_submit(struct drm_device *drm, void *data,
			 struct drm_file *file);

#endif
