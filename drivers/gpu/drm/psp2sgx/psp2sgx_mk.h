/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * psp2sgx: the microkernel, event-driven USSE code on core 0 (psp2sgx_mk.c).
 *
 * Core 0's event program starts a run for every event it is given (a KICK2
 * from the CPU, later the TA's and the 3D's ends).  One run at a time (lock
 * 7).  A run takes the next job from a ring the CPU fills, or goes on where
 * the last one stopped (RESUME); a wait that is not met stores its own
 * index in RESUME and ends the run, so a run never waits.  Out of jobs, it
 * clears BUSY, reads END again, and ends if it has not moved.
 *
 * The state block, the jobs and their data slots are uncached for the CPU
 * and CACHECONSISTENT for the GPU: neither side flushes for the other.
 */
#ifndef PSP2SGX_MK_H
#define PSP2SGX_MK_H

#include <linux/types.h>

/* The region every address space maps: one page directory entry */
#define SGX_MK_VA		0x00400000u
#define SGX_MK_SIZE		0x00100000u

#define SGX_MK_JOBS_MAX		64u	/* a ring's jobs, a power of two */
#define SGX_MK_DATA_WORDS	128u	/* a job's data slot: its variable values */
/* A supervised call's {register index, value} pairs, from state word 64 */
#define SGX_MK_SV_WORD		64u
#define SGX_MK_SV_PAIRS		16u

/* Offsets in the region */
#define SGX_MK_EVENT_PDS	0x00000u	/* core 0's event program */
#define SGX_MK_KICKER		0x00100u	/* EVENT_KICKER's word */
#define SGX_MK_STATE		0x01000u	/* CACHECONSISTENT from here */
#define SGX_MK_JOBS		(SGX_MK_STATE + 0x200u)
#define SGX_MK_JOBS3		(SGX_MK_STATE + 0x600u)
#define SGX_MK_SLOTS		(SGX_MK_STATE + 0x1000u)
#define SGX_MK_SLOTS3		(SGX_MK_SLOTS + SGX_MK_JOBS_MAX * SGX_MK_DATA_WORDS * 4u)
#define SGX_MK_STATE_END	(SGX_MK_SLOTS3 + SGX_MK_JOBS_MAX * SGX_MK_DATA_WORDS * 4u)
#define SGX_MK_CODE		0x40000u	/* READONLY from here */
#define SGX_MK_CODE_MAX		((SGX_MK_SIZE - SGX_MK_CODE) / 8u)

/* Code base 14 for the event program's DOUTU, 15 for the supervisor vector */
#define SGX_MK_CODE_BASE	14
#define SGX_MK_SV_CODE_BASE	15
/* r0..r31 in the event program's DOUTU: a KICK2 task's r36 and up hold nothing */
#define SGX_MK_TEMP_UNITS	8u
#define SGX_MK_EVENT_PDS_UNITS	3u
#define SGX_MK_EVENT_PDS_WORDS	19u

/* State words: who writes each */
enum {
	SGX_MK_END,		/* CPU: one past the last TA-stream job (free-running) */
	SGX_MK_POS,		/* GPU: the TA stream's next job */
	SGX_MK_BUSY,		/* CPU sets it before its kick; GPU clears it, out of jobs */
	SGX_MK_DONE,		/* GPU: jobs finished */
	SGX_MK_VALUE,		/* GPU: the last READ */
	SGX_MK_WAKE_ARMED,	/* CPU sets, GPU clears as it raises SW_EVENT */
	SGX_MK_WAKE_DONE,	/* CPU: SW_EVENT once DONE reaches this */
	SGX_MK_WAKES,		/* GPU: SW_EVENTs raised */
	SGX_MK_RESUME,		/* GPU: the TA stream's index to go on at, 0 for none */
	SGX_MK_DATA,		/* GPU: the running job's data slot */
	SGX_MK_SV_COUNT,	/* GPU: the pairs the next supervised call writes */
	SGX_MK_SV_LINK,		/* GPU: the supervised call's link and p0..p3 */
	SGX_MK_END3,		/* the 3D stream's END, POS and RESUME */
	SGX_MK_POS3,
	SGX_MK_RESUME3,
	SGX_MK_DATA_TA,		/* GPU: each stream's running job's data slot */
	SGX_MK_DATA3,
	SGX_MK_PROGRESS,	/* GPU: whether the round got anywhere */
	SGX_MK_RUNS,		/* GPU: runs started */
	SGX_MK_EVENT,		/* GPU: the last run's IR0, the events that started it */
	SGX_MK_FAULT,		/* GPU: 0, or 1 + the op of job POS - 1 whose poll ran out */
	SGX_MK_AT,		/* GPU: the op a list reached (segments, calls, polls, done) */
	SGX_MK_STALLED,		/* GPU: the register index of the stalled TA's core bank */
	SGX_MK_PARTIALS,	/* GPU: partial renders run */
	SGX_MK_LATE,		/* GPU: runs ended for a job found after BUSY 0 */
	SGX_MK_TA_DONE,		/* GPU: TA stream completions (and serial jobs) */
	SGX_MK_3D_DONE,		/* GPU: 3D stream completions (and serial jobs) */
	SGX_MK_RELOAD,		/* GPU: nonzero if current scene ran a partial render */
	SGX_MK_TA_SCENES,	/* GPU: split TAs binned and stored */
	SGX_MK_D3_KICKS,	/* GPU: split 3Ds started */
	SGX_MK_BIF_BANK0,	/* GPU: shadow of BIF_BANK0 for atomic TA/3D slot updates */
	SGX_MK_STATE_WORDS,
};

#define SGX_MK_STREAM_TA	0
#define SGX_MK_STREAM_3D	1

/* The runtime's entry points, code base window indices */
struct psp2sgx_mk_runtime {
	u32 start;		/* the event program's DOUTU */
	u32 next;		/* a list's end: the round again */
	u32 exit;		/* a run's end, its stores fenced */
	u32 wake;		/* the wake check, a call */
	u32 supervisor;		/* core 0's USE_SPRV vector */
	u32 supervised;		/* a call: SV_COUNT pairs through the vector */
	u32 blocked[2];		/* a wait not met: the TA stream's, the 3D stream's */
};

/*
 * A compiled list's operations.  Offsets to other ops are signed, in ops, in reg (and mask)
 * so that they are part of a shape; a branch target begins a segment.
 */
enum {
	SGX_MK_OP_WRITE,	/* reg = value (mask SGX_MK_VAR: from the data slot always) */
	SGX_MK_OP_SV_WRITE,	/* reg = value, through the supervisor vector */
	SGX_MK_OP_POLL,		/* until (reg & mask) == value, inside the run */
	SGX_MK_OP_WAIT_EVENT,	/* until MASTER_EVENT_STATUS & mask, by event; then cleared */
	SGX_MK_OP_DONE,		/* DONE counted, the wake check */
	/*
	 * until MASTER_EVENT_STATUS & (mask | value), by event, both then cleared: if any mask bit
	 * (TA_FINISHED) is set the list jumps reg ops on, otherwise (value / DPM OOM) it goes on
	 * at the next op
	 */
	SGX_MK_OP_WAIT_TA,
	/* if MASTER_EVENT_STATUS & mask, clear mask|value and jump reg ops on (non-blocking) */
	SGX_MK_OP_SKIP_EVENT,
	SGX_MK_OP_JUMP,		/* on at the op reg ops on (a WAIT_TA before it) */
	SGX_MK_OP_VALUE,	/* nothing: its value sits in the data slot */
	SGX_MK_OP_SLOT_COPY,	/* the data slot word of op reg ops on = that of op mask ops on */
	SGX_MK_OP_SAVE_STALLED,	/* STALLED = the core bank DPM_ABORT_STATUS_MTILE names */
	SGX_MK_OP_WRITE_STALLED, /* that bank's reg = value */
	SGX_MK_OP_POLL_STALLED,	/* until (that bank's reg & mask) == value, inside the run */
	SGX_MK_OP_COPY,		/* reg = the register mask */
	SGX_MK_OP_COUNT,	/* state word reg += 1 */
	SGX_MK_OP_COPY_STALLED,	/* reg = the stalled core bank's register mask */
	SGX_MK_OP_SETTLE,	/* until the TA signature reads the same value spins apart */
	SGX_MK_OP_DELAY,	/* value spins */
	SGX_MK_OP_WAIT_STATE,	/* until (s32)(state[reg] - slot) >= 0, yielding if not met */
	SGX_MK_OP_WRITE_RELOAD,	/* reg = state[RELOAD] ? slot[n-1] : slot[n] (after OP_VALUE) */
	SGX_MK_OP_STORE_STATE,	/* state[reg] = value (value < 0x80) */
	SGX_MK_OP_WAIT_PAGES,	/* until TA_SCENES==D3_KICKS or (PAGE_STATUS>>16) <= value */
	SGX_MK_OP_SKIP_PAGES,	/* if (PAGE_STATUS & 0xffff) >= value, jump reg ops on */
	SGX_MK_OP_BIF_SLOT,	/* atomic BIF_BANK0 = (BIF_BANK0 & ~mask) | slot_val on all banks */
	SGX_MK_OP_LAST = SGX_MK_OP_BIF_SLOT,
};

#define SGX_MK_VAR		1u	/* a WRITE's mask: its value comes from the data slot */

struct psp2sgx_mk_op {
	u8 op;
	u32 reg, mask, value;
};

/* Whether op n's value comes from the job's data slot */
static inline bool psp2sgx_mk_is_var(const struct psp2sgx_mk_op *op,
				     const unsigned long *variable, u32 n)
{
	if (op->op == SGX_MK_OP_VALUE || op->op == SGX_MK_OP_WAIT_STATE ||
	    op->op == SGX_MK_OP_WRITE_RELOAD || op->op == SGX_MK_OP_BIF_SLOT)
		return true;
	return (op->op == SGX_MK_OP_WRITE || op->op == SGX_MK_OP_SV_WRITE) &&
	       ((op->mask & SGX_MK_VAR) || (variable && test_bit(n, variable)));
}

/* Assembles the runtime at window index base; its length, or < 0 */
int psp2sgx_mk_runtime(u64 *code, u32 cap, u32 base,
		       struct psp2sgx_mk_runtime *rt);
/* Core 0's event program: DOUTA of IR0 and IR1, DOUTU to the runtime's start */
void psp2sgx_mk_event_program(u32 *words, u32 start);
/*
 * Compiles a list for a stream at window index base, ending in a jump to
 * rt->next; the variable ops' values come from the job's data slot in
 * order (psp2sgx_mk_values).  Its length, or < 0: -ENOSPC when it does not
 * fit in cap, -E2BIG for more than SGX_MK_DATA_WORDS values, -EINVAL for an
 * op it cannot take.
 */
int psp2sgx_mk_compile(u64 *code, u32 cap, u32 base,
		       const struct psp2sgx_mk_runtime *rt,
		       const struct psp2sgx_mk_op *ops, u32 nops,
		       const unsigned long *variable, u32 stream);
/* A list's data slot: its variable values in order; how many */
u32 psp2sgx_mk_values(u32 *slot, const struct psp2sgx_mk_op *ops, u32 nops,
		      const unsigned long *variable);

#endif
