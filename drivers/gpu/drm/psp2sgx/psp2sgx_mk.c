// SPDX-License-Identifier: GPL-2.0-only
/*
 * psp2sgx: the microkernel (psp2sgx_mk.h): its runtime, assembled at probe,
 * its region and its event program.
 *
 * Registers: r0 the state block, r1 RESUME or POS, r2..r4 and r9..r15
 * scratch (the wake check uses r10..r15), r18 0xffffffff, r19 0x80000000,
 * r20 IR0 in the prologue and the job's data slot after it.  Tests are AND
 * or XOR against zero and a subtraction is ~b + 1 + a: the forms the
 * hardware ran.  A supervised call keeps no temporary for certain: its
 * return point sets r0, r18, r19 and r20 again.
 */
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/ktime.h>
#include <linux/bitops.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>

#include "psp2sgx_drv.h"
#include "psp2sgx_mk.h"
#include "psp2sgx_usse.h"

#define R(n)		USSE_R(n)
#define IMM(n)		USSE_IMM(n)
#define AL		SGX_USSE_ALWAYS
#define DATA_REG	20
#define STATE_VA	(SGX_MK_VA + SGX_MK_STATE)

/* dst = x - y */
static void sub(struct sgx_usse_asm *a, struct sgx_usse_reg dst,
		struct sgx_usse_reg x, struct sgx_usse_reg y)
{
	sgx_usse_bitop(a, AL, SGX_USSE_XOR, dst, y, R(18), 0);
	sgx_usse_imad2(a, AL, dst, dst, IMM(1), IMM(1));
	sgx_usse_imad2(a, AL, dst, dst, IMM(1), x);
}

/* p0 = r < 0, through scratch */
static void negative(struct sgx_usse_asm *a, struct sgx_usse_reg r,
		     struct sgx_usse_reg scratch)
{
	sgx_usse_bitop(a, AL, SGX_USSE_AND, scratch, r, R(19), 0);
	sgx_usse_test(a, AL, 0, SGX_USSE_TST_AND, SGX_USSE_NONZERO, scratch, scratch);
}

/* state[word] += 1, through r9 */
static void count(struct sgx_usse_asm *a, unsigned int word)
{
	sgx_usse_ld(a, AL, R(9), R(0), IMM(word), 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_imad2(a, AL, R(9), R(9), IMM(1), IMM(1));
	sgx_usse_st(a, AL, R(0), IMM(word), R(9));
}

/*
 * The wake check, a subroutine: with WAKE_ARMED set and DONE at WAKE_DONE
 * or past it, WAKE_ARMED cleared, WAKES counted, the stores fenced and
 * SW_EVENT raised.  r10..r15.
 */
static void emit_wake(struct sgx_usse_asm *a)
{
	int no_wake = sgx_usse_label(a);

	sgx_usse_ld(a, AL, R(10), R(0), IMM(SGX_MK_WAKE_ARMED), 0);
	sgx_usse_ld(a, AL, R(11), R(0), IMM(SGX_MK_DONE), 0);
	sgx_usse_ld(a, AL, R(12), R(0), IMM(SGX_MK_WAKE_DONE), 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_test(a, AL, 0, SGX_USSE_TST_AND, SGX_USSE_ZERO, R(10), R(10));
	sgx_usse_ba(a, SGX_USSE_P0, no_wake);
	sub(a, R(15), R(11), R(12));
	negative(a, R(15), R(10));
	sgx_usse_ba(a, SGX_USSE_P0, no_wake);
	sgx_usse_st(a, AL, R(0), IMM(SGX_MK_WAKE_ARMED), IMM(0));
	count(a, SGX_MK_WAKES);
	sgx_usse_idf(a, 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_limm(a, AL, R(10), SGX_EVENT_SW);
	sgx_usse_str(a, AL, SGX_EVENT_STATUS, R(10));
	sgx_usse_bind(a, no_wake);
	sgx_usse_ret(a, AL);
}

/*
 * A stream's next job: POS past it, its data slot in r20, DATA_x and DATA,
 * then into its code; or with RESUME set, back where the stream stopped.
 * Out of jobs, on to `empty`.
 */
static void emit_take(struct sgx_usse_asm *a, unsigned int resume,
		      unsigned int pos, unsigned int end, unsigned int data,
		      u32 jobs_va, u32 data_va, int empty)
{
	int resumed = sgx_usse_label(a);

	sgx_usse_ld(a, AL, R(1), R(0), IMM(resume), 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_test(a, AL, 0, SGX_USSE_TST_AND, SGX_USSE_NONZERO, R(1), R(1));
	sgx_usse_ba(a, SGX_USSE_P0, resumed);
	sgx_usse_ld(a, AL, R(1), R(0), IMM(pos), 0);
	sgx_usse_ld(a, AL, R(2), R(0), IMM(end), 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_test(a, AL, 0, SGX_USSE_TST_XOR, SGX_USSE_ZERO, R(1), R(2));
	sgx_usse_ba(a, SGX_USSE_P0, empty);
	sgx_usse_bitop(a, AL, SGX_USSE_AND, R(9), R(1), IMM(SGX_MK_JOBS_MAX - 1), 0);
	sgx_usse_limm(a, AL, R(10), jobs_va);
	sgx_usse_imad2(a, AL, R(3), R(9), IMM(4), R(10));
	sgx_usse_ld(a, AL, R(4), R(3), IMM(0), 0);
	sgx_usse_limm(a, AL, R(11), data_va);
	sgx_usse_limm(a, AL, R(12), SGX_MK_DATA_WORDS * 4);
	sgx_usse_imad2(a, AL, R(DATA_REG), R(9), R(12), R(11));
	sgx_usse_imad2(a, AL, R(1), R(1), IMM(1), IMM(1));
	sgx_usse_st(a, AL, R(0), IMM(pos), R(1));
	sgx_usse_st(a, AL, R(0), IMM(data), R(DATA_REG));
	sgx_usse_st(a, AL, R(0), IMM(SGX_MK_DATA), R(DATA_REG));
	sgx_usse_st(a, AL, R(0), IMM(SGX_MK_PROGRESS), IMM(1));
	sgx_usse_wdf(a, 0);
	sgx_usse_setl(a, R(4));
	sgx_usse_ret(a, AL);
	sgx_usse_bind(a, resumed);
	sgx_usse_ld(a, AL, R(DATA_REG), R(0), IMM(data), 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_st(a, AL, R(0), IMM(SGX_MK_DATA), R(DATA_REG));
	sgx_usse_setl(a, R(1));
	sgx_usse_ret(a, AL);
}

int psp2sgx_mk_runtime(u64 *code, u32 cap, u32 base,
		       struct psp2sgx_mk_runtime *rt)
{
	struct sgx_usse_asm *a;
	int next, round, exit, quiet, wake, ta_part, round_end, blocked3;
	int blocked_ta, supervisor, supervised, back, pair, len;

	a = kmalloc(sizeof(*a), GFP_KERNEL);
	if (!a)
		return -ENOMEM;
	sgx_usse_init(a, code, cap, base);
	next = sgx_usse_label(a);
	round = sgx_usse_label(a);
	exit = sgx_usse_label(a);
	quiet = sgx_usse_label(a);
	wake = sgx_usse_label(a);
	ta_part = sgx_usse_label(a);
	round_end = sgx_usse_label(a);
	blocked3 = sgx_usse_label(a);
	blocked_ta = sgx_usse_label(a);
	supervisor = sgx_usse_label(a);
	supervised = sgx_usse_label(a);
	back = sgx_usse_label(a);
	pair = sgx_usse_label(a);

	/* The prologue: pa0 before any load and its WDF; a store before any fence. */
	sgx_usse_smlsi(a);
	sgx_usse_mov(a, AL, R(DATA_REG), USSE_PA(0));
	sgx_usse_lock(a, 7);
	sgx_usse_limm(a, AL, R(0), STATE_VA);
	sgx_usse_limm(a, AL, R(18), 0xffffffffu);
	sgx_usse_limm(a, AL, R(19), 0x80000000u);
	sgx_usse_st(a, AL, R(0), IMM(SGX_MK_EVENT), R(DATA_REG));
	count(a, SGX_MK_RUNS);

	/*
	 * A round: the 3D stream, then the TA stream, each going on where it
	 * stopped or taking its next job.  A list's end starts the round again
	 * (next), so a ready 3D goes before the next TA; a wait not met goes on
	 * to the other stream (blocked3) or ends the round (blocked_ta).
	 * Rounds go on while one gets anywhere (PROGRESS).
	 */
	sgx_usse_bind(a, round);
	sgx_usse_st(a, AL, R(0), IMM(SGX_MK_PROGRESS), IMM(0));
	/* after a fault no job runs: the CPU reports where it stopped */
	sgx_usse_ld(a, AL, R(9), R(0), IMM(SGX_MK_FAULT), 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_test(a, AL, 0, SGX_USSE_TST_AND, SGX_USSE_NONZERO, R(9), R(9));
	sgx_usse_ba(a, SGX_USSE_P0, quiet);
	emit_take(a, SGX_MK_RESUME3, SGX_MK_POS3, SGX_MK_END3, SGX_MK_DATA3,
		  SGX_MK_VA + SGX_MK_JOBS3, SGX_MK_VA + SGX_MK_SLOTS3, ta_part);
	sgx_usse_bind(a, blocked3);
	sgx_usse_bind(a, ta_part);
	emit_take(a, SGX_MK_RESUME, SGX_MK_POS, SGX_MK_END, SGX_MK_DATA_TA,
		  SGX_MK_VA + SGX_MK_JOBS, SGX_MK_VA + SGX_MK_SLOTS, round_end);

	sgx_usse_bind(a, next);
	sgx_usse_ba(a, AL, round);

	/*
	 * The round's end: another round if it got anywhere; otherwise a stream
	 * stopped at a wait ends the run (an event or the other stream moves it).
	 */
	sgx_usse_bind(a, blocked_ta);
	sgx_usse_bind(a, round_end);
	sgx_usse_ld(a, AL, R(9), R(0), IMM(SGX_MK_PROGRESS), 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_test(a, AL, 0, SGX_USSE_TST_AND, SGX_USSE_NONZERO, R(9), R(9));
	sgx_usse_ba(a, SGX_USSE_P0, round);
	sgx_usse_ld(a, AL, R(1), R(0), IMM(SGX_MK_RESUME), 0);
	sgx_usse_ld(a, AL, R(2), R(0), IMM(SGX_MK_RESUME3), 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_bitop(a, AL, SGX_USSE_OR, R(9), R(1), R(2), 0);
	sgx_usse_test(a, AL, 0, SGX_USSE_TST_AND, SGX_USSE_NONZERO, R(9), R(9));
	sgx_usse_ba(a, SGX_USSE_P0, exit);

	/*
	 * Out of jobs: both streams are completely idle (no RESUME, no pending
	 * work), so return USSE clock gating to automatic before clearing BUSY.
	 * BUSY cleared and fenced, then both ENDs read again (the
	 * CPU writes END, then reads BUSY: one of the two sees the other's write).
	 * A job found then is the CPU's to kick, not this run's: the CPU may have
	 * read BUSY 0 and kicked, and that kick's start stays pending until the
	 * run ends, core 0's PDS clock busy with it, so the next job's poll for
	 * idle cores would never end (DevKit vk12, vk41).  SW_EVENT has the CPU
	 * kick for it under its lock (mk_irq) unless it did already.
	 */
	sgx_usse_limm(a, AL, R(9), SGX_CLKGATECTL2_AUTO);
	sgx_usse_str(a, AL, SGX_CLKGATECTL2, R(9));
	sgx_usse_st(a, AL, R(0), IMM(SGX_MK_BUSY), IMM(0));
	sgx_usse_idf(a, 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_ld(a, AL, R(1), R(0), IMM(SGX_MK_POS), 0);
	sgx_usse_ld(a, AL, R(2), R(0), IMM(SGX_MK_END), 0);
	sgx_usse_ld(a, AL, R(3), R(0), IMM(SGX_MK_POS3), 0);
	sgx_usse_ld(a, AL, R(4), R(0), IMM(SGX_MK_END3), 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_bitop(a, AL, SGX_USSE_XOR, R(9), R(1), R(2), 0);
	sgx_usse_bitop(a, AL, SGX_USSE_XOR, R(10), R(3), R(4), 0);
	sgx_usse_bitop(a, AL, SGX_USSE_OR, R(9), R(9), R(10), 0);
	sgx_usse_test(a, AL, 0, SGX_USSE_TST_AND, SGX_USSE_ZERO, R(9), R(9));
	sgx_usse_ba(a, SGX_USSE_P0, quiet);
	count(a, SGX_MK_LATE);
	sgx_usse_limm(a, AL, R(10), SGX_EVENT_SW);
	sgx_usse_str(a, AL, SGX_EVENT_STATUS, R(10));
	sgx_usse_ba(a, AL, quiet);

	/* A run's end: everything stored before the lock goes. */
	sgx_usse_bind(a, exit);
	sgx_usse_idf(a, 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_bind(a, quiet);
	sgx_usse_release(a, 7);
	sgx_usse_phas_end(a);
	sgx_usse_nop_end(a);

	sgx_usse_bind(a, wake);
	emit_wake(a);

	/*
	 * Supervised writes: the link and p0..p3 into SV_LINK, sprvv.end, and
	 * the vector's next phase is the instruction after it; p0..p3 and the
	 * link back, then return.  The caller has stored SV_COUNT pairs from
	 * SGX_MK_SV_WORD and fenced them: the vector does not see an event
	 * task's secondary attributes.
	 */
	sgx_usse_bind(a, supervised);
	sgx_usse_savl(a, R(29));
	sgx_usse_bitop(a, AL, SGX_USSE_SHL, R(29), R(29), IMM(4), 0);
	sgx_usse_bitop(a, SGX_USSE_P0, SGX_USSE_OR, R(29), R(29), IMM(1), 0);
	sgx_usse_bitop(a, SGX_USSE_P1, SGX_USSE_OR, R(29), R(29), IMM(2), 0);
	sgx_usse_bitop(a, SGX_USSE_P2, SGX_USSE_OR, R(29), R(29), IMM(4), 0);
	sgx_usse_bitop(a, SGX_USSE_P3, SGX_USSE_OR, R(29), R(29), IMM(8), 0);
	sgx_usse_limm(a, AL, R(27), STATE_VA);
	sgx_usse_st(a, AL, R(27), IMM(SGX_MK_SV_LINK), R(29));
	sgx_usse_idf(a, 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_sprvv(a);
	sgx_usse_bind(a, back);
	sgx_usse_smlsi(a);
	sgx_usse_limm(a, AL, R(27), STATE_VA);
	sgx_usse_ld(a, AL, R(29), R(27), IMM(SGX_MK_SV_LINK), 0);
	sgx_usse_ld(a, AL, R(DATA_REG), R(27), IMM(SGX_MK_DATA), 0);
	sgx_usse_limm(a, AL, R(0), STATE_VA);
	sgx_usse_limm(a, AL, R(18), 0xffffffffu);
	sgx_usse_limm(a, AL, R(19), 0x80000000u);
	sgx_usse_wdf(a, 0);
	sgx_usse_test(a, AL, 0, SGX_USSE_TST_AND, SGX_USSE_NONZERO, R(29), IMM(1));
	sgx_usse_test(a, AL, 1, SGX_USSE_TST_AND, SGX_USSE_NONZERO, R(29), IMM(2));
	sgx_usse_test(a, AL, 2, SGX_USSE_TST_AND, SGX_USSE_NONZERO, R(29), IMM(4));
	sgx_usse_test(a, AL, 3, SGX_USSE_TST_AND, SGX_USSE_NONZERO, R(29), IMM(8));
	sgx_usse_bitop(a, AL, SGX_USSE_SHR, R(29), R(29), IMM(4), 0);
	sgx_usse_setl(a, R(29));
	sgx_usse_ret(a, AL);

	/*
	 * The supervisor vector (core 0's USE_SPRV): each pair's register
	 * written in order, then the next phase at the return point.
	 */
	sgx_usse_bind(a, supervisor);
	sgx_usse_limm(a, AL, R(27), STATE_VA);
	sgx_usse_ld(a, AL, R(26), R(27), IMM(SGX_MK_SV_COUNT), 0);
	sgx_usse_limm(a, AL, R(28), STATE_VA + SGX_MK_SV_WORD * 4);
	sgx_usse_wdf(a, 0);
	sgx_usse_bind(a, pair);
	sgx_usse_ld(a, AL, R(30), R(28), IMM(0), 0);
	sgx_usse_ld(a, AL, R(31), R(28), IMM(1), 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_str_indirect(a, R(30), R(31));
	sgx_usse_imad2(a, AL, R(28), R(28), IMM(1), IMM(8));
	sgx_usse_dec_test(a, AL, 0, SGX_USSE_NONZERO, R(26), R(26), 1);
	sgx_usse_ba(a, SGX_USSE_P0, pair);
	sgx_usse_phas_return(a, sgx_usse_label_index(a, back));

	len = sgx_usse_finish(a) < 0 ? a->err : a->len;
	rt->start = base;
	rt->next = sgx_usse_label_index(a, next);
	rt->exit = sgx_usse_label_index(a, exit);
	rt->wake = sgx_usse_label_index(a, wake);
	rt->supervisor = sgx_usse_label_index(a, supervisor);
	rt->supervised = sgx_usse_label_index(a, supervised);
	rt->blocked[SGX_MK_STREAM_TA] = sgx_usse_label_index(a, blocked_ta);
	rt->blocked[SGX_MK_STREAM_3D] = sgx_usse_label_index(a, blocked3);
	kfree(a);
	return len;
}

/* ------------------------------------------------------------- compiled lists */

/*
 * The temporaries a segment's values go in: its large constants used more
 * than once from the front, its variable values from the back.  All inside
 * r0..r31.  A poll group's reads go in r26..r31.
 */
static const u8 pool_regs[] = { 2, 3, 4, 5, 8, 16, 17, 21, 22, 23, 24, 25 };
#define POOL		ARRAY_SIZE(pool_regs)
#define POLL_GROUP	6u
#define POLL_READS	26u
#define VAR_BATCH	8u	/* variable values loaded together, one WDF */
/* A poll's reads before it gives up: about as many microseconds */
#define POLL_SPINS	200000u
#define SEEN_MAX	256u

struct value_cache {
	u32 value[POOL];
	u32 n;
};

#define FORWARD_MAX	8u

struct mk_compiler {
	struct sgx_usse_asm a;
	u32 seen[SEEN_MAX], uses[SEEN_MAX];
	u32 *slot;		/* each variable op's data slot word */
	u32 *code;		/* where a segment (or a WAIT_TA's check) begins */
	struct { u32 at, target; } forward[FORWARD_MAX];	/* branches to ops ahead */
	u32 nforward;
};

static void patch(struct sgx_usse_asm *a, u32 at, u32 target)
{
	if (!a->err && at < a->len)
		a->code[at] = (a->code[at] & ~0xfffffull) | (target & 0xfffff);
}

/* The segment's constants of 0x80 and up used more than once, the most used first */
static void cache_build(struct mk_compiler *c, struct value_cache *vc, u32 cap,
			const struct psp2sgx_mk_op *ops, const unsigned long *variable,
			u32 from, u32 to)
{
	u32 nseen = 0, k, v, i;

	vc->n = 0;
	for (k = from; k < to; k++) {
		u32 vals[2], nv = 0;

		if ((ops[k].op == SGX_MK_OP_WRITE || ops[k].op == SGX_MK_OP_SV_WRITE) &&
		    ops[k].value >= 0x80 && !psp2sgx_mk_is_var(&ops[k], variable, k)) {
			vals[nv++] = ops[k].value;
		} else if (ops[k].op == SGX_MK_OP_POLL) {
			if (ops[k].mask > 0xffff)
				vals[nv++] = ops[k].mask;
			if (ops[k].value >= 0x80)
				vals[nv++] = ops[k].value;
		}
		for (v = 0; v < nv; v++) {
			for (i = 0; i < nseen && c->seen[i] != vals[v]; i++)
				;
			if (i == nseen && nseen < SEEN_MAX) {
				c->seen[nseen] = vals[v];
				c->uses[nseen++] = 0;
			}
			if (i < SEEN_MAX)
				c->uses[i]++;
		}
	}
	while (vc->n < cap) {
		u32 best = nseen;

		for (i = 0; i < nseen; i++)
			if (c->uses[i] > 1 && (best == nseen || c->uses[i] > c->uses[best]))
				best = i;
		if (best == nseen)
			break;
		vc->value[vc->n++] = c->seen[best];
		c->uses[best] = 0;
	}
}

static void load_pool(struct sgx_usse_asm *a, const struct value_cache *vc)
{
	u32 i;

	for (i = 0; i < vc->n; i++)
		sgx_usse_limm(a, AL, R(pool_regs[i]), vc->value[i]);
}

/* value as an operand: a 7-bit immediate, the pool's temporary, or loaded into r */
static struct sgx_usse_reg cached(struct sgx_usse_asm *a, const struct value_cache *vc,
				  unsigned int r, u32 value)
{
	u32 i;

	if (value < 0x80)
		return IMM(value);
	for (i = 0; i < vc->n; i++)
		if (vc->value[i] == value)
			return R(pool_regs[i]);
	sgx_usse_limm(a, AL, R(r), value);
	return R(r);
}

static struct sgx_usse_reg mask_operand(struct sgx_usse_asm *a, const struct value_cache *vc,
					u32 mask)
{
	return mask <= 0xffff ? IMM(mask) : cached(a, vc, 7, mask);
}

/* FAULT = (1 + index) | (BIT(31) if 3D stream), the stream's RESUME 0, fenced, SW_EVENT, exit */
static void compiled_fault(struct sgx_usse_asm *a, u32 index, u32 resume_word, u32 exit)
{
	u32 fault = (index + 1) | (resume_word == SGX_MK_RESUME3 ? BIT(31) : 0);

	sgx_usse_limm(a, AL, R(9), fault);
	sgx_usse_st(a, AL, R(0), IMM(SGX_MK_FAULT), R(9));
	sgx_usse_st(a, AL, R(0), IMM(resume_word), IMM(0));
	sgx_usse_idf(a, 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_limm(a, AL, R(9), SGX_EVENT_SW);
	sgx_usse_str(a, AL, SGX_EVENT_STATUS, R(9));
	sgx_usse_ba_index(a, AL, exit);
}

/*
 * One poll: a first read ahead of the countdown's set-up (a poll met at once
 * costs its read and four instructions), then the countdown, then the fault
 * with the last read in VALUE.
 */
static void read_reg(struct sgx_usse_asm *a, const struct psp2sgx_mk_op *op)
{
	if (op->op == SGX_MK_OP_POLL_STALLED)
		sgx_usse_ldr_indirect(a, R(10), R(12), 0);	/* r12: emit_stalled() */
	else
		sgx_usse_ldr(a, R(10), op->reg, 0);
}

static void emit_poll(struct sgx_usse_asm *a, const struct value_cache *vc,
		      const struct psp2sgx_mk_op *op, u32 n, u32 resume_word, u32 exit)
{
	struct sgx_usse_reg mask = mask_operand(a, vc, op->mask);
	struct sgx_usse_reg value = cached(a, vc, 6, op->value);
	u32 met_first, met, loop;

	read_reg(a, op);
	sgx_usse_wdf(a, 0);
	sgx_usse_bitop(a, AL, SGX_USSE_AND, R(11), R(10), mask, 0);
	sgx_usse_test(a, AL, 0, SGX_USSE_TST_XOR, SGX_USSE_ZERO, R(11), value);
	met_first = a->len;
	sgx_usse_ba_index(a, SGX_USSE_P0, 0);
	sgx_usse_limm(a, AL, R(13), POLL_SPINS);
	loop = sgx_usse_here(a);
	read_reg(a, op);
	sgx_usse_wdf(a, 0);
	sgx_usse_bitop(a, AL, SGX_USSE_AND, R(11), R(10), mask, 0);
	sgx_usse_test(a, AL, 0, SGX_USSE_TST_XOR, SGX_USSE_ZERO, R(11), value);
	met = a->len;
	sgx_usse_ba_index(a, SGX_USSE_P0, 0);
	sgx_usse_imad2(a, AL, R(13), R(13), IMM(1), R(18));
	sgx_usse_test(a, AL, 1, SGX_USSE_TST_AND, SGX_USSE_ZERO, R(13), R(13));
	sgx_usse_ba_index(a, SGX_USSE_NOT_P1, loop);
	sgx_usse_st(a, AL, R(0), IMM(SGX_MK_VALUE), R(10));
	compiled_fault(a, n, resume_word, exit);
	patch(a, met_first, sgx_usse_here(a));
	patch(a, met, sgx_usse_here(a));
}

static void emit_delay(struct sgx_usse_asm *a, u32 spins)
{
	u32 loop;

	sgx_usse_limm(a, AL, R(13), spins);
	loop = sgx_usse_here(a);
	sgx_usse_imad2(a, AL, R(13), R(13), IMM(1), R(18));
	sgx_usse_test(a, AL, 1, SGX_USSE_TST_AND, SGX_USSE_ZERO, R(13), R(13));
	sgx_usse_ba_index(a, SGX_USSE_NOT_P1, loop);
}

/* r9 = the TA signature's three words folded (Sony's A 0x13c8) */
static void read_signature(struct sgx_usse_asm *a)
{
	sgx_usse_ldr(a, R(9), SGX_TA_SIGNATURE, 0);
	sgx_usse_ldr(a, R(10), SGX_TA_SIGNATURE + 4, 0);
	sgx_usse_ldr(a, R(11), SGX_TA_SIGNATURE + 8, 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_bitop(a, AL, SGX_USSE_XOR, R(9), R(9), R(10), 0);
	sgx_usse_bitop(a, AL, SGX_USSE_XOR, R(9), R(9), R(11), 0);
}

/* Until two reads value spins apart agree; after SETTLE_ROUNDS the fault, the last in VALUE */
#define SETTLE_ROUNDS	1000u
static void emit_settle(struct sgx_usse_asm *a, const struct psp2sgx_mk_op *op, u32 n,
			u32 resume_word, u32 exit)
{
	u32 loop, met;

	sgx_usse_limm(a, AL, R(14), SETTLE_ROUNDS);
	loop = sgx_usse_here(a);
	read_signature(a);
	sgx_usse_bitop(a, AL, SGX_USSE_OR, R(15), R(9), IMM(0), 0);
	emit_delay(a, op->value);
	read_signature(a);
	sgx_usse_test(a, AL, 0, SGX_USSE_TST_XOR, SGX_USSE_ZERO, R(9), R(15));
	met = a->len;
	sgx_usse_ba_index(a, SGX_USSE_P0, 0);
	sgx_usse_imad2(a, AL, R(14), R(14), IMM(1), R(18));
	sgx_usse_test(a, AL, 1, SGX_USSE_TST_AND, SGX_USSE_ZERO, R(14), R(14));
	sgx_usse_ba_index(a, SGX_USSE_NOT_P1, loop);
	sgx_usse_st(a, AL, R(0), IMM(SGX_MK_VALUE), R(9));
	compiled_fault(a, n, resume_word, exit);
	patch(a, met, sgx_usse_here(a));
}

/* AT = n: where a list stood when it stopped */
static void mark(struct sgx_usse_asm *a, u32 n)
{
	sgx_usse_limm(a, AL, R(9), n);
	sgx_usse_st(a, AL, R(0), IMM(SGX_MK_AT), R(9));
}

static bool reg_ok(u32 reg)
{
	return !(reg & 3) && reg < SGX_REG_SIZE;
}

/* r12 = the register index of reg in the stalled core's bank (SAVE_STALLED's) */
static void emit_stalled(struct sgx_usse_asm *a, u32 reg)
{
	sgx_usse_ld(a, AL, R(12), R(0), IMM(SGX_MK_STALLED), 0);
	sgx_usse_wdf(a, 0);
	sgx_usse_limm(a, AL, R(11), reg >> 2);
	sgx_usse_add(a, AL, R(12), R(12), R(11));
}

/* op n + off, or nops when that is outside the list */
static u32 target(const struct psp2sgx_mk_op *ops, u32 nops, u32 n, u32 off)
{
	u32 t = n + off;

	return t < nops ? t : nops;
}

/* Every op's fields, and the targets of the ops that name others */
static bool ops_ok(const struct psp2sgx_mk_op *ops, u32 nops, const unsigned long *variable)
{
	u32 n, t, u;

	for (n = 0; n < nops; n++) {
		const struct psp2sgx_mk_op *op = &ops[n];

		switch (op->op) {
		case SGX_MK_OP_WRITE:
		case SGX_MK_OP_SV_WRITE:
		case SGX_MK_OP_POLL:
			if (!reg_ok(op->reg))
				return false;
			break;
		case SGX_MK_OP_WAIT_EVENT:
		case SGX_MK_OP_DONE:
		case SGX_MK_OP_VALUE:
		case SGX_MK_OP_SAVE_STALLED:
			break;
		case SGX_MK_OP_WAIT_TA:
		case SGX_MK_OP_SKIP_EVENT:
			/* on ahead, at a segment's start: the op after a JUMP */
			t = target(ops, nops, n, op->reg);
			if (t <= n + 1 || t == nops || ops[t - 1].op != SGX_MK_OP_JUMP)
				return false;
			break;
		case SGX_MK_OP_JUMP:
			t = target(ops, nops, n, op->reg);
			if (t >= n || ops[t].op != SGX_MK_OP_WAIT_TA)
				return false;
			break;
		case SGX_MK_OP_SLOT_COPY:
			t = target(ops, nops, n, op->reg);
			u = target(ops, nops, n, op->mask);
			if (t == nops || u == nops || ops[u].op != SGX_MK_OP_VALUE ||
			    ops[t].op == SGX_MK_OP_VALUE || !psp2sgx_mk_is_var(&ops[t], variable, t))
				return false;
			break;
		case SGX_MK_OP_WRITE_STALLED:
		case SGX_MK_OP_POLL_STALLED:
			if (op->reg & 3 || op->reg >= SGX_MASTER)
				return false;
			break;
		case SGX_MK_OP_COPY:
			if (!reg_ok(op->reg) || !reg_ok(op->mask))
				return false;
			break;
		case SGX_MK_OP_COUNT:
			if (op->reg >= SGX_MK_STATE_WORDS)
				return false;
			break;
		case SGX_MK_OP_COPY_STALLED:
			if (!reg_ok(op->reg) || op->mask & 3 || op->mask >= SGX_MASTER)
				return false;
			break;
		case SGX_MK_OP_SETTLE:
		case SGX_MK_OP_DELAY:
			if (!op->value)
				return false;
			break;
		case SGX_MK_OP_WAIT_STATE:
			if (op->reg >= SGX_MK_STATE_WORDS)
				return false;
			break;
		case SGX_MK_OP_WRITE_RELOAD:
			if (!reg_ok(op->reg) || !n || ops[n - 1].op != SGX_MK_OP_VALUE)
				return false;
			break;
		case SGX_MK_OP_STORE_STATE:
			if (op->reg >= SGX_MK_STATE_WORDS || op->value >= 0x80)
				return false;
			break;
		case SGX_MK_OP_WAIT_PAGES:
		case SGX_MK_OP_BIF_SLOT:
			break;
		case SGX_MK_OP_SKIP_PAGES:
			t = target(ops, nops, n, op->reg);
			if (t <= n + 1 || t == nops)
				return false;
			break;
		default:
			return false;
		}
	}
	return true;
}

/* A segment begins at op n: where, and the branches waiting for it */
static void segment_start(struct mk_compiler *c, u32 n)
{
	struct sgx_usse_asm *a = &c->a;
	u32 i;

	c->code[n] = sgx_usse_here(a);
	for (i = 0; i < c->nforward; i++)
		if (c->forward[i].target == n) {
			patch(a, c->forward[i].at, c->code[n]);
			c->forward[i--] = c->forward[--c->nforward];
		}
}

static bool ends_segment(u8 op)
{
	return op == SGX_MK_OP_WAIT_EVENT || op == SGX_MK_OP_WAIT_TA ||
	       op == SGX_MK_OP_SKIP_EVENT || op == SGX_MK_OP_WAIT_STATE ||
	       op == SGX_MK_OP_WAIT_PAGES || op == SGX_MK_OP_SKIP_PAGES ||
	       op == SGX_MK_OP_JUMP;
}

u32 psp2sgx_mk_values(u32 *slot, const struct psp2sgx_mk_op *ops, u32 nops,
		      const unsigned long *variable)
{
	u32 n, k = 0;

	for (n = 0; n < nops; n++)
		if (psp2sgx_mk_is_var(&ops[n], variable, n)) {
			if (k < SGX_MK_DATA_WORDS)
				slot[k] = ops[n].value;
			k++;
		}
	return k;
}

/*
 * Segment by segment: a segment runs from the entry or an event wait to the
 * next one (temporaries do not outlive a run).  Its constants used more
 * than once go into temporaries at its start; its variable values are
 * loaded from the data slot (r20) up to VAR_BATCH at a time as they come.
 */
static int compile(struct mk_compiler *c, const struct psp2sgx_mk_runtime *rt,
		   const struct psp2sgx_mk_op *ops, u32 nops,
		   const unsigned long *variable, u32 stream)
{
	struct sgx_usse_asm *a = &c->a;
	u32 resume_word = stream == SGX_MK_STREAM_3D ? SGX_MK_RESUME3 : SGX_MK_RESUME;
	u32 n, var = 0, nvar = 0;

	if (!ops_ok(ops, nops, variable))
		return -EINVAL;
	for (n = 0; n < nops; n++)
		if (psp2sgx_mk_is_var(&ops[n], variable, n))
			c->slot[n] = nvar++;
	if (nvar > SGX_MK_DATA_WORDS)
		return -E2BIG;

	for (n = 0; n < nops && !a->err;) {
		u32 seg_end = n, seg_vars = 0, batch, seg_var_end;
		u32 loaded_lo = 0, loaded_hi = 0;
		struct value_cache vc;

		segment_start(c, n);
		while (seg_end < nops && !ends_segment(ops[seg_end].op)) {
			seg_vars += psp2sgx_mk_is_var(&ops[seg_end], variable, seg_end);
			seg_end++;
		}
		batch = min(seg_vars, VAR_BATCH);
		cache_build(c, &vc, POOL - batch, ops, variable, n, seg_end);
		mark(a, n);
		load_pool(a, &vc);
		seg_var_end = var + seg_vars;

		while (n < seg_end && !a->err) {
			const struct psp2sgx_mk_op *op = &ops[n];

			switch (op->op) {
			case SGX_MK_OP_WRITE:
				if (psp2sgx_mk_is_var(op, variable, n)) {
					if (var < loaded_lo || var >= loaded_hi) {
						u32 k;

						loaded_lo = var;
						loaded_hi = min(var + batch, seg_var_end);
						for (k = loaded_lo; k < loaded_hi; k++)
							sgx_usse_ld(a, AL,
								    R(pool_regs[POOL - batch + k - loaded_lo]),
								    R(DATA_REG), IMM(k), 0);
						sgx_usse_wdf(a, 0);
					}
					sgx_usse_str(a, AL, op->reg,
						     R(pool_regs[POOL - batch + var - loaded_lo]));
					var++;
				} else {
					sgx_usse_str(a, AL, op->reg, cached(a, &vc, 9, op->value));
				}
				n++;
				break;
			case SGX_MK_OP_SV_WRITE: {
				/* this and the supervised writes after it, one call each SV_PAIRS */
				u32 pairs = 0;

				mark(a, n);

				while (n < seg_end && ops[n].op == SGX_MK_OP_SV_WRITE &&
				       pairs < SGX_MK_SV_PAIRS) {
					struct sgx_usse_reg value;

					if (psp2sgx_mk_is_var(&ops[n], variable, n)) {
						sgx_usse_ld(a, AL, R(6), R(DATA_REG), IMM(var), 0);
						sgx_usse_wdf(a, 0);
						value = R(6);
						var++;
					} else {
						value = cached(a, &vc, 10, ops[n].value);
					}
					sgx_usse_limm(a, AL, R(9), ops[n].reg >> 2);
					sgx_usse_st(a, AL, R(0), IMM(SGX_MK_SV_WORD + pairs * 2), R(9));
					sgx_usse_st(a, AL, R(0), IMM(SGX_MK_SV_WORD + pairs * 2 + 1),
						    value);
					pairs++;
					n++;
				}
				sgx_usse_st(a, AL, R(0), IMM(SGX_MK_SV_COUNT), IMM(pairs));
				sgx_usse_idf(a, 0);
				sgx_usse_wdf(a, 0);
				sgx_usse_call_index(a, AL, rt->supervised);
				/* no temporary survives the call for certain */
				load_pool(a, &vc);
				loaded_lo = loaded_hi = 0;
				break;
			}
			case SGX_MK_OP_BIF_SLOT: {
				static const u32 banks[6] = {
					0, SGX_MASTER,
					SGX_CORE_BANK(0), SGX_CORE_BANK(1),
					SGX_CORE_BANK(2), SGX_CORE_BANK(3),
				};
				u32 b;

				mark(a, n);
				sgx_usse_ld(a, AL, R(6), R(DATA_REG), IMM(var), 0);
				sgx_usse_ld(a, AL, R(9), R(0), IMM(SGX_MK_BIF_BANK0), 0);
				sgx_usse_wdf(a, 0);
				sgx_usse_limm(a, AL, R(10), ~op->mask);
				sgx_usse_bitop(a, AL, SGX_USSE_AND, R(9), R(9), R(10), 0);
				sgx_usse_bitop(a, AL, SGX_USSE_OR, R(9), R(9), R(6), 0);
				sgx_usse_st(a, AL, R(0), IMM(SGX_MK_BIF_BANK0), R(9));
				for (b = 0; b < ARRAY_SIZE(banks); b++) {
					sgx_usse_limm(a, AL, R(10),
						      (banks[b] + SGX_BIF_BANK0) >> 2);
					sgx_usse_st(a, AL, R(0), IMM(SGX_MK_SV_WORD + b * 2),
						    R(10));
					sgx_usse_st(a, AL, R(0), IMM(SGX_MK_SV_WORD + b * 2 + 1),
						    R(9));
				}
				sgx_usse_st(a, AL, R(0), IMM(SGX_MK_SV_COUNT),
					    IMM(ARRAY_SIZE(banks)));
				sgx_usse_idf(a, 0);
				sgx_usse_wdf(a, 0);
				sgx_usse_call_index(a, AL, rt->supervised);
				load_pool(a, &vc);
				loaded_lo = loaded_hi = 0;
				var++;
				n++;
				break;
			}
			case SGX_MK_OP_POLL: {
				/*
				 * Consecutive polls (up to POLL_GROUP): their reads issued
				 * together, one WDF; all met, the group is done, otherwise
				 * each polls in turn.
				 */
				u32 group = 1, k, all_met = 0, slow[POLL_GROUP], slow_at;

				mark(a, n);
				while (n + group < seg_end && group < POLL_GROUP &&
				       ops[n + group].op == SGX_MK_OP_POLL)
					group++;
				if (group > 1) {
					for (k = 0; k < group; k++)
						sgx_usse_ldr(a, R(POLL_READS + k), ops[n + k].reg, 0);
					sgx_usse_wdf(a, 0);
					for (k = 0; k < group; k++) {
						const struct psp2sgx_mk_op *q = &ops[n + k];

						sgx_usse_bitop(a, AL, SGX_USSE_AND, R(11),
							       R(POLL_READS + k),
							       mask_operand(a, &vc, q->mask), 0);
						sgx_usse_test(a, AL, 0, SGX_USSE_TST_XOR,
							      SGX_USSE_ZERO, R(11),
							      cached(a, &vc, 6, q->value));
						slow[k] = a->len;
						sgx_usse_ba_index(a, SGX_USSE_NOT_P0, 0);
					}
					all_met = a->len;
					sgx_usse_ba_index(a, AL, 0);
					slow_at = sgx_usse_here(a);
					for (k = 0; k < group; k++)
						patch(a, slow[k], slow_at);
				}
				for (k = n; k < n + group; k++)
					emit_poll(a, &vc, &ops[k], k, resume_word, rt->exit);
				if (group > 1)
					patch(a, all_met, sgx_usse_here(a));
				n += group;
				break;
			}
			case SGX_MK_OP_VALUE:
				/* the slot word for SLOT_COPY; loaded with a batch, unused */
				var++;
				n++;
				break;
			case SGX_MK_OP_SLOT_COPY:
				sgx_usse_ld(a, AL, R(10), R(DATA_REG),
					    IMM(c->slot[n + op->mask]), 0);
				sgx_usse_wdf(a, 0);
				sgx_usse_st(a, AL, R(DATA_REG), IMM(c->slot[n + op->reg]), R(10));
				sgx_usse_idf(a, 0);
				sgx_usse_wdf(a, 0);
				n++;
				break;
			case SGX_MK_OP_SAVE_STALLED:
				/* bits 7:5 the core: its bank's register index, 0x2000 + core << 12 */
				sgx_usse_ldr(a, R(10), SGX_DPM_ABORT_STATUS_MTILE, 0);
				sgx_usse_wdf(a, 0);
				sgx_usse_bitop(a, AL, SGX_USSE_AND, R(10), R(10), IMM(0xe0), 0);
				sgx_usse_bitop(a, AL, SGX_USSE_SHL, R(10), R(10), IMM(7), 0);
				sgx_usse_limm(a, AL, R(11), SGX_CORE_BANK(0) >> 2);
				sgx_usse_add(a, AL, R(10), R(10), R(11));
				sgx_usse_st(a, AL, R(0), IMM(SGX_MK_STALLED), R(10));
				sgx_usse_idf(a, 0);
				sgx_usse_wdf(a, 0);
				n++;
				break;
			case SGX_MK_OP_WRITE_STALLED:
				emit_stalled(a, op->reg);
				sgx_usse_limm(a, AL, R(9), op->value);
				sgx_usse_str_indirect(a, R(12), R(9));
				n++;
				break;
			case SGX_MK_OP_POLL_STALLED:
				mark(a, n);
				emit_stalled(a, op->reg);
				emit_poll(a, &vc, op, n, resume_word, rt->exit);
				n++;
				break;
			case SGX_MK_OP_COPY:
				sgx_usse_ldr(a, R(10), op->mask, 0);
				sgx_usse_wdf(a, 0);
				sgx_usse_str(a, AL, op->reg, R(10));
				n++;
				break;
			case SGX_MK_OP_COUNT:
				count(a, op->reg);
				sgx_usse_idf(a, 0);
				sgx_usse_wdf(a, 0);
				n++;
				break;
			case SGX_MK_OP_COPY_STALLED:
				emit_stalled(a, op->mask);
				sgx_usse_ldr_indirect(a, R(10), R(12), 0);
				sgx_usse_wdf(a, 0);
				sgx_usse_str(a, AL, op->reg, R(10));
				n++;
				break;
			case SGX_MK_OP_SETTLE:
				mark(a, n);
				emit_settle(a, op, n, resume_word, rt->exit);
				n++;
				break;
			case SGX_MK_OP_DELAY:
				emit_delay(a, op->value);
				n++;
				break;
			case SGX_MK_OP_WRITE_RELOAD:
				sgx_usse_ld(a, AL, R(10), R(0), IMM(SGX_MK_RELOAD), 0);
				sgx_usse_ld(a, AL, R(11), R(DATA_REG), IMM(c->slot[n]), 0);
				sgx_usse_ld(a, AL, R(12), R(DATA_REG), IMM(c->slot[n - 1]), 0);
				sgx_usse_wdf(a, 0);
				sgx_usse_test(a, AL, 0, SGX_USSE_TST_AND, SGX_USSE_NONZERO,
					      R(10), R(10));
				sgx_usse_bitop(a, SGX_USSE_P0, SGX_USSE_OR, R(11), R(12),
					       IMM(0), 0);
				sgx_usse_str(a, AL, op->reg, R(11));
				var++;
				n++;
				break;
			case SGX_MK_OP_STORE_STATE:
				sgx_usse_st(a, AL, R(0), IMM(op->reg), IMM(op->value));
				sgx_usse_idf(a, 0);
				sgx_usse_wdf(a, 0);
				n++;
				break;
			case SGX_MK_OP_DONE:
				mark(a, n);
				sgx_usse_idf(a, 0);
				sgx_usse_wdf(a, 0);
				count(a, SGX_MK_DONE);
				sgx_usse_idf(a, 0);
				sgx_usse_wdf(a, 0);
				sgx_usse_call_index(a, AL, rt->wake);
				n++;
				break;
			}
		}
		if (n < nops && ops[n].op == SGX_MK_OP_JUMP) {
			sgx_usse_ba_index(a, AL, c->code[n + ops[n].reg]);
			n++;
		} else if (n < nops && ops[n].op == SGX_MK_OP_WAIT_PAGES) {
			const struct psp2sgx_mk_op *op = &ops[n];
			u32 here = sgx_usse_here(a), met_early, met;

			c->code[n] = here;
			sgx_usse_ld(a, AL, R(10), R(0), IMM(SGX_MK_TA_SCENES), 0);
			sgx_usse_ld(a, AL, R(11), R(0), IMM(SGX_MK_D3_KICKS), 0);
			sgx_usse_ldr(a, R(12), SGX_DPM_PAGE_STATUS, 0);
			sgx_usse_wdf(a, 0);
			sgx_usse_test(a, AL, 0, SGX_USSE_TST_XOR, SGX_USSE_ZERO, R(10), R(11));
			met_early = a->len;
			sgx_usse_ba_index(a, SGX_USSE_P0, 0);
			sgx_usse_bitop(a, AL, SGX_USSE_SHR, R(12), R(12), IMM(16), 0);
			sgx_usse_limm(a, AL, R(14), op->value);
			sub(a, R(15), R(14), R(12));
			negative(a, R(15), R(13));
			met = a->len;
			sgx_usse_ba_index(a, SGX_USSE_NOT_P0, 0);
			sgx_usse_limm(a, AL, R(9), here);
			sgx_usse_st(a, AL, R(0), IMM(resume_word), R(9));
			sgx_usse_ba_index(a, AL, rt->blocked[stream]);
			patch(a, met_early, sgx_usse_here(a));
			patch(a, met, sgx_usse_here(a));
			sgx_usse_st(a, AL, R(0), IMM(SGX_MK_PROGRESS), IMM(1));
			n++;
		} else if (n < nops && ops[n].op == SGX_MK_OP_WAIT_STATE) {
			const struct psp2sgx_mk_op *op = &ops[n];
			u32 here = sgx_usse_here(a), met;

			c->code[n] = here;
			sgx_usse_ld(a, AL, R(10), R(0), IMM(op->reg), 0);
			sgx_usse_ld(a, AL, R(11), R(DATA_REG), IMM(c->slot[n]), 0);
			sgx_usse_wdf(a, 0);
			sub(a, R(15), R(10), R(11));
			negative(a, R(15), R(10));
			met = a->len;
			sgx_usse_ba_index(a, SGX_USSE_NOT_P0, 0);
			sgx_usse_limm(a, AL, R(9), here);
			sgx_usse_st(a, AL, R(0), IMM(resume_word), R(9));
			sgx_usse_ba_index(a, AL, rt->blocked[stream]);
			patch(a, met, sgx_usse_here(a));
			sgx_usse_st(a, AL, R(0), IMM(SGX_MK_PROGRESS), IMM(1));
			var++;
			n++;
		} else if (n < nops && ops[n].op == SGX_MK_OP_SKIP_PAGES) {
			/*
			 * Non-blocking DPM allocation check after WAIT_STATE(3D_DONE):
			 * if (PAGE_STATUS & 0xffff) >= value, jump forward reg ops
			 * directly into the partial render; else fall through to retry
			 * RESTART once.
			 */
			const struct psp2sgx_mk_op *op = &ops[n];
			u32 stay;

			c->code[n] = sgx_usse_here(a);
			if (c->nforward == FORWARD_MAX)
				return -EINVAL;
			sgx_usse_ldr(a, R(12), SGX_DPM_PAGE_STATUS, 0);
			sgx_usse_wdf(a, 0);
			sgx_usse_limm(a, AL, R(13), 0xffff);
			sgx_usse_bitop(a, AL, SGX_USSE_AND, R(12), R(12), R(13), 0);
			sgx_usse_limm(a, AL, R(14), op->value);
			sub(a, R(15), R(12), R(14));
			negative(a, R(15), R(13));
			stay = a->len;
			sgx_usse_ba_index(a, SGX_USSE_P0, 0);
			sgx_usse_st(a, AL, R(0), IMM(SGX_MK_PROGRESS), IMM(1));
			c->forward[c->nforward].at = a->len;
			c->forward[c->nforward++].target = n + op->reg;
			sgx_usse_ba_index(a, AL, 0);
			patch(a, stay, sgx_usse_here(a));
			n++;
		} else if (n < nops && ops[n].op == SGX_MK_OP_SKIP_EVENT) {
			/*
			 * Non-blocking event re-check (e.g. TA_FINISHED after
			 * WAIT_STATE(3D_DONE)): if any mask bit is set, clear
			 * mask | value and skip forward reg ops; else fall through.
			 */
			const struct psp2sgx_mk_op *op = &ops[n];
			u32 skip;

			c->code[n] = sgx_usse_here(a);
			if (c->nforward == FORWARD_MAX)
				return -EINVAL;
			sgx_usse_limm(a, AL, R(7), op->mask);
			sgx_usse_ldr(a, R(10), SGX_MASTER_EVENT_STATUS, 0);
			sgx_usse_wdf(a, 0);
			sgx_usse_test(a, AL, 0, SGX_USSE_TST_AND, SGX_USSE_ZERO, R(10), R(7));
			skip = a->len;
			sgx_usse_ba_index(a, SGX_USSE_P0, 0);
			sgx_usse_st(a, AL, R(0), IMM(SGX_MK_PROGRESS), IMM(1));
			sgx_usse_limm(a, AL, R(8), op->mask | op->value);
			sgx_usse_str(a, AL, SGX_MASTER_EVENT_HOST_CLEAR, R(8));
			c->forward[c->nforward].at = a->len;
			c->forward[c->nforward++].target = n + op->reg;
			sgx_usse_ba_index(a, AL, 0);
			patch(a, skip, sgx_usse_here(a));
			n++;
		} else if (n < nops) {
			/*
			 * The event wait that ends the segment: not met, the stream goes
			 * on here at a later run; met, the event cleared.  A WAIT_TA
			 * checks its mask (TA_FINISHED) first so simultaneous TA_FINISHED
			 * and DPM OOM take the normal path instead of a spurious partial.
			 */
			const struct psp2sgx_mk_op *op = &ops[n];
			bool ta = op->op == SGX_MK_OP_WAIT_TA;
			u32 here = sgx_usse_here(a), met;

			c->code[n] = here;
			sgx_usse_limm(a, AL, R(7), ta ? op->mask | op->value : op->mask);
			sgx_usse_ldr(a, R(10), SGX_MASTER_EVENT_STATUS, 0);
			sgx_usse_wdf(a, 0);
			sgx_usse_test(a, AL, 0, SGX_USSE_TST_AND, SGX_USSE_ZERO, R(10), R(7));
			met = a->len;
			sgx_usse_ba_index(a, SGX_USSE_NOT_P0, 0);
			sgx_usse_limm(a, AL, R(9), here);
			sgx_usse_st(a, AL, R(0), IMM(resume_word), R(9));
			sgx_usse_ba_index(a, AL, rt->blocked[stream]);
			patch(a, met, sgx_usse_here(a));
			sgx_usse_st(a, AL, R(0), IMM(SGX_MK_PROGRESS), IMM(1));
			sgx_usse_str(a, AL, SGX_MASTER_EVENT_HOST_CLEAR, R(7));
			if (ta) {
				if (c->nforward == FORWARD_MAX)
					return -EINVAL;
				sgx_usse_limm(a, AL, R(8), op->mask);
				sgx_usse_test(a, AL, 0, SGX_USSE_TST_AND, SGX_USSE_ZERO, R(10), R(8));
				c->forward[c->nforward].at = a->len;
				c->forward[c->nforward++].target = n + op->reg;
				sgx_usse_ba_index(a, SGX_USSE_NOT_P0, 0);
			}
			n++;
		}
	}
	if (a->err == SGX_USSE_ENOSPC)
		return -ENOSPC;
	if (a->err < 0)
		return -EINVAL;
	if (c->nforward)
		return -EINVAL;
	/* the list's end: the round again */
	sgx_usse_st(a, AL, R(0), IMM(resume_word), IMM(0));
	sgx_usse_ba_index(a, AL, rt->next);
	if (a->err == SGX_USSE_ENOSPC)
		return -ENOSPC;
	return a->err < 0 ? -EINVAL : (int)a->len;
}

int psp2sgx_mk_compile(u64 *code, u32 cap, u32 base,
		       const struct psp2sgx_mk_runtime *rt,
		       const struct psp2sgx_mk_op *ops, u32 nops,
		       const unsigned long *variable, u32 stream)
{
	struct mk_compiler *c = kmalloc(sizeof(*c), GFP_KERNEL);
	int len = -ENOMEM;

	if (!c)
		return -ENOMEM;
	c->slot = kmalloc_array(nops, sizeof(*c->slot), GFP_KERNEL);
	c->code = kmalloc_array(nops, sizeof(*c->code), GFP_KERNEL);
	c->nforward = 0;
	if (c->slot && c->code) {
		sgx_usse_init(&c->a, code, cap, base);
		len = compile(c, rt, ops, nops, variable, stream);
	}
	kfree(c->slot);
	kfree(c->code);
	kfree(c);
	return len;
}

static u32 movs(unsigned int dest, unsigned int s1sel, unsigned int s1,
		unsigned int s2sel, unsigned int s2, unsigned int w0,
		unsigned int w1, unsigned int w2, unsigned int w3)
{
	return 7u << 24 | s1sel << 23 | (s1 & 0x1f) << 18 | s2sel << 17 |
	       (s2 & 0x1f) << 12 | w0 << 10 | w1 << 8 | w2 << 6 | w3 << 4 | dest;
}

/*
 * Three data units (DS0 words 0 and 1, DS1 words 0 and 1 each), then the
 * code: DOUTA of IR0 and IR1, the data rows, DOUTU with code base 14, the
 * runtime's start and its temporaries.
 */
void psp2sgx_mk_event_program(u32 *w, u32 start)
{
	static const u32 data[12] = { 0, 0x100, 0, 0, 0, 0x200, 0, 0, 0, 1, 0, 0 };
	unsigned int n;

	memcpy(w, data, sizeof(data));
	w[8] = SGX_MK_CODE_BASE | start << 4 | SGX_MK_TEMP_UNITS << 24;
	w[12] = movs(6, 0, 0, 1, 0, 2, 0, 0, 0);
	w[13] = movs(6, 0, 0, 1, 1, 2, 1, 0, 0);
	for (n = 14; n < 17; n++)
		w[n] = movs(6, 0, 1, 0, 0, 0, 1, 0, 0);
	w[17] = movs(5, 0, 2, 0, 0, 0, 1, 2, 0);
	w[18] = 0xaf000000;	/* HALT */
}

/* ---------------------------------------------------------------- device */

#define RUNTIME_CAP	1024u

static void put_code(void *dst, const u64 *code, u32 n)
{
	u32 *w = dst;
	u32 i;

	for (i = 0; i < n; i++) {
		w[2 * i] = lower_32_bits(code[i]);
		w[2 * i + 1] = upper_32_bits(code[i]);
	}
}

/* Code at window index index, low word first; before the job that runs it is published */
void psp2sgx_mk_put_code(struct psp2sgx_device *sgx, u32 index, const u64 *code, u32 n)
{
	if (WARN_ON(index > SGX_MK_CODE_MAX || n > SGX_MK_CODE_MAX - index))
		return;
	put_code(sgx->mk.region + SGX_MK_CODE + index * 8, code, n);
	wmb();
}

/*
 * The region, its page table (every address space's directory points at
 * it, psp2sgx_mmu.c), the runtime and the event program.
 */
static void region_free(struct psp2sgx_device *sgx)
{
	struct psp2sgx_mk *mk = &sgx->mk;

	if (mk->region) {
		vunmap(mk->region);
		dma_unmap_page(sgx->dev, mk->region_dma, SGX_MK_SIZE, DMA_BIDIRECTIONAL);
	}
	if (mk->region_pages)
		__free_pages(mk->region_pages, get_order(SGX_MK_SIZE));
	mk->region = NULL;
	mk->region_pages = NULL;
}

/*
 * The region: the microkernel writes its state words, which the kernel
 * reads, through a write-combined mapping (non-shareable: PL310_NONSHAREABLE_UNCACHED).
 */
static int region_alloc(struct psp2sgx_device *sgx)
{
	const unsigned int n = SGX_MK_SIZE >> PAGE_SHIFT;
	struct psp2sgx_mk *mk = &sgx->mk;
	struct page **pages = kmalloc_array(n, sizeof(*pages), GFP_KERNEL);
	unsigned int i;

	mk->region_pages = alloc_pages(GFP_KERNEL | __GFP_ZERO, get_order(SGX_MK_SIZE));
	if (!pages || !mk->region_pages)
		goto err;
	mk->region_dma = dma_map_page(sgx->dev, mk->region_pages, 0, SGX_MK_SIZE,
				      DMA_BIDIRECTIONAL);
	if (dma_mapping_error(sgx->dev, mk->region_dma))
		goto err;
	for (i = 0; i < n; i++)
		pages[i] = mk->region_pages + i;
	mk->region = vmap(pages, n, VM_MAP,
			  pgprot_writecombine(PAGE_KERNEL));
	if (!mk->region) {
		dma_unmap_page(sgx->dev, mk->region_dma, SGX_MK_SIZE, DMA_BIDIRECTIONAL);
		goto err;
	}
	kfree(pages);
	return 0;
err:
	kfree(pages);
	region_free(sgx);
	return -ENOMEM;
}

int psp2sgx_mk_init(struct psp2sgx_device *sgx)
{
	struct psp2sgx_mk *mk = &sgx->mk;
	u64 *code;
	u32 n;
	int len;

	BUILD_BUG_ON(SGX_MK_STATE_END > SGX_MK_CODE);
	BUILD_BUG_ON(SGX_MK_SV_WORD < SGX_MK_STATE_WORDS);
	BUILD_BUG_ON((SGX_MK_SV_WORD + 2 * SGX_MK_SV_PAIRS) * 4 > SGX_MK_JOBS - SGX_MK_STATE);
	BUILD_BUG_ON(SGX_MK_VA % SGX_MMU_PDE_SPAN || SGX_MK_SIZE > SGX_MMU_PDE_SPAN ||
		     SGX_MK_VA + SGX_MMU_PDE_SPAN > PSP2SGX_GENERAL_BASE);

	if (region_alloc(sgx))
		return -ENOMEM;
	mk->pt = dma_alloc_wc(sgx->dev, SGX_MMU_PAGE_SIZE, &mk->pt_dma, GFP_KERNEL);
	code = kcalloc(RUNTIME_CAP, sizeof(*code), GFP_KERNEL);
	if (!mk->pt || !code) {
		kfree(code);
		psp2sgx_mk_fini(sgx);
		return -ENOMEM;
	}
	memset(mk->pt, 0, SGX_MMU_PAGE_SIZE);
	for (n = 0; n < SGX_MK_SIZE >> SGX_MMU_PAGE_SHIFT; n++) {
		u32 at = n << SGX_MMU_PAGE_SHIFT;
		u32 flags = at >= SGX_MK_CODE ? SGX_MMU_PTE_READONLY :
			    at >= SGX_MK_STATE ? SGX_MMU_PTE_CACHECONSISTENT : 0;

		mk->pt[((SGX_MK_VA + at) >> SGX_MMU_PAGE_SHIFT) % SGX_MMU_ENTRIES] =
			(u32)(mk->region_dma + at) | SGX_MMU_PTE_VALID | flags;
	}

	len = psp2sgx_mk_runtime(code, RUNTIME_CAP, 0, &mk->rt);
	if (len < 0) {
		dev_err(sgx->dev, "microkernel: the runtime does not assemble (%d)\n", len);
		kfree(code);
		psp2sgx_mk_fini(sgx);
		return -EINVAL;
	}
	put_code(mk->region + SGX_MK_CODE, code, len);
	kfree(code);
	mk->runtime_len = len;
	psp2sgx_mk_event_program(mk->region + SGX_MK_EVENT_PDS, mk->rt.start);
	mk->state = mk->region + SGX_MK_STATE;
	wmb();
	return 0;
}

void psp2sgx_mk_fini(struct psp2sgx_device *sgx)
{
	struct psp2sgx_mk *mk = &sgx->mk;

	if (mk->pt)
		dma_free_wc(sgx->dev, SGX_MMU_PAGE_SIZE, mk->pt, mk->pt_dma);
	region_free(sgx);
	mk->pt = NULL;
	mk->state = NULL;
}

/* The state words to 0: the GPU idle, no run in flight. */
void psp2sgx_mk_reset_state(struct psp2sgx_device *sgx)
{
	memset(sgx->mk.state, 0, SGX_MK_STATE_WORDS * 4);
	sgx->mk.state[SGX_MK_BIF_BANK0] = 0x00010007u;
	wmb();
}

/* Core 0's KICK2: a run, which takes the jobs published before it. */
void psp2sgx_mk_kick(struct psp2sgx_device *sgx)
{
	/* writel orders the state and job writes before it */
	sgx_write(sgx, SGX_CORE_BANK(0) + SGX_EVENT_KICK2, 1);
}

/*
 * At probe, with the GPU idle and no jobs: a kick must count a run that
 * finds the rings empty and clears BUSY.
 */
int psp2sgx_mk_selftest(struct psp2sgx_device *sgx)
{
	u32 *st = sgx->mk.state;
	ktime_t start;
	s64 us;

	psp2sgx_mk_reset_state(sgx);
	WRITE_ONCE(st[SGX_MK_BUSY], 1);
	start = ktime_get();
	psp2sgx_mk_kick(sgx);
	while (!READ_ONCE(st[SGX_MK_RUNS]) || READ_ONCE(st[SGX_MK_BUSY])) {
		us = ktime_us_delta(ktime_get(), start);
		if (us > 20000) {
			dev_err(sgx->dev,
				"microkernel: no run after a kick: runs %u busy %u event 0x%x\n",
				READ_ONCE(st[SGX_MK_RUNS]), READ_ONCE(st[SGX_MK_BUSY]),
				READ_ONCE(st[SGX_MK_EVENT]));
			psp2sgx_diag_dump(sgx, "microkernel self-test", sgx->current_vm, NULL);
			return -EIO;
		}
		udelay(1);
	}
	us = ktime_us_delta(ktime_get(), start);
	dev_info(sgx->dev, "microkernel: %u instructions, a kick ran in %lld us (IR0 0x%x)\n",
		 sgx->mk.runtime_len, us, READ_ONCE(st[SGX_MK_EVENT]));
	return 0;
}
