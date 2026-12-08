// SPDX-License-Identifier: GPL-2.0-only

// The USSE instruction words the microkernel's assembler (psp2sgx_usse.c) writes, one builder
// per form: the fields in, the 64-bit word out. The pattern forms follow Vita3K's decoder
// patterns, 64 characters from bit 63 down: a run of one letter is a field, 0 and 1 are fixed
// bits, - is written as 0. A field too wide for its bits sets *bad; the word then holds its low
// bits.
#ifndef PSP2SGX_USSE_ENC_H
#define PSP2SGX_USSE_ENC_H

#include <linux/types.h>

static inline u64 sgx_enc_put(u32 value, unsigned shift, unsigned width,
			      int *bad)
{
	if ((u64)value >> width)
		*bad = 1;
	return ((u64)value & ((1ULL << width) - 1)) << shift;
}

/* VBW: bitwise and shifts: 01ooopppsnrydecxaaaaittttthhbwkkffggjjjjjjjlllllllmmmmmmmqqqqqqq */
struct sgx_enc_vbw_fields {
	u32 op1, pred, skipinv, nosched, repeat_sel, sync_start, dest_ext, end,
		src1_ext, src2_ext, repeat_count, src2_invert, src2_rot,
		src2_exth, op2, bitwise_partial, dest_bank, src1_bank,
		src2_bank, dest_n, src2_sel, src1_n, src2_n;
};
static inline u64 sgx_enc_vbw(struct sgx_enc_vbw_fields f, int *bad)
{
	return 0x4000000000000000ULL | sgx_enc_put(f.op1, 59, 3, bad) |
	       sgx_enc_put(f.pred, 56, 3, bad) |
	       sgx_enc_put(f.skipinv, 55, 1, bad) |
	       sgx_enc_put(f.nosched, 54, 1, bad) |
	       sgx_enc_put(f.repeat_sel, 53, 1, bad) |
	       sgx_enc_put(f.sync_start, 52, 1, bad) |
	       sgx_enc_put(f.dest_ext, 51, 1, bad) |
	       sgx_enc_put(f.end, 50, 1, bad) |
	       sgx_enc_put(f.src1_ext, 49, 1, bad) |
	       sgx_enc_put(f.src2_ext, 48, 1, bad) |
	       sgx_enc_put(f.repeat_count, 44, 4, bad) |
	       sgx_enc_put(f.src2_invert, 43, 1, bad) |
	       sgx_enc_put(f.src2_rot, 38, 5, bad) |
	       sgx_enc_put(f.src2_exth, 36, 2, bad) |
	       sgx_enc_put(f.op2, 35, 1, bad) |
	       sgx_enc_put(f.bitwise_partial, 34, 1, bad) |
	       sgx_enc_put(f.dest_bank, 32, 2, bad) |
	       sgx_enc_put(f.src1_bank, 30, 2, bad) |
	       sgx_enc_put(f.src2_bank, 28, 2, bad) |
	       sgx_enc_put(f.dest_n, 21, 7, bad) |
	       sgx_enc_put(f.src2_sel, 14, 7, bad) |
	       sgx_enc_put(f.src1_n, 7, 7, bad) |
	       sgx_enc_put(f.src2_n, 0, 7, bad);
}

/* I16MAD: 16-bit integer multiply-add:
 * 10100ppasnredbck-tttmmffoolhhgiijjqquuuuuuuvvvvvvvwwwwwwwxxxxxxx */
struct sgx_enc_i16mad_fields {
	u32 pred, abs, skipinv, nosched, src2_neg, sel1h_upper8, dest_bank_ext,
		end, src1_bank_ext, src2_bank_ext, repeat_count, mode,
		src2_format, src1_format, sel2h_upper8, or_shift, src0_bank,
		dest_bank, src1_bank, src2_bank, dest_n, src0_n, src1_n, src2_n;
};
static inline u64 sgx_enc_i16mad(struct sgx_enc_i16mad_fields f, int *bad)
{
	return 0xa000000000000000ULL | sgx_enc_put(f.pred, 57, 2, bad) |
	       sgx_enc_put(f.abs, 56, 1, bad) |
	       sgx_enc_put(f.skipinv, 55, 1, bad) |
	       sgx_enc_put(f.nosched, 54, 1, bad) |
	       sgx_enc_put(f.src2_neg, 53, 1, bad) |
	       sgx_enc_put(f.sel1h_upper8, 52, 1, bad) |
	       sgx_enc_put(f.dest_bank_ext, 51, 1, bad) |
	       sgx_enc_put(f.end, 50, 1, bad) |
	       sgx_enc_put(f.src1_bank_ext, 49, 1, bad) |
	       sgx_enc_put(f.src2_bank_ext, 48, 1, bad) |
	       sgx_enc_put(f.repeat_count, 44, 3, bad) |
	       sgx_enc_put(f.mode, 42, 2, bad) |
	       sgx_enc_put(f.src2_format, 40, 2, bad) |
	       sgx_enc_put(f.src1_format, 38, 2, bad) |
	       sgx_enc_put(f.sel2h_upper8, 37, 1, bad) |
	       sgx_enc_put(f.or_shift, 35, 2, bad) |
	       sgx_enc_put(f.src0_bank, 34, 1, bad) |
	       sgx_enc_put(f.dest_bank, 32, 2, bad) |
	       sgx_enc_put(f.src1_bank, 30, 2, bad) |
	       sgx_enc_put(f.src2_bank, 28, 2, bad) |
	       sgx_enc_put(f.dest_n, 21, 7, bad) |
	       sgx_enc_put(f.src0_n, 14, 7, bad) |
	       sgx_enc_put(f.src1_n, 7, 7, bad) |
	       sgx_enc_put(f.src2_n, 0, 7, bad);
}

/* I32MAD: 32-bit integer multiply-add:
 * 10101pps-nrcdeba0tttif00yy000kgghhjjlllllllmmmmmmmoooooooqqqqqqq */
struct sgx_enc_i32mad_fields {
	u32 pred, src0_high, nosched, src1_high, src2_high, dest_bank_ext, end,
		src1_bank_ext, src2_bank_ext, repeat_count, is_signed, is_sat,
		src2_type, src0_bank, dest_bank, src1_bank, src2_bank, dest_n,
		src0_n, src1_n, src2_n;
};
static inline u64 sgx_enc_i32mad(struct sgx_enc_i32mad_fields f, int *bad)
{
	return 0xa800000000000000ULL | sgx_enc_put(f.pred, 57, 2, bad) |
	       sgx_enc_put(f.src0_high, 56, 1, bad) |
	       sgx_enc_put(f.nosched, 54, 1, bad) |
	       sgx_enc_put(f.src1_high, 53, 1, bad) |
	       sgx_enc_put(f.src2_high, 52, 1, bad) |
	       sgx_enc_put(f.dest_bank_ext, 51, 1, bad) |
	       sgx_enc_put(f.end, 50, 1, bad) |
	       sgx_enc_put(f.src1_bank_ext, 49, 1, bad) |
	       sgx_enc_put(f.src2_bank_ext, 48, 1, bad) |
	       sgx_enc_put(f.repeat_count, 44, 3, bad) |
	       sgx_enc_put(f.is_signed, 43, 1, bad) |
	       sgx_enc_put(f.is_sat, 42, 1, bad) |
	       sgx_enc_put(f.src2_type, 38, 2, bad) |
	       sgx_enc_put(f.src0_bank, 34, 1, bad) |
	       sgx_enc_put(f.dest_bank, 32, 2, bad) |
	       sgx_enc_put(f.src1_bank, 30, 2, bad) |
	       sgx_enc_put(f.src2_bank, 28, 2, bad) |
	       sgx_enc_put(f.dest_n, 21, 7, bad) |
	       sgx_enc_put(f.src0_n, 14, 7, bad) |
	       sgx_enc_put(f.src1_n, 7, 7, bad) |
	       sgx_enc_put(f.src2_n, 0, 7, bad);
}

/* I32MAD2: 32-bit integer multiply-add, a 16-bit multiplier:
 * 11010ppp-nssdercbooo00iga0000kttffhhjjjjjjjlllllllmmmmmmmqqqqqqq */
struct sgx_enc_i32mad2_fields {
	u32 pred, nosched, sn, dest_bank_ext, end, src1_bank_ext, src2_bank_ext,
		src0_bank_ext, count, is_signed, negative_src1, negative_src2,
		src0_bank, dest_bank, src1_bank, src2_bank, dest_n, src0_n,
		src1_n, src2_n;
};
static inline u64 sgx_enc_i32mad2(struct sgx_enc_i32mad2_fields f, int *bad)
{
	return 0xd000000000000000ULL | sgx_enc_put(f.pred, 56, 3, bad) |
	       sgx_enc_put(f.nosched, 54, 1, bad) |
	       sgx_enc_put(f.sn, 52, 2, bad) |
	       sgx_enc_put(f.dest_bank_ext, 51, 1, bad) |
	       sgx_enc_put(f.end, 50, 1, bad) |
	       sgx_enc_put(f.src1_bank_ext, 49, 1, bad) |
	       sgx_enc_put(f.src2_bank_ext, 48, 1, bad) |
	       sgx_enc_put(f.src0_bank_ext, 47, 1, bad) |
	       sgx_enc_put(f.count, 44, 3, bad) |
	       sgx_enc_put(f.is_signed, 41, 1, bad) |
	       sgx_enc_put(f.negative_src1, 40, 1, bad) |
	       sgx_enc_put(f.negative_src2, 39, 1, bad) |
	       sgx_enc_put(f.src0_bank, 34, 1, bad) |
	       sgx_enc_put(f.dest_bank, 32, 2, bad) |
	       sgx_enc_put(f.src1_bank, 30, 2, bad) |
	       sgx_enc_put(f.src2_bank, 28, 2, bad) |
	       sgx_enc_put(f.dest_n, 21, 7, bad) |
	       sgx_enc_put(f.src0_n, 14, 7, bad) |
	       sgx_enc_put(f.src1_n, 7, 7, bad) |
	       sgx_enc_put(f.src2_n, 0, 7, bad);
}

/* VTST: test, a predicate from an ALU result (bit 54, a don't-care in Vita3K's pattern, is its
 * nosched bit): 01001pppsKoydrceavttiizzmhhhnnbbkkffgggggggwlluuuujjjjjjjqqqqqqq */
struct sgx_enc_vtst_fields {
	u32 pred, skipinv, nosched, onceonly, syncstart, dest_ext, src1_neg,
		src1_ext, src2_ext, prec, src2_vscomp, rpt_count, sign_test,
		zero_test, test_crcomb_and, chan_cc, pdst_n, dest_bank,
		src1_bank, src2_bank, dest_n, test_wben, alu_sel, alu_op,
		src1_n, src2_n;
};
static inline u64 sgx_enc_vtst(struct sgx_enc_vtst_fields f, int *bad)
{
	return 0x4800000000000000ULL | sgx_enc_put(f.pred, 56, 3, bad) |
	       sgx_enc_put(f.skipinv, 55, 1, bad) |
	       sgx_enc_put(f.nosched, 54, 1, bad) |
	       sgx_enc_put(f.onceonly, 53, 1, bad) |
	       sgx_enc_put(f.syncstart, 52, 1, bad) |
	       sgx_enc_put(f.dest_ext, 51, 1, bad) |
	       sgx_enc_put(f.src1_neg, 50, 1, bad) |
	       sgx_enc_put(f.src1_ext, 49, 1, bad) |
	       sgx_enc_put(f.src2_ext, 48, 1, bad) |
	       sgx_enc_put(f.prec, 47, 1, bad) |
	       sgx_enc_put(f.src2_vscomp, 46, 1, bad) |
	       sgx_enc_put(f.rpt_count, 44, 2, bad) |
	       sgx_enc_put(f.sign_test, 42, 2, bad) |
	       sgx_enc_put(f.zero_test, 40, 2, bad) |
	       sgx_enc_put(f.test_crcomb_and, 39, 1, bad) |
	       sgx_enc_put(f.chan_cc, 36, 3, bad) |
	       sgx_enc_put(f.pdst_n, 34, 2, bad) |
	       sgx_enc_put(f.dest_bank, 32, 2, bad) |
	       sgx_enc_put(f.src1_bank, 30, 2, bad) |
	       sgx_enc_put(f.src2_bank, 28, 2, bad) |
	       sgx_enc_put(f.dest_n, 21, 7, bad) |
	       sgx_enc_put(f.test_wben, 20, 1, bad) |
	       sgx_enc_put(f.alu_sel, 18, 2, bad) |
	       sgx_enc_put(f.alu_op, 14, 4, bad) |
	       sgx_enc_put(f.src1_n, 7, 7, bad) |
	       sgx_enc_put(f.src2_n, 0, 7, bad);
}

/* VLDST: load and store: 111oopppsnmycrbakkkkddeetgffihjlqquuvvvvvvvwwwwwwwxxxxxxxzzzzzzz */
struct sgx_enc_vldst_fields {
	u32 op, pred, skipinv, nosched, moe_expand, sync_start, cache_ext,
		src0_bank_ext, src1_bank_ext, src2_bank_ext, mask_count,
		addr_mode, mode, dest_bank_primattr, range_enable, data_type,
		increment_or_decrement, src0_bank, cache_by_pass12, drc_sel,
		src1_bank, src2_bank, dest_n, src0_n, src1_n, src2_n;
};
static inline u64 sgx_enc_vldst(struct sgx_enc_vldst_fields f, int *bad)
{
	return 0xe000000000000000ULL | sgx_enc_put(f.op, 59, 2, bad) |
	       sgx_enc_put(f.pred, 56, 3, bad) |
	       sgx_enc_put(f.skipinv, 55, 1, bad) |
	       sgx_enc_put(f.nosched, 54, 1, bad) |
	       sgx_enc_put(f.moe_expand, 53, 1, bad) |
	       sgx_enc_put(f.sync_start, 52, 1, bad) |
	       sgx_enc_put(f.cache_ext, 51, 1, bad) |
	       sgx_enc_put(f.src0_bank_ext, 50, 1, bad) |
	       sgx_enc_put(f.src1_bank_ext, 49, 1, bad) |
	       sgx_enc_put(f.src2_bank_ext, 48, 1, bad) |
	       sgx_enc_put(f.mask_count, 44, 4, bad) |
	       sgx_enc_put(f.addr_mode, 42, 2, bad) |
	       sgx_enc_put(f.mode, 40, 2, bad) |
	       sgx_enc_put(f.dest_bank_primattr, 39, 1, bad) |
	       sgx_enc_put(f.range_enable, 38, 1, bad) |
	       sgx_enc_put(f.data_type, 36, 2, bad) |
	       sgx_enc_put(f.increment_or_decrement, 35, 1, bad) |
	       sgx_enc_put(f.src0_bank, 34, 1, bad) |
	       sgx_enc_put(f.cache_by_pass12, 33, 1, bad) |
	       sgx_enc_put(f.drc_sel, 32, 1, bad) |
	       sgx_enc_put(f.src1_bank, 30, 2, bad) |
	       sgx_enc_put(f.src2_bank, 28, 2, bad) |
	       sgx_enc_put(f.dest_n, 21, 7, bad) |
	       sgx_enc_put(f.src0_n, 14, 7, bad) |
	       sgx_enc_put(f.src1_n, 7, 7, bad) |
	       sgx_enc_put(f.src2_n, 0, 7, bad);
}

/* BR: branch: 11111ppps000e-----wynba00r----------------iloooooooooooooooooooo */
struct sgx_enc_br_fields {
	u32 pred, syncend, exception, pwait, sync_ext, nosched, br_monitor,
		save_link, br_type, any_inst, all_inst, br_off;
};
static inline u64 sgx_enc_br(struct sgx_enc_br_fields f, int *bad)
{
	return 0xf800000000000000ULL | sgx_enc_put(f.pred, 56, 3, bad) |
	       sgx_enc_put(f.syncend, 55, 1, bad) |
	       sgx_enc_put(f.exception, 51, 1, bad) |
	       sgx_enc_put(f.pwait, 45, 1, bad) |
	       sgx_enc_put(f.sync_ext, 44, 1, bad) |
	       sgx_enc_put(f.nosched, 43, 1, bad) |
	       sgx_enc_put(f.br_monitor, 42, 1, bad) |
	       sgx_enc_put(f.save_link, 41, 1, bad) |
	       sgx_enc_put(f.br_type, 38, 1, bad) |
	       sgx_enc_put(f.any_inst, 21, 1, bad) |
	       sgx_enc_put(f.all_inst, 20, 1, bad) |
	       sgx_enc_put(f.br_off, 0, 20, bad);
}

/* PHAS: a phase's end, the next phase and its wait:
 * 11111010s100eirc--matwwwppppppppbbnn--------xxxxxxoooooooddddddd */
struct sgx_enc_phas_fields {
	u32 sprvv, end, imm, src1_bank_ext, src2_bank_ext, mode, rate_hi,
		rate_lo_or_nosched, wait_cond, temp_count, src1_bank, src2_bank,
		exe_addr_high, src1_n_or_exe_addr_mid, src2_n_or_exe_addr_low;
};
static inline u64 sgx_enc_phas(struct sgx_enc_phas_fields f, int *bad)
{
	return 0xfa40000000000000ULL | sgx_enc_put(f.sprvv, 55, 1, bad) |
	       sgx_enc_put(f.end, 51, 1, bad) | sgx_enc_put(f.imm, 50, 1, bad) |
	       sgx_enc_put(f.src1_bank_ext, 49, 1, bad) |
	       sgx_enc_put(f.src2_bank_ext, 48, 1, bad) |
	       sgx_enc_put(f.mode, 45, 1, bad) |
	       sgx_enc_put(f.rate_hi, 44, 1, bad) |
	       sgx_enc_put(f.rate_lo_or_nosched, 43, 1, bad) |
	       sgx_enc_put(f.wait_cond, 40, 3, bad) |
	       sgx_enc_put(f.temp_count, 32, 8, bad) |
	       sgx_enc_put(f.src1_bank, 30, 2, bad) |
	       sgx_enc_put(f.src2_bank, 28, 2, bad) |
	       sgx_enc_put(f.exe_addr_high, 14, 6, bad) |
	       sgx_enc_put(f.src1_n_or_exe_addr_mid, 7, 7, bad) |
	       sgx_enc_put(f.src2_n_or_exe_addr_low, 0, 7, bad);
}

/* SMLSI: the register increments and limits of a repeat:
 * 11111010--01-n--ttttppppssssdrcieeeeeeeeaaaaaaaabbbbbbbbffffffff */
struct sgx_enc_smlsi_fields {
	u32 nosched, temp_limit, pa_limit, sa_limit, dest_inc_mode,
		src0_inc_mode, src1_inc_mode, src2_inc_mode, dest_inc, src0_inc,
		src1_inc, src2_inc;
};
static inline u64 sgx_enc_smlsi(struct sgx_enc_smlsi_fields f, int *bad)
{
	return 0xfa10000000000000ULL | sgx_enc_put(f.nosched, 50, 1, bad) |
	       sgx_enc_put(f.temp_limit, 44, 4, bad) |
	       sgx_enc_put(f.pa_limit, 40, 4, bad) |
	       sgx_enc_put(f.sa_limit, 36, 4, bad) |
	       sgx_enc_put(f.dest_inc_mode, 35, 1, bad) |
	       sgx_enc_put(f.src0_inc_mode, 34, 1, bad) |
	       sgx_enc_put(f.src1_inc_mode, 33, 1, bad) |
	       sgx_enc_put(f.src2_inc_mode, 32, 1, bad) |
	       sgx_enc_put(f.dest_inc, 24, 8, bad) |
	       sgx_enc_put(f.src0_inc, 16, 8, bad) |
	       sgx_enc_put(f.src1_inc, 8, 8, bad) |
	       sgx_enc_put(f.src2_inc, 0, 8, bad);
}

/* LIMM: a 32-bit immediate: 11111100sn10deiiiiiipppmmmmm--tt----uuuuuuuvvvvvvvvvvvvvvvvvvvvv */
struct sgx_enc_limm_fields {
	u32 skipinv, nosched, dest_bank_ext, end, pred, dest_bank, dest_n,
		value;
};
static inline u64 sgx_enc_limm(struct sgx_enc_limm_fields f, int *bad)
{
	return 0xfc20000000000000ULL | sgx_enc_put(f.skipinv, 55, 1, bad) |
	       sgx_enc_put(f.nosched, 54, 1, bad) |
	       sgx_enc_put(f.dest_bank_ext, 51, 1, bad) |
	       sgx_enc_put(f.end, 50, 1, bad) |
	       sgx_enc_put(f.value >> 26, 44, 6, bad) |
	       sgx_enc_put(f.pred, 41, 3, bad) |
	       sgx_enc_put((f.value >> 21) & 0x1f, 36, 5, bad) |
	       sgx_enc_put(f.dest_bank, 32, 2, bad) |
	       sgx_enc_put(f.dest_n, 21, 7, bad) |
	       sgx_enc_put(f.value & 0x1fffff, 0, 21, bad);
}

/* The flow-control group (BR's 11111ppps000 head) beside BR: bits 40..38 the operation. */
static inline u64 sgx_enc_nop(u32 nosched, u32 end, int *bad)
{
	return 0xf800014000000000ULL | sgx_enc_put(end, 50, 1, bad) |
	       sgx_enc_put(nosched, 43, 1, bad);
}
static inline u64 sgx_enc_ret(u32 pred, int *bad)
{
	return 0xf800008000000000ULL | sgx_enc_put(pred, 56, 3, bad);
}
/* SETL and SAVL: the link register from and to a temporary. */
static inline u64 sgx_enc_setl(u32 src_n, int *bad)
{
	return 0xf80000c000000000ULL | sgx_enc_put(src_n, 7, 7, bad);
}
static inline u64 sgx_enc_savl(u32 dest_n, int *bad)
{
	return 0xf800010000000000ULL | sgx_enc_put(dest_n, 21, 7, bad);
}

/* IDF and WDF: mark the outstanding accesses on data counter drc, and wait for them. */
static inline u64 sgx_enc_idf(u32 drc, int *bad)
{
	return 0xf820000000000000ULL | sgx_enc_put(drc, 32, 2, bad);
}
static inline u64 sgx_enc_wdf(u32 drc, u32 nosched, int *bad)
{
	return 0xf920000000000000ULL | sgx_enc_put(nosched, 43, 1, bad) |
	       sgx_enc_put(drc, 32, 2, bad);
}

/* LOCK and RELEASE of a hardware mutex, and SETM, a monitor's set. */
static inline u64 sgx_enc_lock(u32 mutex, u32 release, int *bad)
{
	return 0xfd20000000000000ULL | sgx_enc_put(mutex, 4, 4, bad) |
	       sgx_enc_put(release, 0, 1, bad);
}
static inline u64 sgx_enc_setm(u32 monitor, int *bad)
{
	return 0xfa20000000000000ULL | sgx_enc_put(monitor, 0, 4, bad);
}

/*
 * LDR and STR: a control register by its index (the byte offset / 4, 18 bits) into or from a
 * register, or by an index in a register (the indirect forms). dest_pa: the destination is a
 * primary attribute, else a temporary. src: a source 1/2 operand's bank, extension and number;
 * short_pred: STR's always, p0, p1, !p0.
 */
static inline u64 sgx_enc_ldr(u32 dest_pa, u32 dest_n, u32 index, u32 drc,
			      int *bad)
{
	return 0xfe21000000000000ULL | sgx_enc_put(dest_pa, 39, 1, bad) |
	       sgx_enc_put(index >> 14, 34, 4, bad) |
	       sgx_enc_put(drc, 32, 2, bad) | 2ULL << 28 |
	       sgx_enc_put(dest_n, 21, 7, bad) |
	       sgx_enc_put((index >> 7) & 0x7f, 14, 7, bad) |
	       sgx_enc_put(index & 0x7f, 0, 7, bad);
}
static inline u64 sgx_enc_str(u32 short_pred, u32 src_bank, u32 src_ext,
			      u32 src_n, u32 index, int *bad)
{
	return 0xfe29000000000000ULL | sgx_enc_put(src_ext, 49, 1, bad) |
	       sgx_enc_put(short_pred, 41, 2, bad) |
	       sgx_enc_put(index >> 14, 34, 4, bad) |
	       sgx_enc_put(src_bank, 30, 2, bad) | 2ULL << 28 |
	       sgx_enc_put((index >> 7) & 0x7f, 14, 7, bad) |
	       sgx_enc_put(src_n, 7, 7, bad) |
	       sgx_enc_put(index & 0x7f, 0, 7, bad);
}
static inline u64 sgx_enc_ldr_indirect(u32 dest_pa, u32 dest_n, u32 drc,
				       u32 index_bank, u32 index_n, int *bad)
{
	return 0xfe20000000000000ULL | sgx_enc_put(dest_pa, 39, 1, bad) |
	       sgx_enc_put(drc, 32, 2, bad) |
	       sgx_enc_put(index_bank, 28, 2, bad) |
	       sgx_enc_put(dest_n, 21, 7, bad) |
	       sgx_enc_put(index_n, 0, 7, bad);
}
static inline u64 sgx_enc_str_indirect(u32 src_bank, u32 src_ext, u32 src_n,
				       u32 index_bank, u32 index_n, int *bad)
{
	return 0xfe28000000000000ULL | sgx_enc_put(src_ext, 49, 1, bad) |
	       sgx_enc_put(src_bank, 30, 2, bad) |
	       sgx_enc_put(index_bank, 28, 2, bad) |
	       sgx_enc_put(src_n, 7, 7, bad) | sgx_enc_put(index_n, 0, 7, bad);
}

/*
 * EMIT to the PDS: a task for the data mover, its sources in register pairs (task, PDS words,
 * IR0), the 14-bit sideband split over three fields.
 */
static inline u64 sgx_enc_emitpds(u32 task_pair, u32 pds_pair, u32 ir0_pair,
				  u32 sideband, int *bad)
{
	return 0xfb20000000000000ULL | 2ULL << 46 | 1ULL << 45 |
	       1ULL << 44 | sgx_enc_put(sideband >> 12, 54, 2, bad) |
	       sgx_enc_put((sideband >> 6) & 0x3f, 35, 6, bad) |
	       sgx_enc_put(sideband & 0x3f, 22, 6, bad) |
	       sgx_enc_put(task_pair, 14, 7, bad) |
	       sgx_enc_put(pds_pair, 7, 7, bad) |
	       sgx_enc_put(ir0_pair, 0, 7, bad);
}

/* The vertex program's end: the compiler's emitvtx.end of the vertex's outputs. */
#define SGXD_USSE_EMITVTX_END 0xfb275000a0200000ULL

#endif
