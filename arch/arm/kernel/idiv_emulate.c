// SPDX-License-Identifier: GPL-2.0
/*
 * SDIV and UDIV for userspace on ARMv7 cores without the integer divide
 * extension (Cortex-A9, Cortex-A8): they take the undefined instruction
 * exception, and this does the division as the hardware would. Libraries
 * built for later cores (ARMv7VE, or AArch32 code from ARMv8 devices) use
 * these instructions even though the armeabi-v7a ABI does not include them.
 *
 * As on ARMv7-A, a division by zero gives 0 and INT_MIN / -1 gives INT_MIN.
 * Each emulated instruction counts as a perf emulation fault. HWCAP_IDIVA
 * and HWCAP_IDIVT stay clear, so code that checks for them keeps its own
 * division.
 */

#include <linux/init.h>
#include <linux/perf_event.h>
#include <linux/ptrace.h>

#include <asm/hwcap.h>
#include <asm/opcodes.h>
#include <asm/traps.h>

#define IDIV_UNSIGNED	BIT(21)		/* UDIV in both encodings */

/* bad: the registers whose use is UNPREDICTABLE, PC and in Thumb SP */
static int idiv_do(struct pt_regs *regs, u32 instr, unsigned int rd, unsigned int rn,
		   unsigned int rm, u32 bad)
{
	u32 n, m;

	if ((BIT(rd) | BIT(rn) | BIT(rm)) & bad)
		return 1;
	n = regs->uregs[rn];
	m = regs->uregs[rm];
	if (!m)
		regs->uregs[rd] = 0;
	else if (instr & IDIV_UNSIGNED)
		regs->uregs[rd] = n / m;
	else if (n == 0x80000000 && m == 0xffffffff)
		regs->uregs[rd] = n;
	else
		regs->uregs[rd] = (s32)n / (s32)m;
	return 0;
}

/* cond 0111 0U01 dddd 1111 mmmm 0001 nnnn */
static int idiv_arm(struct pt_regs *regs, unsigned int instr)
{
	perf_sw_event(PERF_COUNT_SW_EMULATION_FAULTS, 1, regs, regs->ARM_pc);

	switch (arm_check_condition(instr, regs->ARM_cpsr)) {
	case ARM_OPCODE_CONDTEST_FAIL:
		break;
	case ARM_OPCODE_CONDTEST_PASS:
		if (idiv_do(regs, instr, (instr >> 16) & 0xf, instr & 0xf, (instr >> 8) & 0xf,
			    BIT(15)))
			return 1;
		break;
	default:
		return 1;
	}
	regs->ARM_pc += 4;
	return 0;
}

/* 1111 1011 1U01 nnnn  1111 dddd 1111 mmmm, the two halfwords composed */
static int idiv_thumb(struct pt_regs *regs, unsigned int instr)
{
	u32 cpsr = regs->ARM_cpsr;

	perf_sw_event(PERF_COUNT_SW_EMULATION_FAULTS, 1, regs, regs->ARM_pc);

	/* in an IT block the condition is ITSTATE<7:4> */
	if ((cpsr & PSR_IT_MASK) &&
	    arm_check_condition((cpsr & 0xf000) << 16, cpsr) == ARM_OPCODE_CONDTEST_FAIL) {
		/* not executed */
	} else if (idiv_do(regs, instr, (instr >> 8) & 0xf, (instr >> 16) & 0xf, instr & 0xf,
			   BIT(13) | BIT(15))) {
		return 1;
	}
	if (cpsr & PSR_IT_MASK)
		regs->ARM_cpsr = it_advance(cpsr);
	regs->ARM_pc += 4;
	return 0;
}

static struct undef_hook idiv_hooks[] = {
	{
		.instr_mask	= 0x0fd0f0f0,
		.instr_val	= 0x0710f010,
		.cpsr_mask	= MODE_MASK | PSR_T_BIT,
		.cpsr_val	= USR_MODE,
		.fn		= idiv_arm,
	},
	{
		.instr_mask	= 0xffd0f0f0,
		.instr_val	= 0xfb90f0f0,
		.cpsr_mask	= MODE_MASK | PSR_T_BIT,
		.cpsr_val	= USR_MODE | PSR_T_BIT,
		.fn		= idiv_thumb,
	},
};

static int __init idiv_emulation_init(void)
{
	/* cores with the extension never trap these */
	if ((elf_hwcap & (HWCAP_IDIVA | HWCAP_IDIVT)) == (HWCAP_IDIVA | HWCAP_IDIVT))
		return 0;
	register_undef_hook(&idiv_hooks[0]);
	register_undef_hook(&idiv_hooks[1]);
	pr_info("Registered SDIV/UDIV emulation handler\n");
	return 0;
}
late_initcall(idiv_emulation_init);
