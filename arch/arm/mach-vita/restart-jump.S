/* SPDX-License-Identifier: GPL-2.0 */
#include <linux/linkage.h>
#include <asm/assembler.h>

	.arch	armv7-a
	.pushsection	.idmap.text, "ax"
	.arm
/*
 * vita_bootloader_jump(entry, magic, reason, resume), from the identity map with the caches
 * off: the MMU off, then the boot loader's _start with r1 to r3 as given (restart.c). r0 is
 * unused: the boot loader keeps its own copy of what the loader gave it.
 */
ENTRY(vita_bootloader_jump)
	mrc	p15, 0, ip, c1, c0, 0
	bic	ip, ip, #1			@ SCTLR.M
	bic	ip, ip, #1 << 30		@ SCTLR.TE: the boot loader is ARM code
	mcr	p15, 0, ip, c1, c0, 0
	isb
	mov	ip, r0
	mov	r0, #0
	bx	ip
ENDPROC(vita_bootloader_jump)
	.popsection
