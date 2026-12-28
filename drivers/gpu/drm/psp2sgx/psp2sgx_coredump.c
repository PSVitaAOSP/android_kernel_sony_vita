// SPDX-License-Identifier: GPL-2.0-only
/*
 * psp2sgx: a GPU core dump when a job fails or the microkernel stops, as a
 * devcoredump (/sys/class/devcoredump/devcdN/data, kept five minutes or
 * until something is written to it).  device/sony/vita/tools/sgxdump.py
 * reads it.
 *
 * A header, then sections: a 16-byte name, the size of its bytes and a base
 * (a GPU address, or what the section says), then the bytes; little endian,
 * every size a multiple of four.
 *   regs     {offset, value} pairs: the registers SceGpuEs4's debug dump
 *            reads, in the master, bank 0 and each core
 *   mk       the microkernel's region up to the code in use (base SGX_MK_VA)
 *   mkpt     its page table
 *   list     the stopped job's list: {op, reg, mask, value} each (base: its
 *            code's window index)
 *   listvar  which of those take their value from the data slot (a bitmap)
 *   jobs     the jobs published and not signalled: {seqno, done count}
 *   vmmap    the current address space's mappings: {start, size}
 *   pd       its page directory
 *   pt       each page table it has (base: the address the table maps)
 */
#include <linux/devcoredump.h>
#include <linux/ktime.h>
#include <linux/vmalloc.h>

#include "psp2sgx_drv.h"
#include "psp2sgx_regdump.h"

#define DUMP_MAGIC	"SGXCORE1"

struct dump_header {
	char magic[8];
	u32 version, sections;
	char why[64];
	u64 time_ns;
};

struct dump_section {
	char name[16];
	u32 size, base;
};

struct dump {
	u8 *buf;
	size_t len, cap;
	u32 sections;
};

static void *section(struct dump *d, const char *name, u32 size, u32 base)
{
	struct dump_section *s;

	if (d->len + sizeof(*s) + size > d->cap)
		return NULL;
	s = (void *)(d->buf + d->len);
	strscpy_pad(s->name, name, sizeof(s->name));
	s->size = size;
	s->base = base;
	d->len += sizeof(*s) + size;
	d->sections++;
	return s + 1;
}

static u32 *put_regs(struct psp2sgx_device *sgx, u32 *p, u32 bank, const u16 *regs, u32 n)
{
	u32 i;

	for (i = 0; i < n; i++) {
		*p++ = bank + regs[i];
		*p++ = sgx_read(sgx, bank + regs[i]);
	}
	return p;
}

void psp2sgx_coredump(struct psp2sgx_device *sgx, const char *why,
		      const struct psp2sgx_dump_extra *x)
{
	const u32 nregs = ARRAY_SIZE(psp2sgx_dump_master) +
			  (PSP2SGX_NUM_CORES + 1) * ARRAY_SIZE(psp2sgx_dump_core);
	struct psp2sgx_vm *vm = x && x->vm ? x->vm : sgx->current_vm;
	u32 mk_bytes = SGX_MK_CODE + min(sgx->mk_code_used, SGX_MK_CODE_MAX) * 8;
	u32 tables = 0, nodes = 0, n, *p;
	struct dump_header *h;
	struct drm_mm_node *node;
	struct dump d = { };

	if (vm) {
		mutex_lock(&vm->lock);
		for (n = 0; n < SGX_MMU_ENTRIES; n++)
			tables += !!vm->pt[n];
		drm_mm_for_each_node(node, &vm->mm)
			nodes++;
	}
	tables += sgx->pb.npde;
	d.cap = sizeof(*h) + (14 + sgx->pb.npde) * sizeof(struct dump_section) + nregs * 8 +
		mk_bytes + SGX_MMU_PAGE_SIZE * (2 + tables) + nodes * 8 +
		(x ? x->nops * 16 + BITS_TO_LONGS(x->nops) * sizeof(long) + x->njobs * 8 +
		 x->prev_nops * 16 + BITS_TO_LONGS(x->prev_nops) * sizeof(long) : 0);
	d.buf = vzalloc(d.cap);
	if (!d.buf) {
		if (vm)
			mutex_unlock(&vm->lock);
		dev_err(sgx->dev, "no memory for a GPU core dump of %zu bytes\n", d.cap);
		return;
	}
	h = (void *)d.buf;
	memcpy(h->magic, DUMP_MAGIC, sizeof(h->magic));
	h->version = 1;
	strscpy_pad(h->why, why, sizeof(h->why));
	h->time_ns = ktime_get_ns();
	d.len = sizeof(*h);

	p = section(&d, "regs", nregs * 8, 0);
	if (p) {
		p = put_regs(sgx, p, 0, psp2sgx_dump_master, ARRAY_SIZE(psp2sgx_dump_master));
		p = put_regs(sgx, p, 0, psp2sgx_dump_core, ARRAY_SIZE(psp2sgx_dump_core));
		for (n = 0; n < PSP2SGX_NUM_CORES; n++)
			p = put_regs(sgx, p, SGX_CORE_BANK(n), psp2sgx_dump_core,
				     ARRAY_SIZE(psp2sgx_dump_core));
	}
	p = section(&d, "mk", mk_bytes, SGX_MK_VA);
	if (p)
		memcpy(p, sgx->mk.region, mk_bytes);
	p = section(&d, "mkpt", SGX_MMU_PAGE_SIZE, SGX_MK_VA);
	if (p)
		memcpy(p, sgx->mk.pt, SGX_MMU_PAGE_SIZE);
	if (x && x->ops) {
		p = section(&d, "list", x->nops * 16, x->entry);
		for (n = 0; p && n < x->nops; n++) {
			*p++ = x->ops[n].op;
			*p++ = x->ops[n].reg;
			*p++ = x->ops[n].mask;
			*p++ = x->ops[n].value;
		}
		p = section(&d, "listvar", BITS_TO_LONGS(x->nops) * sizeof(long), x->nops);
		if (p)
			memcpy(p, x->var, BITS_TO_LONGS(x->nops) * sizeof(long));
	}
	if (x && x->prev_ops) {
		p = section(&d, "prevlist", x->prev_nops * 16, x->prev_entry);
		for (n = 0; p && n < x->prev_nops; n++) {
			*p++ = x->prev_ops[n].op;
			*p++ = x->prev_ops[n].reg;
			*p++ = x->prev_ops[n].mask;
			*p++ = x->prev_ops[n].value;
		}
		p = section(&d, "prevvar", BITS_TO_LONGS(x->prev_nops) * sizeof(long),
			    x->prev_nops);
		if (p)
			memcpy(p, x->prev_var, BITS_TO_LONGS(x->prev_nops) * sizeof(long));
	}
	if (x && x->jobs) {
		p = section(&d, "jobs", x->njobs * 8, 0);
		if (p)
			memcpy(p, x->jobs, x->njobs * 8);
	}
	if (vm) {
		p = section(&d, "vmmap", nodes * 8, 0);
		drm_mm_for_each_node(node, &vm->mm) {
			if (!p)
				break;
			*p++ = node->start;
			*p++ = node->size;
		}
		p = section(&d, "pd", SGX_MMU_PAGE_SIZE, vm->pd_dma);
		if (p)
			memcpy(p, vm->pd, SGX_MMU_PAGE_SIZE);
		for (n = 0; n < SGX_MMU_ENTRIES; n++) {
			if (!vm->pt[n])
				continue;
			p = section(&d, "pt", SGX_MMU_PAGE_SIZE, n << SGX_MMU_PDE_SHIFT);
			if (p)
				memcpy(p, vm->pt[n], SGX_MMU_PAGE_SIZE);
		}
		/* the parameter buffer's, every address space's */
		for (n = 0; n < sgx->pb.npde; n++) {
			if (!sgx->pb.pt[n])
				continue;
			p = section(&d, "pt", SGX_MMU_PAGE_SIZE,
				    PSP2SGX_SCENE_BASE + (n << SGX_MMU_PDE_SHIFT));
			if (p)
				memcpy(p, sgx->pb.pt[n], SGX_MMU_PAGE_SIZE);
		}
		mutex_unlock(&vm->lock);
	}
	h->sections = d.sections;
	dev_err(sgx->dev, "GPU core dump (%s): %zu bytes in /sys/class/devcoredump\n", why, d.len);
	dev_coredumpv(sgx->dev, d.buf, d.len, GFP_KERNEL);
}
