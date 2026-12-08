// SPDX-License-Identifier: GPL-2.0-only
/*
 * psp2sgx: what the GPU holds when a job fails.
 *
 * The registers a bare-metal probe read on the DevKit: every event status
 * view, each core's USSE task and memory write counters and the BIF fault
 * registers, then the full dump of every bank, once.  Everything is logged
 * as a warning: Android lowers the console level to 4 during boot.
 */
#include <linux/delay.h>
#include <linux/moduleparam.h>

#include "psp2sgx_drv.h"

/* core registers the bare-metal probe read */
#define SGX_USE0_SERV_EVENT		0x0b10	/* USSE tasks started */
#define SGX_PDS_EVDM_PC_BASE		0x0b2c	/* last event program's code address >> 2 */
#define SGX_EMU_MEM_WRITE		0x0ebc	/* memory writes issued */
#define SGX_MASTER_BIF_INT_STAT		0x4c04
#define SGX_MASTER_BIF_FAULT		0x4c08

void psp2sgx_diag_dump(struct psp2sgx_device *sgx, const char *why, struct psp2sgx_vm *vm,
		       struct psp2sgx_vm *prev)
{
	u32 c0 = SGX_CORE_BANK(0);
	/* the GPU may still be running: write back, drop nothing */
	int flush = psp2sgx_hw_slc_writeback(sgx);
	unsigned int n;

	rmb();
	dev_warn(sgx->dev, "diag %s: SLC flush %s, host enable %#x\n",
		 why, flush ? "TIMED OUT" : "ok", sgx_read(sgx, SGX_MASTER_EVENT_HOST_ENABLE));
	dev_warn(sgx->dev, "diag %s: EVENT_STATUS bank0 %08x master %08x cores %08x %08x %08x %08x; STATUS2 bank0 %08x core0 %08x\n",
		 why, sgx_read(sgx, SGX_EVENT_STATUS), sgx_read(sgx, SGX_MASTER_EVENT_STATUS),
		 sgx_read(sgx, SGX_CORE_BANK(0) + SGX_EVENT_STATUS),
		 sgx_read(sgx, SGX_CORE_BANK(1) + SGX_EVENT_STATUS),
		 sgx_read(sgx, SGX_CORE_BANK(2) + SGX_EVENT_STATUS),
		 sgx_read(sgx, SGX_CORE_BANK(3) + SGX_EVENT_STATUS),
		 sgx_read(sgx, SGX_EVENT_STATUS2), sgx_read(sgx, c0 + SGX_EVENT_STATUS2));
	for (n = 0; n < 4; n++)
		dev_warn(sgx->dev, "diag %s: core %u USSE tasks %08x memory writes %08x event program %08x (%08x)\n",
			 why, n, sgx_read(sgx, SGX_CORE_BANK(n) + SGX_USE0_SERV_EVENT),
			 sgx_read(sgx, SGX_CORE_BANK(n) + SGX_EMU_MEM_WRITE),
			 sgx_read(sgx, SGX_CORE_BANK(n) + SGX_PDS_EVDM_PC_BASE),
			 sgx_read(sgx, SGX_CORE_BANK(n) + SGX_PDS_EVDM_PC_BASE) << 2);
	dev_warn(sgx->dev, "diag %s: BIF int/fault cores %08x/%08x %08x/%08x %08x/%08x %08x/%08x master %08x/%08x; SLC status %08x\n",
		 why, sgx_read(sgx, c0 + SGX_BIF_INT_STAT), sgx_read(sgx, c0 + SGX_BIF_FAULT),
		 sgx_read(sgx, SGX_CORE_BANK(1) + SGX_BIF_INT_STAT),
		 sgx_read(sgx, SGX_CORE_BANK(1) + SGX_BIF_FAULT),
		 sgx_read(sgx, SGX_CORE_BANK(2) + SGX_BIF_INT_STAT),
		 sgx_read(sgx, SGX_CORE_BANK(2) + SGX_BIF_FAULT),
		 sgx_read(sgx, SGX_CORE_BANK(3) + SGX_BIF_INT_STAT),
		 sgx_read(sgx, SGX_CORE_BANK(3) + SGX_BIF_FAULT),
		 sgx_read(sgx, SGX_MASTER_BIF_INT_STAT), sgx_read(sgx, SGX_MASTER_BIF_FAULT),
		 sgx_read(sgx, SGX_MASTER_SLC_EVENT_STATUS));
	/* the debug bus words Sony's lockup classification reads, as
	 * SGXDumpDebugState selects them (the other driver for this GPU reads
	 * all 109 the same way): 0x25 (PERF_TA_2, bit 4 MTE_CLIP_BARY), 0x27
	 * (0xa230 for a core stuck in the clipper); the selects put back */
	for (n = 0; n < PSP2SGX_NUM_CORES; n++) {
		const u32 bank = SGX_CORE_BANK(n);
		const u32 s78 = sgx_read(sgx, bank + 0x78), s90 = sgx_read(sgx, bank + 0x90);
		const u32 s94 = sgx_read(sgx, bank + 0x94);
		static const u8 ids[] = { 0x25, 0x27 };
		u32 word[ARRAY_SIZE(ids)];
		unsigned int i;

		sgx_write(sgx, bank + 0x78, 1);
		for (i = 0; i < ARRAY_SIZE(ids); i++) {
			const u32 sel = ids[i] | (u32)ids[i] << 16;

			sgx_write(sgx, bank + 0x90, sel | 0x08000000);
			sgx_write(sgx, bank + 0x94, sel | 0x18001000);
			word[i] = sgx_read(sgx, bank + 0x70);
		}
		sgx_write(sgx, bank + 0x90, s90);
		sgx_write(sgx, bank + 0x94, s94);
		sgx_write(sgx, bank + 0x78, s78);
		dev_warn(sgx->dev, "diag %s: core %u debug bus 0x25 %08x 0x27 %08x; CLKGATESTATUS %08x\n",
			 why, n, word[0], word[1], sgx_read(sgx, bank + 0x0008));
	}
	for (n = 0; n < PSP2SGX_NUM_CORES; n++) {
		u32 fault = sgx_read(sgx, SGX_CORE_BANK(n) + SGX_BIF_FAULT) & 0xfffff000;

		u32 start = 0, size = 0;

		if (!(sgx_read(sgx, SGX_CORE_BANK(n) + SGX_BIF_INT_STAT) & 0x3fff))
			continue;
		if (vm) {
			if (!psp2sgx_vm_node_at(vm, fault, &start, &size))
				start = size = 0;
			dev_warn(sgx->dev, "diag %s: core %u fault at %08x: PTE %08x, mapping %08x + %x in the stopped job's address space\n",
				 why, n, fault, psp2sgx_vm_pte_read(vm, fault), start, size);
		}
		/* a fault the job before left (its primitives still in a core) is in its own */
		if (prev && prev != vm) {
			if (!psp2sgx_vm_node_at(prev, fault, &start, &size))
				start = size = 0;
			dev_warn(sgx->dev, "diag %s: core %u fault at %08x: PTE %08x, mapping %08x + %x in the address space of the job before\n",
				 why, n, fault, psp2sgx_vm_pte_read(prev, fault), start, size);
		}
	}
	dev_warn(sgx->dev, "diag %s: directories %08x %08x\n", why,
		 sgx_read(sgx, SGX_BIF_DIR_LIST_BASE(0)), sgx_read(sgx, SGX_BIF_DIR_LIST_BASE(7)));
	dev_warn(sgx->dev, "diag %s: 2D unit status %08x requests %08x clock %#x directory %08x\n",
		 why, sgx_read(sgx, SGX_MASTER_PTLA_STATUS), sgx_read(sgx, SGX_MASTER_PTLA_REQUEST),
		 sgx_read(sgx, SGX_MASTER_CLKGATECTL2), sgx_read(sgx, SGX_BIF_DIR_LIST_BASE(1)));
}
