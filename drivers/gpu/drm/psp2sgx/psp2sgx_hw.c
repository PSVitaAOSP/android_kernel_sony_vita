// SPDX-License-Identifier: GPL-2.0-only
/*
 * psp2sgx: power, start-up, initialisation, caches and the kick.
 *
 * The sequences are those a bare-metal SGX probe ran on the DevKit, which
 * in turn replay what SceGpuEs4 and gpuinit_es4 write on a genuine resume
 * (an MMIO trace).  Anything the probe did not run is marked as such.
 */
#include <linux/delay.h>
#include <linux/iopoll.h>

#include "psp2sgx_drv.h"

/*
 * The GPU power domain belongs to the secure world: SceGpuEs4 switches it
 * with SMC 0x110 (bus 0 = GPU, 1 = start, 0 = stop), and the monitor then
 * programs the Pervasive reset and gate registers.  Whether the monitor is
 * still resident depends on how Linux was started, so the device tree says
 * whether to call it (sony,power-smc).
 */
static u32 psp2sgx_smc_bus(u32 service, u32 bus, u32 command)
{
	register u32 r0 asm("r0") = bus;
	register u32 r1 asm("r1") = command;
	register u32 r12 asm("r12") = service;

	asm volatile(".arch_extension sec\n\tsmc #0"
		     : "+r"(r0) : "r"(r1), "r"(r12) : "r2", "r3", "memory");
	return r0;
}


/*
 * SceGpuEs4's SGXStart after the power-up: master clocks and SLC set-up,
 * master soft reset with the BIF set up during it, core clock gating.  The
 * genuine resume writes exactly these before its first SGX read; any read
 * before them hangs the bus.  Its delays are 100 SGX clocks.
 */
static void psp2sgx_start(struct psp2sgx_device *sgx)
{
	/* the master hands work to every core (the count less one; Sony's) */
	sgx_write(sgx, SGX_MASTER_CORE, PSP2SGX_NUM_CORES - 1);
	sgx_write(sgx, SGX_MASTER_CLKGATECTL2, 0x2a9);
	sgx_write(sgx, SGX_MASTER_CLKGATECTL, 0xaa);
	sgx_write(sgx, SGX_MASTER_SOFT_RESET, 0x7ff);
	wmb();
	udelay(10);
	sgx_write(sgx, SGX_MASTER_BIF_CTRL, 0);
	sgx_write(sgx, 0x4d00, 0x4c800);
	sgx_write(sgx, 0x4d04, 0x4000000);
	wmb();
	udelay(10);
	sgx_write(sgx, SGX_MASTER_SOFT_RESET, 0);
	wmb();
	udelay(10);
	sgx_write(sgx, SGX_CLKGATECTL, 0x2aaaaa);
	sgx_write(sgx, SGX_CLKGATECTL2, 0xa8a8aaa);
	wmb();
	udelay(10);
}

int psp2sgx_hw_power_on(struct psp2sgx_device *sgx)
{
	if (sgx->power_smc >= 0) {
		u32 ret = psp2sgx_smc_bus(sgx->power_smc, sgx->power_smc_bus, 1);

		if (ret)
			dev_warn(sgx->dev, "power SMC returned %#x\n", ret);
		/* not measured; the probe waited far longer for other reasons */
		usleep_range(1000, 2000);
	}
	psp2sgx_start(sgx);
	sgx->core_id = sgx_read(sgx, SGX_CORE_ID);
	sgx->core_revision = sgx_read(sgx, SGX_CORE_REVISION);
	return 0;
}

/*
 * A restart after a lockup, as SceGpuEs4's lockup thread does it (SGXStart(dev, 1) from
 * 0x81005A50): the start sequence's soft resets again, the power domain left on
 */
void psp2sgx_hw_restart(struct psp2sgx_device *sgx)
{
	sgx_write(sgx, SGX_EVENT_HOST_ENABLE, 0);
	sgx_write(sgx, SGX_EVENT_HOST_ENABLE2, 0);
	psp2sgx_start(sgx);
}

void psp2sgx_hw_power_off(struct psp2sgx_device *sgx)
{
	sgx_write(sgx, SGX_EVENT_HOST_ENABLE, 0);
	sgx_write(sgx, SGX_EVENT_HOST_ENABLE2, 0);
	if (sgx->power_smc >= 0)
		psp2sgx_smc_bus(sgx->power_smc, sgx->power_smc_bus, 0);
}

static int poll_bits(struct psp2sgx_device *sgx, u32 reg, u32 bits, u32 *seen)
{
	u32 v;
	int err;

	err = readl_poll_timeout_atomic(sgx->regs + reg, v, (v & bits) == bits,
					1, 1000);
	if (seen)
		*seen = v;
	return err;
}

/*
 * One SLC request, acknowledged in MASTER_SLC_EVENT_STATUS.  The bit is
 * cleared before the request as well: one left set would end the wait at
 * once, with the request still going.  slc_lock keeps two requests
 * from taking each other's bits.
 */
static int slc_request(struct psp2sgx_device *sgx, u32 ctrl, u32 value, u32 event)
{
	int err;

	spin_lock(&sgx->slc_lock);
	sgx_write(sgx, SGX_MASTER_SLC_EVENT_CLEAR, event);
	sgx_write(sgx, ctrl, value);
	err = poll_bits(sgx, SGX_MASTER_SLC_EVENT_STATUS, event, NULL);
	sgx_write(sgx, SGX_MASTER_SLC_EVENT_CLEAR, event);
	spin_unlock(&sgx->slc_lock);
	return err;
}

/*
 * Write the SLC's dirty lines back and drop every line.  Only while no
 * render is going: an invalidate drops the stores of a unit that is
 * running (seen on the DevKit).
 */
int psp2sgx_hw_slc_flush(struct psp2sgx_device *sgx)
{
	int err;

	err = slc_request(sgx, SGX_MASTER_SLC_CTRL_FLUSH, SGX_SLC_FLUSH_ALL,
			  SGX_SLC_EVENT_FLUSH);
	if (err)
		return err;
	return slc_request(sgx, SGX_MASTER_SLC_CTRL_INVAL, SGX_SLC_INVAL_ALL,
			   SGX_SLC_EVENT_INVAL);
}

/*
 * Write the dirty lines back and keep them: what the GPU stored reaches
 * memory only this way, a render's pixels included.
 */
int psp2sgx_hw_slc_writeback(struct psp2sgx_device *sgx)
{
	return slc_request(sgx, SGX_MASTER_SLC_CTRL_FLUSH, SGX_SLC_FLUSH_ALL,
			   SGX_SLC_EVENT_FLUSH);
}

void psp2sgx_dir_slots_reset(struct psp2sgx_device *sgx)
{
	unsigned int i;

	for (i = 0; i < PSP2SGX_VM_SLOTS; i++) {
		psp2sgx_vm_put(sgx->dir_slots[i].vm);
		sgx->dir_slots[i].vm = NULL;
		sgx->dir_slots[i].tlb_gen = 0;
		sgx->dir_slots[i].last_seq = 0;
	}
}

/* Point every requestor at vm's page directory and drop the BIF's TLBs. */
void psp2sgx_hw_set_vm(struct psp2sgx_device *sgx, struct psp2sgx_vm *vm)
{
	unsigned int n;
	u32 kpd = sgx->kernel_vm ? sgx->kernel_vm->pd_dma : vm->pd_dma;

	psp2sgx_dir_slots_reset(sgx);
	if (sgx->mk.state)
		WRITE_ONCE(sgx->mk.state[SGX_MK_BIF_BANK0], 0x00010007u);
	sgx->last_use_xvm_valid = false;
	if (sgx->current_vm != vm) {
		psp2sgx_vm_put(sgx->current_vm);
		sgx->current_vm = psp2sgx_vm_get(vm);
	}
	if (sgx->ptla_vm != vm) {
		psp2sgx_vm_put(sgx->ptla_vm);
		sgx->ptla_vm = psp2sgx_vm_get(vm);
	}
	sgx->current_tlb_gen = 0;
	sgx_write(sgx, SGX_BIF_DIR_LIST_BASE(0), vm->pd_dma);
	sgx_write(sgx, SGX_BIF_DIR_LIST_BASE(1), vm->pd_dma);
	sgx_write(sgx, SGX_BIF_DIR_LIST_BASE(7), kpd);
	sgx_write(sgx, SGX_BIF_BANK0, 0x00010007u);
	sgx_write(sgx, SGX_BIF_CTRL_INVAL, 0);
	sgx_write(sgx, SGX_BIF_CTRL_INVAL, SGX_BIF_CTRL_INVAL_ALL);
	sgx_write(sgx, SGX_MASTER_BIF_CTRL + SGX_BIF_DIR_LIST_BASE(0) - 0x0c00, vm->pd_dma);
	sgx_write(sgx, SGX_MASTER_BIF_CTRL + SGX_BIF_DIR_LIST_BASE(1) - 0x0c00, vm->pd_dma);
	sgx_write(sgx, SGX_MASTER_BIF_CTRL + SGX_BIF_DIR_LIST_BASE(7) - 0x0c00, kpd);
	sgx_write(sgx, SGX_MASTER_BIF_CTRL + SGX_BIF_BANK0 - 0x0c00, 0x00010007u);
	sgx_write(sgx, SGX_MASTER_BIF_CTRL + SGX_BIF_CTRL_INVAL - 0x0c00, 0);
	sgx_write(sgx, SGX_MASTER_BIF_CTRL + SGX_BIF_CTRL_INVAL - 0x0c00, SGX_BIF_CTRL_INVAL_ALL);
	for (n = 0; n < PSP2SGX_NUM_CORES; n++) {
		u32 bank = SGX_CORE_BANK(n);

		sgx_write(sgx, bank + SGX_BIF_DIR_LIST_BASE(0), vm->pd_dma);
		sgx_write(sgx, bank + SGX_BIF_DIR_LIST_BASE(1), vm->pd_dma);
		sgx_write(sgx, bank + SGX_BIF_DIR_LIST_BASE(7), kpd);
		sgx_write(sgx, bank + SGX_BIF_BANK0, 0x00010007u);
		sgx_write(sgx, bank + SGX_BIF_CTRL_INVAL, 0);
		sgx_write(sgx, bank + SGX_BIF_CTRL_INVAL, SGX_BIF_CTRL_INVAL_ALL);
	}
	wmb();
}

static u32 code_base(u32 va, u32 dm)
{
	return (va >> 6) | dm << SGX_USE_CODE_BASE_DM_SHIFT;
}

/*
 * The genuine init script's writes after the start sequence, in its order
 * (an MMIO trace of a resume), with our addresses.  The values
 * without a comment are the traced ones, which the DevKit ran.
 */
int psp2sgx_hw_init(struct psp2sgx_device *sgx)
{
	static const u32 zeroed[] = {
		SGX_BIF_CTRL, SGX_BIF_BANK_SET, SGX_BIF_BANK0, SGX_BIF_DIR_LIST_BASE(0),
		0x0c38, 0x0c3c, 0x0c40, 0x0c44, 0x0c48, 0x0c4c, 0x0c50,
	};
	unsigned int n;

	for (n = 0; n < ARRAY_SIZE(zeroed); n++)
		sgx_write(sgx, zeroed[n], 0);
	/* every data master's requests go through directory 7 or 0; both hold the same */
	/* every requestor through directory 0 but the 2D unit's, index 1 in
	 * bits 19:16 (Sony's 0x00010007): the microkernel points directory 1 at
	 * each job's address space */
	sgx_write(sgx, SGX_BIF_BANK0, 0x00010007);
	psp2sgx_hw_set_vm(sgx, sgx->kernel_vm);
	/*
	 * The counters on, as SceGpuEs4's SET_HWPERF_STATUS (0x81005E68 case 3) switches them
	 * for Razor; a retail Vita's Vita OS leaves them off. devfreq reads the busy cycles.
	 */
	sgx_write(sgx, SGX_PERF_DEBUG_CTRL, 1);
	sgx_write(sgx, 0x001c, 0);
	/* the host's one interrupt is the microkernel's wake, enabled below */
	sgx_write(sgx, SGX_EVENT_HOST_ENABLE, 0);
	sgx_write(sgx, SGX_EVENT_HOST_ENABLE2, 0);
	sgx_write(sgx, SGX_PDS_CACHE_HOST_ENABLE, 0);
	sgx_write(sgx, 0x0a7c, 0);
	sgx_write(sgx, 0x0a80, 0);
	sgx_write(sgx, SGX_DMS_CTRL, 0x208200);
	sgx_write(sgx, 0x0abc, 0x40);
	sgx_write(sgx, 0x0ab8, 0);
	sgx_write(sgx, SGX_TSP_CONFIG, 0x10);
	sgx_write(sgx, SGX_DCU_CTRL, 0);
	sgx_write(sgx, SGX_TCU_CTRL, 0x5e0);
	sgx_write(sgx, SGX_DCU_PCTRL, 0xffff);
	sgx_write(sgx, 0x0a00, 0x7c000);
	/*
	 * Code bases: 0 and 1 are the vertex and fragment windows of every
	 * address space (data master 0 and 1 in bits 26..27); nothing uses
	 * the others, which get the vertex window so they are valid.
	 */
	for (n = 0; n < 16; n++)
		sgx_write(sgx, SGX_USE_CODE_BASE(n), code_base(PSP2SGX_CODE_VERTEX_BASE, 0));
	sgx_write(sgx, SGX_USE_CODE_BASE(1), code_base(PSP2SGX_CODE_FRAGMENT_BASE, 1));
	/*
	 * The microkernel (psp2sgx_mk.c): its code at code base 14, which
	 * core 0's event program starts, and 15, which the supervisor
	 * vector's index is taken in; the USE's code cache dropped.  The
	 * event timer stays off: a run starts only on a kick or an event.
	 */
	sgx_write(sgx, SGX_USE_CODE_BASE(SGX_MK_CODE_BASE), code_base(SGX_MK_VA + SGX_MK_CODE, 0));
	sgx_write(sgx, SGX_USE_CODE_BASE(SGX_MK_SV_CODE_BASE),
		  code_base(SGX_MK_VA + SGX_MK_CODE, 0));
	sgx_write(sgx, SGX_USE_CACHE, 1);
	sgx_write(sgx, 0x0b30, 0x100);
	sgx_write(sgx, SGX_EVENT_KICKER, SGX_MK_VA + SGX_MK_KICKER);
	for (n = 0; n < 2; n++) {
		u32 bank = n ? SGX_CORE_BANK(0) : 0;

		sgx_write(sgx, bank + SGX_EVENT_OTHER_PDS_EXEC, SGX_MK_VA + SGX_MK_EVENT_PDS);
		sgx_write(sgx, bank + SGX_EVENT_OTHER_PDS_DATA, SGX_MK_EVENT_PDS_UNITS);
		sgx_write(sgx, bank + SGX_EVENT_OTHER_PDS_INFO, 0x12001);
	}
	sgx_write(sgx, SGX_CORE_BANK(0) + SGX_EVENT_TIMER, 0);
	sgx_write(sgx, SGX_CORE_BANK(0) + SGX_USE_SPRV, sgx->mk.rt.supervisor);
	/*
	 * The events that start the event program, the TA's and the 3D's ends
	 * among them (another driver's values for this GPU, which its
	 * microkernel ran with).
	 */
	sgx_write(sgx, SGX_CORE_BANK(0) + SGX_EVENT_PDS_ENABLE, 0x2200c000);
	/*
	 * Sony's microkernel start-up (shell register trace): TA_CLK_GATE
	 * START_TO_END in every core, the TA clocked from start to end.
	 */
	for (n = 0; n < PSP2SGX_NUM_CORES; n++)
		sgx_write(sgx, SGX_CORE_BANK(n) + SGX_TA_CLK_GATE, 1);
	/*
	 * Sony's 0x0804300F less events a job polls for or never waits on:
	 * TWOD_COMPLETE (bit 27), DPM_3D_MEM_FREE (bit 0), and bit 3.  An
	 * enabled event that latches during a run leaves the event program's
	 * start pending, and core 0's PDS clock reads busy until the run ends:
	 * a poll for that clock in the same run never ends.  DevKit: the next
	 * job's first poll after a 2D completion (tbk59, 0x8008 = 0x880), and
	 * a small render's wait_3d_idle() when its pages were free before the
	 * poll's first read (tbk69, 0x8880; the run after it had IR0
	 * MP3DMEMFREE alone).
	 */
	sgx_write(sgx, SGX_MASTER_EVENT_PDS_ENABLE, 0x00043006);
	sgx_write(sgx, 0x4808, 4);
	/*
	 * MASTER_MP_PRIMITIVE: runs of 1000 primitives a core, with SPLIT_MODE.
	 * Its pictures are those of one-core binning word for word, a 543-draw
	 * TA took 1150 us with it against 1700 to 1840 us without, and it kept a
	 * frame that locked a core's clipper running (measured on another driver
	 * for this GPU).
	 */
	sgx_write(sgx, 0x4144, 0x503e8);
	sgx_write(sgx, 0x414c, 0);
	sgx_write(sgx, 0x0bb4, 0);
	/*
	 * bank 0's enable and the master's are one register: the last write
	 * counts.  The microkernel's wake (SW_EVENT) is the only one enabled.
	 */
	sgx_write(sgx, SGX_MASTER_EVENT_HOST_ENABLE, SGX_EVENT_SW);
	wmb();
	return 0;
}
