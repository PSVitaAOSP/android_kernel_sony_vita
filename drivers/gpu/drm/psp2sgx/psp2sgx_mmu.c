// SPDX-License-Identifier: GPL-2.0-only
/*
 * psp2sgx: GPU address spaces.
 *
 * The SGX MMU (the BIF) walks a two-level table: a 1024-entry page directory
 * of 4 MiB entries and 1024-entry page tables of 4 KiB pages, each entry the
 * physical address in bits 31..12 plus flags (sgxmmu.h; a PDE's bits 3..1
 * select the page size, 0 for 4 KiB).  The probe ran exactly this format.
 *
 * Every open file gets an address space of its own.  All of them map the
 * microkernel's region at SGX_MK_VA through one shared page table
 * (psp2sgx_mk.c), and the parameter buffer at PSP2SGX_SCENE_BASE through
 * the buffer's own (psp2sgx_pb.c).  The hardware tables live
 * in write-combined memory, so the GPU sees the CPU's writes once they leave
 * the write buffer; the BIF's TLBs are dropped before every job
 * (psp2sgx_hw_set_vm).
 */
#include <linux/dma-mapping.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>

#include "psp2sgx_drv.h"


static void *table_alloc(struct psp2sgx_device *sgx, dma_addr_t *dma)
{
	void *t = dma_alloc_wc(sgx->dev, SGX_MMU_PAGE_SIZE, dma, GFP_KERNEL);

	if (t)
		memset(t, 0, SGX_MMU_PAGE_SIZE);
	return t;
}

static void table_free(struct psp2sgx_device *sgx, void *t, dma_addr_t dma)
{
	dma_free_wc(sgx->dev, SGX_MMU_PAGE_SIZE, t, dma);
}

struct psp2sgx_vm *psp2sgx_vm_create(struct psp2sgx_device *sgx)
{
	struct psp2sgx_vm *vm = kzalloc(sizeof(*vm), GFP_KERNEL);
	u32 n;

	if (!vm)
		return ERR_PTR(-ENOMEM);
	vm->sgx = sgx;
	kref_init(&vm->ref);
	atomic_set(&vm->tlb_gen, 1);
	mutex_init(&vm->lock);
	INIT_LIST_HEAD(&vm->free_va_list);
	vm->pd = table_alloc(sgx, &vm->pd_dma);
	if (!vm->pd) {
		kfree(vm);
		return ERR_PTR(-ENOMEM);
	}
	vm->pd[SGX_MK_VA >> SGX_MMU_PDE_SHIFT] = sgx->mk.pt_dma | SGX_MMU_PDE_VALID;
	for (n = 0; n < sgx->pb.npde; n++)
		vm->pd[(PSP2SGX_SCENE_BASE >> SGX_MMU_PDE_SHIFT) + n] = sgx->pb.pd[n];
	drm_mm_init(&vm->mm, PSP2SGX_GENERAL_BASE,
		    PSP2SGX_CODE_END - PSP2SGX_GENERAL_BASE);
	wmb();
	return vm;
}

static void psp2sgx_vm_release(struct kref *ref)
{
	struct psp2sgx_vm *vm = container_of(ref, struct psp2sgx_vm, ref);
	struct psp2sgx_device *sgx = vm->sgx;
	unsigned int n;

	mutex_lock(&vm->lock);
	psp2sgx_vm_flush_quarantine(vm);
	mutex_unlock(&vm->lock);
	drm_mm_takedown(&vm->mm);
	for (n = 0; n < SGX_MMU_ENTRIES; n++)
		if (vm->pt[n])
			table_free(sgx, vm->pt[n], vm->pt_dma[n]);
	if (vm->pt4m)
		table_free(sgx, vm->pt4m, vm->pt4m_dma);
	table_free(sgx, vm->pd, vm->pd_dma);
	mutex_destroy(&vm->lock);
	kfree(vm);
}

void psp2sgx_vm_put(struct psp2sgx_vm *vm)
{
	if (vm)
		kref_put(&vm->ref, psp2sgx_vm_release);
}

static int vm_alloc_4m_slot(struct psp2sgx_vm *vm)
{
	int slot;

	if (!vm->pt4m) {
		vm->pt4m = table_alloc(vm->sgx, &vm->pt4m_dma);
		if (!vm->pt4m)
			return -1;
	}
	slot = find_first_zero_bit(vm->pt4m_map, 256);
	if (slot >= 256)
		return -1;
	set_bit(slot, vm->pt4m_map);
	return slot;
}

static void vm_free_4m_pde(struct psp2sgx_vm *vm, u32 pde)
{
	u32 val = vm->pd[pde];

	if (!(val & SGX_MMU_PDE_PAGE_4M))
		return;
	vm->pd[pde] = 0;
	if (vm->pt4m) {
		u32 slot = ((val & ~0xfu) - (u32)vm->pt4m_dma) >> 4;

		if (slot < 256) {
			vm->pt4m[slot * 4] = 0;
			clear_bit(slot, vm->pt4m_map);
		}
	}
}

static u32 *vm_pte(struct psp2sgx_vm *vm, u32 va, bool alloc, bool *new_pde)
{
	u32 pde = va >> SGX_MMU_PDE_SHIFT;

	if (WARN_ON(pde == SGX_MK_VA >> SGX_MMU_PDE_SHIFT || psp2sgx_pb_pde(va)))
		return NULL;		/* the microkernel's or the parameter buffer's */
	if (vm->pd[pde] & SGX_MMU_PDE_PAGE_4M) {
		WARN_ON(alloc);
		return NULL;
	}
	if (!vm->pt[pde]) {
		if (!alloc)
			return NULL;
		vm->pt[pde] = table_alloc(vm->sgx, &vm->pt_dma[pde]);
		if (!vm->pt[pde])
			return NULL;
		wmb();
		vm->pd[pde] = vm->pt_dma[pde] | SGX_MMU_PDE_VALID;
		if (new_pde)
			*new_pde = true;
	}
	return &vm->pt[pde][(va >> SGX_MMU_PAGE_SHIFT) % SGX_MMU_ENTRIES];
}

/* Maps the first size bytes of sgt at va; the caller holds vm->lock. */
int psp2sgx_vm_map_sgt(struct psp2sgx_vm *vm, u32 va, struct sg_table *sgt,
		       size_t size, u32 flags)
{
	struct sg_dma_page_iter it;
	u32 at = va, end = va + size;
	bool need_inval = false;

	for_each_sgtable_dma_page(sgt, &it, 0) {
		dma_addr_t addr = sg_page_iter_dma_address(&it);
		u32 *pte;

		if (at >= end)
			break;
		pte = vm_pte(vm, at, true, &need_inval);
		if (!pte) {
			psp2sgx_vm_unmap(vm, va, at - va);
			return -ENOMEM;
		}
		if (*pte & SGX_MMU_PTE_VALID)
			need_inval = true;
		*pte = (u32)addr | SGX_MMU_PTE_VALID | flags;
		at += SGX_MMU_PAGE_SIZE;
	}
	wmb();
	if (need_inval)
		atomic_inc(&vm->tlb_gen);
	return at >= end ? 0 : -EINVAL;
}

/* Maps size bytes of physically contiguous memory at va; the caller holds vm->lock. */
int psp2sgx_vm_map_contig(struct psp2sgx_vm *vm, u32 va, phys_addr_t pa,
			  size_t size, u32 flags)
{
	u32 at;
	bool need_inval = false;

	/* a PTE holds address bits 31..12 */
	if (!IS_ALIGNED(pa | size, SGX_MMU_PAGE_SIZE) ||
	    pa + size - 1 > U32_MAX)
		return -EINVAL;
	for (at = 0; at < size; ) {
		u32 cur_va = va + at;
		u32 pde = cur_va >> SGX_MMU_PDE_SHIFT;
		u32 pte_idx, pages, i;
		u32 *pte;

		if (IS_ALIGNED(cur_va, SGX_MMU_PDE_SPAN) &&
		    IS_ALIGNED(pa + at, SGX_MMU_PDE_SPAN) &&
		    size - at >= SGX_MMU_PDE_SPAN &&
		    pde != SGX_MK_VA >> SGX_MMU_PDE_SHIFT &&
		    !psp2sgx_pb_pde(cur_va) && !vm->pt[pde]) {
			int slot = vm_alloc_4m_slot(vm);

			if (slot >= 0) {
				if (vm->pd[pde] & SGX_MMU_PDE_PAGE_4M)
					vm_free_4m_pde(vm, pde);
				vm->pt4m[slot * 4] = (u32)(pa + at) | SGX_MMU_PTE_VALID | flags;
				wmb();
				vm->pd[pde] = (u32)(vm->pt4m_dma + slot * 16) |
					      SGX_MMU_PDE_VALID | SGX_MMU_PDE_PAGE_4M;
				need_inval = true;
				at += SGX_MMU_PDE_SPAN;
				continue;
			}
		}
		pte = vm_pte(vm, cur_va, true, &need_inval);
		if (!pte) {
			psp2sgx_vm_unmap(vm, va, at);
			return -ENOMEM;
		}
		pte_idx = (cur_va >> SGX_MMU_PAGE_SHIFT) & (SGX_MMU_ENTRIES - 1);
		pages = min_t(u32, (size - at) >> SGX_MMU_PAGE_SHIFT,
			      SGX_MMU_ENTRIES - pte_idx);
		for (i = 0; i < pages; i++) {
			if (pte[i] & SGX_MMU_PTE_VALID)
				need_inval = true;
			pte[i] = (u32)(pa + at + (i << SGX_MMU_PAGE_SHIFT)) |
				 SGX_MMU_PTE_VALID | flags;
		}
		at += pages << SGX_MMU_PAGE_SHIFT;
	}
	/* the PTEs out of the write buffer before a job walks them */
	wmb();
	if (need_inval)
		atomic_inc(&vm->tlb_gen);
	return 0;
}

void psp2sgx_vm_unmap_no_inval(struct psp2sgx_vm *vm, u32 va, size_t size)
{
	u32 at;

	for (at = va; at < va + size; ) {
		u32 pde = at >> SGX_MMU_PDE_SHIFT;
		u32 pte_idx, pages, i;
		u32 *pte;

		if (IS_ALIGNED(at, SGX_MMU_PDE_SPAN) &&
		    va + size - at >= SGX_MMU_PDE_SPAN &&
		    (vm->pd[pde] & SGX_MMU_PDE_PAGE_4M)) {
			vm_free_4m_pde(vm, pde);
			at += SGX_MMU_PDE_SPAN;
			continue;
		}
		pte_idx = (at >> SGX_MMU_PAGE_SHIFT) & (SGX_MMU_ENTRIES - 1);
		pages = min_t(u32, (va + size - at) >> SGX_MMU_PAGE_SHIFT,
			      SGX_MMU_ENTRIES - pte_idx);
		pte = vm_pte(vm, at, false, NULL);
		if (pte) {
			for (i = 0; i < pages; i++)
				pte[i] = 0;
		}
		at += pages << SGX_MMU_PAGE_SHIFT;
	}
	wmb();
}

void psp2sgx_vm_unmap(struct psp2sgx_vm *vm, u32 va, size_t size)
{
	psp2sgx_vm_unmap_no_inval(vm, va, size);
	atomic_inc(&vm->tlb_gen);
}

u32 psp2sgx_vm_pte_read(struct psp2sgx_vm *vm, u32 va)
{
	u32 pde = va >> SGX_MMU_PDE_SHIFT;
	u32 *pte;

	if (pde == SGX_MK_VA >> SGX_MMU_PDE_SHIFT)
		return READ_ONCE(vm->sgx->mk.pt[(va >> SGX_MMU_PAGE_SHIFT) % SGX_MMU_ENTRIES]);
	if (psp2sgx_pb_pde(va)) {
		u32 n = (va - PSP2SGX_SCENE_BASE) >> SGX_MMU_PDE_SHIFT;

		if (n >= vm->sgx->pb.npde)
			return 0;
		if (vm->sgx->pb.pd[n] & SGX_MMU_PDE_PAGE_4M)
			return READ_ONCE(vm->sgx->pb.pt4m[n * 4]);
		return READ_ONCE(vm->sgx->pb.pt[n][(va >> SGX_MMU_PAGE_SHIFT) % SGX_MMU_ENTRIES]);
	}
	mutex_lock(&vm->lock);
	if (vm->pd[pde] & SGX_MMU_PDE_PAGE_4M) {
		u32 slot = ((vm->pd[pde] & ~0xfu) - (u32)vm->pt4m_dma) >> 4;
		u32 val = (vm->pt4m && slot < 256) ? READ_ONCE(vm->pt4m[slot * 4]) : 0;

		mutex_unlock(&vm->lock);
		return val;
	}
	pte = vm_pte(vm, va, false, NULL);
	mutex_unlock(&vm->lock);
	return pte ? READ_ONCE(*pte) : 0;
}

/* The mapping holding va: its start and size, false when none (diagnostics) */
bool psp2sgx_vm_node_at(struct psp2sgx_vm *vm, u32 va, u32 *start, u32 *size)
{
	struct drm_mm_node *node;
	bool found = false;

	mutex_lock(&vm->lock);
	drm_mm_for_each_node(node, &vm->mm) {
		if (va >= node->start && va - node->start < node->size) {
			*start = node->start;
			*size = node->size;
			found = true;
			break;
		}
	}
	mutex_unlock(&vm->lock);
	return found;
}
