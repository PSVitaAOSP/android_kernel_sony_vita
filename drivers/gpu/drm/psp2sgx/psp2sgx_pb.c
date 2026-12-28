// SPDX-License-Identifier: GPL-2.0-only
/*
 * psp2sgx: the parameter buffer, one for every context, as Sony's.
 *
 * Binning writes a scene's parameters into 4 KiB pages the DPM takes from a
 * free list; a deallocating 3D gives the scene's pages back at the list's
 * tail.  One buffer in CDRAM serves every address space: each directory maps
 * it at PSP2SGX_SCENE_BASE, the BIF requestor base page numbers count from,
 * through the same page tables.  It holds the page table the DPM links the
 * pages in (one word per page number, PREV << 16 | NEXT, 0xffff at the
 * ends), the pages, and the DPM state slot a scene's page chain is stored
 * in between its TA and its 3D.  The table is linked here once and the first
 * job loads the TA's and the 3D's free lists once; after that pages only
 * come back through deallocation (the SGX hardware notes).  Another driver
 * for this GPU runs the same scheme under games.
 */
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/sizes.h>

#include <drm/drm_managed.h>

#include "psp2sgx_drv.h"

#define PB_TABLE_BYTES	SZ_256K		/* 64Ki page numbers */
#define PB_SLOT_BYTES	SZ_4K		/* a state slot is 34 words */
/*
 * 20 MiB of 4 KiB pages for every context (above libgxm's 16 MiB default to reduce partial
 * renders while keeping ~9 MiB CDRAM headroom under 1080p60 BBB).  Nothing handles a render
 * that bins more (no partial render, no grow): its TA stalls at DPM_ZLS_PAGE_THRESHOLD and
 * the job stops the GPU (psp2sgx_job.c names it).  8 MiB was too little for a Chrome page.
 */
#define PB_PAGES	5120u
static_assert(PB_TABLE_BYTES + PB_PAGES * SZ_4K + PB_SLOT_BYTES <= PSP2SGX_PB_WINDOW);

bool psp2sgx_pb_pde(u32 va)
{
	return va >= PSP2SGX_SCENE_BASE && va < PSP2SGX_SCENE_HEAP_BASE;
}

static void pb_release(struct drm_device *drm, void *data)
{
	struct psp2sgx_device *sgx = data;
	struct psp2sgx_pb *pb = &sgx->pb;
	u32 i;

	for (i = 0; i < pb->npde; i++)
		if (pb->pt[i])
			dma_free_wc(sgx->dev, SGX_MMU_PAGE_SIZE, pb->pt[i], pb->pt_dma[i]);
	if (pb->pt4m)
		dma_free_wc(sgx->dev, SGX_MMU_PAGE_SIZE, pb->pt4m, pb->pt4m_dma);
	if (drm_mm_node_allocated(&pb->node))
		psp2sgx_cdram_unreserve(sgx, &pb->node);
}

/*
 * The page table linked as one free list of every page: at the probe, and at a resume, when
 * the DPM's lists (its registers) are gone with the power and every scene was done before
 * the suspend; the next job loads the lists again (pb->loaded clear).
 */
int psp2sgx_pb_link(struct psp2sgx_device *sgx)
{
	struct psp2sgx_pb *pb = &sgx->pb;
	u32 last = pb->first + pb->pages - 1, p;
	u32 __iomem *table;

	table = ioremap_wc(pb->node.start, PB_TABLE_BYTES);
	if (!table)
		return -ENOMEM;
	for (p = pb->first; p <= last; p++)
		writel((p == pb->first ? 0xffffu : p - 1) << 16 | (p == last ? 0xffffu : p + 1),
		       table + p);
	iounmap(table);
	wmb();
	return 0;
}

int psp2sgx_pb_init(struct psp2sgx_device *sgx)
{
	struct psp2sgx_pb *pb = &sgx->pb;
	u32 size, n, p, gbl;
	int err;

	err = drmm_add_action(&sgx->drm, pb_release, sgx);
	if (err)
		return err;
	pb->pages = PB_PAGES;
	size = PB_TABLE_BYTES + pb->pages * SZ_4K + PB_SLOT_BYTES;
	err = psp2sgx_cdram_reserve(sgx, size, SZ_4M, &pb->node);
	if (err)
		err = psp2sgx_cdram_reserve(sgx, size, PAGE_SIZE, &pb->node);
	if (err) {
		dev_err(sgx->dev, "the parameter buffer needs %u KiB of CDRAM (%d): the device tree's cdram_gpu region and psp2sgx.cdram=1\n",
			size >> 10, err);
		return err;
	}

	pb->first = PB_TABLE_BYTES / SZ_4K;
	err = psp2sgx_pb_link(sgx);
	if (err)
		return err;

	pb->npde = DIV_ROUND_UP(size, SGX_MMU_PDE_SPAN);
	pb->pt4m = dma_alloc_wc(sgx->dev, SGX_MMU_PAGE_SIZE, &pb->pt4m_dma, GFP_KERNEL);
	if (pb->pt4m)
		memset(pb->pt4m, 0, SGX_MMU_PAGE_SIZE);
	for (n = 0; n < pb->npde; n++) {
		u32 base_off = n * SGX_MMU_PDE_SPAN;

		if (pb->pt4m && IS_ALIGNED(pb->node.start + base_off, SGX_MMU_PDE_SPAN) &&
		    size - base_off >= SGX_MMU_PDE_SPAN) {
			pb->pt4m[n * 4] = (u32)(pb->node.start + base_off) | SGX_MMU_PTE_VALID;
			pb->pd[n] = (u32)(pb->pt4m_dma + n * 16) | SGX_MMU_PDE_VALID |
				    SGX_MMU_PDE_PAGE_4M;
			continue;
		}
		pb->pt[n] = dma_alloc_wc(sgx->dev, SGX_MMU_PAGE_SIZE, &pb->pt_dma[n], GFP_KERNEL);
		if (!pb->pt[n])
			return -ENOMEM;
		memset(pb->pt[n], 0, SGX_MMU_PAGE_SIZE);
		for (p = 0; p < SGX_MMU_ENTRIES; p++) {
			u32 off = base_off + p * SGX_MMU_PAGE_SIZE;

			if (off < size)
				pb->pt[n][p] = (u32)(pb->node.start + off) | SGX_MMU_PTE_VALID;
		}
		pb->pd[n] = (u32)pb->pt_dma[n] | SGX_MMU_PDE_VALID;
	}
	wmb();
	dev_info(sgx->dev, "parameter buffer at %pa (%u KiB): %u/%u PDEs mapped as 4 MiB\n",
		 &pb->node.start, size >> 10,
		 ({ u32 c = 0, i; for (i = 0; i < pb->npde; i++) if (pb->pd[i] & SGX_MMU_PDE_PAGE_4M) c++; c; }),
		 pb->npde);

	pb->table_va = PSP2SGX_SCENE_BASE;
	pb->slot_va = PSP2SGX_SCENE_BASE + PB_TABLE_BYTES + pb->pages * SZ_4K;
	/* Sony's values for a buffer of N pages (the SGX hardware notes) */
	gbl = pb->pages - 34;
	pb->ta_threshold = pb->pages + 16;
	pb->pds_threshold = min(pb->ta_threshold, gbl) > 256 ? min(pb->ta_threshold, gbl) - 256 : 0;
	pb->global_list = 0x10000 | gbl;
	dev_info(sgx->dev, "parameter buffer: %u pages at %#x, for every context\n",
		 pb->pages, PSP2SGX_SCENE_BASE + PB_TABLE_BYTES);
	return 0;
}
