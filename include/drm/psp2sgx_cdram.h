/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The GPU's CDRAM for another driver's buffers (drivers/gpu/drm/psp2sgx/
 * psp2sgx_cdram.c): vita-display's dumb buffers come from the same
 * allocator as the GPU's objects, and the boot loader's framebuffer joins
 * it once the display scans out something else.
 */
#ifndef __DRM_PSP2SGX_CDRAM_H__
#define __DRM_PSP2SGX_CDRAM_H__

#include <linux/types.h>

struct drm_mm_node;

int psp2sgx_cdram_alloc(size_t size, struct drm_mm_node *node);
int psp2sgx_cdram_alloc_aligned(size_t size, size_t align, struct drm_mm_node *node);
void psp2sgx_cdram_free(struct drm_mm_node *node);
bool psp2sgx_cdram_ready(void);
void psp2sgx_cdram_release_boot_fb(void);

#endif
