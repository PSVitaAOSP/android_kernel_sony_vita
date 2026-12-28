/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Coordination hooks for resetting the shared PERV_IFTU block (0xE3101088 bit 0)
 * from vita-display without interrupting or aborting on in-flight IFTU2 jobs.
 */
#ifndef __SOC_SONY_VITA_IFTU2_H
#define __SOC_SONY_VITA_IFTU2_H

#if IS_REACHABLE(CONFIG_VITA_IFTU2)
void vita_iftu2_quiesce(void);
void vita_iftu2_resume(void);
#else
static inline void vita_iftu2_quiesce(void) {}
static inline void vita_iftu2_resume(void) {}
#endif

#endif
