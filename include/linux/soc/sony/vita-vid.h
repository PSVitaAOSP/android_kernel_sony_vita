/* SPDX-License-Identifier: GPL-2.0 */
/*
 * PlayStation Vita voltage IDs (ScePervasiveVid): ScePower asks Syscon for
 * 0x8A - vid in 10 mV units, 1.38 V less the ID.
 */
#ifndef __SOC_SONY_VITA_VID_H
#define __SOC_SONY_VITA_VID_H

#include <linux/types.h>

struct device;
struct device_node;

#define VITA_VID_REF_UV		1380000
#define VITA_VID_STEP_UV	10000

int vita_vid_read_min(struct device_node *np, const char *name, u32 *vid);
int vita_vid_opp_set_voltages(struct device *dev);

#endif
