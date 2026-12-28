/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Shared lock for PlayStation Vita Pervasive USB Reset/Gate/Misc registers
 * touched by both phy-vita-usb and vita_udc.
 */
#ifndef __SOC_SONY_VITA_USB_H
#define __SOC_SONY_VITA_USB_H

#include <linux/spinlock.h>

#if IS_REACHABLE(CONFIG_PHY_VITA_USB)
extern spinlock_t vita_usb_perv_lock;
#else
static DEFINE_SPINLOCK(vita_usb_perv_lock);
#endif

#endif
