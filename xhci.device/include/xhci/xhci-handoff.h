/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef XHCI_HANDOFF_H
#define XHCI_HANDOFF_H

#include <types.h>

/* PCI BAR mapping and extent come from the public PCI library. */
s32 xhci_acquire_handoff(volatile u8 *base, u32 size, volatile u8 **legacy);
s32 xhci_check_handoff(volatile u8 *legacy);

static inline s32 xhci_bios_handoff(volatile u8 *base, u32 size)
{
    volatile u8 *legacy;
    return xhci_acquire_handoff(base, size, &legacy);
}

#endif
