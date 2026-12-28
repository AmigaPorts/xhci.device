/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef XHCI_SEGMENT_H
#define XHCI_SEGMENT_H

/* Software queues keep CPU pointers. Only the hardware-facing ring fields
 * and completion events carry addresses in the controller's address space. */
struct xhci_segment
{
    union xhci_trb *trbs;
    dma_addr_t bus;
    struct xhci_segment *next;
};

static inline dma_addr_t segment_bus(const struct xhci_segment *seg, const union xhci_trb *trb)
{
    return seg->bus + (dma_addr_t)((uintptr_t)trb - (uintptr_t)seg->trbs);
}

/* Ring segments need not be adjacent in either address space. Exclude the
 * optional prefetch padding and reject addresses wider than the DMA API. */
static inline dma_addr_t segment_cpu(const struct xhci_segment *first, u64 address)
{
    if (!first || address > 0xffffffffU || (address & (sizeof(union xhci_trb) - 1)))
    {
        return 0;
    }

    const struct xhci_segment *seg = first;
    do
    {
        const dma_addr_t offset = (dma_addr_t)address - seg->bus;
        if (offset < SEGMENT_SIZE)
        {
            return (dma_addr_t)seg->trbs + offset;
        }
        seg = seg->next;
    } while (seg != first);

    return 0;
}

#endif
