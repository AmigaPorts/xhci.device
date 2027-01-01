// SPDX-License-Identifier: MPL-2.0
#pragma once

static ULONG le32(ULONG x)
{
    return __builtin_bswap32(x);
}

static void ringInit(struct Ring* ring, struct DmaBlock* block, ULONG offset)
{
    ring->entries = (struct Trb*)(block->data + offset);
    ring->bus = block->bus + offset;
    ring->index = 0;
    ring->cycle = 1;
}

static void publish(struct Controller* host, struct Trb* entry, ULONG control)
{
    __atomic_store_n(&entry->control, le32(control), __ATOMIC_RELEASE);
    host->exec->CacheClearE(entry, sizeof(*entry), CACRF_ClearD);
}

static ULONG enqueue(
    struct Controller* host, struct Ring* ring, ULONG low, ULONG high, ULONG status, ULONG control, BOOL defer)
{
    ULONG index = ring->index;
    struct Trb* entry = ring->entries + index;
    entry->low = le32(low);
    entry->high = le32(high);
    entry->status = le32(status);
    publish(host, entry, control | (ring->cycle ^ !!defer));

    if (++ring->index == XHC_SEGMENT - 1) {
        struct Trb* link = entry + 1;
        link->low = le32(ring->bus);
        link->high = 0;
        link->status = 0;
        publish(host, link, (6u << 10) | 2 | ring->cycle);
        ring->index = 0;
        ring->cycle ^= 1;
    }
    return ring->bus + index * sizeof(*entry);
}

// All DMA blocks are below 4 GiB. Complete each 64-bit xHCI register
// write with its high dword even when only the low dword changes.
static void program(struct Controller* host, UBYTE* reg, ULONG low)
{
    host->pci->pci_outl(low, reg);
    host->pci->pci_outl(0, reg + 4);
}

static BOOL eventReady(struct Controller* host, struct Trb* event)
{
    struct Ring* ring = &host->bus.events;
    struct Trb* entry = ring->entries + ring->index;
    host->exec->CacheClearE(entry, sizeof(*entry), CACRF_InvalidateD);
    ULONG ctrl = le32(__atomic_load_n(&entry->control, __ATOMIC_ACQUIRE));
    if ((ctrl & 1) != ring->cycle) {
        return FALSE;
    }

    *event = (struct Trb){le32(entry->low), le32(entry->high), le32(entry->status), ctrl};
    // Port events can arrive while a command owns the event ring.
    // The hub worker must still see them after that command has retired.
    if (((ctrl >> 10) & 63) == XHC_PORT) {
        host->bus.check_ports = TRUE;
    }

    if (++ring->index == XHC_SEGMENT) {
        ring->index = 0;
        ring->cycle ^= 1;
    }
    program(host, host->rt + 56, (ring->bus + ring->index * sizeof(*entry)) | 8);
    return TRUE;
}
