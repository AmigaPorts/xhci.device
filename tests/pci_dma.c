// SPDX-License-Identifier: GPL-2.0-only
/* Host fixture for the driver's DMA span code. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef void *APTR;
typedef uint8_t UBYTE;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef u32 ULONG;
typedef uintptr_t dma_addr_t;
typedef int BOOL;

#define TRUE 1
#define FALSE 0
#define BIT(n) (1U << (n))
#define ALIGN_UP(x, n) (((x) + (n) - 1) & ~((typeof(x))(n) - 1))
#define DMA_ALIGN_MIN 64
#define DMA_ALIGN_MIN_MASK 63
#define DMA_ReadFromRAM 1
#define DMA_WriteToRAM 2
#define XHCI_BOUNCE_SMALL_SIZE 256
#define XHCI_BOUNCE_MED_SIZE 32768
#define XHCI_BOUNCE_LARGE_SIZE 2097152
#define XHCI_LINK_SLOT_SIZE 1024
#define UHCD_EPTYPE_BULK 2
#define PERF_T0(...)
#define PERF_ADD(...)
#define Kprintf(...)

#include <xhci/xhci-dma.h>

struct usb_device { u32 slot; };
union xhci_trb { u32 words[4]; };
#define SEGMENT_SIZE 4096
#include "xhci-segment.h"

struct xhci_ctrl
{
    struct ExecBase *sysBase;
    struct Library *dma_pcie;
    struct pci_dev *pci_dev;
    struct xhci_pci_buffer *pci_buffers;
    u32 idle_pci_pages;
};

struct xhci_xfer
{
    struct xhci_dma_span data_span;
    APTR data;
    u32 type;
    u32 data_length;
};

#define pool_alloc(pool, n) ((void)SysBase, malloc(n))
#define pool_free(pool, p) ((void)SysBase, free(p))
#define dma_addr_reachable(ctx, ptr, n) ((void)ctrl, TRUE)
#define slab_alloc(pool) (abort(), (APTR)NULL)
#define slab_free(pool, ptr) abort()
#define dma_alloc(pool, align, n) ((void)ctrl, abort(), (APTR)NULL)
#define dma_zalloc(pool, align, n) calloc(1, n)
#define dma_free(pool, ptr) ((void)ctrl, (void)(ptr), abort())
#define cache_pre_dma(p, n, dir) ((void)SysBase, (void)(dir), assert((p) && (n)))
#define cache_post_dma(p, n, flags) ((void)SysBase, assert((p) && (n)))

static _Alignas(4096) UBYTE storage[12][16384];
static u32 sizes[12];
static unsigned live;
static uintptr_t bus_base = 0x100000;
static enum { OK, NO_MEMORY, DISCONTIGUOUS, BAD_REVERSE } fault;

static APTR allocate(u32 size)
{
    if (fault == NO_MEMORY)
    {
        return NULL;
    }

    assert(size == 8191 || size == 12287 || size == 16383);
    for (unsigned i = 0; i < 12; ++i)
    {
        if (!sizes[i])
        {
            sizes[i] = size;
            ++live;
            return storage[i] + 1;
        }
    }

    abort();
}

static void release(APTR ptr, u32 size)
{
    for (unsigned i = 0; i < 12; ++i)
    {
        if (ptr == storage[i] + 1)
        {
            assert(size == sizes[i]);
            sizes[i] = 0;
            --live;
            return;
        }
    }

    abort();
}

static APTR to_bus(APTR cpu)
{
    uintptr_t offset = (uintptr_t)cpu - (uintptr_t)storage - 4096;
    assert(offset < sizeof(storage));

    if (fault == DISCONTIGUOUS && offset == 4096)
    {
        return NULL;
    }

    return (APTR)(bus_base + offset);
}

static APTR from_bus(APTR bus)
{
    uintptr_t offset = (uintptr_t)bus - bus_base;
    if (fault == BAD_REVERSE && offset == 8191)
    {
        return NULL;
    }

    return (APTR)((uintptr_t)storage + 4096 + offset);
}

#define AllocateDMAMemoryForBoard(dev, n, flags) (assert(pcielibBase), allocate(n))
#define ReleaseDMAMemoryForBoard(dev, p, n) (assert(pcielibBase), release(p, n))
#define pci_logic_to_physic_addr(p, dev) (assert(pcielibBase && (dev)), to_bus(p))
#define pci_physic_to_logic_addr(p, dev) (assert(pcielibBase && (dev)), from_bus(p))
#include "xhci-dma.c"

static void test_errors(struct xhci_ctrl *ctrl)
{
    struct xhci_dma_span span;
    struct xhci_dma_extent extent;
    UBYTE data[4098];

    assert(xhci_dma_span_map(ctrl, &span, data, 0, 0));
    assert(xhci_dma_span_extents(&span, &extent) == 1 && !extent.addr && !extent.length);
    assert(!xhci_dma_span_map(ctrl, &span, NULL, 1, 0));
    assert(!xhci_dma_span_map(ctrl, &span, data, UINT32_MAX, 0));

    for (fault = NO_MEMORY; fault <= BAD_REVERSE; ++fault)
    {
        assert(!xhci_dma_span_map(ctrl, &span, data, 4097, XHCI_MAP_MAY_SPLIT));
        assert(!live && !ctrl->pci_buffers);
    }
    fault = OK;

    const uintptr_t invalid[] = {0, 1, 0xfffff000};
    for (unsigned i = 0; i < 3; ++i)
    {
        bus_base = invalid[i];
        assert(!xhci_dma_span_map(ctrl, &span, data, 4097, 0));
        assert(!live);
    }
    bus_base = 0x100000;

    assert(xhci_dma_span_map(ctrl, &span, data + 1, 4097, XHCI_MAP_MAY_SPLIT));
    assert(xhci_dma_span_extents(&span, &extent) == 1);
    assert(extent.addr == bus_base && extent.length == 4097);
    xhci_dma_span_unmap(ctrl, &span, 0);
    assert(!live);
}

static void test_transfers(struct xhci_ctrl *ctrl)
{
    UBYTE data[31];
    memset(data, 0x4c, sizeof(data));
    struct xhci_xfer req = {.type = UHCD_EPTYPE_BULK, .data = data, .data_length = sizeof(data)};
    struct xhci_dma_span *out = &req.data_span;
    struct xhci_dma_span in;
    struct xhci_dma_extent extent;

    assert(xhci_dma_req_map(ctrl, &req, TRUE));
    assert(xhci_dma_span_extents(out, &extent) == 1 && extent.addr == bus_base);
    assert(out->bounce_buf == from_bus((APTR)extent.addr));
    assert(!memcmp(data, out->bounce_buf, sizeof(data)));
    assert(xhci_dma_req_map(ctrl, &req, TRUE) && live == 1);
    assert(!xhci_dma_span_link_piece(ctrl, out, 30, 2));
    fault = NO_MEMORY;
    assert(!xhci_dma_span_link_piece(ctrl, out, 10, 5));
    assert(!out->link.slot && !out->link.pci && live == 1);
    fault = OK;

    dma_addr_t link = xhci_dma_span_link_piece(ctrl, out, 10, 5);
    assert(link && !memcmp(from_bus((APTR)link), data + 10, 5));
    assert(!xhci_dma_span_link_piece(ctrl, out, 5, 5));
    xhci_dma_span_submit(out, 1);

    assert(xhci_dma_span_map(ctrl, &in, data, sizeof(data), XHCI_MAP_OWNS_LINES));
    assert(in.bounce_buf != out->bounce_buf && in.bounce_buf != data);
    memset(in.bounce_buf, 0xff, sizeof(data));
    link = xhci_dma_span_link_piece(ctrl, &in, 10, 5);
    assert(link);
    memset(from_bus((APTR)link), 0x23, 5);
    xhci_dma_span_submit(&in, 2);
    xhci_dma_hold_slot(ctrl, 1, NULL);
    assert(out->pci->state == PCI_BUFFER_HELD && out->link.pci->state == PCI_BUFFER_HELD);
    xhci_dma_span_unmap(ctrl, out, 0);
    xhci_dma_span_unmap(ctrl, &in, 12);
    xhci_dma_span_unmap(ctrl, &in, 12);
    assert(live == 4 && ctrl->idle_pci_pages == 2);
    for (unsigned i = 0; i < sizeof(data); ++i)
    {
        assert(data[i] == (i < 10 ? 0xff : i < 12 ? 0x23 : 0x4c));
    }

    assert(xhci_dma_span_map(ctrl, &in, data, sizeof(data), 0));
    assert(!in.pci->submitted_slot && live == 4);
    memset(in.bounce_buf, 0xaa, sizeof(data));
    xhci_dma_span_unmap(ctrl, &in, UINT32_MAX);
    assert(data[0] == 0xaa && data[30] == 0xaa);
    xhci_dma_shutdown(ctrl, TRUE);
    assert(!live && !ctrl->pci_buffers && !ctrl->idle_pci_pages);
}

static void test_failed_endpoint(struct xhci_ctrl *ctrl)
{
    UBYTE data[64];
    struct xhci_dma_span first;
    struct xhci_dma_span second;
    struct xhci_dma_span queued;

    assert(xhci_dma_span_map(ctrl, &first, data, sizeof(data), 0));
    assert(xhci_dma_span_link_piece(ctrl, &first, 32, 16));
    assert(xhci_dma_span_map(ctrl, &second, data, sizeof(data), 0));
    assert(xhci_dma_span_map(ctrl, &queued, data, sizeof(data), 0));
    xhci_dma_span_submit(&first, 1);
    xhci_dma_span_submit(&second, 2);

    xhci_dma_span_wait_slot(&first);
    xhci_dma_span_wait_slot(&second);
    xhci_dma_span_wait_slot(&queued);
    xhci_dma_span_unmap(ctrl, &first, 0);
    xhci_dma_span_unmap(ctrl, &second, 0);
    xhci_dma_span_unmap(ctrl, &queued, 0);
    assert(live == 4 && ctrl->idle_pci_pages == 1);

    xhci_dma_slot_disabled(ctrl, 1);
    assert(live == 2 && ctrl->idle_pci_pages == 1);
    xhci_dma_hold_slot(ctrl, 2, NULL);
    xhci_dma_slot_disabled(ctrl, 2);
    assert(live == 2);
    xhci_dma_shutdown(ctrl, TRUE);
    assert(!live);
}

static void test_objects(struct xhci_ctrl *ctrl)
{
    struct usb_device first = {1};
    struct usb_device second = {2};
    struct xhci_segment a = {0};
    struct xhci_segment b = {0};
    dma_addr_t table_bus;

    fault = NO_MEMORY;
    assert(!xhci_dma_object_alloc(ctrl, &first, 64, 64, &table_bus));
    assert(!table_bus && !live);
    fault = OK;
    assert(!xhci_dma_object_alloc(ctrl, &first, 64, 3, &table_bus));
    assert(!xhci_dma_object_alloc(ctrl, &first, 0xfffff000U, 8192, &table_bus));

    /* A controller with double-sized, 8 KiB aligned prefetch storage.
     * Bus and CPU page numbers have different parity here. */
    memset(storage, 0xa5, sizeof(storage));
    bus_base = 0x101000;
    a.trbs = xhci_dma_object_alloc(ctrl, &first, 8192, 8192, &a.bus);
    b.trbs = xhci_dma_object_alloc(ctrl, &first, 4096, 4096, &b.bus);
    APTR table = xhci_dma_object_alloc(ctrl, &second, 1056, 2048, &table_bus);
    assert(a.trbs && b.trbs && table && live == 3);
    assert(a.bus == 0x102000 && (APTR)a.trbs == from_bus((APTR)a.bus));
    assert(table == from_bus((APTR)table_bus));
    assert(!((UBYTE *)a.trbs)[8191] && !((UBYTE *)table)[1055]);
    a.next = &b;
    b.next = &a;

    for (unsigned i = 0; i < 256; ++i)
    {
        assert(segment_bus(&a, a.trbs + i) == a.bus + 16 * i);
        assert(segment_cpu(&a, b.bus + 16 * i) == (uintptr_t)(b.trbs + i));
        assert(segment_cpu(&b, a.bus + 16 * i) == (uintptr_t)(a.trbs + i));
    }

    assert(!segment_cpu(&a, a.bus + 4096));
    assert(!segment_cpu(&a, a.bus + 1));
    assert(!segment_cpu(&a, a.bus + (1ULL << 32)));
    assert(!segment_cpu(&a, table_bus));

    xhci_dma_hold_slot(ctrl, 1, &first);
    xhci_dma_object_free(ctrl, a.trbs);
    xhci_dma_object_free(ctrl, b.trbs);
    assert(live == 3);
    xhci_dma_object_free(ctrl, table);
    assert(live == 2 && !ctrl->idle_pci_pages);
    xhci_dma_shutdown(ctrl, TRUE);
    assert(!live && !ctrl->pci_buffers);
    bus_base = 0x100000;
}

int main(void)
{
    struct xhci_ctrl ctrl = {0};
    UBYTE data[64];
    struct xhci_dma_span spans[10];

    assert(xhci_dma_span_map(&ctrl, spans, data, 64, XHCI_MAP_TO_DEVICE));
    assert(spans[0].mapping == XHCI_DMA_DIRECT);
    xhci_dma_span_unmap(&ctrl, spans, 64);

    ctrl.dma_pcie = (struct Library *)&ctrl;
    ctrl.pci_dev = (struct pci_dev *)&ctrl;
    test_errors(&ctrl);
    test_transfers(&ctrl);
    test_failed_endpoint(&ctrl);
    test_objects(&ctrl);

    for (unsigned i = 0; i < 10; ++i)
    {
        assert(xhci_dma_span_map(&ctrl, &spans[i], data, 64, 0));
    }
    for (unsigned i = 1; i < 10; ++i)
    {
        xhci_dma_span_unmap(&ctrl, &spans[i], 0);
    }
    assert(live == 9 && ctrl.idle_pci_pages == 8);
    xhci_dma_span_submit(spans, 1);

    dma_addr_t bus;
    APTR table = xhci_dma_object_alloc(&ctrl, NULL, 2048, 2048, &bus);
    struct xhci_pci_buffer *table_record = ctrl.pci_buffers;
    assert(table && bus && table_record->data == table);
    xhci_dma_shutdown(&ctrl, FALSE);
    assert(live == 2 && sizes[0] && sizes[9]);
    free(table_record);
    free(spans[0].pci); /* Simulate destruction of the metadata pool. */
    puts("PASS PCI transfers, controller objects, ring addresses, slot isolation and reset failure");
}
