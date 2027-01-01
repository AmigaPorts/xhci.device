// SPDX-License-Identifier: MPL-2.0
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef void* APTR;
typedef uint32_t ULONG;
typedef int32_t LONG;
typedef uint8_t UBYTE;
typedef int BOOL;
enum { TRUE = 1, FALSE = 0, USBERR_STALL = -32, USBERR_XFERFAIL = -33, CACRF_InvalidateD = 1, CACRF_ClearD = 2 };

struct Node {
    struct Node* ln_Succ;
    struct Node* ln_Pred;
};
struct Message {
    struct Node mn_Node;
    unsigned order;
};
struct USBIOReqHCD {
    struct Message io_Message;
    APTR io_Data;
    APTR io_SetupData;
    ULONG io_Length;
    ULONG io_Actual;
    LONG io_Error;
};

#include "bus.h"

struct Exec {
    void (*CacheClearE)(void*, ULONG, ULONG);
    void (*ReplyMsg)(struct Message*);
    void (*Forbid)(void);
    void (*Permit)(void);
    void (*FreeVec)(APTR);
};
struct PCI {
    void (*pci_outl)(ULONG, UBYTE*);
};
struct Controller {
    struct Exec* exec;
    struct PCI* pci;
    struct Bus bus;
    UBYTE* db;
};
static ULONG lastLength;
static ULONG lastCacheOp;
static ULONG lastCacheLength;
static unsigned replies;
static unsigned submitted;
static UBYTE doorbell[8];
static UBYTE dma[XHC_PAGE + XHC_BULK_BUFFER];

static void reply(struct Message* msg)
{
    assert(!msg->order);
    msg->order = ++replies;
}

static void syncCache(void* buffer, ULONG length, ULONG op)
{
    assert(buffer == dma + XHC_PAGE && length && length <= XHC_BULK_BUFFER);
    lastCacheOp = op;
    lastCacheLength = length;
}

static void ringDoorbell(ULONG index, UBYTE* address)
{
    assert((index == 3 || index == 4) && address == doorbell + 4);
    ++submitted;
}

static ULONG enqueue(
    struct Controller* host, struct Ring* ring, ULONG low, ULONG high, ULONG length, ULONG control, BOOL defer)
{
    assert(host->bus.outstanding == 1 && low == 0x3000 && high == 0);
    assert(length <= XHC_BULK_BUFFER && (control >> 10) == 1 && !defer);
    assert(control & 32);
    assert(!!(control & 4) == (ring == &host->bus.slots[1]->endpoints[3].ring));
    lastLength = length;
    return ring->bus + ring->index++ * sizeof(struct Trb);
}

static struct Trb* pending;

static BOOL eventReady(struct Controller* host, struct Trb* event)
{
    if (!pending) {
        return FALSE;
    }

    *event = *pending;
    pending = NULL;
    if (((event->control >> 10) & 63) == XHC_PORT) {
        host->bus.check_ports = TRUE;
    }
    return TRUE;
}

#include "transfers.h"

enum { IOERR_ABORTED = -2 };
static unsigned locked, freed, disabled;
static ULONG disableResult;
static struct Trb lateRead;

static void forbid(void)
{
    ++locked;
}

static void permit(void)
{
    assert(locked);
    --locked;
}

static void freeSlot(APTR slot)
{
    assert(slot && disabled && !locked);
    ++freed;
}

static void freeBlock(struct Controller* host, struct DmaBlock* block)
{
    assert(!host->bus.slots[1] && disabled && !locked);
    if (block->allocation) {
        ++freed;
    }
}

static ULONG command(struct Controller* host, ULONG parameter, ULONG control)
{
    assert(!parameter && control == ((1 << 24) | (XHC_DISABLE_SLOT << 10)));
    assert(!freed && locked);
    // The command loop consumes transfer events before its own completion.
    deliver(host, &lateRead);
    struct Trb disk = {.control = (2 << 24) | (4 << 16), .low = 0x8000, .status = XHC_SUCCESS << 24};
    deliver(host, &disk);
    disabled = disableResult == 1;
    return disableResult;
}

#include "slot.h"

static void disconnectTest(struct Controller* host, ULONG result, BOOL bulk)
{
    UBYTE buffer[XHC_PAGE + 1] = {0};
    struct USBIOReqHCD a = {.io_Data = buffer, .io_Length = bulk ? sizeof(buffer) : 4};
    struct USBIOReqHCD b = {.io_Data = buffer, .io_Length = 4};
    struct Slot slot = {.id = 1, .max_dci = 3, .dma.allocation = dma};
    struct Endpoint* ep = &slot.endpoints[3];
    *ep = (struct Endpoint){.slot = &slot, .index = 3, .handle = &a, .bulk = bulk,
        .dma = {.allocation = dma, .data = dma, .bus = 0x2000, .size = 2 * XHC_PAGE}, .ring.bus = 0x2000};
    struct Slot disk = {.id = 2, .max_dci = 4};
    struct USBIOReqHCD write = {.io_Length = 512};
    struct Endpoint* out = &disk.endpoints[4];
    *out = (struct Endpoint){.slot = &disk, .index = 4, .handle = &write, .bulk = TRUE,
        .request = &write, .length = 512, .actual = 512, .final = 0x8000};
    struct Slot* slots[] = {NULL, &slot, &disk};
    struct Controller local = *host;
    local.bus.slots = slots;
    local.bus.count = 2;
    disabled = freed = 0;
    disableResult = result;
    memset(dma + XHC_PAGE, 0x55, sizeof(buffer));
    startTransfer(&local, ep, &a);
    queueTransfer(ep, &b);
    armTransfer(&local, out);
    lateRead = (struct Trb){.control = (1 << 24) | (3 << 16), .low = ep->final, .status = XHC_SUCCESS << 24};
    unsigned before = submitted;

    dropSlot(&local, &slot);
    assert(submitted == before && !buffer[0]);
    assert(a.io_Error == IOERR_ABORTED && b.io_Error == IOERR_ABORTED);
    assert(a.io_Message.order && b.io_Message.order == a.io_Message.order + 1);
    assert(!ep->handle && !ep->request && !ep->first && !ep->last);
    assert(!locked && !local.bus.outstanding && slot.detached);
    assert(!local.bus.bulkOutstanding && slots[2] == &disk && !disk.detached);
    assert(write.io_Message.order && !write.io_Error && write.io_Actual == 512);
    if (result != slot.id) {
        assert(slots[1] == &slot && !freed);
        disableResult = slot.id;
        dropSlot(&local, &slot);
    }
    assert(!slots[1] && freed == 3 && !locked);
}

static void keyboardBurstTest(struct Controller* host, struct Slot* slot)
{
    struct Endpoint* ep = &slot->endpoints[3];
    *ep = (struct Endpoint){.slot = slot, .index = 3,
        .dma = {.data = dma, .bus = 0x2000, .size = 2 * XHC_PAGE}, .ring.bus = 0x2000};
    struct USBIOReqHCD reads[3] = {0};
    UBYTE reports[3][8] = {0};
    struct Trb event = {.control = (1 << 24) | (3 << 16), .status = XHC_SUCCESS << 24};
    unsigned first = replies;
    unsigned before = submitted;

    // usbsys.device can let all three keyboard reads finish before
    // returning the buffers. The next batch must restart an idle endpoint.
    for (unsigned batch = 0; batch < 2; ++batch) {
        for (unsigned i = 0; i < 3; ++i) {
            reads[i] = (struct USBIOReqHCD){.io_Data = reports[i], .io_Length = sizeof(reports[i])};
        }
        startTransfer(host, ep, &reads[0]);
        queueTransfer(ep, &reads[1]);
        queueTransfer(ep, &reads[2]);
        for (unsigned i = 0; i < 3; ++i) {
            assert(ep->request == &reads[i] && host->bus.outstanding == 1);
            assert(lastLength == sizeof(reports[i]));
            memset(dma + XHC_PAGE, batch * 3 + i + 1, lastLength);
            event.low = ep->final;
            deliver(host, &event);
            assert(reads[i].io_Message.order == first + batch * 3 + i + 1);
            assert(!reads[i].io_Error && reads[i].io_Actual == sizeof(reports[i]));
        }
        assert(!ep->active && !ep->request && !ep->first && !ep->last);
        assert(!host->bus.outstanding && !host->bus.bulkOutstanding);
        for (unsigned i = 0; i < 3; ++i) {
            assert(reports[i][0] == batch * 3 + i + 1 && reports[i][7] == reports[i][0]);
        }
        deliver(host, &event);
        assert(replies == first + (batch + 1) * 3 && submitted == before + (batch + 1) * 3);
    }
}

static void keyboardUnbindTest(struct Controller* host, struct Slot* slot)
{
    struct Endpoint* ep = &slot->endpoints[3];
    *ep = (struct Endpoint){.slot = slot, .index = 3,
        .dma = {.data = dma, .bus = 0x2000, .size = 2 * XHC_PAGE}, .ring.bus = 0x2000};
    struct USBIOReqHCD reads[3] = {0};
    UBYTE reports[3][8] = {0};
    unsigned first = replies;
    unsigned before = submitted;

    for (unsigned i = 0; i < 3; ++i) {
        reads[i].io_Data = reports[i];
        reads[i].io_Length = sizeof(reports[i]);
    }
    startTransfer(host, ep, &reads[0]);
    queueTransfer(ep, &reads[1]);
    queueTransfer(ep, &reads[2]);

    // Releasing the boot keyboard driver returns all its buffers while the
    // old interrupt transfer can still complete into private DMA storage.
    cancelTransfers(host, ep, IOERR_ABORTED);
    for (unsigned i = 0; i < 3; ++i) {
        assert(reads[i].io_Message.order == first + i + 1);
        assert(reads[i].io_Error == IOERR_ABORTED && !reads[i].io_Actual);
    }
    assert(!ep->request && !ep->first && !ep->last);
    assert(ep->active && host->bus.outstanding == 1);

    memset(dma + XHC_PAGE, 0x55, sizeof(reports[0]));
    struct Trb late = {.control = (1 << 24) | (3 << 16), .low = ep->final, .status = XHC_SUCCESS << 24};
    deliver(host, &late);
    assert(!ep->active && !host->bus.outstanding);
    assert(submitted == before + 1 && replies == first + 3);
    for (unsigned i = 0; i < 3; ++i) {
        assert(!reports[i][0] && !reads[i].io_Actual);
    }
}

static void fastBulkTest(struct Controller* host, struct Slot* slot)
{
    UBYTE buffer[XHC_BULK_BUFFER + 17];
    struct Endpoint* ep = &slot->endpoints[3];
    *ep = (struct Endpoint){.slot = slot, .index = 3, .bulk = TRUE,
        .dma = {.data = dma, .bus = 0x2000, .size = sizeof(dma)}, .ring.bus = 0x2000};
    struct USBIOReqHCD request = {.io_Data = buffer, .io_Length = sizeof(buffer)};
    struct Trb event = {.control = (1 << 24) | (3 << 16) | (XHC_TRANSFER << 10), .status = XHC_SUCCESS << 24};
    struct Trb port = {.control = XHC_PORT << 10};

    startTransfer(host, ep, &request);
    assert(lastLength == XHC_BULK_BUFFER && !tryBulkCompletion(host, ep));
    pending = &port;
    assert(!tryBulkCompletion(host, ep) && host->bus.check_ports);
    host->bus.check_ports = FALSE;

    event.low = ep->final;
    pending = &event;
    memset(dma + XHC_PAGE, 0x43, lastLength);
    assert(!tryBulkCompletion(host, ep) && lastLength == 17 && !request.io_Message.order);
    assert(request.io_Actual == XHC_BULK_BUFFER);
    event.low = ep->final;
    pending = &event;
    memset(dma + XHC_PAGE, 0x22, lastLength);
    assert(tryBulkCompletion(host, ep) && request.io_Message.order);
    assert(buffer[XHC_BULK_BUFFER - 1] == 0x43 && buffer[sizeof(buffer) - 1] == 0x22);
    assert(request.io_Actual == sizeof(buffer) && !host->bus.outstanding);

    for (ULONG bus = 0; bus < 0x20000; bus += XHC_PAGE) {
        ep->dma.bus = bus;
        ULONG length = chunkCapacity(&ep->dma);
        ULONG first = bus + XHC_PAGE;
        assert(length && length <= XHC_BULK_BUFFER && length % XHC_PAGE == 0);
        assert((first >> 16) == ((first + length - 1) >> 16));
    }
}

static void bulkTest(struct Controller* host, struct Slot* slot, unsigned index)
{
    BOOL input = index & 1;
    struct Endpoint* ep = &slot->endpoints[index];
    *ep = (struct Endpoint){.slot = slot, .index = index, .bulk = TRUE,
        .dma = {.data = dma, .bus = 0x2000, .size = 2 * XHC_PAGE}, .ring.bus = 0x2000};
    UBYTE buffer[2 * XHC_PAGE + 11];
    memset(buffer, 0xcd, sizeof(buffer));
    memset(buffer + XHC_PAGE, 0xab, XHC_PAGE);
    struct USBIOReqHCD a = {.io_Data = buffer, .io_Length = sizeof(buffer)};
    struct USBIOReqHCD b = {0};
    struct Trb event = {.control = (1 << 24) | (index << 16), .status = XHC_SUCCESS << 24};

    startTransfer(host, ep, &a);
    queueTransfer(ep, &b);
    for (unsigned i = 0; i < 3; ++i) {
        ULONG offset = i * XHC_PAGE;
        assert(lastLength == (i == 2 ? 11 : XHC_PAGE));
        assert(a.io_Actual == offset && ep->request == &a && !a.io_Message.order);
        if (input) {
            memset(dma + XHC_PAGE, i + 1, lastLength);
        } else {
            assert(lastCacheLength == lastLength && lastCacheOp == CACRF_ClearD);
            assert(!memcmp(dma + XHC_PAGE, buffer + offset, lastLength));
        }
        event.low = ep->final;
        deliver(host, &event);
        if (input) {
            assert(lastCacheOp == CACRF_InvalidateD && lastCacheLength == (i == 2 ? 11 : XHC_PAGE));
            assert(buffer[offset] == i + 1 && buffer[offset + lastCacheLength - 1] == i + 1);
        }
    }

    assert(a.io_Actual == sizeof(buffer) && !a.io_Error && a.io_Message.order);
    assert(ep->request == &b && !lastLength && host->bus.bulkOutstanding == 1);
    deliver(host, &event);
    assert(!b.io_Message.order);
    event.low = ep->final;
    deliver(host, &event);
    assert(b.io_Message.order == a.io_Message.order + 1 && !b.io_Actual && !host->bus.outstanding);

    a.io_Actual = a.io_Message.order = 0;
    startTransfer(host, ep, &a);
    event.low = ep->final;
    deliver(host, &event);
    assert(a.io_Actual == XHC_PAGE);
    event.low = ep->final;
    if (input) {
        memset(dma + XHC_PAGE, 9, XHC_PAGE);
        event.status = (XHC_SHORT << 24) | (XHC_PAGE - 7);
        deliver(host, &event);
        assert(a.io_Actual == XHC_PAGE + 7 && !a.io_Error);
        assert(buffer[XHC_PAGE + 6] == 9 && buffer[XHC_PAGE + 7] == 2);
    } else {
        complete(host, ep, -2);
        unsigned before = submitted;
        deliver(host, &event);
        assert(a.io_Actual == XHC_PAGE && a.io_Error == -2 && before == submitted);
    }
    assert(a.io_Message.order && !ep->request && !host->bus.outstanding && !host->bus.bulkOutstanding);

    // A bad residual must not underflow the byte count or copy stale DMA data.
    a.io_Actual = a.io_Message.order = 0;
    startTransfer(host, ep, &a);
    event.low = ep->final;
    event.status = (XHC_SHORT << 24) | (XHC_PAGE + 1);
    deliver(host, &event);
    assert(a.io_Error == USBERR_XFERFAIL && !a.io_Actual && !host->bus.bulkOutstanding);

    // Keep the completed prefix if the next transaction stalls. No queued
    // request may be issued to this endpoint until it has been reset.
    a.io_Message.order = b.io_Message.order = 0;
    startTransfer(host, ep, &a);
    queueTransfer(ep, &b);
    event.low = ep->final;
    event.status = XHC_SUCCESS << 24;
    deliver(host, &event);
    event.low = ep->final;
    event.status = XHC_STALL << 24;
    deliver(host, &event);
    assert(a.io_Actual == XHC_PAGE && a.io_Error == USBERR_STALL && b.io_Error == USBERR_STALL);
    assert(ep->halted && !ep->request && !ep->first && !ep->last);
    assert(!host->bus.outstanding && !host->bus.bulkOutstanding);
}

int main(void)
{
    struct Exec exec = {syncCache, reply, forbid, permit, freeSlot};
    struct PCI pci = {ringDoorbell};
    struct Slot slot = {.id = 1};
    struct Slot* slots[] = {NULL, &slot};
    struct Controller host = {.exec = &exec, .pci = &pci, .db = doorbell, .bus = {.slots = slots, .count = 1}};
    struct Endpoint* ep = &slot.endpoints[3];
    *ep = (struct Endpoint){.slot = &slot, .index = 3,
        .dma = {.data = dma, .bus = 0x2000, .size = 2 * XHC_PAGE}, .ring.bus = 0x2000};
    struct USBIOReqHCD io[4] = {0};
    UBYTE output[4][4] = {0};
    for (unsigned i = 0; i < 4; ++i) {
        io[i].io_Data = output[i];
        io[i].io_Length = 4;
    }
    startTransfer(&host, ep, &io[0]);
    for (unsigned i = 1; i < 4; ++i) {
        queueTransfer(ep, &io[i]);
    }
    for (unsigned i = 0; i < 4; ++i) {
        assert(submitted == i + 1 && ep->request == &io[i]);
        memset(dma + XHC_PAGE, i + 1, 4);
        struct Trb event = {.control = (1 << 24) | (3 << 16), .low = ep->final, .status = XHC_SUCCESS << 24};
        if (i) {
            // A late event from the previous interrupt read must not consume
            // the next buffer or advance the queue.
            struct Trb late = event;
            late.low -= sizeof(struct Trb);
            late.status = (XHC_SHORT << 24) | 2;
            deliver(&host, &late);
            assert(ep->active && ep->actual == 4 && ep->request == &io[i]);
            late.status = XHC_SUCCESS << 24;
            deliver(&host, &late);
            assert(!io[i].io_Message.order && ep->request == &io[i]);
            assert(host.bus.outstanding == 1 && submitted == i + 1);
        }
        deliver(&host, &event);
        assert(io[i].io_Message.order == i + 1 && io[i].io_Actual == 4);
    }
    for (unsigned i = 0; i < 4; ++i) {
        assert(output[i][0] == i + 1 && output[i][3] == i + 1);
    }
    assert(!ep->active && !ep->request && !host.bus.outstanding && !ep->first);

    // A second interrupt read must never ring a halted endpoint's doorbell.
    const ULONG errors[] = {XHC_STALL, XHC_TRANSACTION_ERROR, XHC_BABBLE, XHC_SPLIT_ERROR, XHC_EVENT_LOST};
    for (unsigned i = 0; i < sizeof(errors) / sizeof(errors[0]); ++i) {
        unsigned before = submitted;
        LONG expected = errors[i] == XHC_STALL ? USBERR_STALL : USBERR_XFERFAIL;
        memset(io, 0, sizeof(io));
        ep->halted = FALSE;
        for (unsigned n = 0; n < 2; ++n) {
            io[n].io_Data = output[n];
            io[n].io_Length = 4;
        }
        startTransfer(&host, ep, &io[0]);
        queueTransfer(ep, &io[1]);
        struct Trb error = {.control = (1 << 24) | (3 << 16), .low = ep->final, .status = errors[i] << 24};
        deliver(&host, &error);
        assert(submitted == before + 1 && ep->halted);
        assert(io[0].io_Error == expected && io[1].io_Error == expected);
        assert(io[0].io_Message.order && io[1].io_Message.order == io[0].io_Message.order + 1);
        assert(!host.bus.outstanding && !ep->first && !ep->last && !ep->active);
    }
    keyboardBurstTest(&host, &slot);
    keyboardUnbindTest(&host, &slot);
    bulkTest(&host, &slot, 3);
    bulkTest(&host, &slot, 4);
    fastBulkTest(&host, &slot);
    disconnectTest(&host, 1, FALSE);
    disconnectTest(&host, 0, FALSE);
    disconnectTest(&host, 2, TRUE);
    puts("PASS three queued keyboard reads, idle completion and buffer reuse");
    puts("PASS keyboard unbind, ordered cancellation and late completion");
    puts("PASS interrupt and bulk disconnect, unrelated disk I/O, disable failure and mismatched slot");
    puts("PASS immediate bulk completion, delayed data, port event and 64 KiB boundaries");
    puts("PASS bulk IN/OUT, FIFO, short read, zero length, abort and late completion");
    puts("PASS ordered DMA completion, stale interrupts, separate buffers and five endpoint halt cases");
}
