// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "queue.h"
#include "completion.h"

static ULONG chunkCapacity(const struct DmaBlock* dma)
{
    // A Normal TRB cannot span a 64 KiB boundary. Both limits are
    // page-aligned so every non-final chunk ends on a packet boundary.
    ULONG space = dma->size - XHC_PAGE;
    ULONG boundary = 0x10000u - ((dma->bus + XHC_PAGE) & 0xffffu);
    return space < boundary ? space : boundary;
}

static void submitChunk(struct Controller* host, struct Endpoint* ep)
{
    struct USBIOReqHCD* request = ep->request;
    ULONG remaining = request->io_Length - request->io_Actual;
    ULONG capacity = chunkCapacity(&ep->dma);
    ULONG length = remaining > capacity ? capacity : remaining;
    if (!ep->read && length) {
        UBYTE* buffer = ep->dma.data + XHC_PAGE;
        memcpy(buffer, (UBYTE*)request->io_Data + request->io_Actual, length);
        host->exec->CacheClearE(buffer, length, CACRF_ClearD);
    }

    ep->actual = ep->length = length;
    ULONG flags = (1u << 10) | 32 | (ep->read ? 4 : 0);
    ep->final = enqueue(host, &ep->ring, ep->dma.bus + XHC_PAGE, 0, length, flags, FALSE);
    host->pci->pci_outl(ep->index, host->db + ep->slot->id * 4);
}

static void startTransfer(struct Controller* host, struct Endpoint* ep, struct USBIOReqHCD* request)
{
    ep->read = ep->index & 1;
    armTransfer(host, ep);
    ep->request = request;
    submitChunk(host, ep);
}

static void cancelTransfers(struct Controller* host, struct Endpoint* ep, LONG error)
{
    // Return the oldest request first. The controller may still own the
    // private DMA buffer until Stop Endpoint or a transfer event retires it.
    complete(host, ep, error);

    struct USBIOReqHCD* io;
    while ((io = takeTransfer(ep, NULL))) {
        io->io_Error = error;
        host->exec->ReplyMsg(&io->io_Message);
    }
}

static void deliver(struct Controller* host, struct Trb* event)
{
    struct Endpoint* ep = finishTransfer(host, event);
    if (ep && ep->active) {
        submitChunk(host, ep);
    } else if (ep && !ep->stopping && ep->first) {
        if (ep->halted) {
            cancelTransfers(host, ep, transferError(event->status >> 24));
        } else {
            startTransfer(host, ep, takeTransfer(ep, NULL));
        }
    }
}

static BOOL tryBulkCompletion(struct Controller* host, struct Endpoint* ep)
{
    struct Trb event;
    if (!eventReady(host, &event) || ((event.control >> 10) & 63) != XHC_TRANSFER) {
        return FALSE;
    }

    deliver(host, &event);
    return !ep->active && !host->bus.check_ports;
}
