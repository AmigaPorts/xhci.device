// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "topology.h"

static void recordChunk(struct Controller* host, struct Endpoint* ep, struct USBIOReqHCD* request)
{
    ULONG offset = ep->bulk ? request->io_Actual : 0;
    if (ep->read && ep->actual) {
        UBYTE* buffer = ep->dma.data + XHC_PAGE;
        host->exec->CacheClearE(buffer, ep->actual, CACRF_InvalidateD);
        memcpy((UBYTE*)request->io_Data + offset, buffer, ep->actual);
    }
    request->io_Actual = offset + ep->actual;
}

static void complete(struct Controller* host, struct Endpoint* ep, LONG error)
{
    struct USBIOReqHCD* request = ep->request;
    ep->request = NULL;
    if (!request) {
        return;
    }
    request->io_Error = error;
    if (!error) {
        recordChunk(host, ep, request);
        if (ep->index == 1) {
            observeControl(ep->slot, request->io_SetupData, request->io_Data, request->io_Actual);
        }
    }
    host->exec->ReplyMsg(&request->io_Message);
}

static void armTransfer(struct Controller* host, struct Endpoint* ep)
{
    ep->active = TRUE;
    ++host->bus.outstanding;
    if (ep->bulk) {
        ++host->bus.bulkOutstanding;
    }
}

static void retireTransfer(struct Controller* host, struct Endpoint* ep, LONG error)
{
    ep->active = FALSE;
    --host->bus.outstanding;
    if (ep->bulk) {
        --host->bus.bulkOutstanding;
    }
    complete(host, ep, error);
}

static ULONG previousTrb(const struct Ring* ring, ULONG address)
{
    // The last entry is a Link TRB, never a transfer stage.
    if (address == ring->bus) {
        return ring->bus + (XHC_SEGMENT - 2) * sizeof(struct Trb);
    }
    return address - sizeof(struct Trb);
}

static BOOL matchesTransfer(const struct Endpoint* ep, ULONG address)
{
    if (address == ep->final) {
        return TRUE;
    }
    if (ep->index != 1) {
        return FALSE;
    }

    // EP0 has Setup, optional Data and Status. A late event from a
    // different control transfer must not truncate or retire this one.
    ULONG previous = previousTrb(&ep->ring, ep->final);
    return address == previous || (ep->length && address == previousTrb(&ep->ring, previous));
}

static LONG transferError(ULONG code)
{
    return code == XHC_STALL ? USBERR_STALL : USBERR_XFERFAIL;
}

static struct Endpoint* finishTransfer(struct Controller* host, struct Trb* event)
{
    unsigned slot = event->control >> 24;
    unsigned index = (event->control >> 16) & 31;
    if (!slot || slot > host->bus.count || !host->bus.slots[slot] || !index) {
        return NULL;
    }
    struct Endpoint* ep = &host->bus.slots[slot]->endpoints[index];
    if (!ep->active || event->high || !matchesTransfer(ep, event->low)) {
        return NULL;
    }
    unsigned code = event->status >> 24;
    ULONG residual = event->status & 0xffffff;
    LONG result = 0;
    if (code == XHC_SHORT && residual <= ep->length) {
        ep->actual = ep->length - residual;
        if (ep->final != event->low) {
            return NULL;
        }
    } else if (code != XHC_SUCCESS || ep->final != event->low) {
        // xHCI 1.2 section 4.8. An endpoint can halt without a device STALL.
        // Recover the ring before the next request, preserving the USB error.
        ep->halted = code == XHC_STALL || code == XHC_TRANSACTION_ERROR || code == XHC_BABBLE ||
            code == XHC_SPLIT_ERROR || code == XHC_EVENT_LOST;
        result = transferError(code);
    }
    if (ep->bulk && ep->request && !ep->stopping && code == XHC_SUCCESS &&
        ep->length < ep->request->io_Length - ep->request->io_Actual) {
        recordChunk(host, ep, ep->request);
        return ep;
    }

    retireTransfer(host, ep, result);
    return ep;
}
