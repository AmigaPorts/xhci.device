// SPDX-License-Identifier: MPL-2.0
#pragma once

// A transfer error can halt the endpoint. AbortIO can also leave an outstanding
// transfer into the private DMA buffer. Neither may consume a new request.
static BOOL prepareEndpoint(struct Controller* host, struct Endpoint* ep)
{
    ULONG slot = ep->slot->id;
    ULONG target = (slot << 24) | (ep->index << 16);
    if (ep->active) {
        if (ep->request) {
            return FALSE;
        }
        ep->stopping = TRUE;
        ULONG result = command(host, 0, target | (XHC_STOP_EP << 10));
        ep->stopping = FALSE;
        if (result != slot) {
            return FALSE;
        }
        // A transfer event may have retired the request ahead of Stop Endpoint.
        if (ep->active) {
            retireTransfer(host, ep, IOERR_ABORTED);
        }
        ep->stopped = TRUE;
    }
    if (ep->halted) {
        if (command(host, 0, target | (XHC_RESET_EP << 10)) != slot) {
            return FALSE;
        }
        ep->halted = FALSE;
        ep->stopped = TRUE;
    }
    if (ep->stopped) {
        // With one outstanding TD, the producer position skips exactly the
        // cancelled or stalled TD, including any unexecuted status stage.
        ULONG next = ep->ring.bus + ep->ring.index * sizeof(struct Trb);
        if (command(host, next | ep->ring.cycle, target | (XHC_SET_DEQUEUE << 10)) != slot) {
            return FALSE;
        }
        ep->stopped = FALSE;
    }
    return TRUE;
}

// xHCI 1.2 section 6.2.3.3. Full-speed EP0 starts at eight bytes. Wait
// until it is idle, outside the completion loop, before updating the size.
static BOOL updateControlPacket(struct Controller* host, struct Endpoint* ep)
{
    struct Slot* slot = ep->slot;
    unsigned packet = slot->control_packet;
    if (!packet || ep->packet == packet) {
        return TRUE;
    }

    ULONG stride = host->bus.stride;
    ULONG* input = (ULONG*)(slot->dma.data + XHC_PAGE);
    memset(input, 0, XHC_PAGE);
    input[1] = le32(1u << 1);
    input[2 * stride + 1] = le32(packet << 16);
    host->exec->CacheClearE(input, 3 * stride * 4, CACRF_ClearD);
    if (command(host, slot->dma.bus + XHC_PAGE, (slot->id << 24) | (XHC_EVALUATE << 10)) != slot->id) {
        return FALSE;
    }

    ep->packet = packet;
    return TRUE;
}
