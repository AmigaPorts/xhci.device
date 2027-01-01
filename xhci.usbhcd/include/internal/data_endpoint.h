// SPDX-License-Identifier: MPL-2.0
#pragma once

static BOOL activateEndpoint(struct Controller* host, struct Endpoint* ep)
{
    struct Slot* slot = ep->slot;
    if (slot->hub && !slot->hub_ports) {
        return FALSE;
    }

    unsigned index = ep->index;
    unsigned packet = ep->packet;
    BOOL bulk = ep->bulk;
    BOOL read = (index & 1) != 0;
    ULONG stride = host->bus.stride;
    ULONG* input = (ULONG*)(slot->dma.data + XHC_PAGE);
    ULONG* context = input + (index + 1) * stride;
    unsigned last = slot->max_dci > index ? slot->max_dci : index;
    memset(input, 0, XHC_PAGE);
    input[1] = le32(1u | (1u << index));
    writeSlotContext(input + stride, slot, last, FALSE);
    context[0] = le32(ep->interval << 16);
    unsigned endpointType = bulk ? (read ? 6 : 2) : 7;
    context[1] = le32((packet << 16) | (endpointType << 3) | (3u << 1));
    context[2] = le32(ep->ring.bus | 1);
    context[4] = le32(bulk ? packet : (packet << 16) | packet);
    host->exec->CacheClearE(input, (index + 2) * stride * 4, CACRF_ClearD);
    if (command(host, slot->dma.bus + XHC_PAGE, (slot->id << 24) | (XHC_CONFIGURE << 10)) != slot->id) {
        return FALSE;
    }

    ep->deferred = FALSE;
    return TRUE;
}

static struct Endpoint* configureDataEndpoint(
    struct Controller* host, struct Slot* slot, const struct USBBusEPDsc* descriptor, APTR handle)
{
    if (!descriptor || !(descriptor->ed_Address & 15) || (descriptor->ed_Address & 0x70)) {
        return NULL;
    }

    BOOL read = (descriptor->ed_Address & 0x80) != 0;
    unsigned index = 2 * (descriptor->ed_Address & 15) + read;
    unsigned packet = LE_WORD(descriptor->ed_MaxPacketSize);
    unsigned type = descriptor->ed_Attributes & 3;
    unsigned interval = descriptor->ed_Interval;
    BOOL bulk = type == USBEPTT_BULK;
    if (bulk) {
        // A page must end on a packet boundary until the final transfer.
        if (slot->speed == 3) {
            if (packet != 512) {
                return NULL;
            }
        } else if (slot->speed != 1 || packet < 8 || packet > 64 || (packet & (packet - 1))) {
            return NULL;
        }
        interval = 0;
    } else if (type != USBEPTT_INTERRUPT || !read || !packet || packet > 1024 || !interval) {
        return NULL;
    } else if (slot->speed == 3) {
        if (interval > 16) {
            return NULL;
        }
        --interval;
    } else {
        unsigned frames = interval;
        interval = 3;
        while (frames > 1) {
            frames >>= 1;
            ++interval;
        }
    }

    struct Endpoint* ep = slot->endpoints + index;
    if (ep->handle || ep->active || !newEndpoint(host, slot, index, bulk)) {
        return NULL;
    }
    ep->bulk = bulk;
    ep->packet = packet;
    ep->interval = interval;
    // usbsys opens the status endpoint before it reads the hub descriptor.
    // Configure it on first use so the controller gets the actual port count.
    ep->deferred = slot->hub && !slot->hub_ports;
    if (!ep->deferred && !activateEndpoint(host, ep)) {
        if (!host->bus.failed) {
            freeBlock(host, &ep->dma);
            memset(ep, 0, sizeof(*ep));
        }
        return NULL;
    }

    ep->handle = handle;
    if (index > slot->max_dci) {
        slot->max_dci = index;
    }
    return ep;
}

// OS4 can release its boot driver and bind hid.usbfd to the same interface.
// Drop the old context before reusing its endpoint number or releasing DMA.
static void dropDataEndpoint(struct Controller* host, struct Endpoint* ep)
{
    struct Slot* slot = ep->slot;
    if (!prepareEndpoint(host, ep)) {
        return;
    }

    unsigned last = slot->max_dci;
    while (last > 1 && (last == ep->index || !slot->endpoints[last].dma.allocation)) {
        --last;
    }
    if (ep->deferred) {
        slot->max_dci = last;
        freeBlock(host, &ep->dma);
        memset(ep, 0, sizeof(*ep));
        return;
    }

    ULONG stride = host->bus.stride;
    ULONG* input = (ULONG*)(slot->dma.data + XHC_PAGE);
    memset(input, 0, XHC_PAGE);
    input[0] = le32(1u << ep->index);
    input[1] = le32(1);
    writeSlotContext(input + stride, slot, last, FALSE);
    host->exec->CacheClearE(input, 2 * stride * 4, CACRF_ClearD);

    if (command(host, slot->dma.bus + XHC_PAGE, (slot->id << 24) | (XHC_CONFIGURE << 10)) == slot->id) {
        slot->max_dci = last;
        freeBlock(host, &ep->dma);
        memset(ep, 0, sizeof(*ep));
    }
}
