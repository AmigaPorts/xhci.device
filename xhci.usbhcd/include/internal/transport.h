// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "ring.h"

static void freeBlock(struct Controller* host, struct DmaBlock* block)
{
    if (block->allocation) {
        host->exec->EndDMA(block->data, block->size, 0);
        host->pci->ReleaseDMAMemoryForBoard(host->board, block->allocation, block->size + XHC_PAGE - 1);
        memset(block, 0, sizeof(*block));
    }
}

static BOOL allocateBlock(struct Controller* host, struct DmaBlock* block, ULONG size)
{
    struct PCIEIFace* pci = host->pci;
    ULONG total = size + XHC_PAGE - 1;
    UBYTE* raw = pci->AllocateDMAMemoryForBoard(host->board, total, MEM_NONCACHEABLE);
    if (!raw) {
        return FALSE;
    }

    ULONG address = (ULONG)pci->pci_logic_to_physic_addr(raw, host->board);
    ULONG delta = -address & (XHC_PAGE - 1);
    UBYTE* data = raw + delta;
    if (!address || address > ~0UL - total || ((ULONG)data & 3)) {
        goto fail;
    }
    for (ULONG i = 0; i < size; i += XHC_PAGE) {
        if ((ULONG)pci->pci_logic_to_physic_addr(data + i, host->board) != address + delta + i) {
            goto fail;
        }
    }

    memset(data, 0, size);
    if (!host->exec->StartDMA(data, size, 0)) {
        goto fail;
    }
    *block = (struct DmaBlock){raw, data, address + delta, size};
    return TRUE;
fail:
    pci->ReleaseDMAMemoryForBoard(host->board, raw, total);
    return FALSE;
}

#include "scratchpads.h"
#include "transfers.h"

static ULONG command(struct Controller* host, ULONG parameter, ULONG control)
{
    struct Bus* bus = &host->bus;
    if (bus->failed) {
        return 0;
    }

    // Only the owning task may consume completions until the command retires.
    host->exec->Forbid();
    ULONG address = enqueue(host, &bus->commands, parameter, 0, 0, control, FALSE);
    host->pci->pci_outl(0, host->db);
    ULONG result = 0;
    for (ULONG attempt = 0; attempt < 100000; ++attempt) {
        struct Trb event;
        if (!eventReady(host, &event)) {
            continue;
        }
        ULONG type = (event.control >> 10) & 63;
        if (type == XHC_TRANSFER) {
            deliver(host, &event);
        } else if (type == XHC_COMPLETION && event.low == address && !event.high) {
            if ((event.status >> 24) == XHC_SUCCESS) {
                result = event.control >> 24;
            }
            host->exec->Permit();
            return result;
        } else if (type != XHC_PORT) {
            break;
        }
    }
    bus->failed = TRUE;
    host->exec->Permit();
    return 0;
}

static BOOL waitFor(struct Controller* host, unsigned offset, ULONG mask, ULONG expected)
{
    for (unsigned i = 0; i < 100000; ++i) {
        ULONG status = host->pci->pci_inl(host->op + offset);
        if (status == ~0UL) {
            break;
        }
        if ((status & mask) == expected) {
            return TRUE;
        }
    }
    return FALSE;
}

static void shutdownBus(struct Controller* host)
{
    struct Bus* bus = &host->bus;
    if (bus->dma.allocation) {
        host->pci->pci_outl(0, host->op);
        if (!waitFor(host, 4, 1, 1)) {
            host->pci->pci_write_config_word(4, bus->command & ~4u, host->board);
            return;
        }
        host->pci->pci_outl(2, host->op);
        if (!waitFor(host, 0, 2, 0) || !waitFor(host, 4, 2049, 1)) {
            return;
        }
        host->pci->pci_write_config_word(4, bus->command, host->board);
        freeScratchpads(host);
        freeBlock(host, &bus->dma);
    }
    if (bus->slots) {
        host->exec->FreeVec(bus->slots);
        bus->slots = NULL;
    }
}

static BOOL startBus(struct Controller* host)
{
    struct Bus* bus = &host->bus;
    struct PCIEIFace* pci = host->pci;
    UBYTE* ir = host->rt + 32;
    if (!bus->count || !(pci->pci_inl(host->op + 8) & 1)) {
        return FALSE;
    }

    bus->command = pci->pci_read_config_word(4, host->board);
    bus->slots = host->exec->AllocVecTags((bus->count + 1) * sizeof(*bus->slots), AVT_ClearWithValue, 0, TAG_DONE);
    if (!bus->slots || !allocateBlock(host, &bus->dma, 2 * XHC_PAGE)) {
        goto fail;
    }
    if (!allocateScratchpads(host)) {
        freeBlock(host, &bus->dma);
        goto fail;
    }

    pci->pci_outl(2, host->op);
    if (!waitFor(host, 0, 2, 0) || !waitFor(host, 4, 2049, 1) || !pci->pci_set_master(host->board)) {
        goto fail;
    }

    ringInit(&bus->commands, &bus->dma, XHC_PAGE);
    ringInit(&bus->events, &bus->dma, XHC_PAGE + 1024);
    ULONG* erst = (ULONG*)(bus->dma.data + 2048);
    erst[0] = le32(bus->events.bus);
    erst[2] = le32(XHC_SEGMENT);
    host->exec->CacheClearE(erst, 16, CACRF_ClearD);

    pci->pci_outl(bus->count, host->op + 56);
    program(host, host->op + 48, bus->dma.bus);
    program(host, host->op + 24, bus->commands.bus | 1);
    pci->pci_outl(1, ir + 8);
    program(host, ir + 24, bus->events.bus);
    program(host, ir + 16, bus->dma.bus + 2048);
    pci->pci_outl(1, host->op);
    if (waitFor(host, 4, 1, 0)) {
        return TRUE;
    }
fail:
    shutdownBus(host);
    return FALSE;
}

#include "slot.h"

static BOOL newEndpoint(struct Controller* host, struct Slot* slot, unsigned index, BOOL bulk)
{
    struct Endpoint* ep = slot->endpoints + index;
    if (ep->dma.allocation) {
        return FALSE;
    }

    // Keep the single-page transfer path available on fragmented DMA heaps.
    if ((!bulk || !allocateBlock(host, &ep->dma, XHC_PAGE + XHC_BULK_BUFFER)) &&
        !allocateBlock(host, &ep->dma, 2 * XHC_PAGE)) {
        return FALSE;
    }
    ep->slot = slot;
    ep->index = index;
    ringInit(&ep->ring, &ep->dma, 0);
    return TRUE;
}

static void writeSlotContext(ULONG* context, const struct Slot* slot, unsigned last, BOOL address)
{
    ULONG words[3];
    slotContext(slot, last, address, words);
    for (unsigned i = 0; i < 3; ++i) {
        context[i] = le32(words[i]);
    }
}

static struct Slot* newSlot(struct Controller* host, const struct Slot* parent, ULONG port, ULONG deviceSpeed)
{
    struct Bus* bus = &host->bus;
    struct Route route = {0};
    ULONG speed, rootPort;
    if (parent) {
        switch (deviceSpeed) {
            case USB_SPEED_LOW: speed = 2; break;
            case USB_SPEED_FULL: speed = 1; break;
            case USB_SPEED_HIGH: speed = 3; break;
            default: return NULL;
        }
        if (!downstreamRoute(parent, port, speed, &route)) {
            return NULL;
        }
        rootPort = parent->port;
    } else {
        if (port >= host->ports) {
            return NULL;
        }
        ULONG state = host->pci->pci_inl(portReg(host, port + 1));
        speed = (state >> 10) & 15;
        if ((state & 3) != 3 || !speed || speed > 3) {
            return NULL;
        }
        rootPort = port + host->first_port;
    }

    struct Slot* slot = host->exec->AllocVecTags(sizeof(*slot), AVT_ClearWithValue, 0, TAG_DONE);
    if (!slot) {
        return NULL;
    }
    slot->id = command(host, 0, (bus->protocol << 16) | (XHC_ENABLE_SLOT << 10));
    if (!slot->id || slot->id > bus->count || bus->slots[slot->id]) {
        host->exec->FreeVec(slot);
        return NULL;
    }
    bus->slots[slot->id] = slot;
    slot->port = rootPort;
    slot->route = route;
    slot->speed = speed;
    slot->max_dci = 1;
    if (!allocateBlock(host, &slot->dma, 2 * XHC_PAGE) || !newEndpoint(host, slot, 1, FALSE)) {
        goto fail;
    }

    ULONG* dcbaa = (ULONG*)bus->dma.data;
    dcbaa[2 * slot->id] = le32(slot->dma.bus);
    host->exec->CacheClearE(&dcbaa[2 * slot->id], 8, CACRF_ClearD);
    ULONG* input = (ULONG*)(slot->dma.data + XHC_PAGE);
    ULONG* context = input + bus->stride;
    ULONG* ep = context + bus->stride;
    input[1] = le32(3);
    writeSlotContext(context, slot, 1, TRUE);
    slot->endpoints[1].packet = speed == 3 ? 64 : 8;
    ep[1] = le32((slot->endpoints[1].packet << 16) | (4u << 3) | (3u << 1));
    ep[2] = le32(slot->endpoints[1].ring.bus | 1);
    ep[4] = le32(8);
    host->exec->CacheClearE(input, 3 * bus->stride * 4, CACRF_ClearD);
    if (command(host, slot->dma.bus + XHC_PAGE, (slot->id << 24) | (XHC_ADDRESS << 10)) == slot->id) {
        return slot;
    }
fail:
    dropSlot(host, slot);
    return NULL;
}

static BOOL serviceTransfers(struct Controller* host)
{
    struct Trb event;
    while (eventReady(host, &event)) {
        if (((event.control >> 10) & 63) == XHC_TRANSFER) {
            deliver(host, &event);
        }
    }
    return host->bus.outstanding != 0;
}

#include "recovery.h"
#include "data_endpoint.h"

static LONG submit(struct Controller* host, struct Endpoint* ep, struct USBIOReqHCD* request)
{
    UBYTE* setup = request->io_SetupData;
    ULONG length = request->io_Length;
    if (host->bus.failed || !host->worker) {
        return USBERR_IOERROR;
    }
    if ((!ep->bulk && length > XHC_PAGE) || (length && !request->io_Data)) {
        return USBERR_BADLENGTH;
    }
    if (ep->index != 1) {
        if (setup || (!ep->bulk && !length) || request->io_Command != ((ep->index & 1) ? CMD_READ : CMD_WRITE)) {
            return USBERR_BADARGS;
        }
        if (ep->request) {
            request->io_Flags &= ~IOF_QUICK;
            queueTransfer(ep, request);
            return 1;
        }
        if ((ep->deferred && !activateEndpoint(host, ep)) || !prepareEndpoint(host, ep)) {
            return USBERR_IOERROR;
        }
        request->io_Flags &= ~IOF_QUICK;
        startTransfer(host, ep, request);
        // BeginIO already owns the event ring. Check once without waiting,
        // leaving incomplete transfers and port changes to the worker.
        if (ep->bulk && tryBulkCompletion(host, ep)) {
            return 1;
        }
        host->exec->Signal(host->worker, SIGBREAKF_CTRL_E);
        return 1;
    }
    if (!setup || request->io_SetupLength != 8) {
        return USBERR_BADARGS;
    }
    if (ep->request || !prepareEndpoint(host, ep)) {
        return USBERR_IOERROR;
    }
    ULONG wanted = setup[6] | (setup[7] << 8);
    if (wanted > length) {
        return USBERR_BADLENGTH;
    }
    length = wanted;

    // xHCI addresses the device itself during Address Device.
    if (!setup[0] && setup[1] == 5 && !length) {
        return 0;
    }
    if (!updateControlPacket(host, ep)) {
        return USBERR_IOERROR;
    }
    BOOL read = !!(setup[0] & 128);
    if (!read && length) {
        memcpy(ep->dma.data + XHC_PAGE, request->io_Data, length);
        host->exec->CacheClearE(ep->dma.data + XHC_PAGE, length, CACRF_ClearD);
    }
    armTransfer(host, ep);
    ep->request = request;
    ep->actual = ep->length = length;
    ep->read = read;
    request->io_Flags &= ~IOF_QUICK;
    struct Ring* ring = &ep->ring;
    unsigned cycle = ring->cycle;
    struct Trb* first = ring->entries + ring->index;
    ULONG setupWords[2];
    memcpy(setupWords, setup, 8);
    ULONG ctrl = ((length ? (read ? 3u : 2u) : 0u) << 16) | (2u << 10) | 64;
    enqueue(host, ring, le32(setupWords[0]), le32(setupWords[1]), 8, ctrl, TRUE);
    if (length) {
        enqueue(host, ring, ep->dma.bus + XHC_PAGE, 0, length, (3u << 10) | (read ? 0x10004 : 0), FALSE);
    }
    ep->final = enqueue(host, ring, 0, 0, 0, (4u << 10) | 32 | (length && read ? 0 : 0x10000), FALSE);
    publish(host, first, ctrl | cycle);
    host->pci->pci_outl(ep->index, host->db + ep->slot->id * 4);
    host->exec->Signal(host->worker, SIGBREAKF_CTRL_E);
    return 1;
}

static struct Endpoint* findEndpoint(struct Controller* host, APTR handle)
{
    for (unsigned i = 1; i <= host->bus.count; ++i) {
        struct Slot* slot = host->bus.slots[i];
        if (!slot) {
            continue;
        }
        for (unsigned j = 1; j <= slot->max_dci; ++j) {
            if (handle == &slot->endpoints[j] && slot->endpoints[j].handle) {
                return &slot->endpoints[j];
            }
        }
    }
    return NULL;
}
