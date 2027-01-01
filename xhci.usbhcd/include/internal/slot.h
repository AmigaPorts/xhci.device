// SPDX-License-Identifier: MPL-2.0
#pragma once

static void dropSlot(struct Controller* host, struct Slot* slot)
{
    // command() drains transfer events. Unbind clients first so a late
    // completion cannot submit another read or continue a bulk transfer.
    host->exec->Forbid();
    slot->detached = TRUE;
    for (unsigned i = 1; i <= slot->max_dci; ++i) {
        struct Endpoint* ep = &slot->endpoints[i];
        ep->handle = NULL;
        if (ep->active) {
            retireTransfer(host, ep, IOERR_ABORTED);
        }
        cancelTransfers(host, ep, IOERR_ABORTED);
    }

    // DMA uses private buffers. Keep them and the slot reserved until
    // the controller confirms that this particular slot is disabled.
    if (command(host, 0, (slot->id << 24) | (XHC_DISABLE_SLOT << 10)) != slot->id) {
        host->exec->Permit();
        return;
    }
    host->bus.slots[slot->id] = NULL;
    host->exec->Permit();

    for (unsigned i = 1; i < 32; ++i) {
        freeBlock(host, &slot->endpoints[i].dma);
    }
    freeBlock(host, &slot->dma);
    host->exec->FreeVec(slot);
}
