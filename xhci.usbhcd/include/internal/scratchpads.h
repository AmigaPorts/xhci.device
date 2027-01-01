// SPDX-License-Identifier: MPL-2.0
#pragma once

// HCSPARAMS2 stores the low five bits above the high five bits.
// Bit 26 is the restore capability and is not part of the count.
static ULONG scratchpadCount(ULONG params)
{
    return (params >> 27) | (((params >> 21) & 31) << 5);
}

static void freeScratchpads(struct Controller* host)
{
    struct Bus* bus = &host->bus;
    if (bus->scratchPages) {
        for (ULONG i = 0; i < bus->scratchCount; ++i) {
            freeBlock(host, &bus->scratchPages[i]);
        }

        host->exec->FreeVec(bus->scratchPages);
        bus->scratchPages = NULL;
    }

    freeBlock(host, &bus->scratchTable);
}

static BOOL allocateScratchpads(struct Controller* host)
{
    struct Bus* bus = &host->bus;
    ULONG count = bus->scratchCount;
    if (!count) {
        return TRUE;
    }

    // Only the pointer array must be contiguous. The controller uses
    // 4 KiB pages, as checked against PAGESIZE before starting the bus.
    bus->scratchPages = host->exec->AllocVecTags(count * sizeof(*bus->scratchPages),
        AVT_ClearWithValue, 0, TAG_DONE);
    if (!bus->scratchPages || !allocateBlock(host, &bus->scratchTable, count * 8)) {
        freeScratchpads(host);
        return FALSE;
    }

    ULONG* table = (ULONG*)bus->scratchTable.data;
    for (ULONG i = 0; i < count; ++i) {
        if (!allocateBlock(host, &bus->scratchPages[i], XHC_PAGE)) {
            freeScratchpads(host);
            return FALSE;
        }

        table[2 * i] = le32(bus->scratchPages[i].bus);
        table[2 * i + 1] = 0;
    }

    host->exec->CacheClearE(table, count * 8, CACRF_ClearD);

    // DCBAA entry zero points to the completed array, never a partial list.
    ULONG* dcbaa = (ULONG*)bus->dma.data;
    dcbaa[0] = le32(bus->scratchTable.bus);
    dcbaa[1] = 0;
    host->exec->CacheClearE(dcbaa, 8, CACRF_ClearD);
    return TRUE;
}
