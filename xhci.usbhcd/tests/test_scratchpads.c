// SPDX-License-Identifier: MPL-2.0
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef void* APTR;
typedef uint32_t ULONG;
typedef uint8_t UBYTE;
typedef int BOOL;
enum { FALSE, TRUE, CACRF_ClearD };
#include "bus.h"

static unsigned calls, failAt, live, published;
static void* allocate(ULONG size, int tag, int val, int end)
{
    assert(tag == 1 && val == 0 && end == 0);
    if (++calls == failAt) {
        return NULL;
    }

    ++live;
    return calloc(1, size);
}

static void release(void* p)
{
    assert(p && live);
    --live;
    free(p);
}

static void flush(void* p, ULONG size, ULONG flags)
{
    assert(p && size && flags == CACRF_ClearD);
    ++published;
}

enum { AVT_ClearWithValue = 1, TAG_DONE = 0 };
struct Exec {
    void* (*AllocVecTags)(ULONG, int, int, int);
    void (*FreeVec)(void*);
    void (*CacheClearE)(void*, ULONG, ULONG);
};
struct Controller {
    struct Exec* exec;
    struct Bus bus;
};

static BOOL allocateBlock(struct Controller* host, struct DmaBlock* block, ULONG size)
{
    (void)host;
    block->data = allocate(size, 1, 0, 0);
    block->allocation = block->data;
    block->bus = (calls + 1) * 0x3000;
    block->size = size;
    return block->data != NULL;
}

static void freeBlock(struct Controller* host, struct DmaBlock* block)
{
    (void)host;
    if (block->allocation) {
        release(block->allocation);
        memset(block, 0, sizeof(*block));
    }
}

static ULONG le32(ULONG x)
{
    return __builtin_bswap32(x);
}

#include "scratchpads.h"

static void check(unsigned count, unsigned fail)
{
    ULONG dcbaa[512] = {0};
    struct Exec exec = {allocate, release, flush};
    struct Controller host = {.exec = &exec};
    struct Bus* bus = &host.bus;
    calls = published = 0;
    failAt = fail;
    bus->dma.data = (UBYTE*)dcbaa;
    bus->scratchCount = count;
    assert(allocateScratchpads(&host) == !fail);

    if (count && !fail) {
        assert(dcbaa[0] == le32(bus->scratchTable.bus) && !dcbaa[1] && !dcbaa[2]);
        assert(bus->scratchTable.size >= count * 8 && published >= 2);
        ULONG* table = (ULONG*)bus->scratchTable.data;
        for (unsigned i = 0; i < count; ++i) {
            assert(bus->scratchPages[i].size == XHC_PAGE);
            assert(table[2 * i] == le32(bus->scratchPages[i].bus));
            assert(!table[2 * i + 1]);
        }
    } else {
        assert(!dcbaa[0] && !dcbaa[1] && !published);
    }
    freeScratchpads(&host);
    assert(!live);
}

int main(void)
{
    assert(scratchpadCount(0) == 0);
    assert(scratchpadCount(1u << 26) == 0);
    assert(scratchpadCount(0x14200054) == 34);
    assert(scratchpadCount(0xffe00000) == 1023);
    check(0, 0);
    check(1, 0);
    check(34, 0);
    check(1023, 0);
    for (unsigned fail = 1; fail <= 36; ++fail) {
        check(34, fail);
    }
    puts("PASS scratchpad counts, DCBAA, little-endian addresses and partial allocation cleanup");
}
