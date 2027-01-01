// SPDX-License-Identifier: MPL-2.0
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef void* APTR;
typedef uint32_t ULONG;
typedef uint8_t UBYTE;
typedef int BOOL;
enum { FALSE = 0, TRUE = 1, USBEPTT_BULK = 2, USBEPTT_INTERRUPT = 3, CACRF_ClearD = 2 };

struct USBBusEPDsc {
    UBYTE ed_Address, ed_Attributes, ed_Interval;
    uint16_t ed_MaxPacketSize;
};

#define LE_WORD(x) __builtin_bswap16(x)
#define le32(x) __builtin_bswap32(x)

#include "bus.h"
#include "topology.h"

struct Exec {
    void (*CacheClearE)(void*, ULONG, ULONG);
};
struct Controller {
    struct Exec* exec;
    struct Bus bus;
};

static unsigned commands, releases;
static BOOL fail;
static ULONG buffer[XHC_PAGE * 2 / sizeof(ULONG)];

static void clear(void* data, ULONG length, ULONG op)
{
    assert(data == buffer + XHC_PAGE / sizeof(ULONG));
    assert(length <= XHC_PAGE && op == CACRF_ClearD);
}

static ULONG command(struct Controller* host, ULONG parameter, ULONG control)
{
    assert(host->bus.stride == 8 || host->bus.stride == 16);
    assert(parameter == 0x9000 && control == ((5u << 24) | (XHC_CONFIGURE << 10)));
    ++commands;
    return fail ? 0 : 5;
}

static BOOL newEndpoint(struct Controller* host, struct Slot* slot, unsigned index, BOOL bulk)
{
    (void)host;
    (void)bulk;
    struct Endpoint* ep = slot->endpoints + index;
    assert(!ep->dma.allocation);
    ep->slot = slot;
    ep->index = index;
    ep->dma.allocation = (UBYTE*)ep;
    ep->ring.bus = 0x4000;
    return TRUE;
}

static BOOL prepareEndpoint(struct Controller* host, struct Endpoint* ep)
{
    (void)host;
    return !ep->active;
}

static void freeBlock(struct Controller* host, struct DmaBlock* block)
{
    assert(!host->bus.failed && block->allocation);
    ++releases;
}

static void writeSlotContext(ULONG* context, const struct Slot* slot, unsigned last, BOOL address)
{
    ULONG words[3];
    slotContext(slot, last, address, words);
    for (unsigned i = 0; i < 3; ++i) {
        context[i] = le32(words[i]);
    }
}

#include "data_endpoint.h"

int main(void)
{
    for (unsigned stride = 8; stride <= 16; stride *= 2) {
        struct Exec exec = {clear};
        struct Controller host = {.exec = &exec, .bus.stride = stride};
        struct Slot slot = {.id = 5, .port = 4, .speed = 1, .hub = TRUE, .max_dci = 1,
            .dma = {.bus = 0x8000, .data = (UBYTE*)buffer}};
        struct USBBusEPDsc status = {0x81, USBEPTT_INTERRUPT, 8, LE_WORD(2)};
        ULONG* input = buffer + XHC_PAGE / sizeof(ULONG);
        commands = releases = 0;
        struct Endpoint* ep = configureDataEndpoint(&host, &slot, &status, &status);
        assert(ep && ep->deferred && slot.max_dci == 3 && !commands);
        assert(!activateEndpoint(&host, ep) && !commands);
        dropDataEndpoint(&host, ep);
        assert(releases == 1 && !commands && slot.max_dci == 1);

        ep = configureDataEndpoint(&host, &slot, &status, &status);
        assert(ep && !commands);
        slot.hub_ports = 3;
        fail = TRUE;
        assert(!activateEndpoint(&host, ep) && ep->deferred && commands == 1);
        fail = FALSE;
        assert(activateEndpoint(&host, ep) && !ep->deferred && commands == 2);
        assert(le32(input[1]) == 9 && le32(input[stride]) == 0x1c100000);
        assert(le32(input[stride + 1]) == 0x03040000);
        assert(le32(input[4 * stride]) == (6u << 16));
        assert(le32(input[4 * stride + 2]) == 0x4001);
        assert(!configureDataEndpoint(&host, &slot, &status, &status));
        dropDataEndpoint(&host, ep);
        assert(releases == 2 && commands == 3 && slot.max_dci == 1);
        assert(le32(input[0]) == 8 && le32(input[1]) == 1);
        ep = configureDataEndpoint(&host, &slot, &status, &status);
        assert(ep && !ep->deferred && commands == 4);
        dropDataEndpoint(&host, ep);
        assert(releases == 3 && commands == 5);
    }
    puts("PASS deferred hub endpoint, first use, retry, cancellation and rebind for both context sizes");
    return 0;
}
