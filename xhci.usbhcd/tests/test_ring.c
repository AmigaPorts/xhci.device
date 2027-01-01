// SPDX-License-Identifier: MPL-2.0
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>
typedef uint8_t UBYTE;
typedef uint32_t ULONG;
typedef int BOOL;
typedef void* APTR;
enum { TRUE = 1, FALSE = 0, CACRF_ClearD = 1, CACRF_InvalidateD = 2 };
#include "bus.h"

struct Exec {
    void (*CacheClearE)(void*, ULONG, ULONG);
};
struct PCI {
    void (*pci_outl)(ULONG, UBYTE*);
};
struct Controller {
    struct Bus bus;
    struct Exec* exec;
    struct PCI* pci;
    UBYTE* rt;
};
static UBYTE* erdp;
static unsigned writes;
static ULONG low;
static ULONG dequeue;

static void writeReg(ULONG value, UBYTE* addr)
{
    if (!(writes & 1)) {
        assert(addr == erdp);
        low = value;
    } else {
        assert(addr == erdp + 4 && value == 0);
        dequeue = low;
    }
    ++writes;
}
static void cache(void* addr, ULONG size, ULONG flags)
{
    assert(addr && size == 16 && (flags == 1 || flags == 2));
}

#include "ring.h"

int main(void)
{
    struct PCI pci = {writeReg};
    struct Exec exec = {cache};
    _Alignas(struct Trb) UBYTE data[4096] = {0};
    struct Controller host = {.pci = &pci, .exec = &exec, .rt = data + 2048};
    struct DmaBlock block = {.data = data, .bus = 0x10000};
    struct Ring *cmd = &host.bus.commands, *events = &host.bus.events;
    erdp = host.rt + 56;
    ringInit(cmd, &block, 0);
    ringInit(events, &block, 1024);

    for (unsigned i = 0; i < 2048; ++i) {
        unsigned index = i % 63, cycle = 1 ^ ((i / 63) & 1);
        assert(cmd->index == index && cmd->cycle == cycle);
        assert(enqueue(&host, cmd, i, 0, 8, 2 << 10, 1) == block.bus + 16 * index);
        struct Trb* first = cmd->entries + index;
        assert(le32(first->control) == ((2u << 10) | (cycle ^ 1)));
        publish(&host, first, (2u << 10) | cycle);
        assert(le32(first->low) == i);
        if (index == 62) {
            assert(le32(first[1].low) == block.bus);
            assert(le32(first[1].control) == ((6u << 10) | 2 | cycle));
        }

        struct Trb event;
        assert(!eventReady(&host, &event));
        struct Trb* in = &events->entries[i % 64];
        in->low = le32(i);
        in->control = le32((32u << 10) | (1 ^ ((i / 64) & 1)));
        assert(eventReady(&host, &event));
        assert(event.low == i);
        assert(writes == 2 * (i + 1));
        assert(dequeue == (events->bus + ((i + 1) % 64) * 16 + 8));
        assert(!eventReady(&host, &event));
    }
    assert(writes == 4096);
    assert(!host.bus.check_ports);
    events->entries[0].control = le32((XHC_PORT << 10) | events->cycle);
    struct Trb port;
    assert(eventReady(&host, &port) && host.bus.check_ports);
    puts("PASS 2048 command and event cycles, deferred publication, link and dequeue wrap");
}
