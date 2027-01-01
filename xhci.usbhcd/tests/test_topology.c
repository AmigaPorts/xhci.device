// SPDX-License-Identifier: MPL-2.0
#include <assert.h>
#include <stdint.h>
#include <stdio.h>

typedef void* APTR;
typedef uint32_t ULONG;
typedef uint8_t UBYTE;
typedef int BOOL;
enum { FALSE = 0, TRUE = 1 };

#include "bus.h"
#include "topology.h"

int main(void)
{
    struct Slot hub = {.port = 5, .id = 4, .speed = 3};
    struct Route route = {0};
    ULONG words[3];
    const UBYTE device[] = {0x80, 6, 0, 1, 0, 0, 8, 0};
    const UBYTE getHub[] = {0xa0, 6, 0, 0x29, 0, 0, 255, 0};
    const UBYTE multi[] = {1, 11, 1, 0, 0, 0, 0, 0};
    const UBYTE single[] = {1, 11, 0, 0, 0, 0, 0, 0};
    const UBYTE deviceData[] = {18, 1, 0, 2, 9, 0, 2, 64};
    UBYTE descriptor[] = {9, 0x29, 3, 0x60, 0, 0, 0, 0, 0xff};

    observeControl(&hub, device, deviceData, 7);
    assert(!hub.hub);
    observeControl(&hub, device, deviceData, sizeof(deviceData));
    assert(hub.hub && hub.multi_capable && !hub.multi_tt);
    observeControl(&hub, getHub, descriptor, 6);
    assert(!downstreamRoute(&hub, 0, 1, &route));
    descriptor[2] = 128;
    observeControl(&hub, getHub, descriptor, sizeof(descriptor));
    assert(!hub.hub_ports);
    descriptor[2] = 3;
    observeControl(&hub, getHub, descriptor, sizeof(descriptor));
    assert(hub.hub_ports == 3 && hub.think_time == 3);
    assert(!downstreamRoute(&hub, 3, 1, &route));
    assert(!downstreamRoute(&hub, 0, 4, &route));
    assert(downstreamRoute(&hub, 1, 3, &route));
    assert(route.path == 2 && !route.tt && !route.multi);
    observeControl(&hub, multi, NULL, 0);
    slotContext(&hub, 3, FALSE, words);
    assert(words[0] == 0x1e300000 && words[1] == 0x03050000 && words[2] == 0x30000);

    struct Slot full = {.port = 5, .id = 6, .speed = 1};
    assert(downstreamRoute(&hub, 2, full.speed, &full.route));
    assert(full.route.path == 3 && full.route.tt == 0x304 && full.route.multi);
    slotContext(&full, 1, TRUE, words);
    assert(words[0] == 0x0a100003 && words[1] == 0x50000 && words[2] == 0x304);
    observeControl(&full, getHub, descriptor, sizeof(descriptor));
    assert(!full.think_time && !downstreamRoute(&full, 0, 3, &route));
    assert(downstreamRoute(&full, 1, 2, &route));
    assert(route.path == 0x23 && route.depth == 2 && route.tt == 0x304 && route.multi);

    observeControl(&hub, single, NULL, 0);
    hub.hub_ports = 31;
    hub.route.depth = 4;
    assert(downstreamRoute(&hub, 24, 2, &route));
    assert(route.path == 0xf0000 && route.depth == 5 && route.tt == 0x1904 && !route.multi);
    full.route = route;
    assert(!downstreamRoute(&full, 0, 1, &route));
    puts("PASS USB2 hub descriptors, slot contexts, route depth and inherited transaction translator");
    return 0;
}
