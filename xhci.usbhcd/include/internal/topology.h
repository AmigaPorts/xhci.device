// SPDX-License-Identifier: MPL-2.0
#pragma once

// xHCI 1.2 section 4.5.2. The root port stays fixed. Each downstream
// hub appends a one-based port in the next four bits of the route.
static inline BOOL downstreamRoute(const struct Slot* parent, ULONG port, ULONG speed, struct Route* result)
{
    if (!parent->hub_ports || port >= parent->hub_ports || parent->route.depth >= 5 ||
        !speed || speed > 3 || parent->speed == 2 || (speed == 3 && parent->speed != 3)) {
        return FALSE;
    }

    ULONG physical = port + 1;
    struct Route route = parent->route;
    route.path |= (physical > 15 ? 15 : physical) << (4 * route.depth);
    ++route.depth;

    // Low/full speed descendants share the nearest high-speed hub's TT
    // even when a full-speed hub sits between that hub and the device.
    if (parent->speed == 3 && speed != 3) {
        route.tt = parent->id | (physical << 8);
        route.multi = parent->multi_tt;
    }
    *result = route;
    return TRUE;
}

static inline void observeControl(struct Slot* slot, const UBYTE* setup, const UBYTE* data, ULONG size)
{
    if (!setup || !slot || slot->speed == 2) {
        return;
    }
    if (setup[0] == 0x80 && setup[1] == 6 && !setup[2] && setup[3] == 1 && size >= 8 &&
        data[0] == 18 && data[1] == 1) {
        unsigned packet = data[7];
        if (slot->speed == 1 && packet >= 8 && packet <= 64 && !(packet & (packet - 1))) {
            slot->control_packet = packet;
        }
        if (data[4] == 9) {
            slot->hub = TRUE;
            slot->multi_capable = slot->speed == 3 && data[6] == 2;
        }
    } else if (setup[0] == 0xa0 && setup[1] == 6 && setup[3] == 0x29 && size >= 7 &&
        data[0] >= 7 && data[1] == 0x29 && data[2] && data[2] <= 127) {
        slot->hub = TRUE;
        slot->hub_ports = data[2];
        slot->think_time = slot->speed == 3 ? (data[3] >> 5) & 3 : 0;
    } else if (slot->multi_capable && setup[0] == 1 && setup[1] == 11 && !setup[3] &&
        !setup[4] && !setup[5] && !size) {
        slot->multi_tt = setup[2] == 1;
    }
}

static inline void slotContext(const struct Slot* slot, unsigned last, BOOL address, ULONG words[3])
{
    words[0] = (last << 27) | (slot->speed << 20) | slot->route.path;
    words[1] = slot->port << 16;
    words[2] = slot->route.tt;
    if (slot->route.multi) {
        words[0] |= 1u << 25;
    }
    if (!address && slot->hub_ports) {
        words[0] |= (1u << 26) | ((ULONG)slot->multi_tt << 25);
        words[1] |= (ULONG)slot->hub_ports << 24;
        words[2] |= (ULONG)slot->think_time << 16;
    }
}
