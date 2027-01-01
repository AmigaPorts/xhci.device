// SPDX-License-Identifier: MPL-2.0
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t UBYTE;
typedef uint16_t UWORD;
typedef uint32_t ULONG;
typedef int32_t LONG;
typedef int BOOL;

enum {
    USBHUB_PORTSTATUSF_SUSPENDED = 4,
    USBHUB_PORTSTATUSF_POWERED = 256,
    USBHUB_PORTSTATUSF_LOWSPEED = 512,
    USBHUB_PORTSTATUSF_HIGHSPEED = 1024,
    USBFEAT_HUB_PORT_ENABLE = 1,
    USBFEAT_HUB_PORT_RESET = 4,
    USBFEAT_HUB_PORT_POWER = 8,
    USBDESC_HUB = 41,
    USBERR_STALL = -2,
    IOERR_BADLENGTH = -3
};

struct USBIOReqHCD {
    UBYTE* io_SetupData;
    ULONG io_SetupLength;
    UBYTE* io_Data;
    ULONG io_Length;
    ULONG io_Actual;
};

struct Bus {
    ULONG (*pci_inl)(UBYTE*);
    void (*pci_outl)(ULONG, UBYTE*);
};

struct Controller {
    struct Bus* pci;
    ULONG first_port, ports;
    UBYTE* op;
    int power_switching;
    UBYTE address, configured;
};

#include "root.h"

static UBYTE aperture[0x400 + 255 * 16];
static unsigned writes;
static ULONG state = 0x4effce7b;
static UBYTE* dest;
static ULONG value;

static ULONG input(UBYTE* addr)
{
    assert(addr >= aperture + 0x400 && addr < aperture + sizeof(aperture));
    assert(!((addr - aperture) % 16));
    return state;
}

static void output(ULONG bits, UBYTE* addr)
{
    dest = addr;
    value = bits;
    writes++;
}

int main(void)
{
    struct Bus bus = {input, output};
    struct Controller host = {.pci = &bus, .first_port = 1, .op = aperture};
    UBYTE setup[8] = {0xa0, 6, 0, 41, 0, 0, 255, 0};
    UBYTE buffer[80];
    struct USBIOReqHCD io = {setup, 8, buffer, sizeof(buffer), 0};
    for (unsigned n = 1; n <= 255; ++n) {
        host.ports = n;
        unsigned bytes = n / 8 + 1;
        for (unsigned requested = 0; requested < 256; ++requested) {
            memset(buffer, 0x55, sizeof(buffer));
            setup[6] = requested;
            io.io_Length = requested % 81;
            unsigned total = 7 + bytes * 2;
            unsigned length = requested < total ? requested : total;
            if (length > io.io_Length)
                length = io.io_Length;
            assert(rootControl(&host, &io) == 0);
            assert(io.io_Actual == length);
            if (length >= 3) {
                assert(buffer[0] == total && buffer[1] == 41 && buffer[2] == n);
            }
            if (length >= 8)
                assert(!(buffer[7] & 1));
            for (unsigned pos = 1; pos <= n && (7 + pos / 8) < length; ++pos) {
                assert(buffer[7 + pos / 8] & (1u << (pos % 8)));
            }
            for (unsigned pos = 7 + bytes; pos < length; ++pos)
                assert(buffer[pos] == 255);
            for (unsigned pos = length; pos < sizeof(buffer); ++pos)
                assert(buffer[pos] == 0x55);
        }
    }

    state = 3;
    host.ports = 255;
    assert(!rootChanges(&host, &io) && !io.io_Actual);
    state = 0x4effce7b;
    assert(rootChanges(&host, &io));
    assert(io.io_Actual == 32 && buffer[0] == 254 && buffer[31] == 255);
    host.ports = 15;
    assert(rootChanges(&host, &io));
    assert(io.io_Actual == 2 && buffer[0] == 254 && buffer[1] == 255);
    host.ports = 4;
    io.io_Length = sizeof(buffer);
    memcpy(setup, (UBYTE[]){0x80, 6, 0, 1, 0, 0, 18, 0}, 8);
    assert(!rootControl(&host, &io) && io.io_Actual == 18);
    assert(buffer[0] == 18 && buffer[1] == 1 && buffer[4] == 9 && buffer[7] == 64);
    setup[6] = 8;
    assert(!rootControl(&host, &io) && io.io_Actual == 8);
    setup[3] = 2;
    setup[6] = 255;
    assert(!rootControl(&host, &io) && io.io_Actual == 25);
    assert(buffer[2] == 25 && !buffer[3] && buffer[14] == 9 && buffer[20] == 0x81);
    assert(buffer[21] == 3 && buffer[22] == 1 && !buffer[23]);
    setup[3] = 3;
    assert(rootControl(&host, &io) == USBERR_STALL && io.io_Actual == 0);
    memcpy(setup, (UBYTE[]){0, 5, 127, 0, 0, 0, 0, 0}, 8);
    assert(!rootControl(&host, &io) && host.address == 127);
    setup[2] = 128;
    assert(rootControl(&host, &io) == USBERR_STALL && host.address == 127);
    setup[1] = 9;
    setup[2] = 1;
    assert(!rootControl(&host, &io) && host.configured == 1);
    setup[2] = 2;
    assert(rootControl(&host, &io) == USBERR_STALL && host.configured == 1);
    memcpy(setup, (UBYTE[]){0x80, 8, 0, 0, 0, 0, 1, 0}, 8);
    assert(!rootControl(&host, &io) && io.io_Actual == 1 && buffer[0] == 1);
    host.first_port = 5;
    io.io_Length = 4;
    memcpy(setup, (UBYTE[]){0xa3, 0, 0, 0, 4, 0, 4, 0}, 8);
    assert(!rootControl(&host, &io) && io.io_Actual == 4);
    assert(!memcmp(buffer, (UBYTE[]){0x1f, 5, 31, 0}, 4));
    assert(portStatus(2u << 10) == 512);
    assert(portStatus(1u << 10) == 0);
    const UBYTE change[] = {17, 18, 22, 20, 21};
    memcpy(setup, (UBYTE[]){0x23, 1, 16, 0, 4, 0, 0, 0}, 8);
    for (unsigned i = 0; i < 5; ++i) {
        setup[2] = 16 + i;
        assert(portChanges(1u << change[i]) == (1u << i));
        assert(!rootControl(&host, &io));
        assert(dest == aperture + 0x470);
        assert(value == (0x0e00c200u | (1u << change[i])));
        assert(writes == i + 1 && !io.io_Actual);
    }
    setup[2] = 8;
    assert(!rootControl(&host, &io) && value == 0xe00c000);
    setup[1] = 3;
    assert(!rootControl(&host, &io) && value == 0xe00c200);
    setup[2] = 4;
    assert(!rootControl(&host, &io) && value == 0xe00c210);
    setup[4] = 0;
    assert(rootControl(&host, &io) == USBERR_STALL);
    setup[4] = 5;
    assert(rootControl(&host, &io) == USBERR_STALL);
    setup[4] = 1;
    setup[6] = 1;
    assert(rootControl(&host, &io) == USBERR_STALL);
    assert(writes == 8);
    io.io_SetupLength = 7;
    io.io_Actual = 9;
    assert(rootControl(&host, &io) == IOERR_BADLENGTH && !io.io_Actual);
    puts("PASS 65,280 hub descriptor reads, USB2 port state, change, power, reset, invalid requests");
}
