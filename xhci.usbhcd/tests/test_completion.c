// SPDX-License-Identifier: MPL-2.0
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef uint8_t UBYTE;
typedef uint32_t ULONG;
typedef int32_t LONG;
typedef int BOOL;
typedef void* APTR;

enum { TRUE = 1, FALSE = 0, CACRF_InvalidateD = 1, CACRF_ClearD = 2, USBERR_STALL = -32, USBERR_XFERFAIL = -33, IOERR_ABORTED = -2 };

#include "bus.h"

struct USBIOReqHCD {
    int io_Message;
    LONG io_Error;
    ULONG io_Length;
    ULONG io_Actual;
    APTR io_Data;
    APTR io_SetupData;
};

struct Exec {
    void (*CacheClearE)(void*, ULONG, ULONG);
    void (*ReplyMsg)(int*);
};

struct Controller {
    struct Bus bus;
    struct Exec* exec;
};

#include "completion.h"

_Alignas(ULONG) static UBYTE dma[XHC_PAGE * 2];
static ULONG invalidated;

static void invalidate(void* buffer, ULONG length, ULONG op)
{
    assert(buffer == dma + XHC_PAGE);
    assert(op == CACRF_InvalidateD || op == CACRF_ClearD);
    invalidated = length;
}

static void reply(int* count)
{
    ++*count;
}

static ULONG commands[4];
static ULONG parameters[4];
static unsigned count;
static unsigned fail;

static ULONG command(struct Controller* host, ULONG parameter, ULONG control)
{
    (void)host;
    assert(count < 4);
    commands[count] = control;
    parameters[count] = parameter;
    return ++count == fail ? 0 : control >> 24;
}

static ULONG le32(ULONG x)
{
    return __builtin_bswap32(x);
}

#include "recovery.h"

static void checkTransferStages(void)
{
    const unsigned entries = XHC_SEGMENT - 1;
    struct Endpoint ep = {.ring.bus = 0x4000};
    for (unsigned first = 0; first < entries; ++first) {
        for (unsigned stages = 1; stages <= 3; ++stages) {
            ep.index = stages == 1 ? 3 : 1;
            ep.length = stages == 2 ? 0 : 8;
            unsigned last = (first + stages - 1) % entries;
            ep.final = ep.ring.bus + last * sizeof(struct Trb);

            for (unsigned i = 0; i < XHC_SEGMENT; ++i) {
                ULONG address = ep.ring.bus + i * sizeof(struct Trb);
                BOOL belongs = i != entries && (i + entries - first) % entries < stages;
                assert(matchesTransfer(&ep, address) == belongs);
                assert(!matchesTransfer(&ep, address + 1));
            }
        }
    }
}

int main(void)
{
    checkTransferStages();
    struct Exec exec = {invalidate, reply};
    struct Slot slot = {.id = 1};
    struct Slot* slots[] = {NULL, &slot};
    struct Controller host = {.bus = {.slots = slots, .count = 1}, .exec = &exec};
    struct Endpoint* ep = &slot.endpoints[1];
    UBYTE result[8];
    memset(result, 0xff, sizeof(result));
    memcpy(dma + XHC_PAGE, "ABCDEFGH", 8);
    struct USBIOReqHCD request = {.io_Data = result};
    *ep = (struct Endpoint){.slot = &slot,
        .index = 1,
        .dma.data = dma,
        .ring.bus = 0x4000,
        .final = 0x4020,
        .length = 8,
        .actual = 8,
        .read = TRUE,
        .request = &request};
    armTransfer(&host, ep);
    struct Trb event = {.low = 0x4010, .status = (XHC_SHORT << 24) | 3, .control = (1 << 24) | (1 << 16)};
    // Neither a short data packet nor a status event from the previous
    // transfer may change the new descriptor read after a ring wrap.
    struct Trb late = event;
    late.low = ep->ring.bus + (XHC_SEGMENT - 3) * sizeof(struct Trb);
    assert(!finishTransfer(&host, &late));
    assert(ep->actual == 8);
    late.low += sizeof(struct Trb);
    late.status = XHC_SUCCESS << 24;
    assert(!finishTransfer(&host, &late));
    assert(ep->active && !request.io_Message && host.bus.outstanding == 1);
    finishTransfer(&host, &event);
    assert(ep->active && !request.io_Message && !invalidated);
    event.low = ep->final;
    event.status = XHC_SUCCESS << 24;
    finishTransfer(&host, &event);
    finishTransfer(&host, &event);
    assert(!ep->active && request.io_Message == 1 && !request.io_Error);
    assert(request.io_Actual == 5 && invalidated == 5);
    assert(!memcmp(result, "ABCDE", 5) && result[5] == 0xff);

    armTransfer(&host, ep);
    ep->request = &request;
    invalidated = 0;
    event.status = 6 << 24;
    finishTransfer(&host, &event);
    assert(request.io_Error == USBERR_STALL && request.io_Message == 2 && !invalidated);

    assert(ep->halted);
    ep->ring.index = 3;
    ep->ring.cycle = 1;
    fail = 2;
    assert(!prepareEndpoint(&host, ep));
    assert(!ep->halted && ep->stopped);
    assert(prepareEndpoint(&host, ep));
    ULONG target = (1u << 24) | (1u << 16);
    assert(commands[0] == (target | (XHC_RESET_EP << 10)));
    assert(commands[1] == (target | (XHC_SET_DEQUEUE << 10)));
    assert(commands[2] == commands[1] && parameters[2] == 0x4031);
    assert(!ep->stopped && !ep->halted && !ep->active);

    // A transaction error during the data stage halts EP0. Even a failed
    // reset must leave the endpoint recoverable on the next attempt.
    count = 0;
    fail = 1;
    armTransfer(&host, ep);
    ep->request = &request;
    event.low = 0x4010;
    event.status = XHC_TRANSACTION_ERROR << 24;
    finishTransfer(&host, &event);
    assert(request.io_Error == USBERR_XFERFAIL && request.io_Message == 3 && !invalidated);
    assert(!prepareEndpoint(&host, ep) && ep->halted && !ep->active);
    assert(prepareEndpoint(&host, ep) && !ep->halted && !ep->stopped);
    assert(count == 3 && commands[0] == (target | (XHC_RESET_EP << 10)));
    assert(commands[1] == commands[0] && commands[2] == (target | (XHC_SET_DEQUEUE << 10)));
    assert(parameters[2] == 0x4031);
    event.low = ep->final;

    count = fail = 0;
    armTransfer(&host, ep);
    ep->request = &request;
    assert(!prepareEndpoint(&host, ep) && !count);
    complete(&host, ep, IOERR_ABORTED);
    assert(prepareEndpoint(&host, ep));
    assert(commands[0] == (target | (XHC_STOP_EP << 10)));
    assert(commands[1] == (target | (XHC_SET_DEQUEUE << 10)));
    assert(!host.bus.outstanding);
    armTransfer(&host, ep);
    ep->request = &request;
    request.io_Message = 2;
    complete(&host, ep, IOERR_ABORTED);
    event.status = XHC_SUCCESS << 24;
    finishTransfer(&host, &event);
    assert(request.io_Error == IOERR_ABORTED && request.io_Message == 3 && !invalidated && !ep->active);
    assert(!host.bus.outstanding);
    count = 0;
    fail = 1;
    host.bus.stride = 16;
    slot.speed = 1;
    slot.dma.data = dma;
    slot.dma.bus = 0x8000;
    ep->packet = 8;
    UBYTE setup[] = {0x80, 6, 0, 1, 0, 0, 8, 0};
    UBYTE data[] = {18, 1, 0, 2, 0, 0, 0, 12};
    request.io_SetupData = setup;
    ep->length = ep->actual = sizeof(data);
    memcpy(dma + XHC_PAGE, data, sizeof(data));
    ep->request = &request;
    complete(&host, ep, 0);
    assert(updateControlPacket(&host, ep) && !count);

    dma[XHC_PAGE + 7] = 32;
    ep->request = &request;
    complete(&host, ep, 0);
    assert(slot.control_packet == 32 && !count);
    assert(!updateControlPacket(&host, ep) && ep->packet == 8);
    assert(updateControlPacket(&host, ep) && ep->packet == 32);
    assert(updateControlPacket(&host, ep) && count == 2);
    assert(commands[1] == ((1u << 24) | (XHC_EVALUATE << 10)) && parameters[1] == 0x9000);
    const ULONG* input = (const ULONG*)(dma + XHC_PAGE);
    assert(le32(input[1]) == 2 && le32(input[33]) == (32u << 16));
    puts("PASS control and data stages at every ring position, stale data and status after wrap");
    puts("PASS full-speed packet update, invalid descriptor, failed evaluate and retry");
    puts("PASS short control data, status, duplicate completion, stall recovery, dequeue retry, stop and late "
         "completion after abort");
}
