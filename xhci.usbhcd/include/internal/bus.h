// SPDX-License-Identifier: MPL-2.0
#pragma once

enum {
    XHC_PAGE = 4096,
    XHC_BULK_BUFFER = 32 * 1024,
    XHC_SEGMENT = 64,
    XHC_TRANSFER = 32,
    XHC_COMPLETION = 33,
    XHC_PORT = 34,
    XHC_ENABLE_SLOT = 9,
    XHC_DISABLE_SLOT = 10,
    XHC_ADDRESS = 11,
    XHC_CONFIGURE = 12,
    XHC_EVALUATE = 13,
    XHC_RESET_EP = 14,
    XHC_STOP_EP = 15,
    XHC_SET_DEQUEUE = 16,
    XHC_SUCCESS = 1,
    XHC_BABBLE = 3,
    XHC_TRANSACTION_ERROR = 4,
    XHC_STALL = 6,
    XHC_SHORT = 13,
    XHC_EVENT_LOST = 32,
    XHC_SPLIT_ERROR = 36
};

struct DmaBlock {
    UBYTE* allocation;
    UBYTE* data;
    ULONG bus;
    ULONG size;
};

struct Trb {
    ULONG low, high, status, control;
};

struct Ring {
    struct Trb* entries;
    ULONG bus;
    ULONG index;
    ULONG cycle;
};

struct Slot;

struct Endpoint {
    struct Slot* slot;
    APTR handle;
    ULONG index;
    struct DmaBlock dma;
    struct Ring ring;
    struct USBIOReqHCD* request;
    struct Node* first;
    struct Node* last;
    ULONG final;
    ULONG length;
    ULONG actual;
    ULONG packet;
    ULONG interval;
    BOOL deferred;
    BOOL bulk;
    BOOL read;
    BOOL active;
    BOOL halted;
    BOOL stopping;
    BOOL stopped;
};

struct Route {
    ULONG path;
    ULONG tt;
    unsigned depth;
    BOOL multi;
};

struct Slot {
    struct DmaBlock dma;
    ULONG id;
    ULONG port;
    ULONG speed;
    struct Route route;
    BOOL detached;
    BOOL hub;
    BOOL multi_capable;
    BOOL multi_tt;
    UBYTE control_packet;
    UBYTE hub_ports;
    UBYTE think_time;
    ULONG max_dci;
    struct Endpoint endpoints[32];
};

struct Bus {
    struct DmaBlock dma;
    struct DmaBlock scratchTable;
    struct DmaBlock* scratchPages;
    ULONG scratchCount;
    struct Ring commands;
    struct Ring events;
    struct Slot** slots;
    ULONG count;
    ULONG stride;
    ULONG protocol;
    ULONG command;
    BOOL failed;
    BOOL check_ports;
    ULONG outstanding;
    ULONG bulkOutstanding;
};
