// SPDX-License-Identifier: MPL-2.0
#include <exec/exec.h>
#include <dos/dos.h>
#include <interfaces/exec.h>
#include <interfaces/usbhcd.h>
#include <interfaces/usbsys.h>
#include <interfaces/usbresource.h>
#include <interfaces/pcie.h>
#include <libraries/pcitags.h>
#include <libraries/openpci.h>
#include <exec/execbase.h>
#include <stdarg.h>
#include <string.h>

#include "bus.h"

struct Controller {
    struct Device device;
    struct Unit unit;
    struct ExecIFace* exec;
    struct USBResourceIFace* resource;
    struct USBSysIFace* stack;
    struct PCIEIFace* pci;
    struct pci_dev* board;
    APTR key;
    struct UsbInterface* parent;
    struct UsbRawFunction* root;
    struct MsgPort* port;
    APTR root_handle;
    APTR parent_handle;
    ULONG ports;
    ULONG first_port;
    UBYTE* op;
    UBYTE* rt;
    UBYTE* db;
    BOOL power_switching;
    UBYTE address;
    UBYTE configured;
    APTR root_control;
    APTR root_changes;
    struct Task* creator;
    struct Task* worker;
    ULONG ready;
    struct USBIOReqHCD* pending;
    struct Bus bus;
};

static const char id[] = VERSION_STRING;
static const char name[] = "xhci.usbhcd";

static ULONG obtain(struct Interface* self)
{
    return __atomic_fetch_add(&self->Data.RefCount, 1, __ATOMIC_RELAXED);
}

static ULONG release(struct Interface* self)
{
    return __atomic_fetch_sub(&self->Data.RefCount, 1, __ATOMIC_RELAXED);
}

static void openDevice(struct DeviceManagerInterface* self, struct IORequest* req, ULONG unit, ULONG flags)
{
    (void)flags;
    struct Controller* host = (APTR)self->Data.LibBase;
    if (unit != 0 || !host->board) {
        req->io_Error = IOERR_OPENFAIL;
        return;
    }
    host->exec->Forbid();
    ++host->unit.unit_OpenCnt;
    ++host->device.dd_Library.lib_OpenCnt;
    host->exec->Permit();
    req->io_Unit = &host->unit;
    req->io_Device = &host->device;
    req->io_Error = 0;
}

static APTR closeDevice(struct DeviceManagerInterface* self, struct IORequest* req)
{
    struct Controller* host = (APTR)self->Data.LibBase;
    host->exec->Forbid();
    --host->unit.unit_OpenCnt;
    --host->device.dd_Library.lib_OpenCnt;
    host->exec->Permit();
    req->io_Unit = NULL;
    req->io_Device = NULL;
    return NULL;
}

static APTR expunge(struct DeviceManagerInterface* self)
{
    (void)self;
    return NULL;
}

#include <usb/usb.h>
#include <usb/hub.h>
#include "root.h"
#include "transport.h"
#include "changes.h"

static void beginIO(struct DeviceManagerInterface* self, struct IORequest* request)
{
    struct Controller* host = (APTR)self->Data.LibBase;
    struct USBIOReqHCD* io = (APTR)request;
    LONG result = IOERR_NOCMD;
    io->io_Actual = 0;
    if (host->root_changes && io->io_EndPoint == host->root_changes && io->io_Command == CMD_READ) {
        result = USBERR_BADLENGTH;
        if (io->io_Data && io->io_Length >= packetLength(host)) {
            host->exec->Forbid();
            if (!host->pending && host->worker) {
                io->io_Flags &= ~IOF_QUICK;
                // Also report changes latched before this read was armed.
                host->bus.check_ports = TRUE;
                host->pending = io;
                host->exec->Signal(host->worker, SIGBREAKF_CTRL_E);
                host->exec->Permit();
                return;
            }
            host->exec->Permit();
            result = USBERR_IOERROR;
        }
    } else if (io->io_EndPoint == host->root_control && host->root_control) {
        result = rootControl(host, io);
    } else {
        host->exec->Forbid();
        struct Endpoint* ep = findEndpoint(host, io->io_EndPoint);
        result = ep ? submit(host, ep, io) : USBERR_NOENDPOINT;
        host->exec->Permit();
        if (result == 1) {
            return;
        }
    }
    request->io_Error = result;
    if (!(request->io_Flags & IOF_QUICK)) {
        host->exec->ReplyMsg(&request->io_Message);
    }
}

static void abortIO(struct DeviceManagerInterface* self, struct IORequest* req)
{
    struct Controller* host = (APTR)self->Data.LibBase;
    struct USBIOReqHCD* io = (APTR)req;
    host->exec->Forbid();
    struct Endpoint* ep = findEndpoint(host, io->io_EndPoint);
    if (ep && ep->request == io) {
        complete(host, ep, IOERR_ABORTED);
        if (ep->first) {
            if (prepareEndpoint(host, ep)) {
                startTransfer(host, ep, takeTransfer(ep, NULL));
            } else {
                cancelTransfers(host, ep, USBERR_IOERROR);
            }
        }
    } else if (ep && takeTransfer(ep, io)) {
        io->io_Error = IOERR_ABORTED;
        host->exec->ReplyMsg(&io->io_Message);
    } else {
        cancelChange(host, io);
    }
    host->exec->Permit();
}

static struct TagItem* nextTag(struct TagItem** cursor)
{
    while (*cursor) {
        struct TagItem* item = (*cursor)++;
        switch (item->ti_Tag) {
            case TAG_DONE:
                return NULL;
            case TAG_MORE:
                *cursor = (APTR)item->ti_Data;
                break;
            case TAG_SKIP:
                *cursor += item->ti_Data;
                break;
            case TAG_IGNORE:
                break;
            default:
                return item;
        }
    }
    return NULL;
}

static void attributes(struct USBHCDIFace* self, struct TagItem* tags)
{
    (void)self;
    struct TagItem* item;
    while ((item = nextTag(&tags))) {
        if (item->ti_Tag == USBA_HCD_APIVersion) {
            *(ULONG*)item->ti_Data = USBHCD_APIVERSION;
        } else if (item->ti_Tag == USBA_DeviceSpeed) {
            *(ULONG*)item->ti_Data = USB_SPEED_HIGH;
        }
    }
}

static void unitAttrs(struct USBHCDIFace* self, APTR unit, struct TagItem* tags)
{
    (void)unit;
    attributes(self, tags);
}

static ULONG frame(struct USBHCDIFace* self, APTR unit, struct TimeVal* when)
{
    (void)when;
    struct Controller* host = (APTR)self->Data.LibBase;
    (void)unit;
    return (host->pci->pci_inl(host->rt) & 0x3fff) >> 3;
}

static APTR attach(struct USBHCDIFace* self, APTR unit, APTR parent, APTR function, struct TagItem* tags)
{
    (void)unit;
    struct Controller* host = (APTR)self->Data.LibBase;
    ULONG port = ~0UL;
    ULONG speed = USB_SPEED_LOW;
    LONG* error = NULL;
    struct TagItem* item;
    while ((item = nextTag(&tags))) {
        if (item->ti_Tag == USBA_HubPort) {
            port = item->ti_Data;
        }
        if (item->ti_Tag == USBA_DeviceSpeed) {
            speed = item->ti_Data;
        }
        if (item->ti_Tag == USBA_ErrorCode) {
            error = (APTR)item->ti_Data;
        }
    }
    if (parent == &host->parent_handle) {
        host->root_handle = function;
        return &host->root_handle;
    }
    struct Slot* slot = NULL;
    if (parent == &host->root_handle) {
        slot = newSlot(host, NULL, port, speed);
    } else if (parent) {
        for (unsigned i = 1; i <= host->bus.count; ++i) {
            if (host->bus.slots[i] == parent && !host->bus.slots[i]->detached) {
                slot = newSlot(host, parent, port, speed);
                break;
            }
        }
    }
    if (error) {
        *error = slot ? 0 : USBERR_ATTACHFAIL;
    }
    return slot;
}

static void detach(struct USBHCDIFace* self, APTR unit, APTR function)
{
    struct Controller* host = (APTR)self->Data.LibBase;
    (void)unit;
    if (function == &host->root_handle) {
        host->root_handle = NULL;
    } else {
        for (unsigned i = 1; i <= host->bus.count; ++i) {
            if (function && function == host->bus.slots[i]) {
                dropSlot(host, function);
                break;
            }
        }
    }
}

static APTR addEndpoint(
    struct USBHCDIFace* self, APTR unit, APTR function, APTR endpoint, LONG number, struct TagItem* tags)
{
    struct Controller* host = (APTR)self->Data.LibBase;
    (void)unit;
    struct USBBusEPDsc* descriptor = NULL;
    struct TagItem* item;
    while ((item = nextTag(&tags))) {
        if (item->ti_Tag == USBA_EndPointDesc) {
            descriptor = (APTR)item->ti_Data;
        }
    }
    if (function != &host->root_handle) {
        for (unsigned i = 1; i <= host->bus.count; ++i) {
            struct Slot* slot = host->bus.slots[i];
            if (!slot || slot != function || slot->detached) {
                continue;
            }
            if (number != 0) {
                return configureDataEndpoint(host, slot, descriptor, endpoint);
            }
            struct Endpoint* ep = &slot->endpoints[1];
            ep->handle = endpoint;
            return ep;
        }
        return NULL;
    }
    if (!number) {
        host->root_control = endpoint;
    } else if (number == 1 || number == 0x81) {
        host->root_changes = endpoint;
    } else {
        return NULL;
    }
    return endpoint;
}

static void removeEndpoint(struct USBHCDIFace* self, APTR unit, APTR endpoint)
{
    (void)unit;
    struct Controller* host = (APTR)self->Data.LibBase;
    if (endpoint == host->root_control) {
        host->root_control = NULL;
    } else if (endpoint == host->root_changes) {
        host->root_changes = NULL;
        cancelChange(host, NULL);
    }
    host->exec->Forbid();
    struct Endpoint* ep = findEndpoint(host, endpoint);
    if (ep) {
        ep->handle = NULL;
        cancelTransfers(host, ep, IOERR_ABORTED);
        if (ep->index != 1) {
            dropDataEndpoint(host, ep);
        }
    }
    host->exec->Permit();
}

static LONG initHub(
    struct USBHCDIFace* self, APTR unit, struct UsbRawInterface* raw, APTR* handle, struct TagItem* tags)
{
    (void)unit;
    struct Controller* host = (APTR)self->Data.LibBase;
    (void)tags;
    if (!handle) {
        return USBERR_BADARGS;
    }
    if (!raw) {
        *handle = &host->parent_handle;
        return 0;
    }
    struct ExecIFace* exec = host->exec;
    exec->Forbid();
    struct Node* sys = exec->FindName(&((struct ExecBase*)exec->Data.LibBase)->DeviceList, "usbsys.device");
    if (sys) {
        host->stack = (APTR)exec->GetInterface((struct Library*)sys, "main", 1, NULL);
    }
    exec->Permit();
    if (!host->stack) {
        return USBERR_ATTACHFAIL;
    }
    host->port = startChanges(host) ? exec->AllocSysObject(ASOT_PORT, NULL) : NULL;
    if (!host->port) {
        exec->DropInterface((struct Interface*)host->stack);
        host->stack = NULL;
        return USBERR_NOMEM;
    }
    host->parent = host->stack->USBClaimInterface(raw, &host->parent_handle, host->port);
    if (host->parent) {
        *handle = &host->parent_handle;
        struct TagItem speed[] = {{USBA_DeviceSpeed, USB_SPEED_HIGH}, {TAG_DONE, 0}};
        host->root = host->stack->USBAddFunctionA(host->parent, speed);
        if (host->root) {
            return 0;
        }
        host->stack->USBDeclaimInterface(host->parent);
        host->parent = NULL;
        *handle = NULL;
    }
    exec->FreeSysObject(ASOT_PORT, host->port);
    host->port = NULL;
    exec->DropInterface((struct Interface*)host->stack);
    host->stack = NULL;
    return USBERR_ATTACHFAIL;
}

static void uninitHub(struct USBHCDIFace* self, APTR unit, APTR handle)
{
    (void)unit;
    (void)handle;
    struct Controller* host = (APTR)self->Data.LibBase;
    if (host->root) {
        host->stack->USBRemFunction(host->root, host->parent);
        host->stack->USBDeclaimInterface(host->parent);
        host->exec->FreeSysObject(ASOT_PORT, host->port);
        host->exec->DropInterface((struct Interface*)host->stack);
        host->root = NULL;
        host->parent = NULL;
        host->stack = NULL;
        host->port = NULL;
    }
}

#define TAG_WRAPPER(name, type, last, params, call)                                                                    \
    static type APICALL name params                                                                                    \
    {                                                                                                                  \
        va_list args;                                                                                                  \
        va_startlinear(args, last);                                                                                    \
        struct TagItem* tags = va_getlinearva(args, struct TagItem*);                                                  \
        va_end(args);                                                                                                  \
        return call;                                                                                                   \
    }
typedef struct USBHCDIFace Hcd;
TAG_WRAPPER(attachTags, APTR, f, (Hcd * s, APTR u, APTR p, APTR f, ...), attach(s, u, p, f, tags))
TAG_WRAPPER(endpointTags, APTR, n, (Hcd * s, APTR u, APTR f, APTR e, LONG n, ...), addEndpoint(s, u, f, e, n, tags))
TAG_WRAPPER(attrTags, void, s, (Hcd * s, ...), attributes(s, tags))
TAG_WRAPPER(hubTags, LONG, h, (Hcd * s, APTR u, struct UsbRawInterface* r, APTR* h, ...), initHub(s, u, r, h, tags))
TAG_WRAPPER(unitTags, void, u, (Hcd * s, APTR u, ...), unitAttrs(s, u, tags))

static const APTR manager[] = {
    obtain, release, NULL, NULL, openDevice, closeDevice, expunge, NULL, beginIO, abortIO, (APTR)-1};
static const APTR methods[] = {obtain, release, NULL, NULL, attach, attachTags, detach, addEndpoint, endpointTags,
    removeEndpoint, attributes, attrTags, initHub, hubTags, uninitHub, frame, unitAttrs, unitTags, (APTR)-1};
static const struct TagItem managerTags[] = {
    {MIT_Name, (ULONG) "__device"}, {MIT_VectorTable, (ULONG)manager}, {MIT_Version, 1}, {TAG_DONE, 0}};
static const struct TagItem apiTags[] = {
    {MIT_Name, (ULONG) "main"}, {MIT_VectorTable, (ULONG)methods}, {MIT_Version, 1}, {TAG_DONE, 0}};
static const struct TagItem* const interfaces[] = {managerTags, apiTags, NULL};
static const struct TagItem deviceTags[] = {{CLT_DataSize, sizeof(struct Controller)},
    {CLT_Interfaces, (ULONG)interfaces}, {CLT_NoLegacyIFace, TRUE}, {TAG_DONE, 0}};

static BOOL discover(struct Controller* host)
{
    struct PCIEIFace* pci = host->pci;
    struct pci_dev* device = host->board;
    ULONG bar = 0, size = 0, flags = 0;
    struct TagItem tags[] = {{PRM_MemoryAddr0, (ULONG)&bar}, {PRM_MemorySize0, (ULONG)&size},
        {PRM_MemoryFlags0, (ULONG)&flags}, {TAG_DONE, 0}};

    if (pci->GetBoardAttrsA(device, tags) != 3 || !bar || size < 0x420 || (flags & 1) || size - 1 > ~0UL - bar ||
        !(pci->pci_read_config_word(4, device) & 2)) {
        return FALSE;
    }
    UBYTE* base = (APTR)bar;
    ULONG cap = pci->pci_inl(base) & 255;
    ULONG ports = pci->pci_inl(base + 4) >> 24;
    ULONG db = pci->pci_inl(base + 20) & ~3UL;
    ULONG rt = pci->pci_inl(base + 24) & ~31UL;
    if (cap < 32 || cap & 3 || !ports || size < cap + 0x400 + 16 * ports || db < 32 || db > size - 8 || rt < 32 ||
        rt > size - 64) {
        return FALSE;
    }

    host->op = base + cap;
    host->db = base + db;
    host->rt = base + rt;
    if (!(pci->pci_inl(host->op + 4) & 1)) {
        return FALSE;
    }
    host->bus.count = pci->pci_inl(base + 4) & 255;
    host->bus.stride = (pci->pci_inl(base + 16) & 4) ? 16 : 8;
    ULONG params = pci->pci_inl(base + 8);
    if (params == ~0UL || 4 * (host->bus.count + 1) > size - db) {
        return FALSE;
    }
    host->bus.scratchCount = scratchpadCount(params);
    host->power_switching = !!(pci->pci_inl(base + 16) & 8);
    ULONG off = (pci->pci_inl(base + 16) >> 16) * 4;
    while (off && off <= size - 16) {
        ULONG head = pci->pci_inl(base + off);
        if ((head & 255) == 2 && (head >> 24) == 2) {
            ULONG range = pci->pci_inl(base + off + 8);
            host->first_port = range & 255;
            host->ports = (range >> 8) & 255;
            host->bus.protocol = pci->pci_inl(base + off + 12) & 31;
            return host->first_port && host->ports && host->first_port - 1 + host->ports <= ports;
        }
        ULONG next = (head >> 8) & 255;
        if (!next) {
            break;
        }
        off += 4 * next;
    }
    return FALSE;
}

static APTR init(APTR unused, BPTR seglist, struct ExecBase* sys)
{
    (void)unused;
    (void)seglist;
    struct ExecIFace* exec = (APTR)sys->MainInterface;
    struct Controller* host = (APTR)exec->CreateLibrary(deviceTags);
    if (!host) {
        return NULL;
    }
    struct Library* lib = &host->device.dd_Library;
    lib->lib_Node.ln_Name = (STRPTR)name;
    lib->lib_Node.ln_Type = NT_DEVICE;
    lib->lib_Version = LIBRARY_VERSION;
    lib->lib_Revision = LIBRARY_REVISION;
    lib->lib_IdString = (STRPTR)(id + 6);
    host->exec = exec;
    struct Library* resource = exec->OpenLibrary("usbresource.library", 1);
    struct Library* pci = exec->OpenLibrary("pcie.library", 2);
    if (pci && resource) {
        host->resource = (APTR)exec->GetInterface(resource, "main", 1, NULL);
        host->pci = (APTR)exec->GetInterface(pci, "main", 1, NULL);
    }
    if (host->resource && host->pci) {
        host->board = host->pci->pci_find_class(0x0c0330, NULL);
        struct TagItem claim[] = {{PRM_BoardOwner, (ULONG)&lib->lib_Node}, {TAG_DONE, 0}};
        if (host->board && host->pci->SetBoardAttrsA(host->board, claim)) {
            if (discover(host) && startBus(host)) {
                LONG error = 0;
                struct TagItem tags[] = {
                    {USBA_HCD_Name, (ULONG)name}, {USBA_HCD_Unit, 0}, {USBA_ErrorCode, (ULONG)&error}, {TAG_DONE, 0}};
                exec->AddDevice(&host->device);
                host->key = host->resource->USBResRegisterHCDA(tags);
                if (host->key) {
                    return host;
                }
                exec->RemDevice(&host->device);
                shutdownBus(host);
            }
            claim[0].ti_Data = 0;
            host->pci->SetBoardAttrsA(host->board, claim);
        }
    }
    if (host->pci) {
        exec->DropInterface((struct Interface*)host->pci);
    }
    if (host->resource) {
        exec->DropInterface((struct Interface*)host->resource);
    }
    if (pci) {
        exec->CloseLibrary(pci);
    }
    if (resource) {
        exec->CloseLibrary(resource);
    }
    exec->DeleteLibrary(lib);
    return NULL;
}

const struct Resident resident
    __attribute__((used)) = {RTC_MATCHWORD, (struct Resident*)&resident, (APTR)(&resident + 1),
        RTF_NATIVE | RTF_COLDSTART, LIBRARY_VERSION, NT_DEVICE, -46, (STRPTR)name, (STRPTR)(id + 6), (APTR)init};
