// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <devices/timer.h>

static void cancelChange(struct Controller* host, struct USBIOReqHCD* request)
{
    struct ExecIFace* exec = host->exec;
    exec->Forbid();
    if (host->pending && (!request || request == host->pending)) {
        struct USBIOReqHCD* pending = host->pending;
        host->pending = NULL;
        pending->io_Error = IOERR_ABORTED;
        exec->ReplyMsg(&pending->io_Message);
    }
    exec->Permit();
}

static void changeTask(struct Controller* host)
{
    struct ExecIFace* exec = host->exec;
    struct MsgPort* port = exec->AllocSysObject(ASOT_PORT, NULL);
    const struct TagItem tags[] = {
        {ASOIOR_Size, sizeof(struct TimeRequest)}, {ASOIOR_ReplyPort, (ULONG)port}, {TAG_DONE, 0}};
    struct TimeRequest* timer = port ? exec->AllocSysObject(ASOT_IOREQUEST, tags) : NULL;
    if (!timer || exec->OpenDevice(TIMERNAME, UNIT_MICROHZ, &timer->Request, 0)) {
        if (timer) {
            exec->FreeSysObject(ASOT_IOREQUEST, timer);
        }
        if (port) {
            exec->FreeSysObject(ASOT_PORT, port);
        }
        exec->Signal(host->creator, host->ready);
        return;
    }

    host->worker = exec->FindTask(NULL);
    exec->Signal(host->creator, host->ready);
    for (;;) {
        exec->Wait(SIGBREAKF_CTRL_E);
        for (;;) {
            exec->Forbid();
            BOOL active = serviceTransfers(host);
            BOOL bulk = host->bus.bulkOutstanding != 0;
            struct USBIOReqHCD* request = host->pending;
            BOOL check = request && host->bus.check_ports;
            if (check) {
                host->bus.check_ports = FALSE;
            }
            if (check && rootChanges(host, request)) {
                host->pending = NULL;
                request->io_Error = 0;
                exec->ReplyMsg(&request->io_Message);
                request = NULL;
            }
            exec->Permit();
            if (!request && !active) {
                break;
            }

            // New submissions wake the worker even during a long hub poll.
            // Poll bulk traffic once per high-speed microframe.
            timer->Time.Seconds = 0;
            timer->Time.Microseconds = bulk ? 125 : (active ? 2000 : 16000);
            timer->Request.io_Command = TR_ADDREQUEST;
            exec->SendIO(&timer->Request);
            ULONG signals = exec->Wait((1UL << port->mp_SigBit) | SIGBREAKF_CTRL_E);
            if ((signals & SIGBREAKF_CTRL_E) && !exec->CheckIO(&timer->Request)) {
                exec->AbortIO(&timer->Request);
            }
            LONG error = exec->WaitIO(&timer->Request);
            if (error && error != IOERR_ABORTED) {
                cancelChange(host, NULL);
                break;
            }
        }
    }
}

static BOOL startChanges(struct Controller* host)
{
    if (host->worker) {
        return TRUE;
    }
    struct ExecIFace* exec = host->exec;
    BYTE signal = exec->AllocSignal(-1);
    if (signal < 0) {
        return FALSE;
    }

    host->creator = exec->FindTask(NULL);
    host->ready = 1u << signal;
    exec->SetSignal(0, host->ready);
    const struct TagItem tags[] = {{AT_Param1, (ULONG)host}, {TAG_DONE, 0}};
    if (exec->CreateTask("xHCI hub", 5, changeTask, 16384, tags)) {
        exec->Wait(host->ready);
    }
    exec->FreeSignal(signal);
    host->creator = NULL;
    return host->worker != NULL;
}
