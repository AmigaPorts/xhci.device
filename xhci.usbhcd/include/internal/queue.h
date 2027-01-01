// SPDX-License-Identifier: MPL-2.0
#pragma once

// Exec lends the device the message links until ReplyMsg. Keep pending
// requests in issue order, with only the active request owning the DMA buffer.
static void queueTransfer(struct Endpoint* ep, struct USBIOReqHCD* request)
{
    struct Node* node = &request->io_Message.mn_Node;
    node->ln_Succ = NULL;
    node->ln_Pred = ep->last;
    if (ep->last) {
        ep->last->ln_Succ = node;
    } else {
        ep->first = node;
    }
    ep->last = node;
}

static struct USBIOReqHCD* takeTransfer(struct Endpoint* ep, struct USBIOReqHCD* request)
{
    struct Node* node = ep->first;
    while (node && request && node != &request->io_Message.mn_Node) {
        node = node->ln_Succ;
    }
    if (!node) {
        return NULL;
    }

    if (node->ln_Pred) {
        node->ln_Pred->ln_Succ = node->ln_Succ;
    } else {
        ep->first = node->ln_Succ;
    }

    if (node->ln_Succ) {
        node->ln_Succ->ln_Pred = node->ln_Pred;
    } else {
        ep->last = node->ln_Pred;
    }
    node->ln_Succ = NULL;
    node->ln_Pred = NULL;
    return (struct USBIOReqHCD*)node;
}
