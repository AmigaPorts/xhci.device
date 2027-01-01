// SPDX-License-Identifier: MPL-2.0
#include <assert.h>
#include <stdio.h>
#include <stdint.h>

typedef void* APTR;
typedef uint32_t ULONG;
typedef uint8_t UBYTE;
typedef int BOOL;
struct Node {
    struct Node* ln_Succ;
    struct Node* ln_Pred;
};
struct USBIOReqHCD {
    struct {
        struct Node mn_Node;
    } io_Message;
};

#include "bus.h"
#include "queue.h"

int main(void)
{
    struct USBIOReqHCD io[5] = {0};
    struct Endpoint ep = {0};
    for (unsigned repeat = 0; repeat < 256; ++repeat) {
        for (unsigned j = 0; j < 4; ++j) {
            queueTransfer(&ep, &io[j]);
        }
        assert(!takeTransfer(&ep, &io[4]));
        assert(takeTransfer(&ep, &io[2]) == &io[2]);
        assert(takeTransfer(&ep, NULL) == &io[0]);
        assert(takeTransfer(&ep, &io[3]) == &io[3]);
        queueTransfer(&ep, &io[2]);
        assert(takeTransfer(&ep, NULL) == &io[1]);
        assert(takeTransfer(&ep, NULL) == &io[2]);
        assert(!ep.first && !ep.last);
        assert(!takeTransfer(&ep, NULL));
    }
    puts("PASS ordered transfer queue, middle and tail cancellation, reuse");
}
