/* SPDX-License-Identifier: GPL-2.0-only */
#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

typedef int32_t s32;
typedef uint32_t u32;
typedef uint8_t u8;
typedef uintptr_t ULONG;
typedef uint16_t UWORD;
typedef int BOOL;
struct Node { char *ln_Name; };

struct xhci_hccr {
    u32 cr_capbase, cr_hcsparams1, reserved[3], cr_dboff, cr_rtsoff, cr_hccparams2;
};
struct xhci_hcor { u32 or_usbcmd, or_usbsts; };
struct Library { unsigned active; };
struct ExecBase { unsigned pc; };
struct XHCIDevice {
    struct ExecBase *sysBase;
    struct Library *pcieBase;
    struct XHCIPciClaim *claims;
    BOOL resetGuard, resetWarned;
};
struct XHCIUnit { struct XHCIDevice *device; };
struct xhci_ctrl {
    struct Library *dma_pcie;
    struct pci_dev *pci_dev;
    BOOL *claim_blocked;
    volatile u8 *legacy;
    struct xhci_hcor *hcor;
    struct XHCIUnit *reset_unit;
};
struct pci_dev {
    void *base_address[1];
    ULONG base_size[1];
    UWORD vendor, device;
};
struct TagItem { ULONG tag, data; };

#define Kprintf(...)
#define KprintfT(...)
#define STS_HALT 1U
#define STS_CNR 0x800U
#define CMD_RUN 1U
#define CMD_RESET_USB 2U
#define XHCI_MAX_HALT_USEC 16000
#define XHCI_MAX_RESET_USEC 1000000
#define PCI_COMMAND 4
#define PCI_BASE_ADDRESS_0 16
#define PCI_VENDOR_ID 0
#define PCI_COMMAND_MEMORY 2U
#define PCI_COMMAND_MASTER 4U
#define HC_LENGTH(x) ((x) & 255U)
#define HCS_MAX_SLOTS(x) ((x) & 255U)
#define HCS_MAX_PORTS(x) ((x) >> 24)
#define HCS_MAX_INTRS(x) (((x) >> 8) & 2047U)
#define RTSOFF_MASK (~31U)
#define DBOFF_MASK (~3U)
#define PRM_MemorySize0 1
#define PRM_BoardOwner 2
#define TAG_DONE 0
#define FALSE 0
#define TRUE 1
#define DEVICE_NAME "xhci.device"
#define AllocMem(size, flags) (assert(SysBase), calloc(1, size))
#define FreeMem(p, size) do { assert(SysBase); free(p); } while (0)
#define FindTask(task) SysBase
#define is_pc_host(sys) ((sys)->pc)
#define xhci_open_pcie_library(dev) (!(dev)->pcieBase)
#define pcie_xhci_is_supported(lib, pd) ((lib)->active && (pd) == &board)
#define GetBoardAttrsA(pd, tags) query(pcielibBase, pd, tags)

static struct {
    struct xhci_hccr caps;
    struct xhci_hcor op;
    u8 registers[65536 - 40];
} bar;
static struct pci_dev board = {{&bar}, {0xffffc004}, 0x1b36, 0x000d};
static struct pci_dev second;
static struct Node *second_owner;
static struct Library library = {1};
static struct ExecBase exec = {1};
static struct XHCIDevice device = {&exec, &library, NULL, TRUE, FALSE};
static struct XHCIUnit unit = {&device};
static UWORD command;
static int claimed, refuse, handoff, timeout, stuck, waits, writes, releases;
static struct Node *current;
static int fail_release;
static u32 legacy[2];
static int acquisitions, resets, enables, starts, no_legacy;
static BOOL preparing;
static u32 reset_timeout;

enum stage {
    NONE, HALT, DISABLE, BEFORE_HALT, RESET_HALT, RESET, READY,
    BEFORE_MASTER, MASTER, BEFORE_RUN, RUN
};
static enum stage change_at;
static u32 changed_header, changed_control;
static u32 changed_command, changed_status;
static ULONG bar_size;
static ULONG config_low, config_high, config_id;
static unsigned decode_writes, decode_fault;

static u32 mmio_read32(const volatile void *value)
{
    assert(command & PCI_COMMAND_MEMORY);
    return *(const volatile u32 *)value;
}

static void change_owner(enum stage stage)
{
    if (change_at == stage)
    {
        legacy[0] = changed_header;
        legacy[1] = changed_control;
        bar.op.or_usbcmd |= changed_command;
        bar.op.or_usbsts ^= changed_status;
    }
}

static struct pci_dev *pci_find_class(unsigned id, struct pci_dev *prev)
{
    assert(id == 0x0c0330);
    return prev ? NULL : &board;
}

static int SetBoardAttrs(struct pci_dev *pd, int tag, ULONG owner, int end)
{
    assert(tag == PRM_BoardOwner && !end);
    if (pd == &second) {
        assert(!!owner != !!second_owner);
        second_owner = (struct Node *)owner;
        return 1;
    }

    assert(pd == &board);
    if (owner) {
        assert(!claimed && owner != (ULONG)&exec);
        if (refuse) {
            return 0;
        }
        claimed = 1;
        current = (struct Node *)owner;
    } else {
        assert(claimed);
        if (fail_release) {
            return 0;
        }
        claimed = 0;
        current = NULL;
        ++releases;
    }
    return 1;
}

static int query(struct Library *lib, struct pci_dev *pd, struct TagItem *tags)
{
    assert(lib == &library);
    if (pd == &second) {
        assert(tags[0].tag == PRM_BoardOwner);
        *(struct Node **)tags[0].data = second_owner;
        return 1;
    }

    assert(claimed && pd == &board);
    if (tags[0].tag == PRM_BoardOwner) {
        *(struct Node **)tags[0].data = current;
        return 1;
    }
    assert(tags[0].tag == PRM_MemorySize0 && !tags[1].tag);
    *(ULONG *)tags[0].data = bar_size;
    return 1;
}

#define pci_read_config_word(reg, pd) read_command(pcielibBase, reg, pd)
static ULONG pci_read_config_long(unsigned reg, struct pci_dev *pd)
{
    assert(claimed && pd == &board);
    if (reg == PCI_VENDOR_ID)
    {
        return config_id;
    }

    assert(reg == PCI_BASE_ADDRESS_0 || reg == PCI_BASE_ADDRESS_0 + 4);
    return reg == PCI_BASE_ADDRESS_0 ? config_low : config_high;
}

static UWORD read_command(struct Library *lib, unsigned reg, struct pci_dev *pd)
{
    assert(lib == &library && claimed && reg == PCI_COMMAND && pd == &board);
    return command;
}

static void pci_write_config_word(unsigned reg, UWORD value, struct pci_dev *pd)
{
    assert(claimed && reg == PCI_COMMAND && pd == &board);
    if ((value ^ command) & PCI_COMMAND_MEMORY)
    {
        assert(!(command & PCI_COMMAND_MASTER) && (value ^ command) == PCI_COMMAND_MEMORY);
        ++decode_writes;
        if (!stuck)
        {
            command = value;
        }
        switch (decode_fault)
        {
            case 1: command |= PCI_COMMAND_MASTER; break;
            case 2: config_id ^= 1; break;
            case 3: config_low ^= 0x4000; break;
            case 4: config_high ^= 1; break;
        }
        return;
    }

    assert(waits >= 1);
    change_owner(DISABLE);
    assert(value == (command & ~PCI_COMMAND_MASTER));
    ++writes;
    if (!stuck) {
        command = value;
    }
}

static BOOL pci_set_master(struct pci_dev *pd)
{
    assert(claimed && pd == &board && !(command & PCI_COMMAND_MASTER));
    ++enables;
    command |= PCI_COMMAND_MASTER;
    change_owner(MASTER);
    return TRUE;
}

static s32 xhci_acquire_handoff(volatile u8 *ptr, u32 length, volatile u8 **saved)
{
    assert(claimed && ptr == (volatile u8 *)&bar && length == bar_size);
    ++acquisitions;
    *saved = no_legacy ? NULL : (volatile u8 *)legacy;
    return handoff;
}

static void mmio_write32(u32 value, volatile u32 *ptr)
{
    assert(claimed && !handoff && ptr == &bar.op.or_usbcmd);
    if (value & CMD_RESET_USB)
    {
        assert((bar.op.or_usbsts & STS_HALT) && !(value & CMD_RUN));
        if (preparing)
        {
            assert(writes == 1 && !(command & PCI_COMMAND_MASTER));
        }
        ++resets;
        *ptr = value;
        return;
    }
    if (value & CMD_RUN)
    {
        assert((bar.op.or_usbsts & STS_HALT) && enables == 1);
        *ptr = value;
        ++starts;
        return;
    }
    assert(!writes || starts);
    assert(!(bar.op.or_usbsts & STS_HALT));
    assert(value == (*ptr & ~CMD_RUN));
    *ptr = value;
}

static u32 mmio_poll_timeout(volatile u32 *ptr, u32 mask, u32 done, u32 us)
{
    assert(claimed && !handoff);
    if (us == XHCI_MAX_RESET_USEC)
    {
        assert(!done && resets);
        if (reset_timeout == mask)
        {
            *ptr |= mask;
            return *ptr;
        }
        if (ptr == &bar.op.or_usbcmd)
        {
            assert(mask == CMD_RESET_USB && (*ptr & mask));
            *ptr &= ~mask;
            change_owner(RESET);
        }
        else
        {
            assert(ptr == &bar.op.or_usbsts && mask == STS_CNR);
            change_owner(READY);
        }
        return *ptr;
    }

    assert(ptr == &bar.op.or_usbsts);
    if (!done)
    {
        assert(mask == STS_HALT && starts == 1 && us == XHCI_MAX_HALT_USEC);
        change_owner(RUN);
        *ptr &= ~STS_HALT;
        return *ptr;
    }

    change_owner(writes ? RESET_HALT : HALT);
    assert(mask == STS_HALT && done == STS_HALT && us == XHCI_MAX_HALT_USEC);
    ++waits;
    if (!timeout) {
        *ptr |= STS_HALT;
    }
    return *ptr;
}

static BOOL irq_ok;
static unsigned irq_stops;

static BOOL reset_guard_can_wait(BOOL *guard)
{
    return *guard;
}

static BOOL xhci_quiesce_interrupts(struct XHCIUnit *target)
{
    assert(target == &unit && (bar.op.or_usbsts & STS_HALT));
    assert(command & PCI_COMMAND_MASTER);
    ++irq_stops;
    return irq_ok;
}

#include "pci_claim.h"
#include "driver.inc"

static void reset(void)
{
    assert(!claimed && !device.claims && !current);
    bar.caps.cr_capbase = 32;
    bar.caps.cr_hcsparams1 = 0x02000101;
    bar.caps.cr_rtsoff = 0x440;
    bar.caps.cr_dboff = 0x480;
    bar_size = 0x488;
    changed_command = changed_status = 0;
    bar.op.or_usbcmd = CMD_RUN | 4;
    bar.op.or_usbsts = 0;
    command = 0x107;
    config_low = 4;
    config_high = 0x30;
    config_id = 0x000d1b36;
    board.base_size[0] = 0xffffc004;
    decode_fault = decode_writes = 0;
    change_at = NONE;
    reset_timeout = 0;
    acquisitions = resets = enables = starts = no_legacy = 0;
    legacy[0] = 0x01002201;
    legacy[1] = 0x40000000;
    refuse = handoff = timeout = stuck = waits = writes = releases = 0;
}

static void check(s32 result, int polls, int changes, int released)
{
    BOOL running = !!(bar.op.or_usbcmd & CMD_RUN);
    preparing = TRUE;
    assert(xhci_prepare_firmware_controllers(&device) == result);
    preparing = FALSE;
    assert(claimed == (!result && exec.pc));
    assert(waits == polls && writes == changes && releases == released);
    assert(resets == (running && claimed));
    resets = 0; /* Count subsequent unit resets separately. */
}

static void check_firmware_reset_failure(void)
{
    enum { RESET_TIMEOUT, READY_TIMEOUT, OWNERSHIP_LOST, RESTARTED };
    for (unsigned fault = RESET_TIMEOUT; fault <= RESTARTED; ++fault)
    {
        reset();
        if (fault == RESET_TIMEOUT || fault == READY_TIMEOUT)
        {
            reset_timeout = fault == RESET_TIMEOUT ? CMD_RESET_USB : STS_CNR;
        }
        else
        {
            change_at = READY;
            changed_header = 0x01012201;
            no_legacy = fault == RESTARTED;
            changed_command = no_legacy ? CMD_RUN : 0;
        }

        preparing = TRUE;
        assert(xhci_prepare_firmware_controllers(&device) == -EIO);
        preparing = FALSE;
        assert(claimed && device.claims->blocked && !releases);
        assert(!xhci_release_firmware_claims(&device));
        assert(claim_board(&device, &board) == -EBUSY);
        assert(!(command & PCI_COMMAND_MASTER) && !enables && !starts);
        assert(resets == 1 && writes == 1 && waits == 1);

        free(device.claims);
        device.claims = NULL;
        current = NULL;
        claimed = 0;
    }
}

static void check_stop(BOOL reset_ok, BOOL master_stuck)
{
    reset();
    check(0, 1, 1, 0);
    assert(current == &device.claims->owner);
    assert(!claim_board(&device, &board) && !releases);
    struct xhci_ctrl ctrl = {&library, &board, &device.claims->blocked,
                             device.claims->legacy, &bar.op, &unit};
    command |= PCI_COMMAND_MASTER;
    stuck = master_stuck;
    BOOL safe = reset_ok && !master_stuck;
    assert(xhci_finish_stop(&ctrl, reset_ok) == safe);
    assert(writes == 2 && !!(command & PCI_COMMAND_MASTER) == master_stuck);
    assert(xhci_release_firmware_claims(&device) == safe);
    if (!safe) {
        assert(claimed && !releases && device.claims->blocked);
        assert(claim_board(&device, &board) == -EBUSY);
        /* Discard the simulated machine, including its retained claim. */
        free(device.claims);
        device.claims = NULL;
        current = NULL;
        claimed = 0;
    } else {
        assert(!claimed && releases == 1);
        assert(!claim_board(&device, &board));
        assert(xhci_release_firmware_claims(&device) && releases == 2);
    }
}

static void check_independent_claims(void)
{
    reset();
    check(0, 1, 1, 0);
    assert(!claim_board(&device, &second));
    assert(second_owner && second_owner != current);
    assert(!claim_board(&device, &board));

    /* A blocked controller at the head must not pin the healthy one. */
    struct XHCIPciClaim *held = *find_claim(&device, &second);
    held->blocked = TRUE;
    assert(!xhci_release_firmware_claims(&device));
    assert(!claimed && releases == 1 && !current);
    assert(device.claims == held && !held->next && second_owner == &held->owner);
    assert(claim_board(&device, &second) == -EBUSY);
    assert(!claim_board(&device, &board));
    assert(!xhci_release_firmware_claims(&device));
    assert(!claimed && releases == 2 && device.claims == held);

    /* End of this simulated boot. */
    free(held);
    device.claims = NULL;
    second_owner = NULL;
}

static void check_loss(enum stage stage, u32 header, u32 control, int error)
{
    reset();
    changed_header = header;
    changed_control = control;
    if (stage == HALT || stage == DISABLE)
    {
        change_at = stage;
        check(error, 1, stage == DISABLE, 1);
        assert(acquisitions == 1 && !resets && !enables);
        return;
    }

    check(0, 1, 1, 0);
    struct xhci_hccr *hccr;
    struct xhci_hcor *hcor;
    struct XHCIPciClaim *claim = device.claims;
    struct xhci_ctrl ctrl = {&library, &board, &claim->blocked, claim->legacy, &bar.op, &unit};

    /* The retained claim must not acquire a second time on open. */
    legacy[0] = header;
    legacy[1] = control;
    assert(pcie_xhci_init(&device, &board, &hccr, &hcor) == error);
    assert(acquisitions == 1 && writes == 1);
    legacy[0] = 0x01002201;
    legacy[1] = 0xc0000000;
    assert(!pcie_xhci_init(&device, &board, &hccr, &hcor));
    assert(acquisitions == 1 && hcor == &bar.op && hccr == &bar.caps);

    change_at = stage;
    change_owner(BEFORE_HALT);
    s32 result = xhci_reset(&ctrl);
    if (stage >= BEFORE_MASTER)
    {
        assert(!result && resets == 1);
        change_owner(BEFORE_MASTER);
        result = xhci_enable_master(&ctrl);
    }
    if (stage >= BEFORE_RUN)
    {
        assert(!result && enables == 1);
        change_owner(BEFORE_RUN);
        result = xhci_start(&ctrl);
    }

    assert(result == error && claim->blocked);
    assert(resets == (stage >= RESET) && enables == (stage >= MASTER));
    assert(starts == (stage == RUN));
    /* Simulate the register recovering before the registration unwind. */
    legacy[0] = 0x01002201;
    legacy[1] = 0;
    assert(xhci_reset(&ctrl) && !xhci_finish_stop(&ctrl, FALSE));
    assert(resets == (stage >= RESET) && writes == 2 && !(command & PCI_COMMAND_MASTER));
    assert(!!(bar.op.or_usbcmd & CMD_RUN) == (stage == RUN));
    assert(!xhci_release_firmware_claims(&device) && !releases);

    free(claim);
    device.claims = NULL;
    current = NULL;
    claimed = 0;
}

static void check_operational_state(void)
{
    const enum stage stages[] = {DISABLE, BEFORE_MASTER, MASTER, BEFORE_RUN};
    for (unsigned i = 0; i < sizeof(stages) / sizeof(*stages); ++i)
    {
        for (unsigned fault = 0; fault < 4; ++fault)
        {
            reset();
            no_legacy = 1;
            change_at = stages[i];
            changed_command = fault == 0 ? CMD_RUN : fault == 1 ? CMD_RESET_USB : 0;
            changed_status = fault == 2 ? STS_CNR : fault == 3 ? STS_HALT : 0;
            if (change_at == DISABLE)
            {
                check(-EIO, 1, 1, 1);
                continue;
            }

            check(0, 1, 1, 0);
            struct XHCIPciClaim *claim = device.claims;
            struct xhci_ctrl ctrl = {&library, &board, &claim->blocked, NULL, &bar.op, &unit};
            assert(!xhci_reset(&ctrl));
            change_owner(BEFORE_MASTER);
            s32 result = xhci_enable_master(&ctrl);
            if (change_at == BEFORE_RUN)
            {
                assert(!result);
                change_owner(BEFORE_RUN);
                result = xhci_start(&ctrl);
            }

            assert(result == -EIO && claim->blocked && !starts && resets == 1);
            assert(enables == (change_at != BEFORE_MASTER));
            assert(xhci_reset(&ctrl) && !xhci_finish_stop(&ctrl, FALSE));
            assert(!(command & PCI_COMMAND_MASTER) && resets == 1);
            assert(!xhci_release_firmware_claims(&device));
            free(claim);
            device.claims = NULL;
            current = NULL;
            claimed = 0;
        }
    }
}

static void check_retained_mapping(void)
{
    reset();
    check(0, 1, 1, 0);
    struct xhci_hccr *hccr;
    struct xhci_hcor *hcor;

    bar_size += 4;
    assert(pcie_xhci_init(&device, &board, &hccr, &hcor) == -EIO);
    bar_size -= 4;
    board.base_address[0] = &bar.op;
    assert(pcie_xhci_init(&device, &board, &hccr, &hcor) == -EIO);
    board.base_address[0] = &bar;
    assert(acquisitions == 1 && writes == 1);
    assert(xhci_release_firmware_claims(&device));
}

static void reset_disabled(void)
{
    reset();
    command = 0;
    bar_size = 0x4000;
}

static void check_register_bounds(void)
{
    /* A full-size runtime block with 1024 interrupters, followed by
     * the command doorbell and all 255 device doorbells. */
    reset();
    bar.caps.cr_hcsparams1 = 0xff0400ff;
    bar.caps.cr_rtsoff = 0x2000;
    bar.caps.cr_dboff = 0xa020;
    bar_size = sizeof(bar);
    check(0, 1, 1, 0);
    assert(xhci_release_firmware_claims(&device));

    /* The default layout ends exactly at the mapping boundary. Also
     * exercise the opposite ordering with doorbells before runtime. */
    reset();
    bar.caps.cr_dboff = 0x440;
    bar.caps.cr_rtsoff = 0x460;
    bar_size = 0x4a0;
    check(0, 1, 1, 0);

    struct xhci_hccr *hccr;
    struct xhci_hcor *hcor;

    bar.caps.cr_hcsparams1 += 1U << 8;
    assert(pcie_xhci_init(&device, &board, &hccr, &hcor) == -EINVAL);
    assert(acquisitions == 1 && writes == 1);
    assert(xhci_release_firmware_claims(&device));

    for (unsigned disabled = 0; disabled < 2; ++disabled)
    {
        for (unsigned fault = 0; fault < 14; ++fault)
        {
            if (disabled)
            {
                reset_disabled();
            }
            else
            {
                reset();
            }

            UWORD saved = command;
            switch (fault)
            {
                case 0: bar.caps.cr_hcsparams1 = 0x02000100; break;
                case 1: bar.caps.cr_hcsparams1 = 0x02000001; break;
                case 2: bar.caps.cr_hcsparams1 = 0x00000101; break;
                case 3: bar.caps.cr_hcsparams1 = 0x02040101; break;
                case 4: bar.caps.cr_hcsparams1 = 0x03000101; break;
                case 5: bar.caps.cr_hcsparams1 = 0x02000201; break;
                case 6: bar.caps.cr_rtsoff = UINT32_MAX; break;
                case 7: bar.caps.cr_dboff = UINT32_MAX; break;
                case 8: bar.caps.cr_rtsoff = 0; break;
                case 9: bar.caps.cr_dboff = 0; break;
                case 10: bar.caps.cr_dboff = bar_size - 4; break;
                case 11: bar.caps.cr_rtsoff = (bar_size - 1) & RTSOFF_MASK; break;
                case 12: bar.caps.cr_dboff = 0x47c; break;
                case 13: bar.caps.cr_dboff = 0x43c; break;
            }

            check(-EINVAL, 0, 0, 1);
            assert(!acquisitions && !enables && !starts && !resets);
            assert(command == saved && decode_writes == 2 * disabled);
        }
    }

    puts("PASS 28 invalid register layouts before firmware acquisition and recheck on open");
}

static void check_memory_decode(void)
{
    for (unsigned wide = 0; wide < 2; ++wide)
    {
        reset_disabled();
        command = wide ? 0 : 0x101;
        UWORD original = command;
        if (!wide)
        {
            config_low = 0x81000000;
            board.base_size[0] = 0xffffc000;
        }

        check(0, 1, 1, 0);
        assert(command == (original | PCI_COMMAND_MEMORY) && decode_writes == 1);
        assert(acquisitions == 1 && !enables && device.claims->enabled_memory);
        assert(xhci_release_firmware_claims(&device));
        assert(command == original && decode_writes == 2 && releases == 1);
    }

    for (unsigned fault = 0; fault < 9; ++fault)
    {
        reset_disabled();
        switch (fault)
        {
            case 0: command = PCI_COMMAND_MASTER; break;
            case 1: config_low = 1; break;
            case 2: config_high = 0; break;
            case 3: config_low |= 16; break;
            case 4: config_id ^= 1; break;
            case 5: command = 0xffff; break;
            case 6: config_high = UINT32_MAX; break;
            case 7: board.base_size[0] = 0xffffc000; break;
            case 8: bar_size -= 4; break;
        }
        check(-EIO, 0, 0, 1);
        assert(!decode_writes && !acquisitions);
    }

    reset_disabled();
    stuck = 1;
    check(-EIO, 0, 0, 1);
    assert(!acquisitions && decode_writes == 1);

    reset_disabled();
    handoff = -ETIMEDOUT;
    check(-ETIMEDOUT, 0, 0, 1);
    assert(!command && decode_writes == 2);

    reset_disabled();
    check(0, 1, 1, 0);
    command |= PCI_COMMAND_MASTER;
    assert(!xhci_release_firmware_claims(&device) && claimed && decode_writes == 1);
    command &= (UWORD)~PCI_COMMAND_MASTER;
    stuck = 1;
    assert(!xhci_release_firmware_claims(&device) && claimed && !releases);
    stuck = 0;
    assert(xhci_release_firmware_claims(&device) && !command && releases == 1);

    reset_disabled();
    check(0, 1, 1, 0);
    command = 0;
    struct xhci_hccr *hccr;
    struct xhci_hcor *hcor;
    assert(pcie_xhci_init(&device, &board, &hccr, &hcor) == -EIO);
    assert(acquisitions == 1 && decode_writes == 1);
    assert(xhci_release_firmware_claims(&device) && decode_writes == 1);

    for (unsigned fault = 1; fault <= 4; ++fault)
    {
        reset_disabled();
        decode_fault = fault;
        assert(xhci_prepare_firmware_controllers(&device) == -EIO);
        assert(claimed && device.claims->blocked && !releases && !acquisitions);
        assert(!xhci_release_firmware_claims(&device) && decode_writes == 1);
        free(device.claims);
        device.claims = NULL;
        current = NULL;
        claimed = 0;
    }
}

static void check_transitions(void)
{
    const u32 bad[][2] = {
        {0x01012201, 0}, {0x00002201, 0}, {0x01002202, 0},
        {0x01002201, 1}, {0x01002201, 16}, {0x01002201, 0x2000},
        {0x01002201, 0x4000}, {0x01002201, 0x8000},
        {UINT32_MAX, 0}, {0x01002201, UINT32_MAX}
    };
    for (unsigned i = 0; i < sizeof(bad) / sizeof(*bad); ++i)
    {
        int error = bad[i][0] == UINT32_MAX || bad[i][1] == UINT32_MAX ? -ENODEV : -EIO;
        for (enum stage stage = HALT; stage <= RUN; ++stage)
        {
            check_loss(stage, bad[i][0], bad[i][1], error);
        }
    }

    for (int absent = 0; absent <= 1; ++absent)
    {
        reset();
        no_legacy = absent;
        check(0, 1, 1, 0);
        struct XHCIPciClaim *claim = device.claims;
        struct xhci_ctrl ctrl = {&library, &board, &claim->blocked, claim->legacy, &bar.op, &unit};
        assert(!xhci_reset(&ctrl) && resets == 1);
        legacy[1] = 0xc0000000;
        assert(!xhci_enable_master(&ctrl) && enables == 1);
        assert(!xhci_start(&ctrl) && starts == 1);
        assert(!xhci_reset(&ctrl) && resets == 2);
        assert(xhci_finish_stop(&ctrl, TRUE));
        assert(xhci_release_firmware_claims(&device));
    }
}

static void check_reboot(void)
{
    enum { NORMAL, KEYBOARD, NO_WAIT, IRQ_FAILURE, MASTER_STUCK, HALT_TIMEOUT, LOST_OWNER };
    for (unsigned scenario = NORMAL; scenario <= LOST_OWNER; ++scenario)
    {
        reset();
        check(0, 1, 1, 0);
        struct XHCIPciClaim *claim = device.claims;
        struct xhci_ctrl ctrl = {&library, &board, &claim->blocked, claim->legacy, &bar.op, &unit};
        assert(!xhci_reset(&ctrl) && !xhci_enable_master(&ctrl) && !xhci_start(&ctrl));

        device.resetGuard = scenario != NO_WAIT;
        device.resetWarned = scenario == KEYBOARD;
        irq_stops = 0;
        irq_ok = scenario != IRQ_FAILURE;
        stuck = scenario == MASTER_STUCK;
        timeout = scenario == HALT_TIMEOUT;
        if (scenario == LOST_OWNER)
        {
            legacy[0] = 0x01012201;
        }

        xhci_reset_quiesce(&ctrl);
        BOOL cleanup = scenario != NO_WAIT && scenario != HALT_TIMEOUT && scenario != LOST_OWNER;
        assert(irq_stops == (unsigned)cleanup);
        assert(writes == 1 + cleanup);
        assert(!!(command & PCI_COMMAND_MASTER) == (!cleanup || stuck));
        assert(resets == 1 + (scenario == NORMAL));
        assert(!!(claim->blocked) == (scenario == IRQ_FAILURE || stuck || scenario == LOST_OWNER));
        assert(claimed && !releases);

        /* End this simulated session without handing the claim to another task. */
        free(claim);
        device.claims = NULL;
        current = NULL;
        claimed = 0;
    }
    device.resetGuard = TRUE;
    device.resetWarned = FALSE;
}

int main(void)
{
    check_firmware_reset_failure();
    puts("PASS early reset timeout, readiness, firmware ownership and unexpected restart");
    check_reboot();
    puts("PASS cold reboot, keyboard warning, no-wait, IRQ, bus master, halt and ownership checks");
    check_register_bounds();
    check_memory_decode();
    puts("PASS memory decoding on fresh 32/64-bit claims, refusal, readback and release");
    check_operational_state();
    check_retained_mapping();
    puts("PASS 16 stopped-state changes without legacy support and changed BAR base/extent");
    check_transitions();
    puts("PASS 10 handoff faults at 10 transitions, retained claim and no-legacy controls");
    check_independent_claims();

    /* R230 legacy boot. The xHC is halted but PCI mastering is still on. */
    reset();
    command = 0x0146;
    bar.op.or_usbcmd = 0x0c;
    bar.op.or_usbsts = STS_HALT;
    check(0, 1, 1, 0);
    assert(command == 0x0142 && bar.op.or_usbcmd == 0x0c);
    assert(xhci_release_firmware_claims(&device) && releases == 1);

    reset();
    check(0, 1, 1, 0);
    assert(command == 0x103 && bar.op.or_usbcmd == 4);
    struct Node foreign;
    current = &foreign;
    assert(claim_board(&device, &board) == -EBUSY);
    assert(!xhci_release_firmware_claims(&device) && releases == 0);
    current = &device.claims->owner;
    fail_release = 1;
    assert(!xhci_release_firmware_claims(&device) && device.claims && !releases);
    fail_release = 0;
    assert(xhci_release_firmware_claims(&device) && releases == 1);
    check_stop(TRUE, FALSE);
    check_stop(FALSE, FALSE);
    check_stop(TRUE, TRUE);
    check_stop(FALSE, TRUE);

    reset();
    refuse = 1;
    check(-EBUSY, 0, 0, 0);
    reset();
    command &= (UWORD)~PCI_COMMAND_MEMORY;
    check(-EIO, 0, 0, 1);
    reset();
    handoff = -ETIMEDOUT;
    check(-ETIMEDOUT, 0, 0, 1);
    assert(bar.op.or_usbcmd & CMD_RUN);
    reset();
    timeout = 1;
    check(-ETIMEDOUT, 1, 0, 1);
    reset();
    stuck = 1;
    check(-EIO, 1, 1, 1);
    reset();
    bar.op.or_usbsts = STS_CNR;
    check(-EBUSY, 0, 0, 1);
    reset();
    bar.op.or_usbcmd = CMD_RESET_USB;
    check(-EBUSY, 0, 0, 1);
    reset();
    bar.op.or_usbsts = STS_HALT;
    check(-EIO, 1, 0, 1);

    for (unsigned offset = 0; offset < 256; ++offset) {
        if (offset != 32) {
            reset();
            bar.caps.cr_capbase = offset;
            check(-EINVAL, 0, 0, 1);
        }
    }
    reset();
    exec.pc = 0;
    check(0, 0, 0, 0);
    puts("PASS early ownership, halt, readback, failure cleanup and BAR bounds");
    return 0;
}
