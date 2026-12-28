/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef XHCI_PCI_CLAIM_H
#define XHCI_PCI_CLAIM_H

/* Only the PC cold-start build uses these records. The PCI owner must
 * outlive the startup task and any individual OpenDevice caller. Init
 * runs before publication. Later operations hold the device openLock. */
struct XHCIPciClaim
{
    struct Node owner;
    struct XHCIPciClaim *next;
    struct pci_dev *board;
    struct xhci_hccr *base;
    ULONG size;
    volatile u8 *legacy;
    BOOL enabled_memory;
    BOOL blocked;
};

static struct XHCIPciClaim **find_claim(struct XHCIDevice *device, struct pci_dev *board)
{
    struct XHCIPciClaim **link = &device->claims;
    while (*link && (*link)->board != board)
    {
        link = &(*link)->next;
    }
    return link;
}

static BOOL owns_board(struct Library *pcielibBase, struct XHCIPciClaim *claim)
{
    struct Node *owner = NULL;
    struct TagItem tags[] = {
        { PRM_BoardOwner, (ULONG)&owner },
        { TAG_DONE, 0 }
    };

    return GetBoardAttrsA(claim->board, tags) == 1 && owner == &claim->owner;
}

static s32 claim_board(struct XHCIDevice *device, struct pci_dev *board)
{
    struct ExecBase *SysBase = device->sysBase;
    struct Library *pcielibBase = device->pcieBase;
    struct XHCIPciClaim *claim = *find_claim(device, board);

    if (claim)
    {
        return !claim->blocked && owns_board(pcielibBase, claim) ? 0 : -EBUSY;
    }

    claim = AllocMem(sizeof(*claim), MEMF_PUBLIC | MEMF_CLEAR);
    if (!claim)
    {
        return -ENOMEM;
    }

    claim->owner.ln_Name = (char *)DEVICE_NAME;
    claim->board = board;
    if (!SetBoardAttrs(board, PRM_BoardOwner, (ULONG)&claim->owner, TAG_DONE))
    {
        FreeMem(claim, sizeof(*claim));
        return -EBUSY;
    }

    claim->next = device->claims;
    device->claims = claim;
    return 0;
}

/* Firmware can leave a mapped controller with decoding and mastering
 * both off. Only enable MMIO on a fresh claim, before the first read.
 * The PCI library owns the mapping, which can be above 4 GiB on the bus. */
static BOOL enable_claim_memory(struct Library *pcielibBase, struct XHCIPciClaim *claim, ULONG size)
{
    struct pci_dev *pd = claim->board;
    UWORD command = pci_read_config_word(PCI_COMMAND, pd);
    if (command == 0xffffU)
    {
        return FALSE;
    }

    if (command & PCI_COMMAND_MEMORY)
    {
        return TRUE;
    }

    if ((command & PCI_COMMAND_MASTER) || claim->base || claim->enabled_memory ||
        !owns_board(pcielibBase, claim))
    {
        return FALSE;
    }

    ULONG bar = pci_read_config_long(PCI_BASE_ADDRESS_0, pd);
    ULONG type = bar & 7U;
    if ((type != 0 && type != 4) || (bar & 15U) != (pd->base_size[0] & 15U) ||
        (size & (size - 1)) || ((bar & ~15UL) & (size - 1)))
    {
        return FALSE;
    }

    ULONG high = type == 4 ? pci_read_config_long(PCI_BASE_ADDRESS_0 + 4, pd) : 0;
    ULONG identity = ((ULONG)pd->device << 16) | pd->vendor;
    if (high == 0xffffffffUL || (!high && !(bar & ~15UL)) ||
        pci_read_config_long(PCI_VENDOR_ID, pd) != identity ||
        pci_read_config_word(PCI_COMMAND, pd) != command)
    {
        return FALSE;
    }

    UWORD enabled = command | PCI_COMMAND_MEMORY;
    claim->enabled_memory = TRUE;
    pci_write_config_word(PCI_COMMAND, enabled, pd);
    UWORD observed = pci_read_config_word(PCI_COMMAND, pd);
    if (observed != enabled)
    {
        claim->blocked = observed != command;
        claim->enabled_memory = claim->blocked;
        return FALSE;
    }

    if (pci_read_config_long(PCI_VENDOR_ID, pd) != identity ||
        pci_read_config_long(PCI_BASE_ADDRESS_0, pd) != bar ||
        (type == 4 && pci_read_config_long(PCI_BASE_ADDRESS_0 + 4, pd) != high) ||
        pci_read_config_word(PCI_COMMAND, pd) != enabled)
    {
        claim->blocked = TRUE;
        return FALSE;
    }
    return TRUE;
}

/* Before requesting ownership, check the register sets advertised by this
 * controller against the mapping from pcie.library. xHCI 1.2 sections
 * 5.3, 5.4.8, 5.5 and 5.6. Only read the capability header here. */
static BOOL claim_registers_fit(struct xhci_hccr *caps, u32 offset, u32 size)
{
    u32 params = mmio_read32(&caps->cr_hcsparams1);
    u32 slots = HCS_MAX_SLOTS(params);
    u32 ports = HCS_MAX_PORTS(params);
    u32 intrs = HCS_MAX_INTRS(params);

    if (!slots || !ports || !intrs || intrs > 1024)
    {
        return FALSE;
    }

    /* CAPLENGTH is one byte and MaxPorts is eight bits. */
    u32 port_end = offset + 0x400U + 16U * ports;
    if (port_end > size)
    {
        return FALSE;
    }

    u32 runtime = mmio_read32(&caps->cr_rtsoff) & RTSOFF_MASK;
    u32 doorbells = mmio_read32(&caps->cr_dboff) & DBOFF_MASK;

    /* Include the runtime header and the command doorbell. The offsets
     * can use all 32 bits, so check by subtraction before adding. */
    u32 runtime_size = 32U * (1U + intrs);
    u32 doorbell_size = 4U * (1U + slots);

    if (runtime < port_end || runtime > size || runtime_size > size - runtime ||
        doorbells < port_end || doorbells > size || doorbell_size > size - doorbells)
    {
        return FALSE;
    }

    return runtime + runtime_size <= doorbells || doorbells + doorbell_size <= runtime;
}

static BOOL release_claim(struct XHCIDevice *device, struct XHCIPciClaim **link)
{
    struct ExecBase *SysBase = device->sysBase;
    struct Library *pcielibBase = device->pcieBase;
    struct XHCIPciClaim *claim = *link;

    if (!claim || claim->blocked || !owns_board(pcielibBase, claim))
    {
        return FALSE;
    }

    if (claim->enabled_memory)
    {
        UWORD command = pci_read_config_word(PCI_COMMAND, claim->board);
        if (command & PCI_COMMAND_MASTER)
        {
            return FALSE;
        }

        if (command & PCI_COMMAND_MEMORY)
        {
            UWORD disabled = (UWORD)(command & ~PCI_COMMAND_MEMORY);
            pci_write_config_word(PCI_COMMAND, disabled, claim->board);
            if (pci_read_config_word(PCI_COMMAND, claim->board) != disabled)
            {
                return FALSE;
            }
        }
        claim->enabled_memory = FALSE;
    }

    if (!SetBoardAttrs(claim->board, PRM_BoardOwner, 0UL, TAG_DONE))
    {
        return FALSE;
    }

    *link = claim->next;
    FreeMem(claim, sizeof(*claim));
    return TRUE;
}
#endif
