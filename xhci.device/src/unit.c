// SPDX-License-Identifier: GPL-2.0-only
#ifdef __INTELLISENSE__
#include <clib/exec_protos.h>
#include <clib/bcmpcie_protos.h>
#else
#define __NOLIBBASE__
#define EXEC_BASE_NAME SysBase /* a local in every function, from its context's sysBase */
#include <proto/exec.h>
#define BCMPCIE_BASE_NAME pcielibBase
#include <proto/bcmpcie.h>
#endif

#include <exec/execbase.h>
#include <exec/types.h>
#include <errors.h>
#include <iomem.h>
#include <strutil.h>
#include <timing.h>
#include <types.h>

#include <debug.h>
#include <device.h>
#include <minlist.h>

#define __NOLIBBASE__
#include <devtree.h>

#include <libraries/pci_constants.h>
#include <libraries/openpci.h>
#include <libraries/pcitags.h>
#include <utility/tagitem.h>
#include <xhci/xhci.h>
#include <xhci/xhci-handoff.h>
#include <xhci/xhci-direct.h>
#include <config.h>
#ifdef XHCI_PC_EARLY_HANDOFF
#include "pci_claim.h"

BOOL xhci_release_firmware_claims(struct XHCIDevice *device)
{
    struct XHCIPciClaim **link = &device->claims;

    while (*link)
    {
        if (!release_claim(device, link))
        {
            link = &(*link)->next;
        }
    }
    return device->claims == NULL;
}
#endif

static s32 unit_init_onboard_xhci(struct XHCIUnit *unit,
								  struct xhci_hccr **hccr,
								  struct xhci_hcor **hcor)
{
	struct ExecBase *SysBase = unit->sysBase;
	APTR DeviceTreeBase = OpenResource((CONST_STRPTR) "devicetree.resource");
	if (DeviceTreeBase == NULL)
	{
		Kprintf("[bcm-xhci] %s: Failed to open devicetree.resource\n", __func__);
		return -1;
	}

	APTR key = DT_OpenSymbol(DeviceTreeBase, (CONST_STRPTR) "xhci"); /* /scb/xhci@7e9c0000; no alias names it */
	if (key == NULL)
	{
		Kprintf("[bcm-xhci] %s: no node labelled xhci\n", __func__);
		return -1;
	}

	CONST_STRPTR status = DT_GetPropValue(DT_FindProperty(key, (CONST_STRPTR) "status"));
	if (status != NULL && _Stricmp(status, (CONST_STRPTR) "disabled") == 0)
	{
		Kprintf("[bcm-xhci] %s: Node %s is disabled\n", __func__, DT_GetKeyName(key));
		DT_CloseKey(key);
		return -1;
	}

	/* another driver for this controller (xhci-legacy.device, or this one
	 * loaded twice) may run it: claimed by the node's name */
	if (!hw_claim_take(SysBase, &unit->onboard_claim, DT_GetKeyName(key)))
	{
		Kprintf("[bcm-xhci] %s: %s is in use by another driver\n", __func__, DT_GetKeyName(key));
		DT_CloseKey(key);
		return -1;
	}

#ifdef DEBUG
	CONST_STRPTR compatible = DT_GetPropValue(DT_FindProperty(key, (CONST_STRPTR) "compatible"));
#endif

	APTR base = DT_GetBaseAddressVirtual(DeviceTreeBase, key, 0);
	if (base == NULL)
	{
		Kprintf("[bcm-xhci] %s: Failed to get base address\n", __func__);
		DT_CloseKey(key);
		return -1;
	}

	Kprintf("[bcm-xhci] %s: compatible: %s\n", __func__, compatible);

	s32 irq = DT_GetInterrupt(DeviceTreeBase, key, 0);
	if (irq < 0)
	{
		Kprintf("[bcm-xhci] %s: Failed to get interrupt number\n", __func__);
		DT_CloseKey(key);
		return -1;
	}
	unit->irq_line = (u32)irq;
	Kprintf("[bcm-xhci] %s: IRQ = %lu\n", __func__, (ULONG)unit->irq_line);

	// We're done with the device tree
	DT_CloseKey(key);

	*hccr = (struct xhci_hccr *)base;
	Kprintf("[bcm-xhci] %s: init mapped hccr %lx\n", __func__, *hccr);

	*hcor = (struct xhci_hcor *)((uintptr_t)*hccr + HC_LENGTH(mmio_read32(&(*hccr)->cr_capbase)));
	Kprintf("[bcm-xhci] %s: init hccr %lx and hcor %lx hc_length %lu\n",
			__func__, *hccr, *hcor, (ULONG)HC_LENGTH(mmio_read32(&(*hccr)->cr_capbase)));

	return 0;
}

static BOOL pcie_xhci_is_supported(struct Library *pcielibBase, struct pci_dev *pd)
{
#ifndef DEBUG
	(void)pcielibBase; /* only used by the debug PCI-config reads below */
#endif
	Kprintf("[xhci] %s: Device Info:\n", __func__);
	Kprintf("[xhci] %s:   Vendor:Device = 0x%04lx:%04lx\n", __func__,
			(ULONG)pd->vendor, (ULONG)pd->device);

	/* Check if device is responding */
	if (pd->vendor == 0xFFFFU && pd->device == 0xFFFFU)
	{
		Kprintf("[xhci] %s: Device not responding to config space reads!\n", __func__);
		return FALSE;
	}

#ifdef DEBUG
	UBYTE revision = pci_read_config_byte(PCI_REVISION_ID, pd);
	UBYTE prog_if = pci_read_config_byte(PCI_CLASS_PROG, pd);
	UBYTE subclass = pci_read_config_byte((UBYTE)PCI_CLASS_DEVICE, pd);
	UBYTE baseclass = pci_read_config_byte((UBYTE)(PCI_CLASS_DEVICE + 1), pd);
	ULONG mcu_firmware = pci_read_config_long((UBYTE)0x50, pd);

	Kprintf("[xhci] %s:   Class = %02lx:%02lx:%02lx (revision %02lx)\n",
			__func__, (ULONG)baseclass, (ULONG)subclass, (ULONG)prog_if, (ULONG)revision);
	Kprintf("[xhci] %s:   MCU Firmware Version: 0x%08lx\n", __func__, mcu_firmware);
#endif

	return TRUE;
}

#define PCI_VENDOR_ID_VIA 0x1106
#define PCI_DEVICE_ID_VIA_VL805 0x3483

/* Derive controller quirks from the PCI identity (mirrors the VL805 entries in
 * Linux xhci_pci_quirks).  pci_dev == NULL is the onboard BCM2711 controller:
 * Linux applies only system-PM quirks there, but its USB2 port goes deaf to
 * attach and detach once software disables it (measured on a CM4), so port
 * disables are ignored. */
static void xhci_detect_quirks(struct Library *pcielibBase, struct xhci_ctrl *ctrl, struct pci_dev *pd)
{
	if (!pd)
	{
		ctrl->quirks |= XHCI_QUIRK_BROKEN_PORT_PED;
		Kprintf("[xhci] %s: onboard controller quirks enabled (0x%lx)\n", __func__, (ULONG)ctrl->quirks);
		return;
	}

	if (pd->vendor == PCI_VENDOR_ID_VIA && pd->device == PCI_DEVICE_ID_VIA_VL805)
	{
		ctrl->quirks |= XHCI_QUIRK_TRB_OVERFETCH | XHCI_QUIRK_SS_BULK_OUT;
		ctrl->vl805_fw_version = pci_read_config_long((UBYTE)0x50, pd);
		Kprintf("[xhci] %s: VL805 quirks enabled (0x%lx), fw 0x%08lx\n",
				__func__, (ULONG)ctrl->quirks, (ULONG)ctrl->vl805_fw_version);
	}
}

/*
 * Map BAR, obtain firmware ownership and get register pointers
 */
static s32 pcie_xhci_init(struct XHCIDevice *device, struct pci_dev *pd,
						  struct xhci_hccr **hccr, struct xhci_hcor **hcor)
{
    struct Library *pcielibBase = device->pcieBase;

	*hccr = (struct xhci_hccr *)pd->base_address[0];
	if (!*hccr)
	{
		Kprintf("[xhci] %s: BAR0 not mapped\n", __func__);
		return -EIO;
	}
	/* PC BIOS may still service this controller in SMM. Obtain ownership
	 * before bus mastering, reset, DMA setup or controller start. */
	ULONG size = 0;
	struct TagItem tags[] = {
		{ PRM_MemorySize0, (ULONG)&size },
		{ TAG_DONE, 0 }
	};
	/* base_size[] stores the raw BAR mask in the public ABI. Ask the
	 * library for its decoded extent instead of treating that mask as bytes. */
	if (GetBoardAttrsA(pd, tags) != 1)
		return -EINVAL;

#ifdef XHCI_PC_EARLY_HANDOFF
    if (size < 40 || size - 1 > (uintptr_t)-1 - (uintptr_t)*hccr)
    {
        return -EINVAL;
    }

    struct XHCIPciClaim *claim = *find_claim(device, pd);
    if (!claim || claim->blocked ||
        (claim->base && (claim->base != *hccr || claim->size != size)) ||
        !enable_claim_memory(pcielibBase, claim, size))
    {
        return -EIO;
    }

    u32 offset = HC_LENGTH(mmio_read32(&(*hccr)->cr_capbase));
    if (offset < 32 || (offset & 3U) || !claim_registers_fit(*hccr, offset, size))
    {
        return -EINVAL;
    }

    s32 result;
    if (claim->base)
    {
        result = xhci_check_handoff(claim->legacy);
    }
    else
    {
        result = xhci_acquire_handoff((volatile u8 *)*hccr, size, &claim->legacy);
        if (!result)
        {
            claim->base = *hccr;
            claim->size = size;
        }
    }
#else
    s32 result = xhci_bios_handoff((volatile u8 *)*hccr, size);
#endif
	if (result)
	{
		Kprintf("[xhci] %s: firmware handoff failed: %ld\n", __func__, result);
		return result;
	}
	Kprintf("[xhci] %s: firmware handoff complete\n", __func__);
	KprintfT("[xhci] %s: init mapped hccr %lx\n", __func__, *hccr);

#ifdef XHCI_PC_EARLY_HANDOFF
    *hcor = (struct xhci_hcor *)((uintptr_t)*hccr + offset);
#else
	*hcor = (struct xhci_hcor *)((uintptr_t)*hccr +
								 HC_LENGTH(mmio_read32(&(*hccr)->cr_capbase)));
#endif

	KprintfT("[xhci] %s: init hccr %lx and hcor %lx hc_length %lu\n",
			__func__, *hccr, *hcor, (ULONG)HC_LENGTH(mmio_read32(&(*hccr)->cr_capbase)));

	return 0;
}

static s32 unit_init_pcie_xhci(LONG unitNumber, struct pci_dev **ret_pci_dev,
							   struct xhci_hccr **ret_hccr,
							   struct xhci_hcor **ret_hcor,
							   struct XHCIDevice *device)
{
#ifndef XHCI_PC_EARLY_HANDOFF
	struct ExecBase *SysBase = device->sysBase;
#endif
	/* Lazily open the PCI library on first PCIe unit access */
	if (xhci_open_pcie_library(device) != 0)
	{
		Kprintf("[xhci] %s: No PCI library available for unit %ld\n", __func__, unitNumber);
		return UHIOERR_BADPARAMS;
	}

	struct Library *pcielibBase = device->pcieBase;

	/* Find the (unitNumber)th PCIe xHCI controller (unit 0 is always onboard;
	 * pcie.library handles bus init + VL805 firmware reload on first open). */
	struct pci_dev *pd = NULL;
	for (LONG i = 0; i < unitNumber; i++)
	{
		pd = pci_find_class(0x0C0330, pd);
		if (!pd)
			break;
	}
	if (!pd)
	{
		Kprintf("[xhci] %s: Failed to find XHCI PCI device (unit %ld)\n", __func__, unitNumber);
		return UHIOERR_BADPARAMS;
	}

	if (!pcie_xhci_is_supported(pcielibBase, pd))
	{
		Kprintf("[xhci] %s: Unsupported XHCI controller\n", __func__);
		return UHIOERR_BADPARAMS;
	}

#ifdef XHCI_PC_EARLY_HANDOFF
    s32 claimed = claim_board(device, pd);
    if (claimed)
    {
        return claimed;
    }
#else
	if (!SetBoardAttrs(pd, PRM_BoardOwner, (ULONG)FindTask(NULL), TAG_DONE))
	{
		Kprintf("[xhci] %s: PCI device already owned by another task\n", __func__);
		return UHIOERR_BADPARAMS;
	}
#endif

	s32 result = pcie_xhci_init(device, pd, ret_hccr, ret_hcor);
	if (result != 0)
	{
		Kprintf("[xhci] %s: Failed to initialize XHCI PCI device: %ld\n", __func__, result);
#ifdef XHCI_PC_EARLY_HANDOFF
        release_claim(device, find_claim(device, pd));
#else
		SetBoardAttrs(pd, PRM_BoardOwner, 0UL, TAG_DONE);
#endif
		return result;
	}

	*ret_pci_dev = pd;
	return 0;
}

static BOOL tree_matches(APTR DeviceTreeBase, CONST_STRPTR path, const char *name, ULONG size)
{
    APTR key = DT_OpenKey(path);
    if (!key)
    {
        return FALSE;
    }

    APTR prop = DT_FindProperty(key, (CONST_STRPTR) "compatible");
    const UBYTE *value = prop ? DT_GetPropValue(prop) : NULL;
    ULONG left = value ? DT_GetPropLen(prop) : 0;
    BOOL found = FALSE;

    while (left >= size)
    {
        if (!memcmp(value, name, size))
        {
            found = TRUE;
            break;
        }

        while (left)
        {
            --left;
            if (!*value++)
            {
                break;
            }
        }
    }

    DT_CloseKey(key);
    return found;
}

/* A bootloader-supplied tree can override the default root compatible. */
static BOOL is_pc_host(struct ExecBase *SysBase)
{
    APTR DeviceTreeBase = OpenResource((CONST_STRPTR) "devicetree.resource");
    static const char pc[] = "emu68,pc";
    static const char acpi[] = "emu68,acpi-namespace";

    return DeviceTreeBase &&
           (tree_matches(DeviceTreeBase, (CONST_STRPTR) "/", pc, sizeof(pc)) ||
            tree_matches(DeviceTreeBase, (CONST_STRPTR) "/acpi", acpi, sizeof(acpi)));
}

#ifdef XHCI_PC_EARLY_HANDOFF
static s32 prepare_firmware_controller(struct XHCIDevice *device, struct pci_dev *pd)
{
    struct Library *pcielibBase = device->pcieBase;
    struct xhci_hccr *hccr;
    struct xhci_hcor *hcor;

    s32 result = pcie_xhci_init(device, pd, &hccr, &hcor);
    if (result)
    {
        return result;
    }

    struct XHCIPciClaim *claim = *find_claim(device, pd);
    return xhci_stop_firmware(hcor, claim->legacy, pcielibBase, pd, &claim->blocked);
}

s32 xhci_prepare_firmware_controllers(struct XHCIDevice *device)
{
    struct ExecBase *SysBase = device->sysBase;
    if (!is_pc_host(SysBase) || xhci_open_pcie_library(device))
    {
        return 0;
    }

    struct Library *pcielibBase = device->pcieBase;
    struct pci_dev *pd = NULL;
    s32 result = 0;

    while ((pd = pci_find_class(0x0c0330, pd)))
    {
        if (!pcie_xhci_is_supported(pcielibBase, pd))
        {
            result = -EBUSY;
            break;
        }

        result = claim_board(device, pd);
        if (!result)
        {
            result = prepare_firmware_controller(device, pd);
        }
        if (result)
        {
            break;
        }
    }

    if (result && !xhci_release_firmware_claims(device))
    {
        return -EIO;
    }
    return result;
}
#endif

static s32 unit_attach_xhci(struct XHCIUnit *unit, struct pci_dev *pci_dev,
							struct xhci_hccr *hccr, struct xhci_hcor *hcor)
{
	struct ExecBase *SysBase = unit->sysBase;
	struct xhci_ctrl *xhci_ctrl = AllocMem(sizeof(struct xhci_ctrl), MEMF_CLEAR | MEMF_PUBLIC);
	if (!xhci_ctrl)
	{
		Kprintf("[xhci] %s: Failed to allocate memory for xhci_ctrl\n", __func__);
		return UHIOERR_OUTOFMEMORY;
	}

	xhci_ctrl->sysBase = unit->sysBase;
	xhci_ctrl->utilityBase = unit->device->utilityBase;
	xhci_ctrl->pci_dev = pci_dev;
    if (pci_dev && is_pc_host(SysBase))
    {
        xhci_ctrl->dma_pcie = unit->device->pcieBase;
#ifdef XHCI_PC_EARLY_HANDOFF
        struct XHCIPciClaim *claim = *find_claim(unit->device, pci_dev);
        if (!claim || claim->blocked || !owns_board(xhci_ctrl->dma_pcie, claim))
        {
            FreeMem(xhci_ctrl, sizeof(*xhci_ctrl));
            return -EBUSY;
        }
        xhci_ctrl->reset_unit = unit;
        xhci_ctrl->claim_blocked = &claim->blocked;
        xhci_ctrl->legacy = claim->legacy;
#endif
    }
    else if (pci_dev)
    {
        struct Library *pcielibBase = unit->device->pcieBase;
        pci_set_master(pci_dev);
    }

	xhci_detect_quirks(unit->device->pcieBase, xhci_ctrl, pci_dev);

	s32 result = xhci_register(xhci_ctrl, hccr, hcor);
	if (result)
	{
		Kprintf("[xhci] %s: xhci_register failed: %ld\n", __func__, result);
		goto err_free_ctrl;
	}

	unit->xhci_ctrl = xhci_ctrl;

	result = UnitTaskStart(unit);
	if (result != UHIOERR_NO_ERROR)
	{
		Kprintf("[xhci] %s: Failed to start unit task: %ld\n", __func__, result);
		goto err_deregister;
	}

	result = xhci_int_enable(unit);
	if (result < 0)
	{
		Kprintf("[xhci] %s: Failed to enable interrupts (%ld)\n", __func__, (LONG)result);
		goto err_shutdown_irq;
	}

	return UHIOERR_NO_ERROR;

err_shutdown_irq:
#ifdef XHCI_PC_EARLY_HANDOFF
    UnitTaskStop(unit);
#endif
	xhci_int_shutdown(unit);
err_deregister:
	xhci_deregister(xhci_ctrl);
	unit->xhci_ctrl = NULL;
err_free_ctrl:
	FreeMem(xhci_ctrl, sizeof(*xhci_ctrl));
	return result;
}

/**
 * unit_release_controller() - Let other drivers have the unit's controller.
 * @unit:    the unit
 * @pci_dev: its PCI board, NULL for the onboard controller or before the
 *           board was claimed
 *
 * The controller must be stopped: another driver may start it at once.
 */
static void unit_release_controller(struct XHCIUnit *unit, struct pci_dev *pci_dev)
{
	struct ExecBase *SysBase = unit->sysBase;
	struct Library *pcielibBase = unit->device->pcieBase;
	if (pcielibBase && pci_dev)
#ifdef XHCI_PC_EARLY_HANDOFF
    {
        release_claim(unit->device, find_claim(unit->device, pci_dev));
    }
#else
		SetBoardAttrs(pci_dev, PRM_BoardOwner, 0UL, TAG_DONE);
#endif
	hw_claim_release(SysBase, &unit->onboard_claim);
}

s32 UnitOpen(struct XHCIUnit *unit, LONG unitNumber)
{
	struct ExecBase *SysBase = unit->sysBase;
	/* openLib enforces exclusive access; a unit arrives here only unopened. */
	KprintfT("[xhci] %s: Opening unit %ld\n", __func__, unitNumber);
	unit->unit.unit_OpenCnt = 1;
	unit->unitNumber = unitNumber;

	unit->memoryPool = CreatePool(MEMF_FAST | MEMF_PUBLIC, 16384, 8192);
	if (unit->memoryPool == NULL)
	{
		Kprintf("[xhci] %s: Failed to create memory pool\n", __func__);
		return UHIOERR_OUTOFMEMORY;
	}

	struct xhci_hccr *hccr;
	struct xhci_hcor *hcor;
	struct pci_dev *pci_dev = NULL;
	s32 result = (unitNumber == 0)
		? unit_init_onboard_xhci(unit, &hccr, &hcor)
		: unit_init_pcie_xhci(unitNumber, &pci_dev, &hccr, &hcor, unit->device);
	if (result != UHIOERR_NO_ERROR)
		goto err_release;

	result = unit_attach_xhci(unit, pci_dev, hccr, hcor);
	if (result != UHIOERR_NO_ERROR)
		goto err_release;

	return UHIOERR_NO_ERROR;

err_release:
	unit_release_controller(unit, pci_dev);
	DeletePool(unit->memoryPool);
	unit->memoryPool = NULL;
	return result;
}

s32 UnitClose(struct XHCIUnit *unit)
{
	struct ExecBase *SysBase = unit->sysBase;
	Kprintf("[xhci] %s: Closing unit %ld\n", __func__, unit->unitNumber);

	unit->unit.unit_OpenCnt--;
	if (unit->unit.unit_OpenCnt == 0)
	{
		Kprintf("[xhci] %s: Last opener closed, cleaning up unit\n", __func__);
		/* Taken now: xhci_deregister() clears the controller, pci_dev with it,
		 * and the board would stay owned, refusing the next open. */
		struct pci_dev *pci_dev = unit->xhci_ctrl->pci_dev;
		UnitTaskStop(unit);
		xhci_direct_detach(unit); /* no direct call may land in a dying controller */
		xhci_int_shutdown(unit);
		xhci_deregister(unit->xhci_ctrl);
		unit_release_controller(unit, pci_dev);
		FreeMem(unit->xhci_ctrl, sizeof(*unit->xhci_ctrl));
		DeletePool(unit->memoryPool);
		unit->memoryPool = NULL;
	}

	return unit->unit.unit_OpenCnt;
}
