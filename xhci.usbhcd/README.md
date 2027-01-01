# xhci.usbhcd

Native PowerPC host controller driver for AmigaOS 4 Classic. It registers
unit 0 with `usbresource.library` and uses the OS4 USB stack for hubs,
storage, keyboards and mice. The 68k driver for AmigaOS 3 lives in
[`xhci.device`](../xhci.device/).

## Requirements

- Native `pcie.library` V2 with board ownership and DMA support.
- OS4 `usbresource.library`, `usbsys.device` and the appropriate USB classes.
- An xHCI controller already halted by firmware or the previous OS.

Include `xhci.usbhcd` in the OS4 boot layout alongside the USB stack. Keep
the previous module and a working alternative boot entry when testing from USB.
The 68k driver must release the controller before the PowerPC handoff.

## Build

In `amigadev/crosstools:ppc-amigaos`, set `PCIE_INCLUDE_DIR` to the PPC
SDK directory containing `interfaces/pcie.h` and the PCI headers.

```sh
cmake -S . -B build/os4 \
    -DCMAKE_TOOLCHAIN_FILE=/opt/ppc-amigaos/lib/ppc-amigaos.cmake \
    -DPPC_CRT=custom -DPCIE_INCLUDE_DIR="$PCIE_INCLUDE_DIR"
cmake --build build/os4
cmake --install build/os4 --prefix "$PWD/install"
```

The boot module is `install/Kickstart/xhci.usbhcd`. Run `sh tests/run.sh`
with a host C17 compiler for the driver tests.

## Scope

The driver uses the first controller's USB 2 port group. It supports
control, bulk IN and OUT, and interrupt IN transfers. It polls the event
ring. SuperSpeed ports, isochronous transfers and interrupt OUT are
not supported.

On an HP EliteBook 840 G5, OS4 booted from USB storage to Workbench.
After reconnecting Intel AMT, its USB mouse opened and closed the Workbench
menu. Its keyboard opened Execute with Right Windows + E and dismissed it
with Escape. The built-in keyboard and pointing stick use `PS2Input`.
The touchpad uses `HIDI2CInput`.

In QEMU, Workbench accepted keyboard and mouse input after reconnecting
both a mouse and its entire full-speed hub. The USB boot disk was on
another port. Reconnecting the hub can take minutes on a busy OS4 desktop.
In a traced QEMU run, OS4 opened the hub's control endpoint in 3 ms,
then took 167 seconds to send the first descriptor request to the driver.
The 65 control requests for the hub, keyboard and mouse spent a combined
0.52 seconds in the driver. Both devices worked after reconnecting.
Disabling USB attachment notifications did not prevent long delays in a
separate run. High-speed hubs still need a physical test.

An OS4 Intuition test received all 44 key and button events in order across
a full hub disconnect and reconnect. Two instrumented QEMU runs produced
identical input logs. The table measures the wait from opening the mouse
control endpoint until the first descriptor request reached the driver,
then the time the driver took to reply.

| Mouse connection | Wait before BeginIO | BeginIO to reply |
|---|---:|---:|
| Initial connection before Workbench | 0.197 s | 1.91 ms |
| Reconnect after Workbench started | 177.501 s | 3.49 ms |
| Reconnect after Workbench disk activity settled | 16.590 s | 4.27 ms |
| Reconnect in a separate run without LoadWB | 11.337 s | 3.72 ms |

These are individual measurements. The long delay occurred before the
driver received the request. Its cause is still open.

In the third run we waited for a 30-second interval with at most two disk
reads. All 44 events arrived in order within each device. After reconnect,
both mouse button transitions arrived before the keyboard released Shift.
The next keyboard read started 1.128 seconds after the previous completion.

In a repeat with the event log in RAM, all 44 events arrived in the
expected order. The longest keyboard gap after reconnect was 696 ms.
The driver replied in 3.35 ms. The queue then stayed empty for 692 ms
until OS4 submitted another read. The driver started it in 0.51 ms.

Another run reproduced the ordering issue after reconnect. The mouse
press reached Intuition before the F and Shift releases. All three
keyboard reads had completed. During the 957 ms wait for a new request,
the submitting task (`USB stack`) was in `TS_WAIT` in all 42 samples.
The transfer tests cover draining and restarting a queue of three
keyboard reads.

With the same driver and test program and only `LoadWB` skipped, all 44
events arrived in order. Neither queue ran dry after reconnect. In a
further trace with Workbench, the driver reached the Shift release reply
251 ms before the left click reply. Intuition still delivered the click
first with Shift held. The keyboard queue ran dry only after the click.
The cause of this mixed keyboard and mouse ordering remains open.

When the boot keyboard hands its endpoint to the HID driver, the driver
returns cancelled reads in submission order. A late completion can still
retire the private DMA transfer without touching the returned buffers.
Disconnect tests also cover a failed Disable Slot command and a reply
for the wrong slot. The driver retains private DMA buffers until the
controller confirms the slot is disabled.

The PowerPC driver is licensed under [MPL 2.0](LICENSE).
The slot and endpoint contexts follow sections 4.5.2 and 6.2.3 of the
[Intel xHCI specification](https://cdrdv2-public.intel.com/625472/625472_xHCI_Rev1_2b.pdf).
