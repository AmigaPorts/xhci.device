#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Test the early PC controller stop with a deterministic PCI/MMIO fixture."""
from pathlib import Path
import re
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
src = root / "xhci.device/src"


def function(path, signature):
    # Compile the actual functions without pulling in the Exec device vectors.
    source = (src / path).read_text()
    pattern = r"^" + re.escape(signature) + r"\([^;{}]*\)\s*\{"
    match, = re.finditer(pattern, source, re.MULTILINE)
    start = match.start()
    return source[start:source.index("\n}", start) + 2] + "\n"


with tempfile.TemporaryDirectory(prefix="xhci-early-") as directory:
    work = Path(directory)
    with (work / "driver.inc").open("w") as out:
        handoff = (src / "xhci/xhci-handoff.c").read_text()
        out.write(handoff[handoff.index("#define XHCI_LEGACY_SUPPORT"):handoff.index("s32 xhci_acquire_handoff")])
        for name in ("static s32 handshake", "static s32 xhci_halt", "static s32 xhci_check_stopped",
                     "static inline s32 xhci_reset_halted",
                     "static s32 xhci_check_controller", "static s32 xhci_enable_master",
                     "static s32 xhci_reset", "static s32 xhci_start",
                     "static BOOL xhci_disable_master", "s32 xhci_stop_firmware", "static BOOL xhci_finish_stop",
                     "void xhci_reset_quiesce"):
            out.write(function("xhci/xhci.c", name))
        for name in ("BOOL xhci_release_firmware_claims", "static s32 pcie_xhci_init",
                     "static s32 prepare_firmware_controller",
                     "s32 xhci_prepare_firmware_controllers"):
            out.write(function("unit.c", name))

    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-g",
                    "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-no-pie",
                    "-DXHCI_PC_EARLY_HANDOFF", "-I", work, "-I", src, root / "tests/early_handoff.c",
                    "-o", work / "test"], check=True)
    subprocess.run([work / "test"], check=True)
