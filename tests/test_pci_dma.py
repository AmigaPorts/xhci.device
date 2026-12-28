#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Exercise the real span code with a PCI bus address distinct from its CPU pointer."""
from pathlib import Path
import subprocess
import tempfile


root = Path(__file__).resolve().parents[1]
driver = root / "xhci.device"

with tempfile.TemporaryDirectory(prefix="xhci-dma-") as directory:
    work = Path(directory)
    for header in ("config.h", "debug.h", "memory.h", "proto/bcmpcie.h", "bits.h",
                   "exec/types.h", "types.h", "xhci/xhci.h", "xhci/xhci-xfer.h"):
        path = work / header
        path.parent.mkdir(parents=True, exist_ok=True)
        path.touch()

    subprocess.run([
        "cc", "-std=gnu11", "-Wall", "-Wextra", "-Werror", "-g",
        "-fsanitize=address,undefined", "-fno-sanitize-recover=all", "-no-pie",
        "-I", work, "-I", driver / "include", "-I", driver / "src/xhci",
        root / "tests/pci_dma.c", "-o", work / "test",
    ], check=True)
    subprocess.run([work / "test"], check=True)
