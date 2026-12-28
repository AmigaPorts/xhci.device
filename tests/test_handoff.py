#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Compile the real handoff implementation against deterministic MMIO/clock fixtures."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory(prefix="xhci-handoff-") as directory:
    work = Path(directory)
    (work / "types.h").write_text("#include <stdint.h>\ntypedef uint8_t u8; typedef uint32_t u32; typedef int32_t s32;\n")
    (work / "errors.h").write_text("#define EINVAL 1\n#define ENODEV 4\n#define ETIMEDOUT 3\n#define EIO 5\n")
    (work / "iomem.h").write_text('''#include <types.h>
u32 mmio_read32(const volatile void *p);
u8 mmio_read8(const volatile void *p);
void mmio_write32(u32 v, volatile void *p);
void mmio_write8(u8 v, volatile void *p);
''')
    (work / "timing.h").write_text('''#include <types.h>
u32 get_time(void);
static inline int time_deadline_passed(u32 now, u32 deadline) { return (s32)(deadline - now) < 0; }
''')
    (work / "test.c").write_text(r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <xhci/xhci-handoff.h>
#include <errors.h>
static u8 memory[65536];
static unsigned legacy, mapped;
static u32 now, last_control;
static unsigned writes, polls, release_after, readbacks;
static u32 stuck, status;
static int reclaim, lost, missing;
static int requested, gone;
static void put(unsigned off, u32 v) {
    for (unsigned i = 0; i < 4; ++i) memory[off + i] = (u8)(v >> (8 * i));
}
static unsigned offset(const volatile void *p, unsigned size) {
    uintptr_t off = (uintptr_t)p - (uintptr_t)memory;
    assert(size <= mapped && off <= mapped - size);
    return (unsigned)off;
}
u32 mmio_read32(const volatile void *p) {
    unsigned off = offset(p, 4);
    if (off == legacy && requested && writes == 1) {
        if (gone) return UINT32_MAX;
        if (++polls >= release_after) memory[legacy + 2] &= (u8)~1U;
    }
    if (writes == 2 && off == legacy + 4) {
        ++readbacks;
    }
    if (writes == 2 && missing == (int)off) {
        return UINT32_MAX;
    }
    u32 v = 0;
    for (unsigned i = 0; i < 4; ++i) v |= (u32)memory[off + i] << (8 * i);
    return v;
}
u8 mmio_read8(const volatile void *p) { return memory[offset(p, 1)]; }
void mmio_write8(u8 v, volatile void *p) {
    unsigned off = offset(p, 1);
    assert(off == legacy + 3 && (v & 1));
    assert((v & 254) == (memory[off] & 254));
    memory[off] = v; requested = 1; ++writes;
}
void mmio_write32(u32 v, volatile void *p) {
    assert(offset(p, 4) == legacy + 4);
    assert(!(memory[legacy + 2] & 1) && (memory[legacy + 3] & 1));
    last_control = v;
    ++writes;
    /* Retain reserved bits and model new status arriving during handoff. */
    put(legacy + 4, (v & 0x1feeU) | stuck | status);
    if (reclaim) {
        memory[legacy + 2] |= 1U;
    }
    if (lost) {
        memory[legacy + 3] &= (u8)~1U;
    }
}
u32 get_time(void) { now += 100000; return now; }
static void reset(void) {
    memset(memory, 0, sizeof(memory));
    now = writes = polls = requested = gone = last_control = 0;
    readbacks = stuck = status = 0;
    reclaim = lost = missing = 0;
    release_after = 3;
    legacy = 64;
    mapped = 256;
    put(16, 16U << 16);
    put(64, 0xa4010001); /* BIOS-owned; preserve OS semaphore byte's reserved bits. */
    put(68, 0xe00fffff); /* All defined SMI enables, RW1C, RO shadows and RsvdP. */
}
static void check_r230(void) {
    /* Captured capability chain and control/status before and after BAR sizing. */
    const u32 observed[] = {0x40000000U, 0xc0000000U};
    for (unsigned i = 0; i < sizeof(observed) / sizeof(*observed); ++i) {
        reset();
        legacy = 0x846c;
        put(16, 0x200077c1);
        put(0x8000, 0x02000802);
        put(0x8020, 0x03001402);
        put(0x8070, 0x004dffc0);
        put(legacy, 0x01002201);
        put(legacy + 4, observed[i]);

        mapped = legacy + 4;
        assert(xhci_bios_handoff(memory, mapped) == -EINVAL && !writes);

        mapped = sizeof(memory);
        volatile u8 *saved = NULL;
        assert(!xhci_acquire_handoff(memory, mapped, &saved));
        assert(saved == memory + legacy);
        assert(writes == 2 && polls == 1 && readbacks == 1);
        assert(last_control == observed[i]);
        assert(mmio_read32(memory + legacy) == 0x01002201);
        assert(!mmio_read32(memory + legacy + 4));

        /* Later checks must not rewrite either semaphore or clear new status. */
        put(legacy + 4, observed[i]);
        assert(!xhci_check_handoff(saved));
        const u32 bad[] = {0x01012201, 0x00002201, UINT32_MAX};
        for (unsigned j = 0; j < sizeof(bad) / sizeof(*bad); ++j) {
            put(legacy, bad[j]);
            assert(xhci_check_handoff(saved) == (bad[j] == UINT32_MAX ? -ENODEV : -EIO));
        }

        put(legacy, 0x01002201);
        for (unsigned bit = 0; bit < 32; ++bit) {
            put(legacy + 4, 1U << bit);
            int enabled = bit == 0 || bit == 4 || (bit >= 13 && bit <= 15);
            assert(xhci_check_handoff(saved) == (enabled ? -EIO : 0));
        }

        put(legacy + 4, UINT32_MAX);
        assert(xhci_check_handoff(saved) == -ENODEV);
        assert(writes == 2 && polls == 1);
    }
}
int main(void) {
    check_r230();
    reset();
    volatile u8 *saved = memory;
    put(16, 0);
    assert(!xhci_acquire_handoff(memory, mapped, &saved));
    assert(!saved && !xhci_check_handoff(saved) && !writes);
    reset(); assert(!xhci_bios_handoff(memory, sizeof(memory)));
    assert(writes == 2 && polls == 3 && memory[67] == 0xa5);
    assert(last_control == 0xe00e1feeU); /* Preserve reserved/status; all enables clear. */
    const unsigned enables[] = {0, 4, 13, 14, 15};
    for (unsigned i = 0; i < sizeof(enables) / sizeof(*enables); ++i) {
        reset();
        stuck = 1U << enables[i];
        assert(xhci_bios_handoff(memory, sizeof(memory)) == -EIO);
        assert(writes == 2 && readbacks == 1);
    }
    reset();
    reclaim = 1;
    assert(xhci_bios_handoff(memory, sizeof(memory)) == -EIO && writes == 2);
    reset();
    lost = 1;
    assert(xhci_bios_handoff(memory, sizeof(memory)) == -EIO && writes == 2);
    for (int off = 64; off <= 68; off += 4) {
        reset();
        missing = off;
        assert(xhci_bios_handoff(memory, sizeof(memory)) == -ENODEV && writes == 2);
    }
    reset();
    status = 0xe0110000U;
    assert(!xhci_bios_handoff(memory, sizeof(memory)));
    assert(writes == 2 && readbacks == 1);
    /* Repeat with OS ownership already held. */
    writes = polls = 0; assert(!xhci_bios_handoff(memory, sizeof(memory))); assert(writes == 2);
    /* Firmware idle still requires OS semaphore assertion. */
    reset(); memory[66] = 0; assert(!xhci_bios_handoff(memory, sizeof(memory))); assert(requested);
    reset(); release_after = 100; assert(xhci_bios_handoff(memory, sizeof(memory)) == -ETIMEDOUT);
    assert(writes == 1 && (memory[66] & 1));
    reset(); now = UINT32_MAX - 500000; release_after = 100;
    assert(xhci_bios_handoff(memory, sizeof(memory)) == -ETIMEDOUT && writes == 1);
    reset(); gone = 1; assert(xhci_bios_handoff(memory, sizeof(memory)) == -ENODEV && writes == 1);
    reset(); put(16, UINT32_MAX); assert(xhci_bios_handoff(memory, sizeof(memory)) == -ENODEV && !writes);
    reset(); put(16, 0); assert(!xhci_bios_handoff(memory, sizeof(memory)) && !writes);
    reset(); put(64, 2); assert(!xhci_bios_handoff(memory, sizeof(memory)) && !writes);
    reset(); put(16, 8U << 16); put(32, 0x802);
    assert(!xhci_bios_handoff(memory, sizeof(memory)) && writes == 2);
    reset(); put(16, 1U << 16); assert(xhci_bios_handoff(memory, sizeof(memory)) == -EINVAL && !writes);
    reset(); put(16, 64U << 16); assert(xhci_bios_handoff(memory, 256) == -EINVAL && !writes);
    reset(); assert(xhci_bios_handoff(memory, 68) == -EINVAL && !writes);
    reset();
    put(64, 0x101); /* The next header cannot overlap USBLEGCTLSTS. */
    assert(xhci_bios_handoff(memory, sizeof(memory)) == -EINVAL && !writes);
    reset();
    put(64, 0x201);
    assert(xhci_bios_handoff(memory, 75) == -EINVAL && !writes);
    assert(!xhci_bios_handoff(memory, 76) && writes == 2);
    reset(); put(64, 0xff02); assert(xhci_bios_handoff(memory, 256) == -EINVAL && !writes);
    reset(); assert(xhci_bios_handoff(memory, 19) == -EINVAL && !writes);
    assert(xhci_bios_handoff(NULL, 256) == -EINVAL);
    puts("xHCI firmware handoff tests passed");
}
''')
    subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=undefined,address",
                    "-I" + str(work), "-I" + str(root / "xhci.device/include"),
                    str(root / "xhci.device/src/xhci/xhci-handoff.c"), str(work / "test.c"),
                    "-o", str(work / "test")], check=True)
    subprocess.run([str(work / "test")], check=True)
