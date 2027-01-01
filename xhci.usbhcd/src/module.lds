/* SPDX-License-Identifier: MPL-2.0 */
/* Adapted from AmigaPorts/interrupt.library, src/os4/module.lds (MPL-2.0). */
SECTIONS
{
    .text : { *(.text*) }
    .rodata : { *(.rodata*) *(.sdata2*) }
    .data : { *(.data*) *(.sdata*) }
    .bss : { *(.bss*) *(.sbss*) }
}
