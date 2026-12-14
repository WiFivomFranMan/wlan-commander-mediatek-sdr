/* SPDX-License-Identifier: MIT
 * AGENT 1037-A9000-SDR: MT7925 WM instruction RAM (code) and data RAM (.bss) layout. */
ENTRY(_start)

MEMORY {
    ILM (rwx) : ORIGIN = 0x0090d000, LENGTH = 0x12000
    DLM (rw)  : ORIGIN = 0x02213000, LENGTH = 0x0c000
}

SECTIONS {
    .text : ALIGN(4) {
        *(.text.entry)
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(4);
    } > ILM

    .bss (NOLOAD) : ALIGN(4) {
        __bss_start = .;
        *(.bss .bss.* COMMON)
        __bss_end = .;
    } > DLM
}
