/* SPDX-License-Identifier: MIT
 * AGENT 1037-A9000-SDR: entry of the A9000 receiver program (stack, .bss clear, sdr_main). */
    .section .text.entry, "ax"
    .global _start
_start:
    lui sp, %hi(0x0221f000)
    addi sp, sp, %lo(0x0221f000)
    lui t0, %hi(__bss_start)
    addi t0, t0, %lo(__bss_start)
    lui t1, %hi(__bss_end)
    addi t1, t1, %lo(__bss_end)
1:
    bgeu t0, t1, 2f
    sw zero, 0(t0)
    addi t0, t0, 4
    j 1b
2:
    call sdr_main
3:
    j 3b
