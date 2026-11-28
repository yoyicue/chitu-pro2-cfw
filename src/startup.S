/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * BR23 XIP entry point (@ 0x01E000C0).
 *
 * Mirrors JieLi cpu0_start: disable IRQs, preserve uboot boot_info pointer (r0),
 * switch sp/ssp to the dedicated 2 KB supervisor stack (_cpu0_sstack_end),
 * clear icfg[9:8], and hand off to C runtime init (cfw_crt_entry).
 */
.section .startup.text, "ax", @progbits
.globl _start
.type _start, @function
_start:
    cli
    r4 = r0
    sp = _cpu0_sstack_end
    ssp = _cpu0_sstack_end
    r2 = icfg
    r2 = r2 & 0xFFFFFCFF
    icfg = r2
    r0 = r4
    call cfw_crt_entry
1:
    nop
    goto 1b
.size _start, .-_start
