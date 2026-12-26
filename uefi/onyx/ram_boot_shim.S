/*
 * Onyx RAM experiment. Based on Mu-Silicium BootShim.S at commit
 * 3429d03f7a04d7859ef90e0eb08da7ac8cd7ed81; SPDX-License-Identifier: BSD-2-Clause-Patent.
 * The concatenated image is: 4K shim, firmware FD, padded XNUP payload.
 * x0 (the Android loader's FDT pointer) is preserved throughout.
 */
.text
.global _start
_start:
_Head:
    adr x1, _Firmware
    b _Start
    .quad FD_BASE
    .quad IMAGE_SIZE
    .quad 0
    .quad 0
    .quad 0
    .quad 0
    .ascii "ARM\x64"
    .long 0
_Start:
    /* Move the running code into the platform's FD_Reserved scratch area.
     * ABL may load this image at the eventual payload destination. */
    adr x7, _Head
    ldr x8, =IMAGE_SIZE
    adds x8, x7, x8
    b.cs _Rejected
    ldr x9, =0xA7000000
    cmp x7, x9
    b.eq _Relocated
    add x10, x9, #4096
    cmp x7, x10
    b.hs _Relocate
    cmp x8, x9
    b.hi _Rejected
_Relocate:
    mov x11, x7
    mov x12, x9
    mov x13, #4096
1:  ldp x2, x3, [x11], #16
    stp x2, x3, [x12], #16
    subs x13, x13, #16
    b.ne 1b
    adr x12, _Relocated
    sub x12, x12, x7
    add x12, x12, x9
    dsb sy
    ic iallu
    dsb sy
    isb
    br x12
_Relocated:
    /* Copying the FD must not destroy payload bytes that are still needed. */
    ldr x6, =FD_SIZE
    add x7, x1, x6
    ldr x8, =PAYLOAD_SIZE
    adds x8, x7, x8
    b.cs _Rejected
    ldr x9, =FD_BASE
    add x10, x9, x6
    cmp x7, x10
    b.hs _PlacementOK
    cmp x8, x9
    b.hi _Rejected
_PlacementOK:
    mov x4, x1
    ldr x5, =FD_BASE
    ldr x6, =FD_SIZE
    bl _Move16
_PayloadCopy:
    ldr x6, =FD_SIZE
    add x4, x1, x6
    ldr x5, =PAYLOAD_BASE
    ldr x6, =PAYLOAD_SIZE
    bl _Move16
_Synchronize:
    /* ABL's entry convention requires caches/MMU off. Complete the stores
     * before SEC sees the reserved payload and its own instructions. */
    dsb sy
    ic iallu
    dsb sy
    isb
    ldr x5, =FD_BASE
    br x5
_Rejected:
    wfe
    b _Rejected
/* memmove of a positive multiple of 16; x0 and x1 are preserved. */
_Move16:
    cmp x4, x5
    b.eq 3f
    b.hs 2f
    add x7, x4, x6
    cmp x5, x7
    b.hs 2f
    add x4, x4, x6
    add x5, x5, x6
1:  ldp x2, x3, [x4, #-16]!
    stp x2, x3, [x5, #-16]!
    subs x6, x6, #16
    b.ne 1b
    ret
2:  ldp x2, x3, [x4], #16
    stp x2, x3, [x5], #16
    subs x6, x6, #16
    b.ne 2b
3:  ret
.ltorg
.balign 4096
_Firmware:
