@ Hot inner loops for tdoa (see tdoa_dsp.h), Cortex-M0+ (ARMv6-M, Thumb-1).
@ Both run from RAM (.time_critical.* is copied to SRAM at boot), unrolled x2.
@ Arrays are walked from the end to the start with one shared byte offset, so every load
@ is a single register-offset LDRSH and the loop test is a compare against zero.
@ Accumulators live in r8-r10 (high registers can be ADDed to without spilling).

    .syntax unified
    .cpu cortex-m0plus
    .thumb

@ ---------------------------------------------------------------------------------------
@ void cmac_conj(const int16_t* xr, const int16_t* xi, const int16_t* tr, const int16_t* ti,
@                int n, int32_t* out)
@   out[0] = sum xr*tr + xi*ti      (real part of x * conj(t))
@   out[1] = sum xi*tr - xr*ti      (imag part)
@ r0=xr r1=xi r2=tr r3=ti, n and out on the stack.  ~17 cycles per complex tap.

.macro CTAP
    subs  r4, r4, #2
    ldrsh r5, [r0, r4]          @ xr
    ldrsh r6, [r2, r4]          @ tr
    movs  r7, r5
    muls  r7, r6, r7            @ xr*tr
    add   r8, r7
    ldrsh r7, [r1, r4]          @ xi
    muls  r6, r7, r6            @ xi*tr
    add   r9, r6
    ldrsh r6, [r3, r4]          @ ti
    muls  r7, r6, r7            @ xi*ti
    add   r8, r7
    muls  r5, r6, r5            @ xr*ti
    add   r10, r5
.endm

    .section .time_critical.cmac_conj, "ax", %progbits
    .global cmac_conj
    .type   cmac_conj, %function
    .thumb_func
    .align  2
cmac_conj:
    push  {r4-r7, lr}
    mov   r4, r8
    mov   r5, r9
    mov   r6, r10
    push  {r4-r6}               @ 32 bytes pushed in total
    movs  r5, #0
    mov   r8, r5                @ re
    mov   r9, r5                @ + xi*tr
    mov   r10, r5               @ + xr*ti   (subtracted at the end)
    ldr   r4, [sp, #32]         @ n
    lsls  r4, r4, #1            @ byte offset one past the last element
    beq   2f
    movs  r5, #2
    tst   r4, r5                @ odd n: do one tap first
    beq   1f
    CTAP
    cmp   r4, #0
    beq   2f
1:
    CTAP
    CTAP
    cmp   r4, #0
    bne   1b
2:
    ldr   r5, [sp, #36]         @ out
    mov   r6, r8
    str   r6, [r5, #0]
    mov   r6, r9
    mov   r7, r10
    subs  r6, r6, r7
    str   r6, [r5, #4]
    pop   {r4-r6}
    mov   r8, r4
    mov   r9, r5
    mov   r10, r6
    pop   {r4-r7, pc}
    .size cmac_conj, . - cmac_conj

@ ---------------------------------------------------------------------------------------
@ void fir2(const int16_t* a, const int16_t* b, const int16_t* h, int n, int32_t* out)
@   out[0] = sum a*h,  out[1] = sum b*h
@ r0=a r1=b r2=h r3=n, out on the stack.  ~12 cycles per tap (2 MACs).

.macro FTAP
    subs  r3, r3, #2
    ldrsh r5, [r2, r3]          @ h
    ldrsh r6, [r0, r3]          @ a
    muls  r6, r5, r6
    adds  r4, r4, r6
    ldrsh r7, [r1, r3]          @ b
    muls  r7, r5, r7
    add   r8, r7
.endm

    .section .time_critical.fir2, "ax", %progbits
    .global fir2
    .type   fir2, %function
    .thumb_func
    .align  2
fir2:
    push  {r4-r7, lr}
    mov   r4, r8
    push  {r4}                  @ 24 bytes pushed in total
    movs  r4, #0                @ sum a*h
    mov   r8, r4                @ sum b*h
    lsls  r3, r3, #1
    beq   2f
    movs  r5, #2
    tst   r3, r5
    beq   1f
    FTAP
    cmp   r3, #0
    beq   2f
1:
    FTAP
    FTAP
    cmp   r3, #0
    bne   1b
2:
    ldr   r5, [sp, #24]         @ out
    str   r4, [r5, #0]
    mov   r6, r8
    str   r6, [r5, #4]
    pop   {r4}
    mov   r8, r4
    pop   {r4-r7, pc}
    .size fir2, . - fir2
