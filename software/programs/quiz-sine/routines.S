// SPDX-License-Identifier: MIT
// quiz-sine: write the routines of Problem D of the quiz here, in RV32I
// assembly. The contracts are in quiz-sine.h; the checks in main.c say what each
// routine must compute, and `make -C <task> quiz` prints what it costs.
//
// Rules: base RV32I only (no M, no CSR, no ecall: scripts/quiz-check.py reads this
// object file); a0 and a1 carry the arguments and the results; s0 to s11 and sp
// must come back as they were; a routine may call another one of this file.
// The harness gives no table: the coefficients A, B and C of quiz_sinq are yours
// to derive and to place (quiz-sine.h says how), and so is Q = 1024.
// Every routine below returns zeros, so every check fails until you replace it.

    .text

    .globl quiz_f32_to_bf16
    .type quiz_f32_to_bf16, @function
quiz_f32_to_bf16:               # a0 = the BF16 pattern of the binary32 pattern a0 (no NaN)
    srli    t0, a0, 16
    andi    t0, t0, 1           # 保留半部的最低位
    li      t1, 0x7fff
    add     a0, a0, t1
    add     a0, a0, t0
    srli    a0, a0, 16
    ret
    .size quiz_f32_to_bf16, .-quiz_f32_to_bf16

    .globl quiz_fold
    .type quiz_fold, @function
quiz_fold:                      # a0 = r (0 to Q), a1 = 1 when the sine of the angle a0 is negative
    srli    a1, a0, 11
    andi    a1, a1, 1           # 半圈的符號位
    andi    a0, a0, 2047        # 半圈內的位置
    li      t0, 1024
    bgeu    t0, a0, 1f
    li      t0, 2048
    sub     a0, t0, a0          # 鏡射回第一象限
1:
    ret
    .size quiz_fold, .-quiz_fold

    .globl quiz_mulq15
    .type quiz_mulq15, @function
quiz_mulq15:                    # a0 = (a0 * a1) >> 15, unsigned, the product below 2^32
    li      t0, 0
    beqz    a1, 3f
1:
    andi    t1, a1, 1
    beqz    t1, 2f
    add     t0, t0, a0
2:
    slli    a0, a0, 1
    srli    a1, a1, 1
    bnez    a1, 1b
3:
    srli    a0, t0, 15          # 無號 Q15 乘積直接取 floor
    ret
    .size quiz_mulq15, .-quiz_mulq15

    .globl quiz_sinq
    .type quiz_sinq, @function
quiz_sinq:                      # a0 = P(x / Q) in Q15, x = a0 from 0 to Q
    addi    sp, sp, -16
    sw      ra, 12(sp)
    slli    a0, a0, 5
    sw      a0, 0(sp)           # u
    mv      a1, a0
    call    quiz_mulq15
    sw      a0, 4(sp)           # u2

    li      a1, 2269            # C
    call    quiz_mulq15
    li      a1, 20922           # B
    sub     a1, a1, a0
    lw      a0, 4(sp)
    call    quiz_mulq15

    li      a1, 51421           # A
    sub     a0, a1, a0
    lw      a1, 0(sp)
    call    quiz_mulq15
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
    .size quiz_sinq, .-quiz_sinq
