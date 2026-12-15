// SPDX-License-Identifier: MIT
// quiz-arith: write the routines of Problem C of the quiz here, in RV32I
// assembly. The contracts are in quiz-arith.h; the checks in main.c say what each
// routine must compute, and `make -C <task> quiz` prints what it costs.
//
// Rules: base RV32I only (no M, no CSR, no ecall: scripts/quiz-check.py reads this
// object file); a0 and a1 carry the arguments and the results; s0 to s11 and sp
// must come back as they were; a routine may call another one of this file.
// Every routine below returns zeros, so every check fails until you replace it.

    .text

    .globl quiz_mulu
    .type quiz_mulu, @function
quiz_mulu:                      # a0 = a * b modulo 2^32, a = a0, b = a1
    li      t0, 0
1:
    beqz    a1, 3f
    andi    t1, a1, 1
    beqz    t1, 2f
    add     t0, t0, a0
2:
    slli    a0, a0, 1
    srli    a1, a1, 1
    j       1b
3:
    mv      a0, t0
    ret
    .size quiz_mulu, .-quiz_mulu

    .globl quiz_qmul15
    .type quiz_qmul15, @function
quiz_qmul15:                    # a0 = a * b in Q15, rounded, a tie away from zero
    xor     a2, a0, a1          # 乘積的符號
    bgez    a0, 1f
    neg     a0, a0
1:
    bgez    a1, 2f
    neg     a1, a1
2:
    li      a3, 0               # 被乘數的高 word
    li      t0, 0               # 累加乘積的低 word
    li      t1, 0               # 累加乘積的高 word
3:
    beqz    a1, 5f
    andi    t2, a1, 1
    beqz    t2, 4f
    add     t2, t0, a0
    sltu    t3, t2, t0          # 低 word 加法的進位
    mv      t0, t2
    add     t1, t1, a3
    add     t1, t1, t3
4:
    srli    t2, a0, 31
    slli    a3, a3, 1
    or      a3, a3, t2
    slli    a0, a0, 1
    srli    a1, a1, 1
    j       3b
5:
    li      t2, 0x4000          # 加 2^14，再縮回 Q15
    add     t2, t0, t2
    sltu    t3, t2, t0
    add     t1, t1, t3
    srli    a0, t2, 15
    slli    t1, t1, 17
    or      a0, a0, t1
    bgez    a2, 6f
    neg     a0, a0
6:
    ret
    .size quiz_qmul15, .-quiz_qmul15

    .globl quiz_udivmod
    .type quiz_udivmod, @function
quiz_udivmod:                   # a0 = n / d, a1 = n % d (unsigned, d != 0)
    li      t0, 0               # 商
    li      t1, 0               # 餘數
    li      t2, 32
1:
    srli    t3, a0, 31
    slli    a0, a0, 1
    slli    t1, t1, 1
    or      t1, t1, t3
    slli    t0, t0, 1
    bltu    t1, a1, 2f
    sub     t1, t1, a1
    ori     t0, t0, 1
2:
    addi    t2, t2, -1
    bnez    t2, 1b
    mv      a0, t0
    mv      a1, t1
    ret
    .size quiz_udivmod, .-quiz_udivmod

    .globl quiz_isqrt
    .type quiz_isqrt, @function
quiz_isqrt:                     # a0 = floor(sqrt(x)), a1 = x - a0 * a0
    mv      a1, a0              # 尚未扣除的餘量
    li      a0, 0               # 逐輪縮放的平方根
    li      t0, 0x40000000      # 最大的 4 的冪
1:
    add     t1, a0, t0
    srli    a0, a0, 1
    bltu    a1, t1, 2f
    sub     a1, a1, t1
    add     a0, a0, t0
2:
    srli    t0, t0, 2
    bnez    t0, 1b
    ret
    .size quiz_isqrt, .-quiz_isqrt

    .globl quiz_smin
    .type quiz_smin, @function
quiz_smin:                      # a0 = the smaller of a0 and a1 (signed)
    blt     a0, a1, 1f
    mv      a0, a1
1:
    ret
    .size quiz_smin, .-quiz_smin

    .globl quiz_clz5
    .type quiz_clz5, @function
quiz_clz5:                      # a0 = the leading zeros of a0 (a0 != 0)
    li      a1, 0
    srli    t0, a0, 16
    bnez    t0, 1f
    addi    a1, a1, 16
    slli    a0, a0, 16
1:
    srli    t0, a0, 24
    bnez    t0, 2f
    addi    a1, a1, 8
    slli    a0, a0, 8
2:
    srli    t0, a0, 28
    bnez    t0, 3f
    addi    a1, a1, 4
    slli    a0, a0, 4
3:
    srli    t0, a0, 30
    bnez    t0, 4f
    addi    a1, a1, 2
    slli    a0, a0, 2
4:
    srli    t0, a0, 31
    xori    t0, t0, 1
    add     a0, a1, t0
    ret
    .size quiz_clz5, .-quiz_clz5
