// SPDX-License-Identifier: MIT
// quiz-nn: write the routines of Problem E of the quiz here, in RV32I assembly.
// The contracts are in quiz-nn.h; the checks in main.c say what each routine
// must compute, and `make -C <task> quiz` prints what it costs.
//
// Rules: base RV32I only (no M, no CSR, no ecall: scripts/quiz-check.py reads this
// object file); a0 and a1 carry the arguments and the results; s0 to s11 and sp
// must come back as they were; a routine may call another one of this file.
// quiz_states (the array of states) is defined by main.c: use
// lui/addi with %hi(quiz_states) and %lo(quiz_states). The tables of the network
// come in through the pointer in a1 of quiz_net.
// Every routine below returns zeros, so every check fails until you replace it.

    .text

    .globl quiz_rank
    .type quiz_rank, @function
quiz_rank:                      # a0 = p * 1197 + o, p = a0, o = a1
    slli    t0, a0, 3
    add     t0, t0, a0          # 9*p
    slli    t1, t0, 2
    add     t1, t1, t0          # 5*(9*p)
    slli    t0, t0, 7           # 128*(9*p)
    add     t0, t0, t1          # 133*9*p = 1197*p
    add     a0, t0, a1
    ret
    .size quiz_rank, .-quiz_rank

    .globl quiz_slot
    .type quiz_slot, @function
quiz_slot:                      # a0 = quiz_states + 130 * i, i = a0
    slli    t0, a0, 7
    slli    a0, a0, 1
    add     a0, a0, t0          # 130*i
    lui     t0, %hi(quiz_states)
    addi    t0, t0, %lo(quiz_states)
    add     a0, a0, t0
    ret
    .size quiz_slot, .-quiz_slot

    .globl quiz_state_copy
    .type quiz_state_copy, @function
quiz_state_copy:                # element dst = element src, dst = a0, src = a1 (even)
    slli    t0, a0, 7
    slli    a0, a0, 1
    add     a0, a0, t0
    slli    t0, a1, 7
    slli    a1, a1, 1
    add     a1, a1, t0
    lui     t0, %hi(quiz_states)
    addi    t0, t0, %lo(quiz_states)
    add     a0, a0, t0          # dst
    add     a1, a1, t0          # src
    addi    t1, a1, 128
1:
    lw      t0, 0(a1)
    sw      t0, 0(a0)
    addi    a1, a1, 4
    addi    a0, a0, 4
    bne     a1, t1, 1b
    lhu     t0, 0(a1)
    sh      t0, 0(a0)           # 最後兩個 byte
    ret
    .size quiz_state_copy, .-quiz_state_copy

    .globl quiz_mul16
    .type quiz_mul16, @function
quiz_mul16:                     # a0 = a * b, a = a0, b = a1 from -4096 to 4096
    bgez    a1, 1f
    neg     a1, a1
    neg     a0, a0
1:
    li      t0, 0
    beqz    a1, 4f
2:
    andi    t1, a1, 1
    beqz    t1, 3f
    add     t0, t0, a0
3:
    slli    a0, a0, 1
    srli    a1, a1, 1
    bnez    a1, 2b
4:
    mv      a0, t0
    ret
    .size quiz_mul16, .-quiz_mul16

    .globl quiz_net
    .type quiz_net, @function
quiz_net:                       # a0 = the sine of u in Q4.12, u = a0, tables at a1
    addi    sp, sp, -32
    sw      ra, 28(sp)
    sw      s0, 0(sp)
    sw      s1, 4(sp)
    sw      s2, 8(sp)
    sw      s3, 12(sp)
    sw      s4, 16(sp)
    sw      s5, 20(sp)

    mv      s0, a0              # u
    mv      s1, a1              # 目前的 W[j] 位址
    addi    s2, a1, 50          # TAB 的起點
    lh      s3, 48(a1)          # B2
    slli    s3, s3, 12          # acc = B2 * 4096
    li      s4, 8

1:
    lh      a0, 0(s1)           # W[j]
    mv      a1, s0
    call    quiz_mul16
    srai    a0, a0, 12
    lh      t0, 16(s1)          # B[j]
    add     a0, a0, t0          # z

    li      t0, 16384
    add     a0, a0, t0          # t = z + 16384
    bgez    a0, 2f
    li      a0, 0
2:
    li      t0, 32767
    bge     t0, a0, 3f
    mv      a0, t0
3:
    andi    a1, a0, 1023        # f = t & 1023
    srli    t0, a0, 10          # i = t >> 10
    slli    t0, t0, 1
    add     t0, s2, t0
    lh      s5, 0(t0)           # TAB[i]
    lh      a0, 2(t0)           # TAB[i+1]
    sub     a0, a0, s5
    call    quiz_mul16
    srai    a0, a0, 10
    add     a1, a0, s5          # 內插後的 activation

    lh      a0, 32(s1)          # V[j]
    call    quiz_mul16
    add     s3, s3, a0          # 先累加完整乘積
    addi    s1, s1, 2
    addi    s4, s4, -1
    bnez    s4, 1b

    srai    a0, s3, 12
    lw      s5, 20(sp)
    lw      s4, 16(sp)
    lw      s3, 12(sp)
    lw      s2, 8(sp)
    lw      s1, 4(sp)
    lw      s0, 0(sp)
    lw      ra, 28(sp)
    addi    sp, sp, 32
    ret
    .size quiz_net, .-quiz_net

    .globl quiz_dfs
    .type quiz_dfs, @function
quiz_dfs:                       # a0 = sum over m = n..0 of (x ^ m), n = a0, x = a1
    beqz    a0, 1f
    addi    sp, sp, -16
    sw      ra, 12(sp)
    xor     t0, a0, a1
    sw      t0, 8(sp)           # 本層的 x ^ n
    addi    a0, a0, -1
    call    quiz_dfs
    lw      t0, 8(sp)
    add     a0, a0, t0
    lw      ra, 12(sp)
    addi    sp, sp, 16
    ret
1:
    mv      a0, a1
    ret
    .size quiz_dfs, .-quiz_dfs
