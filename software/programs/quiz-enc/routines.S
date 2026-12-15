// SPDX-License-Identifier: MIT
// quiz-enc: write the instruction builders of Problem A of the quiz here, in RV32I
// assembly. The contracts are in quiz-enc.h; the checks in main.c say what each
// routine must return, and `make -C <task> quiz` prints what it costs.
//
// Rules: base RV32I only (no M, no CSR, no ecall: scripts/quiz-check.py reads this
// object file); the arguments are in a0, a1, ... and the word comes back in a0; s0 to
// s11 and sp must come back as they were; a routine may call another one of this file.
// Every routine below returns zero, so every check fails until you replace it.

    .text

    .globl quiz_mk_i
    .type quiz_mk_i, @function
quiz_mk_i:                      # a0 = opcode, a1 = funct3, a2 = rd, a3 = rs1, a4 = imm (12 bits)
    slli    a4, a4, 20          # imm[11:0] -> inst[31:20]
    slli    a3, a3, 15          # rs1
    slli    a1, a1, 12          # funct3
    slli    a2, a2, 7           # rd
    or      a0, a0, a4
    or      a0, a0, a3
    or      a0, a0, a1
    or      a0, a0, a2
    ret
    .size quiz_mk_i, .-quiz_mk_i

    .globl quiz_mk_s
    .type quiz_mk_s, @function
quiz_mk_s:                      # a0 = funct3, a1 = rs1, a2 = rs2, a3 = imm (-2048 to 2047)
    andi    t0, a3, 31          # imm[4:0] -> inst[11:7]
    slli    t0, t0, 7
    srli    a3, a3, 5           # imm[11:5] -> inst[31:25]
    slli    a3, a3, 25
    slli    a2, a2, 20          # rs2
    slli    a1, a1, 15          # rs1
    slli    a0, a0, 12          # funct3
    or      a0, a0, a3
    or      a0, a0, a2
    or      a0, a0, a1
    or      a0, a0, t0
    ori     a0, a0, 0x23        # STORE opcode
    ret
    .size quiz_mk_s, .-quiz_mk_s

    .globl quiz_mk_b
    .type quiz_mk_b, @function
quiz_mk_b:                      # a0 = funct3, a1 = rs1, a2 = rs2, a3 = off (even, -4096 to 4094)
    srli    t0, a3, 12          # off[12] -> inst[31]
    slli    t0, t0, 31
    srli    t1, a3, 5           # off[10:5] -> inst[30:25]
    andi    t1, t1, 63
    slli    t1, t1, 25
    or      t0, t0, t1
    andi    t1, a3, 30          # off[4:1] -> inst[11:8]
    slli    t1, t1, 7
    or      t0, t0, t1
    srli    t1, a3, 11          # off[11] -> inst[7]
    andi    t1, t1, 1
    slli    t1, t1, 7
    or      t0, t0, t1
    slli    a2, a2, 20          # rs2
    slli    a1, a1, 15          # rs1
    slli    a0, a0, 12          # funct3
    or      a0, a0, a2
    or      a0, a0, a1
    or      a0, a0, t0
    ori     a0, a0, 0x63        # BRANCH opcode
    ret
    .size quiz_mk_b, .-quiz_mk_b

    .globl quiz_mk_j
    .type quiz_mk_j, @function
quiz_mk_j:                      # a0 = rd, a1 = off (even, -1048576 to 1048574)
    srli    t0, a1, 20          # off[20] -> inst[31]
    slli    t0, t0, 31
    andi    t1, a1, 0x7fe       # off[10:1] -> inst[30:21]
    slli    t1, t1, 20
    or      t0, t0, t1
    srli    t1, a1, 11          # off[11] -> inst[20]
    andi    t1, t1, 1
    slli    t1, t1, 20
    or      t0, t0, t1
    li      t1, 0xff000         # off[19:12] -> inst[19:12]
    and     t1, a1, t1
    or      t0, t0, t1
    slli    a0, a0, 7           # rd
    or      a0, a0, t0
    ori     a0, a0, 0x6f        # JAL opcode
    ret
    .size quiz_mk_j, .-quiz_mk_j

    .globl quiz_mk_u
    .type quiz_mk_u, @function
quiz_mk_u:                      # a0 = opcode (lui 0x37, auipc 0x17), a1 = rd, a2 = imm20
    slli    a2, a2, 12          # imm[19:0] -> inst[31:12]
    slli    a1, a1, 7           # rd
    or      a0, a0, a1
    or      a0, a0, a2
    ret
    .size quiz_mk_u, .-quiz_mk_u
