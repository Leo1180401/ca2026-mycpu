// SPDX-License-Identifier: MIT
// MyCPU is freely redistributable under the MIT License. See the file
// "LICENSE" for information on usage and redistribution of this file.

package mycpu.singlecycle

import chisel3._
import chisel3.util._
import riscv.{ASel, AluOp, BSel}

// Execute：這條指令要跳嗎？目標位址可以取指嗎？
/** Execute: the ALU and the control-transfer decision.
  *
  * The ALU is the student's own from bootcamp 5.2 and the comparator is the one from bootcamp
  * 5.4 (`riscv.BranchUnit`). The bootcamp decode table makes the ALU compute the result of an
  * arithmetic instruction, the address of a load or store, and the sum that the target of a
  * branch or jump is made from, so one adder serves all of them.
  *
  *   - `redirect`: valid when the instruction transfers control (a taken branch or a jump) to a
  *     target that is an instruction address, with that address, which may be pc + 4. A transfer
  *     to a misaligned target raises `target_misaligned` instead.
  *   - `target_misaligned`: the instruction raises the ISA's instruction-address-misaligned
  *     exception (there is no C extension). This core halts on it; from T3 on it is a trap.
  *
  * `mutant` injects a known bug for the negative checks (VER-04), one of [[Execute.mutants]]:
  *   - `sra`: an arithmetic right shift is carried out as a logical one;
  *   - `unsigned-cmp`: `slt`, `slti`, `blt` and `bge` compare as their unsigned forms do.
  *
  * It is `None` in every real build.
  */
class Execute(mutant: Option[String] = None) extends Module {
  require(mutant.forall(Execute.mutants.contains), s"unknown mutant ${mutant.getOrElse("")}")
  val io = IO(new Bundle {
    val pc                = Input(UInt(32.W))
    val decoded           = Input(new DecodedInst)
    val rs1_data          = Input(UInt(32.W))
    val rs2_data          = Input(UInt(32.W))
    val alu_result        = Output(UInt(32.W))
    val redirect          = Output(Valid(UInt(32.W)))
    val target_misaligned = Output(Bool())
  })
  val d = io.decoded

  val alu = Module(new riscv.Alu)
  alu.io.op := (mutant match {
    case Some("sra")          => Mux(d.alu_op === AluOp.Sra, AluOp.Srl, d.alu_op)
    case Some("unsigned-cmp") => Mux(d.alu_op === AluOp.Slt, AluOp.Sltu, d.alu_op)
    case _                    => d.alu_op
  })
  alu.io.a      := MuxLookup(d.op_a_sel, io.rs1_data)(Seq(ASel.Pc -> io.pc, ASel.Zero -> 0.U))
  alu.io.b      := Mux(d.op_b_sel === BSel.Imm, d.imm, io.rs2_data)
  io.alu_result := alu.io.out

  // the comparator decides a conditional branch from the two source registers, while the ALU is
  // busy with the sum
  val branch_unit = Module(new riscv.BranchUnit)
  // branch_funct3 is d.funct3, which `unsigned-cmp` changes (blt, bge: 100, 101 -> bltu, bgeu: bit 1 set)
  val branch_funct3 = if (mutant.contains("unsigned-cmp")) d.funct3 | Cat(d.funct3(2), 0.U(1.W)) else d.funct3
  branch_unit.io.funct3 := branch_funct3
  branch_unit.io.a      := io.rs1_data
  branch_unit.io.b      := io.rs2_data
  val transfers = Wire(Bool()) // the ISA says control goes to the target, if the target allows it

  // [CA26: Exercise 1.4] Control transfers: the redirect, and a target that is no instruction address
  // Contract: `redirect.valid` is high in exactly the cycles in which the instruction at `pc`
  // passes control to `redirect.bits`. The Unprivileged spec gives the target of JAL, of JALR and
  // of the branches, and says which instruction raises an instruction-address-misaligned
  // exception and in which case ("Control Transfer Instructions"): `target_misaligned` is that
  // exception. An instruction that raises it passes control nowhere (bootcamp 5.4; handout §T1.3).

  // transfers：這條指令是否要求跳轉？ d.jal、d.jalr 是 Decoder 給的旗標。條件分支則要同時確認 d.branch 和 branch_unit.io.taken。
  transfers := d.jal || d.jalr || (d.branch && branch_unit.io.taken)

  // target：最終目標是多少？ alu.io.out(31, 1) 取出 ALU 結果的高 31 bits，Cat(..., 0.U(1.W)) 在最右邊接上一個 0，所以只清除 bit 0。Mux 只讓 jalr 使用這個版本，其他指令直接用 ALU 結果。
  val target = Mux(d.jalr, Cat(alu.io.out(31, 1), 0.U(1.W)), alu.io.out)

  // misaligned：位址有沒有對齊4 bytes？ target(1, 0) 取最低兩位，=/= 是 Chisel 的硬體「不等於」。只要最低兩位和 00 不同，misaligned 就為真。
  val misaligned = target(1, 0) =/= 0.U

  // 最後三行：把結果交給 CPU。 有跳轉且對齊，才讓 redirect.valid 為真，Fetch 就能使用 redirect.bits。有跳轉但不對齊，就把 target_misaligned 拉高，讓 CPU 停機。redirect.bits 可以接著 target，Fetch 會用 .valid 判斷這筆位址是否可用。
  io.target_misaligned := transfers && misaligned
  io.redirect.valid    := transfers && !misaligned
  io.redirect.bits     := target
}

object Execute {

  /** The bugs `mutant` can inject (VER-04). */
  val mutants: Set[String] = Set("sra", "unsigned-cmp")
}
