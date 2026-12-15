// SPDX-License-Identifier: MIT
// MyCPU is freely redistributable under the MIT License. See the file
// "LICENSE" for information on usage and redistribution of this file.

package mycpu.rv32im

import chisel3._
import chisel3.util._

/** The four multiplications of the M extension. The values are in the order of funct3: an
  * instruction's `MulOp` is the low two bits of its funct3 (Unprivileged spec, "M" extension).
  */
object MulOp extends ChiselEnum {
  val Mul, Mulh, Mulhsu, Mulhu = Value
}

/** The single-cycle multiplier (T2-02): `result` is the half of the 64-bit product `a` x `b` that
  * `op` asks for. `Mul` gives the low half; `Mulh`, `Mulhsu` and `Mulhu` give the high half, with
  * the operands read as signed x signed, signed x unsigned and unsigned x unsigned.
  *
  * It is combinational (a `RawModule`: there is no clock and no state), built around one signed
  * multiplier of 33 x 33 bits, which the four instructions share. The whole product is formed in
  * the cycle of the instruction, so this is one of the longest paths of a core that uses it:
  * an FPGA maps it to its hard multipliers, and elsewhere it is the first candidate for a
  * register stage. T2-02 asks for one cycle.
  */
class Multiplier extends RawModule {
  val io = IO(new Bundle {
    val op     = Input(MulOp())
    val a      = Input(UInt(32.W))
    val b      = Input(UInt(32.W))
    val result = Output(UInt(32.W))
  })

  // [CA26: Exercise 2.2] One signed multiplier for four instructions
  // Contract: `product` is the 64-bit product of `a` and `b` as the instruction reads them, each
  // operand as a two's complement number or as an unsigned one, from the one signed multiplier
  // of this class; `result` is the half the instruction returns (Unprivileged spec, "M"
  // extension, multiplication operations; bootcamp 2.4 and 2.7 for widths and signed
  // arithmetic; handout §T2.2).

  // 依 io.op 決定 a 和 b 要做符號延伸或零延伸。
  // MULH 兩邊都複製符號位，MULHSU 只複製 a 的符號位。
  val aTop        = Mux((io.op === MulOp.Mulh) || (io.op === MulOp.Mulhsu), io.a(31), false.B)
  val bTop        = Mux(io.op === MulOp.Mulh, io.b(31), false.B)

  // 將選好的最高位接到原本的 32 bits 左邊，讓兩個運算元都能用 33-bit SInt 表示。
  val aSigned     = Cat(aTop, io.a).asSInt
  val bSigned     = Cat(bTop, io.b).asSInt

  // 兩個 33-bit SInt 相乘會得到 66 bits。.asUInt 保留乘積的位元排列，方便後續切位元。
  // 四種指令共用同一個有號乘法器，取 66-bit 結果的低 64 bits 作為乘積。
  val fullProduct = (aSigned * bSigned).asUInt
  val product     = fullProduct(63, 0)


  // [CA26: Exercise 2.2] One signed multiplier for four instructions
  // Contract: the half of `product` that `op` returns.

  // MUL 取 64-bit 乘積的低 32 bits，MULH、MULHSU 和 MULHU 取高 32 bits。
  // 各指令的有號與無號差異已在乘法前的運算元延伸處理。
  io.result := Mux(io.op === MulOp.Mul, product(31, 0), product(63, 32))
}
