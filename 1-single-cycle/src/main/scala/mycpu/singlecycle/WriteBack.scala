// SPDX-License-Identifier: MIT
// MyCPU is freely redistributable under the MIT License. See the file
// "LICENSE" for information on usage and redistribution of this file.

package mycpu.singlecycle

import chisel3._
import chisel3.util._

/** Write-back: the value an instruction writes to `rd`, and whether it writes at all.
  *
  *   - `commit`: the instruction completes in this cycle and does not halt the core.
  *   - `rd_write`, `rd`, `rd_source`: from decode.
  *   - `reg_wen`, `reg_wdata`: the register file's write port (the address is `rd`).
  *   - `retire_rd`, `retire_value`: the retire record's view of the write (`TrapRetire.rd` and
  *     `rdValue`): register 0 and value 0 when no register changes.
  */
class WriteBack extends Module {
  val io = IO(new Bundle {
    val commit       = Input(Bool())
    val rd_write     = Input(Bool())
    val rd           = Input(UInt(5.W))
    val rd_source    = Input(RdSource())
    val alu_result   = Input(UInt(32.W))
    val load_value   = Input(UInt(32.W))
    val pc_plus4     = Input(UInt(32.W))
    val reg_wen      = Output(Bool())
    val reg_wdata    = Output(UInt(32.W))
    val retire_rd    = Output(UInt(5.W))
    val retire_value = Output(UInt(32.W))
  })

  // [CA26: Exercise 1.8] The write-back value, and when a register really changes
  // Contract: `value` is what the instruction computes for rd, by `rd_source`. `changes` is true
  // exactly in a cycle in which the architectural state of some register changes because of
  // this instruction, and the retire record below reports that change (bootcamp 5.4; handout
  // §T1.2 and §T1.7).

  // WriteBack 分成兩線，是因為CPU即使已經算出資料，這條指令也可能還在等記憶體，或者根本沒有暫存器需要寫回

  // "val": 同一個寫入阜，要接哪一種結果? Register File 的寫入埠一次只接收一個值。不同指令的結果卻來自不同地方，所以 Decoder 用 io.rd_source 告訴 MuxLookup 該選哪一路。
  val value = MuxLookup(io.rd_source, 0.U(32.W))(Seq(
    RdSource.Alu  -> io.alu_result,
    RdSource.Load -> io.load_value,
    RdSource.Link -> io.pc_plus4
  ))

  //MuxLookup 做完選擇後，`io.reg_wdata := value` 就把這個結果接到 Register File 的寫入資料線。

  // changes 決定「這拍能不能寫」。同一條 lw 若還在等記憶體，"commit = false"，所以寫入不會生效。等它正常完成，且目的地不是 x0，才會開啟寫入。
  // io.commit 問「這條指令正常完成了嗎？」例如 lw 還在等回覆時，先關閉寫入，避免把尚未有效的資料存進暫存器。
  // io.rd_write 問「這種指令有暫存器結果嗎？」例如 sw 可以正常完成，但它的效果是寫入記憶體。
  // io.rd =/= 0.U 問「目的暫存器的編號是不是非零？」RISC-V 的 x0 固定為零，所以 jal x0, target 仍會跳轉，但不會寫入暫存器。反過來，把數值 0 寫進 x5 是合法的，因為這裡比的是暫存器編號。
  val changes = io.commit && io.rd_write && (io.rd =/= 0.U)

  // io.reg_wen := changes 用這個判斷控制實際寫入。
  // 下面兩條 retire 接線也用同一個 changes：有寫回就記下目的暫存器與寫入值，沒有寫回就用 rd = 0、rdValue = 0 表示。這樣測試看到的紀錄，會和 Register File 實際發生的寫入一致。

  io.reg_wen      := changes
  io.reg_wdata    := value
  io.retire_rd    := Mux(changes, io.rd, 0.U)
  io.retire_value := Mux(changes, value, 0.U)
}
