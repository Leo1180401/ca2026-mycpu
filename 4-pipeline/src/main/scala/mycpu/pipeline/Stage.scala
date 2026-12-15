// SPDX-License-Identifier: MIT
// MyCPU is freely redistributable under the MIT License. See the file
// "LICENSE" for information on usage and redistribution of this file.

package mycpu.pipeline

import chisel3._
import mycpu.csrtrap.HpmEvents

/** What a stage register holds: an instruction (`valid`, with `bits`), or a bubble. A bubble
  * carries `bubble`, the hpm event that a cycle counts when this bubble is in the commit stage
  * (MEM) and nothing retires (`HpmEvents`: divider busy, load-use stall, flush bubble, I-side wait
  * or other), so every lost cycle is charged to the reason the bubble was made for (T3-04,
  * BEN-04). With `valid`, `bubble` means nothing.
  */
class Slot[T <: Data](gen: T) extends Bundle {
  val valid  = Bool()
  val bubble = UInt(Stage.eventBits.W)
  val bits   = gen
}

object Slot {

  /** A slot of `bits`: an instruction if `valid`, else a bubble made for event `bubble`. */
  def apply[T <: Data](valid: Bool, bits: T, bubble: UInt): Slot[T] = {
    val s = Wire(new Slot(chiselTypeOf(bits)))
    s.valid  := valid
    s.bubble := bubble
    s.bits   := bits
    s
  }
}

/** The stage registers of the pipeline (T4-01), the bootcamp's `riscv.Stage` (5.6) with a bubble
  * that says why it is one.
  */
object Stage {

  /** The width of an hpm event ID in a [[Slot]]. */
  val eventBits: Int = 4

  /** The event of the bubbles in the registers after reset: the pipeline fills ("other"). */
  def resetEvent: UInt = HpmEvents.Other.U(eventBits.W)

  /** The event of a bubble that a flush made. */
  def flushEvent: UInt = HpmEvents.FlushBubble.U(eventBits.W)

  /** A stage register that takes `next` at a clock edge with `enable`, or a bubble of
    * [[flushEvent]] at a clock edge with `flush`, and otherwise holds what it has. It starts as a
    * bubble of [[resetEvent]], with `bits` 0.
    */
  def apply[T <: Data](next: Slot[T], enable: Bool, flush: Bool): Slot[T] = {
    val empty = Wire(chiselTypeOf(next))
    empty        := 0.U.asTypeOf(empty)
    empty.bubble := resetEvent
    val r = RegInit(empty)
    // [CA26: Exercise 4.1] A stage register with enable and flush
    // Contract: at each clock edge the register takes `next` when `enable` is high, a bubble
    // when `flush` is high, and keeps what it holds when neither is. When both are high, it does
    // what a stall and a cancellation that meet require (work it out in handout §T4.1; `StageSpec`
    // checks it). A flush bubble is counted as a flush (its `bubble` is `flushEvent`). `bits` of
    // a bubble mean nothing (bootcamp 5.6, `Stage`).

    // 4.1 在做的是「管線暫存器的更新規則」，管線暫存器收到控制訊號後，怎麼更新。
    // 例如在 ID 和 EX 之間，r 存的是 EX 目前正在用的指令資料，next 則是 ID 準備交給 EX 的下一份資料。到了時鐘邊緣，Stage 要決定接收 next、留住 r，還是把這一格清成空拍。
    // valid：這一級裡的指令有效嗎?
    // enable 管「這個元件這一拍要不要動作」，允許這個元件在這個 clock 更新?
    // flush：把已經進入管線的指令清掉，「作廢」：把某幾級裡的指令標成無效
    // bubble：管線中插入的空泡，什麼都不做的指令，在管線裡一路往後流，佔一個時間槽，但不產生任何效果。

    when(flush){
      // flush 優先，指令無效。即使 enable 同時為 true，這格也要清成空拍。
      r.valid  := false.B

      // 記下這個bubble(空拍)是 flush 造成的，故標記成 flushEvent，供後續的效能計數使用。
      r.bubble := flushEvent

    // valid 為 false 時，下一階段會把這格視為空拍。
    // bits 可以保留原值。
    }.elsewhen(enable){

      // 到了時鐘邊緣，將上一階段準備好的整份 Slot 存入 r。
      // 若 next 本身就是空拍，它的 bubble 原因也會一起傳下去。
      r        := next
    }

    // flush 和 enable 都為 false 時，暫存器會保留原值。
    r
  }
}
