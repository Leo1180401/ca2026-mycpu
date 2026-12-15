// SPDX-License-Identifier: MIT
// MyCPU is freely redistributable under the MIT License. See the file
// "LICENSE" for information on usage and redistribution of this file.

package mycpu.pipeline

import chisel3._
import chisel3.util._
import mycpu.csrtrap.HpmEvents

/** An instruction as the fetch unit hands it to ID: its pc, its word (0 if the fetch failed) and
  * whether the instruction memory answered with an error (an instruction access fault, T3-02).
  */
class FetchedInst extends Bundle {
  val pc    = UInt(32.W)
  val inst  = UInt(32.W)
  val fault = Bool()
}

/** The fetch stage (IF) of the pipeline, for an instruction memory of any latency (T4-06).
  *
  * '''The port''' is the bootcamp's `riscv.MemPort`, used as a `Decoupled` request and a `Valid`
  * response: a request is accepted in a cycle with `req.valid` and `req.ready` (`req.fire`), and
  * its response comes in that cycle or in any later one, in the order of the requests (latency 0 is
  * a response in the cycle of `req.fire`). The unit asks for the words at `pc`, `pc + 4`, ... one
  * request per cycle, and keeps the words that come back, in order, in a queue whose head is the
  * instruction in ID (`deq`; ID takes it with `deq.ready`).
  *
  * Rules the unit keeps:
  *   - `req.valid` and `req.bits` depend on registers only, never on `resp` (nor on `redirect`): a
  *     request sent in the cycle of a redirect is on the old path and is dropped like the others;
  *   - it has at most `depth` instructions requested and not yet handed to ID: the requests in
  *     flight plus the queue's entries, so a response always finds room in the queue;
  *   - a request cannot be taken back once it is accepted. A redirect (`redirect.valid`)
  *     therefore leaves every request in flight counted, and the unit drops each of their
  *     responses when it arrives, before it keeps a response again; it empties the queue in the
  *     same cycle, and the next request is for `redirect.bits`. A request that was not accepted
  *     yet is simply not made again (an instruction fetch has no side effect).
  *
  * `expected_pc` is the pc of the next response that will be kept: the instruction after the last
  * one in the queue, and after a redirect its target. `gap` is the hpm event of the bubble that ID
  * passes on while the queue is empty: in the cycle after a redirect a flush bubble (the refetch
  * cannot have arrived yet), otherwise an I-side wait (from reset: "other").
  *
  * @param resetPc
  *   the first pc fetched
  * @param depth
  *   the most instructions requested and not yet handed to ID
  */
class Fetch(resetPc: Long, depth: Int) extends Module {
  require(depth >= 1, "the fetch unit needs room for one instruction")
  val io = IO(new Bundle {
    val imem        = new riscv.MemPort
    val active      = Input(Bool())
    val redirect    = Input(Valid(UInt(32.W)))
    val deq         = Decoupled(new FetchedInst)
    val expected_pc = Output(UInt(32.W))
    val gap         = Output(UInt(Stage.eventBits.W))
  })

  val countBits   = log2Ceil(depth + 1)
  val queue       = Module(new Queue(new FetchedInst, depth, hasFlush = true))
  val pc          = RegInit(resetPc.U(32.W))  // the address of the next request
  val expected_pc = RegInit(resetPc.U(32.W))  // the pc of the next response kept
  val outstanding = RegInit(0.U(countBits.W)) // requests accepted whose responses have not come
  val dropping    = RegInit(0.U(countBits.W)) // how many of those are dropped when they come
  val gap         = RegInit(Stage.resetEvent)

  val req  = io.imem.req
  val resp = io.imem.resp
  req.bits.addr  := pc
  req.bits.wdata := 0.U
  req.bits.wstrb := 0.U

  val flush     = io.redirect.valid       // what was requested or fetched before it is dropped
  val keep      = Wire(Bool())            // the response of this cycle goes into the queue
  val in_flight = Wire(UInt(countBits.W)) // requests in flight after this cycle

  // [CA26: Exercise 4.8] A fetch unit for a memory of any latency
  // Contract: drive `req.valid` and `keep`, and update `pc`, `expected_pc`, `outstanding` and
  // `dropping`, so that the unit keeps the rules of this class's comment: the number of
  // instructions requested and not yet handed to ID never exceeds `depth` (`queue.io.count` is
  // the queue's part of it), a request is never made from a combinational function of the
  // response port, and after a redirect exactly the responses of the requests accepted up to and
  // including that cycle are dropped, whenever they arrive. Responses come in the order of the
  // requests (handout §T4.6; bootcamp 2.6 for `Decoupled`).

  // 4.8 把 IF 做成一個能預取、等待回覆，而且跳轉後能辨認舊回覆的單元。 它要解決兩個問題：
  // 1. 記憶體可能晚幾拍才回覆。 IF 可以先提出後續的取指請求，但要替每一筆回覆預留空間。
  // 2. 等待期間，CPU 可能改變取指方向。 4.3 會通知 IF 重新取指。4.8 要清掉已經抓回來的舊指令，也要處理那些已送出、還在路上的舊請求。

  // 佇列裡已經有的指令，加上已接受、尚未回覆的取指請求。
  // 每筆在途請求都要預留一格，確保回覆到達時放得下。
  // +& 保留加法的進位，讓總數能正確和 depth 比較。
  val used                 = outstanding +& queue.io.count

  // CPU 允許取指，且至少還有一格可以預留，才提出新請求。
  // 用這拍開始時的計數判斷，讓 req.valid 獨立於當拍的記憶體回覆。
  req.valid               := io.active && (used < depth.U)

  // 從目前的 outstanding 算出這拍結束後還有幾筆請求在等。
  // req.fire 表示新請求被接受，要加 1；resp.valid 表示收到回覆，要減 1。
  // .asUInt 把 Bool 轉成 0 或 1。如果兩件事同拍發生，總數維持不變。
  // 即使回覆屬於舊路徑、稍後會被丟掉，收到時仍要從在途計數扣除。
  // 計算本拍結束後，還有多少筆請求尚未收到回覆。
  in_flight := outstanding + req.fire.asUInt - resp.valid.asUInt

  // 記憶體有回覆、沒有重新取指，而且沒有舊路徑的回覆待丟棄，
  // 才能將本次回覆放入 Queue，交給後面的 ID 階段。
  keep := resp.valid && !flush && (dropping === 0.U)

  // 將本拍計算出的在途請求數量，保存到下一拍。
  outstanding := in_flight

  // 如果發生跳轉、Trap、MRET 或 fence.i，
  // 需要重新指定取指位址，並處理舊路徑的請求。
  when(flush) {

    // 下一次取指從新的目標位址開始。
    pc := io.redirect.bits

    // 下一筆應該保留的指令也屬於新的目標位址。
    expected_pc := io.redirect.bits

    // 本拍結束後仍在途的請求全部屬於舊路徑，
    // 未來收到這些回覆時必須依序丟棄。
    dropping := in_flight

  }.otherwise {

    // 只有記憶體真正接受取指請求，才前進到下一個位址。
    when(req.fire) {
      pc := pc + 4.U
    }

    // 只有成功保留一筆有效回覆，
    // 才更新下一筆有效回覆所對應的位址。
    when(keep) {
      expected_pc := expected_pc + 4.U
    }

    // 如果還有舊路徑的回覆需要丟棄，
    // 每收到一筆，就將剩餘數量減一。
    when(resp.valid && (dropping =/= 0.U)) {
      dropping := dropping - 1.U
    }
  }


  queue.io.enq.valid      := keep
  queue.io.enq.bits.pc    := expected_pc
  queue.io.enq.bits.fault := resp.bits.error
  queue.io.enq.bits.inst  := Mux(resp.bits.error, 0.U, resp.bits.rdata)
  queue.io.flush.get      := flush
  // the head is on the old path in a cycle with `flush`; the core flushes ID itself then
  io.deq <> queue.io.deq

  gap            := Mux(flush, Stage.flushEvent, HpmEvents.InstructionWait.U)
  io.gap         := gap
  io.expected_pc := expected_pc

  assert(!keep || queue.io.enq.ready, "a fetched instruction found no room in the queue")
  assert(!resp.valid || outstanding =/= 0.U || req.fire, "a response without a request")
}
