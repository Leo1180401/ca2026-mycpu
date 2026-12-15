// SPDX-License-Identifier: MIT
// MyCPU is freely redistributable under the MIT License. See the file
// "LICENSE" for information on usage and redistribution of this file.

package mycpu.soc

import chisel3._
import chisel3.util._

/** An AXI4-Lite protocol checker (T5-02): it watches one interface, drives nothing and stops the
  * simulation with a Chisel `assert` at the first violation. It is instantiated on every master
  * and slave interface in simulation; the assertions are verification-layer code and disappear
  * from a synthesis build.
  *
  * Rules, per channel (AW, W, B, AR, R; AMBA AXI4-Lite spec §A3.2.1):
  *   1. `VALID` stays high until `READY`: after a cycle with `VALID && !READY`, `VALID` is high.
  *   1. The payload is stable while `VALID && !READY`.
  *
  * Rules between channels (§A3.3.1), by counting transfers:
  *   1. No R without AR: `RVALID` is high only when more AR transfers than R transfers happened in
  *      earlier cycles.
  *   1. No B without a complete write: `BVALID` is high only when more AW transfers and more W
  *      transfers than B transfers happened in earlier cycles (the k-th B follows both the k-th AW
  *      and the k-th W).
  *   1. At most `maxOutstanding` transactions are outstanding at the end of any cycle, and at most
  *      one read and one write: reads that had their AR transfer and not their R transfer, plus
  *      writes that had an AW or a W transfer and not their B transfer. A request transfer in the
  *      cycle of a response transfer replaces it, so a master that starts a transaction in the
  *      cycle the previous one ends has one outstanding.
  *
  * "Earlier cycles" means a response in the cycle of its own request is a violation: a slave's
  * outputs do not depend combinationally on its inputs. Responses in order need no rule of their
  * own: AXI4-Lite has no IDs, so the k-th response on a channel is by definition the answer to the
  * k-th request, and the counting rules above are all a monitor can see of it; that the k-th
  * response carries the k-th request's data is checked against a memory model by the specs.
  *
  * @param maxOutstanding
  *   the bound of rule 5, 1 or 2: 1 on the interface of an [[Axi4LiteMaster]], 2 on a slave port
  *   that both masters reach (a read of one and a write of the other; never two reads or two
  *   writes, since the arbiter passes one transaction per direction)
  */
class Axi4LiteChecker(maxOutstanding: Int = 1) extends Module {
  require(maxOutstanding == 1 || maxOutstanding == 2, "one transaction, or one read and one write")
  val io = IO(new Bundle {
    val axi = Input(new Axi4LiteIO)
  })

  // [CA26: Exercise 5.5] Find the bug: the protocol checker
  // Contract: the checker fires in exactly the cycles that break a rule of this class's
  // description, on any interface it watches: a checker that is wrong blames a correct design, or
  // lets a wrong one pass (AMBA AXI4-Lite spec §A3.2.1, "Handshake process", and §A3.3.1;
  // bootcamp 2.4, sequential logic; handout §T5.2). The code of this class compiles, but one line
  // of it is wrong: find it with the specs and a waveform, fix it, and explain the fix in your
  // report (which run showed it, in which cycle and signal, and why the fix is right).

  // VALID 要維持：你已經說「我有東西要送」，對方還沒收，就要繼續舉著 valid。
  // 傳送內容要穩定：等待期間，地址、資料或回覆碼都要維持原值，直到握手完成。
  // R 必須有先前的 AR：有讀取位址完成握手，之後才會有對應的讀取回覆。
  // B 必須有先前的 AW 和 W：寫入位址和寫入資料都已經被接收，之後才能回覆寫入結果。
  // 在途交易數不能超過上限：已經開始、還沒完成回覆的交易，要按這個介面允許的數量來追蹤。

  // name："通道名稱，例如 "AW"，用在錯誤訊息裡。"
  // channel：現在正在檢查的通道，裡面有 valid、ready 和 bits。
  // channel.bits：這條通道正在傳的內容。AW 是位址，W 是資料與遮罩，B 是回覆碼。
  // waiting：上一拍有沒有 valid = 1、ready = 0。因為用了 RegNext，這拍讀到的是上拍的狀態。
  // stable：這拍是否符合「等待時內容要穩定」的規則。若上拍在等，這拍的 bits 就要等於上拍的 bits。

  // reads：已收到 AR，還沒完成 R 回覆的筆數；AR.fire 時增加，R.fire 時減少
  // addresses：已收到 AW，還沒完成 B 回覆的筆數；AW.fire 時增加，B.fire 時減少
  // datas：已收到 W，還沒完成 B 回覆的筆數；W.fire 時增加，B.fire 時減少

  /** Rules 1 and 2 on one channel. */
  private def handshake[T <: Data](name: String, channel: DecoupledIO[T]): Unit = {
    val waiting = RegNext(channel.valid && !channel.ready, false.B)
    assert(!waiting || channel.valid, s"AXI4-Lite: ${name}VALID fell before ${name}READY")
    val stable = !waiting || channel.bits.asUInt === RegNext(channel.bits.asUInt)
    assert(stable, s"AXI4-Lite: the $name payload changed while ${name}VALID waited for ${name}READY")
  }
  handshake("AW", io.axi.aw)
  handshake("W", io.axi.w)
  handshake("B", io.axi.b)
  handshake("AR", io.axi.ar)
  handshake("R", io.axi.r)

  // Transfers that still wait for their response; one more bit than the bound needs, so a count
  // that breaks rule 5 is still exact in the cycle the assertion reports it.
  private val width = log2Ceil(maxOutstanding + 2) + 1
  val reads         = RegInit(0.U(width.W)) // AR transfers without their R
  val addresses     = RegInit(0.U(width.W)) // AW transfers without their B
  val datas         = RegInit(0.U(width.W)) // W transfers without their B

  assert(!io.axi.r.valid || reads =/= 0.U, "AXI4-Lite: RVALID without an earlier AR transfer")
  assert(
    !io.axi.b.valid || (addresses =/= 0.U && datas =/= 0.U),
    "AXI4-Lite: BVALID before both the AW and the W transfer of the write"
  )

  // A response that answers nothing is reported above and not counted, so it is the only report.
  val r_counted      = io.axi.r.fire && reads =/= 0.U
  val b_fire         = io.axi.b.fire
  val reads_next     = reads + io.axi.ar.fire - r_counted
  val addresses_next = addresses + io.axi.aw.fire - (b_fire && addresses =/= 0.U)

  // val datas_next = datas + io.axi.w.fire - (io.axi.b.valid && datas =/= 0.U)
  // 原本看到 BVALID 就扣，導致 B 等到下一拍時，檢查器找不到先前的 W 紀錄。改用 b_fire 後，會等到 Master 真正接收 B，才把這筆交易從計數裡移除。
  // datas 記錄已完成 W 握手、但尚未完成 B 回覆的筆數。
  // BVALID 為 1、BREADY 為 0 時，回覆仍在等待，要保留這筆 W 的紀錄。
  // 等 B 完成握手後，才和 addresses 一樣扣掉對應的在途紀錄。
  val datas_next = datas + io.axi.w.fire - (b_fire && datas =/= 0.U)
  reads     := reads_next
  addresses := addresses_next
  datas     := datas_next
  val writes_next = Mux(addresses_next > datas_next, addresses_next, datas_next)
  // A bound of 1 is one transaction of either kind; a bound of 2 is one read and one write, which
  // is the total of 2 as well.
  if (maxOutstanding == 1) {
    assert(reads_next +& writes_next <= 1.U, "AXI4-Lite: more than 1 transaction(s) outstanding")
  } else {
    assert(reads_next <= 1.U, "AXI4-Lite: more than one read outstanding")
    assert(writes_next <= 1.U, "AXI4-Lite: more than one write outstanding")
  }
}

/** Builds checkers. */
object Axi4LiteChecker {

  /** Puts a checker on `axi`, an interface of the module being built (of either direction), and
    * returns it.
    */
  def apply(axi: Axi4LiteIO, maxOutstanding: Int = 1): Axi4LiteChecker = {
    val checker = Module(new Axi4LiteChecker(maxOutstanding))
    checker.io.axi :#= axi
    checker
  }

  /** A checker on every slave port `slaves` of the crossbar of `regions`: a bound of 2 on a shared
    * port (one read and one write, which may belong to different masters), `own` on a port that
    * belongs to one master (1 behind an [[Axi4LiteMaster]], 2 behind a raw master that may hold a
    * read and a write at once).
    */
  def onSlaves(regions: Seq[Region], slaves: Vec[Axi4LiteIO], own: Int = 1): Unit =
    for ((region, k) <- regions.zipWithIndex) {
      if (region.perMaster) {
        apply(slaves(Axi4LiteXbar.port(regions, k, Axi4LiteXbar.I)), own)
        apply(slaves(Axi4LiteXbar.port(regions, k, Axi4LiteXbar.D)), own)
      } else apply(slaves(Axi4LiteXbar.port(regions, k)), 2)
    }
}
