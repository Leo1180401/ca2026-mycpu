// SPDX-License-Identifier: MIT
// MyCPU is freely redistributable under the MIT License. See the file
// "LICENSE" for information on usage and redistribution of this file.

package mycpu.soc

import chisel3._
import chisel3.util._
import mycpu.common.MemMap

/** One row of the crossbar's region table: the window of a slave (`MemMap`). A window is
  * a power of two in size and aligned to it, as every window of `MemMap` is.
  *
  * @param base
  *   the first address of the window
  * @param size
  *   its size in bytes
  * @param perMaster
  *   the slave has a port of its own for each master (the dual-ported RAM), so the two masters
  *   never wait for each other there; otherwise the slave has one port, which the masters share
  */
case class Region(base: Long, size: Long, perMaster: Boolean = false) {
  require(base >= 0 && size > 0 && base + size <= (1L << 32), f"bad region 0x$base%x + 0x$size%x")
  // the slaves index their window with the low address bits only
  require(
    isPow2(size) && base % size == 0,
    f"region 0x$base%x + 0x$size%x: the size must be a power of two that divides the base"
  )
}

/** One master to `regions.size` slaves: the address decoder of the crossbar ([[Axi4LiteXbar]]).
  *
  * Reads and writes are decoded independently, each from its own address channel. The master may
  * have one read and one write outstanding; a further AR (AW, W) is not taken until the R (B)
  * transfer of the previous one, and may be taken in the very cycle of that transfer. W carries no
  * address, so it follows the AW of its write: it is passed on in a cycle in which `AWVALID` is
  * high or after the AW transfer, never earlier (a master that sends W first waits for its AW).
  *
  * An address in no region is answered here with `DECERR` (spec §A3.4.4): AR, or AW and W, are
  * taken at once, the response comes in the next cycle, read data is 0, and no slave sees
  * anything of it.
  *
  * `VALID`s to the slaves and `READY`s to the master are combinational in the master's `VALID`s
  * and the slaves' `READY`s; a new request also depends on the response transfer that makes room
  * for it. The slaves' `RVALID` and `BVALID` must therefore not depend combinationally on their
  * inputs.
  *
  * @param mutant
  *   a known bug for negative tests: `"no-decerr"` answers an unmapped address with `OKAY`
  */
class Axi4LiteDecoder(regions: Seq[Region], mutant: Option[String] = None) extends Module {
  require(regions.nonEmpty, "the decoder needs at least one region")
  val io = IO(new Bundle {
    val master = Flipped(new Axi4LiteIO)
    val slaves = Vec(regions.size, new Axi4LiteIO)
  })
  private val unmapped_resp = (if (mutant.contains("no-decerr")) Axi4Lite.Resp.Okay else Axi4Lite.Resp.DecErr).U

  /** One-hot: the region that holds `addr` (all low for an unmapped address). */
  private def decode(addr: UInt): Vec[Bool] = VecInit(regions.map(r => MemMap.in(addr, r.base, r.size)))

  // ---- reads
  val r_active = RegInit(false.B)               // an AR was taken and its R has not been
  val r_sel    = Reg(Vec(regions.size, Bool())) // the slave it went to, one-hot
  val r_none   = !r_sel.asUInt.orR              // it went to no slave: answer DECERR
  val ar_hit   = decode(io.master.ar.bits.addr)
  val ar_none  = !ar_hit.asUInt.orR
  val ar_open  = !r_active || io.master.r.fire  // room for a read
  for ((slave, k) <- io.slaves.zipWithIndex) {
    slave.ar.valid := io.master.ar.valid && ar_open && ar_hit(k)
    slave.ar.bits  := io.master.ar.bits
    slave.r.ready  := io.master.r.ready && r_active && r_sel(k)
  }
  when(io.master.ar.fire) {
    r_active := true.B
    r_sel    := ar_hit
  }.elsewhen(io.master.r.fire) {
    r_active := false.B
  }
  // [CA26: Exercise 5.3] The way back, and an address that no slave owns
  // Contract: the master's AR is taken when there is room (`ar_open`) and the slave it addresses
  // takes it. The master's R channel carries the response of the slave that took the outstanding
  // read (`r_active`, `r_sel`), with that slave's `valid` and payload. A read of an address in
  // no region (`ar_none`, remembered in `r_none`) is taken at once, reaches no slave, and is
  // answered here, a cycle later at the earliest, with data 0 and the response `unmapped_resp`
  // (AMBA AXI4-Lite spec §A3.4.4; bootcamp 2.3 for `Mux1H`; handout §T5.3).

  // 5.3 CPU 要讀某個位址，這筆讀取請求能不能在這一拍被接收？(AR -> R 的讀取路徑)
  // ar_hit(k): 這拍提出的讀取位址是否屬於第 k 個裝置。它是一組 one-hot 選擇訊號，每個裝置各有一個 bit。
  // ar_none: 這拍的位址沒有命中任何裝置，也就是 ar_hit 全為 0。
  // ar_open:	現在能不能接一筆新讀取。沒有舊讀取在等，或舊讀取的 R 回覆這拍完成握手，都可以接。
  // r_active:	有一筆 AR 已接收，還在等待讀取回覆。
  // r_sel(k):	已接收的那筆讀取送到了哪個裝置。這是 AR 握手時存下來的 ar_hit。
  // r_none:	已接收的那筆讀取沒有命中任何裝置，接下來要由 Decoder 回 DECERR。

  // 收集所有裝置的 ar.ready，再用 ar_hit 挑出命中裝置的 ar.ready。
  val ar_slave_ready     = Mux1H(ar_hit, io.slaves.map(_.ar.ready))

  // 決定「Decoder 最後能不能接，有空間接新讀取，且目標裝置準備好了，或由 Decoder 自己接下未命中的請求。
  // ar_open 問「Decoder 還有空間追蹤一筆新的讀取嗎？」它要記住已接受的讀取是送去誰那裡，等回覆到達時才能接回來。這份實作一次追蹤一筆讀取，所以只要舊回覆還沒完成，就要先等。
  // ar_none 問「這個位址是不是沒有任何裝置負責？」如果沒有命中，Decoder 會自己接下請求，再回一個 DECERR（位址解碼錯誤）。
  // ar_slave_ready 問「剛才選出的那個裝置，這拍能接嗎？」
  io.master.ar.ready    := ar_open && (ar_none || ar_slave_ready)

  val r_slave_valid      = Mux1H(r_sel, io.slaves.map(_.r.valid))
  io.master.r.valid     := r_active && (r_none || r_slave_valid)

  // 從各裝置的讀取回覆中，選出當初收到這筆請求的裝置所回傳的資料。
  val r_slave_data       = Mux1H(r_sel, io.slaves.map(_.r.bits.data))

  // 位址未命中時，Decoder 的錯誤回覆帶 0。命中時，傳回裝置的資料。
  io.master.r.bits.data := Mux(r_none, 0.U, r_slave_data)

  // 用 r_sel 找到當初收到讀取請求的裝置，取出它的回覆碼。
  val r_slave_resp = Mux1H(r_sel, io.slaves.map(_.r.bits.resp))

  // 位址未命中時，回 Decoder 自己產生的錯誤碼。
  // 位址有命中時，原樣轉送裝置的回覆碼。
  io.master.r.bits.resp := Mux(r_none, unmapped_resp, r_slave_resp)


  // ---- writes: the current write lasts from its first AW or W transfer to its B transfer
  val aw_sent = RegInit(false.B)               // its AW was taken
  val w_sent  = RegInit(false.B)               // its W was taken
  val w_sel   = Reg(Vec(regions.size, Bool())) // the slave its AW went to, one-hot
  val w_none  = !w_sel.asUInt.orR              // its AW went to no slave: answer DECERR
  val aw_hit  = decode(io.master.aw.bits.addr)
  val aw_none = !aw_hit.asUInt.orR
  val aw_open = !aw_sent || io.master.b.fire   // room for an AW
  val w_open  = !w_sent || io.master.b.fire    // room for a W
  // Where a W goes: to the slave of the AW already taken, else to the slave of the AW on offer.
  val routed  = aw_sent && !io.master.b.fire
  val w_known = routed || io.master.aw.valid
  val w_hit   = Mux(routed, w_sel, aw_hit)
  val w_lost  = !w_hit.asUInt.orR // the W goes to no slave
  val b_due   = aw_sent && w_sent
  for ((slave, k) <- io.slaves.zipWithIndex) {
    slave.aw.valid := io.master.aw.valid && aw_open && aw_hit(k)
    slave.aw.bits  := io.master.aw.bits
    slave.w.valid  := io.master.w.valid && w_open && w_known && w_hit(k)
    slave.w.bits   := io.master.w.bits
    slave.b.ready  := io.master.b.ready && b_due && w_sel(k)
  }
  aw_sent := (aw_sent && !io.master.b.fire) || io.master.aw.fire
  w_sent  := (w_sent && !io.master.b.fire) || io.master.w.fire
  when(io.master.aw.fire)(w_sel := aw_hit)
  // [CA26: Exercise 5.3] The way back, and an address that no slave owns
  // Contract: as for reads. AW is taken when there is room (`aw_open`) and its slave takes it; W
  // when there is room (`w_open`), its slave is known (`w_known`, `w_hit`) and that slave takes
  // it. B carries the response of the slave of the current write once both transfers are done
  // (`b_due`, `w_sel`). A write to an address in no region (`aw_none`, `w_lost`, `w_none`) has
  // its AW and W taken at once, reaches no slave, and is answered here with `unmapped_resp`
  // (AMBA AXI4-Lite spec §A3.3.1 and §A3.4.4; handout §T5.3).

  // 寫入位址、資料和回覆要走到同一個裝置，做的是寫入路徑
  // AW(write address):	Master 送出寫入位址
  // W(write Data): 	Master 送出寫入資料和 byte mask
  // B(Write Response): 裝置回傳寫入結果

  // aw_open:	這拍有沒有空間接收一個 AW。若前一筆寫入的 B 在這拍完成握手，也可以同拍接下一筆的 AW。
  // aw_hit: 根據這拍的 AW 位址，選出對應的裝置。
  // aw_none:	這拍的位址沒有命中任何裝置。Decoder 會接下該筆交易，等 AW 和 W 都收齊後再回 DECERR。

  // 依這拍的寫入位址，挑出目標裝置的 AWREADY。
  val aw_slave_ready = Mux1H(aw_hit, io.slaves.map(_.aw.ready))
  // 有空間接 AW 時，命中的請求跟著裝置的 ready，未命中的請求由 Decoder 接下。
  io.master.aw.ready := aw_open && (aw_none || aw_slave_ready)

  // 挑出目標裝置的 WREADY。
  val w_slave_ready  = Mux1H(w_hit, io.slaves.map(_.w.ready))

  // 有空間(w_open)且已知道目的地時(w_known)，w_open &&　w_known，才決定能不能接收這筆寫入資料。
  // W 資料有兩種方式可以被接收，其中一種成立，Decoder 就可以把 w.ready 拉高。
  // 1. w_slave_ready；目標裝置接收，例:RAM。位址命中 RAM，而且 RAM 準備好接收資料，才可以接收裝置
  // 2. w_lost；Decoder 自己接收。位址已知，但沒有命中任何裝置
  // 所以 w_lost || w_slave_ready 可以讀成：「這筆 W 可以由 Decoder 自己接下，或者交給準備好的目標裝置。」
  io.master.w.ready := w_open && w_known && (w_lost || w_slave_ready)

  // 要讓 Master 收到寫入結果
  // 用已記住的 w_sel，取出當初接收寫入的裝置的 B 回覆。
  val b_slave_valid = Mux1H(w_sel, io.slaves.map(_.b.valid))

  // AW 和 W 都已完成握手後，才可以回覆這筆寫入。
  // b_due 是總開關，它等於 aw_sent && w_sent，表示位址和資料都已經收到了。
  io.master.b.valid := b_due && (w_none || b_slave_valid)

  val b_slave_resp  = Mux1H(w_sel, io.slaves.map(_.b.bits.resp))

  // 位址未命中時回 Decoder 的錯誤碼，命中時轉送裝置的回覆碼。
  io.master.b.bits.resp := Mux(w_none, unmapped_resp, b_slave_resp)
}

/** Two masters to one slave, with a fixed priority: `io.high` before `io.low` (the crossbar
  * connects the data master to `high` and the instruction master to `low`, T5-03).
  *
  * Reads and writes are arbitrated independently, so a read of one master and a write of the
  * other can be outstanding together. Per direction the slave has one transaction outstanding; the
  * next one may be passed on in the cycle the response of the previous one is transferred.
  *
  * '''Grant.''' When the slave is free in a direction and both masters ask, `high` gets it and
  * `low` waits; `low` is served when `high` does not ask. A grant is kept once it shows at the
  * slave: an `ARVALID` (or the `AWVALID`/`WVALID` of a write) that the slave has seen stays with
  * that master, payload unchanged, until the transfer (spec §A3.2.1), even if `high` starts to ask
  * in the meantime. A write keeps the slave from the cycle its `AWVALID` shows there to its B
  * transfer; its W is passed on only inside that span, which is what [[Axi4LiteDecoder]] delivers.
  *
  * Like the decoder, the arbiter is combinational from the masters' `VALID`s to the slave and from
  * the slave's `READY`s back, and a new grant depends on the response transfer that frees the
  * slave.
  */
class Axi4LiteArbiter extends Module {
  val io = IO(new Bundle {
    val high  = Flipped(new Axi4LiteIO)
    val low   = Flipped(new Axi4LiteIO)
    val slave = new Axi4LiteIO
  })

  // ---- reads
  val ar_kept  = RegInit(false.B) // ARVALID showed at the slave and was not taken: the grant is kept
  val ar_owner = Reg(Bool())      // ... by `low` (true) or `high` (false)
  val r_busy   = RegInit(false.B) // a read is outstanding at the slave
  val r_owner  = Reg(Bool())      // ... of `low` (true) or `high` (false)
  val ar_open  = !r_busy || io.slave.r.fire
  val ar_low   = Wire(Bool())     // `low` has the AR channel in this cycle
  io.slave.ar.valid := ar_open && Mux(ar_low, io.low.ar.valid, io.high.ar.valid)
  io.slave.ar.bits  := Mux(ar_low, io.low.ar.bits, io.high.ar.bits)
  io.high.ar.ready  := ar_open && !ar_low && io.slave.ar.ready
  io.low.ar.ready   := ar_open && ar_low && io.slave.ar.ready
  // [CA26: Exercise 5.2] The grant
  // Contract: `ar_low` says which master's AR is passed to the slave in this cycle (true: `low`).
  // `high` has priority whenever the choice is open, and `low` gets the channel when `high` does
  // not ask. The choice is not open after a cycle in which the slave saw `ARVALID` and did not
  // take it: the slave must then see the same master's request again. `ar_kept` and `ar_owner`
  // are registers for you to keep what that takes (AMBA AXI4-Lite spec §A3.2.1; bootcamp
  // 3.2_interlude (Decoupled); handout §T5.3).

  // 5.2 決定誰能送出讀取位址，並記住還沒送完的請求
  // 5.1 的 AXI4-Lite Master 負責把 CPU 的請求送上匯流排。
  // 到了 5.2，Arbiter（仲裁器）要決定哪一筆請求能通過。
  // 這顆 CPU 有兩個 Master，一個負責取指令（I-side），一個負責 lw、sw 等資料存取（D-side）。
  // 當兩邊同時要用同一個共用裝置的讀取通道時，就需要做選擇。
  // 假設 CPU 的 取指端想從 Boot ROM 讀下一條指令，資料端也想用 lw 從同一塊 ROM 讀資料。
  // 兩邊共用同一條 AR（Read Address，讀取位址）通道，所以仲裁器（Arbiter）每拍要決定把誰的讀取位址接到 ROM。


  // io.high: 資料端 D-side。可以重新選擇時，它有優先權。
  // io.low: 指令端 I-side。
  // io.slave: 仲裁器後面的共用裝置，例如 Boot ROM。
  // ar_low: 這一拍選誰。true 選 low，false 選 high。
  // ar_kept: 上一拍選好後，裝置是否還沒接收 AR？ 若是，這一拍要保留原本的選擇。
  // ar_owner: 被保留的 AR 屬於誰。true 記 low，false 記 high。
  // ar_open: 裝置的讀取通道有沒有空間接新的 AR。沒有在途讀取，或舊的 R 回覆這拍完成握手時，才有空間。

  // 決定這拍選誰，有保留的 AR 就沿用原本的 Master，否則資料端有請求時優先選資料端。
  // ar_kept = true，代表上一拍送到裝置端的位址還沒被接收。直接讀 ar_owner，延續同一個 Master。
  // ar_kept = false，可以按優先權選。high.ar.valid = true 時，反相後得到 ar_low = false，所以選資料端。資料端沒有提出請求時，選取指端。
  ar_low  := Mux(ar_kept, ar_owner, Mux(io.high.ar.valid, false.B, true.B))

  // 這拍裝置已看到有效的讀取位址，但尚未接收(還沒ready)，下拍要保留同一個 Master。
  // ar_stalled 看的是 io.slave.ar 裝置端。只有裝置端 valid = 1、ready = 0 時，才代表有一筆送出去的位址還在等。
  // 若 valid = 0，當拍沒有位址送到裝置端。
  val ar_stalled = io.slave.ar.valid && !io.slave.ar.ready

  // ar_kept := ar_stalled 讓 ar_kept 在下一個時鐘邊緣記下等待狀態。
  // 等到 valid = 1、ready = 1 握手成功時，ar_stalled 變成 false，下一拍就解除保留。
  ar_kept := ar_stalled

  // 記下這拍選到的 Master，讓下一拍繼續送同一筆 AR。
  // when(ar_kept) 讀到的是暫存器裡上一拍留下的結果，讓 ar_owner 在同一個時鐘邊緣記下 ar_low。這樣下一拍同時知道要保留和要保留誰。
  when(ar_stalled){
    ar_owner := ar_low
  }

  when(io.slave.ar.fire) {
    r_busy  := true.B
    r_owner := ar_low
  }.elsewhen(io.slave.r.fire) {
    r_busy := false.B
  }
  io.high.r.valid  := io.slave.r.valid && r_busy && !r_owner
  io.low.r.valid   := io.slave.r.valid && r_busy && r_owner
  io.high.r.bits   := io.slave.r.bits
  io.low.r.bits    := io.slave.r.bits
  io.slave.r.ready := r_busy && Mux(r_owner, io.low.r.ready, io.high.r.ready)

  // ---- writes: a write holds the slave from the cycle its AWVALID shows there to its B transfer
  val w_held   = RegInit(false.B)               // a write holds the slave
  val w_owner  = Reg(Bool())                    // ... of `low` (true) or `high` (false)
  val aw_done  = Reg(Bool())                    // its AW was taken
  val w_done   = Reg(Bool())                    // its W was taken
  val b_due    = w_held && aw_done && w_done
  val w_free   = !w_held || io.slave.b.fire
  val w_low    = Wire(Bool())                   // `low` has AW and W in this cycle
  val aw_valid = Mux(w_low, io.low.aw.valid, io.high.aw.valid)
  val w_valid  = Mux(w_low, io.low.w.valid, io.high.w.valid)
  val aw_go    = w_free || !aw_done             // the write's AW is still to be passed on
  val w_go     = Mux(w_free, aw_valid, !w_done) // and its W, once the write has begun
  io.slave.aw.valid := aw_valid && aw_go
  io.slave.aw.bits  := Mux(w_low, io.low.aw.bits, io.high.aw.bits)
  io.slave.w.valid  := w_valid && w_go
  io.slave.w.bits   := Mux(w_low, io.low.w.bits, io.high.w.bits)
  io.high.aw.ready  := !w_low && aw_go && io.slave.aw.ready
  io.low.aw.ready   := w_low && aw_go && io.slave.aw.ready
  io.high.w.ready   := !w_low && w_go && io.slave.w.ready
  io.low.w.ready    := w_low && w_go && io.slave.w.ready
  aw_done           := (aw_done && !w_free) || io.slave.aw.fire
  w_done            := (w_done && !w_free) || io.slave.w.fire
  // [CA26: Exercise 5.2] The grant
  // Contract: `w_low` says which master's AW and W are passed to the slave in this cycle (true:
  // `low`). A write holds the slave from the cycle its `AWVALID` shows there (`aw_valid`) until
  // its B transfer; `w_free` is high in a cycle in which no write holds it or that B transfer
  // happens, and the choice is then open, made from the masters' `AWVALID` as for reads.
  // Otherwise it is the holding write's master. `w_held` and `w_owner` are registers for you to
  // keep that in; `b_due` and `w_free` read them (handout §T5.3).

  // w_low: 這拍把 AW 和 W 接給誰。true 選 low，false 選 high。
  // w_held:	是否有一筆寫入已經占用裝置的寫入通道。
  // w_owner: 暫存占用通道的 Master。true 代表 low。
  // w_free:	這拍能不能選新的 Master。沒有寫入占用，或上一筆的 B 回覆這拍完成握手，就可以選。
  // aw_valid:	目前選到的 Master 有沒有提出有效的寫入位址。

  // w_free = true 時，可以選下一筆寫入。只要 high 提出有效的 AW，!io.high.aw.valid 就是 false，因此選 high。
  // w_free = false 時，舊交易還占用通道，AW 和 W 都繼續接給 w_owner 記住的那一方。
  w_low := Mux(w_free, !io.high.aw.valid, w_owner)

  // 舊寫入仍占用裝置(!w_free)，或這拍開始一筆新寫入，下拍都要保持占用。
  w_held := !w_free || (w_free && aw_valid)

  // 可以接新寫入，而且選中的 Master 已提出 AW，就記下它是誰。
  // w_free && aw_valid 表示這拍開始送新寫入的位址。
  // 即使裝置的 AWREADY = 0，也要在這拍記下 w_owner，因為下一拍必須繼續送同一個 Master 的位址。
  // 交易占用期間，w_low 會沿用 w_owner，所以值不會改變。
  when(w_free && aw_valid){
    w_owner := w_low
  }
  io.high.b.valid  := io.slave.b.valid && b_due && !w_owner
  io.low.b.valid   := io.slave.b.valid && b_due && w_owner
  io.high.b.bits   := io.slave.b.bits
  io.low.b.bits    := io.slave.b.bits
  io.slave.b.ready := b_due && Mux(w_owner, io.low.b.ready, io.high.b.ready)
}

/** The interconnect of the SoC (T5-03): the instruction master `io.i` and the data master `io.d`
  * to the slaves of a region table.
  *
  * Each master has an [[Axi4LiteDecoder]]; each shared slave has an [[Axi4LiteArbiter]] with the
  * data master on its `high` side. So:
  *   - accesses of the two masters to different slaves, or to a `perMaster` slave, proceed in
  *     parallel and never wait for each other;
  *   - when both want the same shared slave in the same direction, D wins and I waits; I is served
  *     when D does not ask (D does not starve I as long as D is idle on that slave now and then);
  *     an I request that the slave has already seen is finished first;
  *   - reads and writes are decoded and arbitrated independently;
  *   - an address in no region is answered with `DECERR` and reaches no slave.
  *
  * The crossbar adds no cycle: a request reaches its slave in the cycle the master raises
  * `VALID`, and the response reaches the master in the cycle the slave raises it. Its
  * combinational paths are those of the decoder and the arbiter; the slaves' `RVALID` and `BVALID`
  * must come from registers.
  *
  * '''Slave ports.''' `io.slaves` has one port per shared region and two per `perMaster` region
  * (I, then D), in table order; `Axi4LiteXbar.port` gives the index.
  *
  * @param regions
  *   the region table (they must not overlap)
  * @param mutant
  *   a known bug for negative tests, see [[Axi4LiteDecoder]]
  */
class Axi4LiteXbar(regions: Seq[Region], mutant: Option[String] = None) extends Module {
  require(mutant.forall(Axi4LiteXbar.mutants.contains), s"unknown mutant $mutant")
  for (Seq(a, b) <- regions.sortBy(_.base).sliding(2))
    require(a.base + a.size <= b.base, f"the regions at 0x${a.base}%08x and 0x${b.base}%08x overlap")
  val io = IO(new Bundle {
    val i      = Flipped(new Axi4LiteIO)
    val d      = Flipped(new Axi4LiteIO)
    val slaves = Vec(Axi4LiteXbar.ports(regions), new Axi4LiteIO)
  })

  val i_decoder = Module(new Axi4LiteDecoder(regions, mutant))
  val d_decoder = Module(new Axi4LiteDecoder(regions, mutant))
  i_decoder.io.master <> io.i
  d_decoder.io.master <> io.d
  for ((region, k) <- regions.zipWithIndex) {
    if (region.perMaster) {
      io.slaves(Axi4LiteXbar.port(regions, k, Axi4LiteXbar.I)) <> i_decoder.io.slaves(k)
      io.slaves(Axi4LiteXbar.port(regions, k, Axi4LiteXbar.D)) <> d_decoder.io.slaves(k)
    } else {
      val arbiter = Module(new Axi4LiteArbiter)
      arbiter.io.high <> d_decoder.io.slaves(k)
      arbiter.io.low <> i_decoder.io.slaves(k)
      io.slaves(Axi4LiteXbar.port(regions, k)) <> arbiter.io.slave
    }
  }
}

/** The port layout and the mutants of [[Axi4LiteXbar]]. */
object Axi4LiteXbar {

  /** The mutants `Axi4LiteXbar` can be built with (negative tests only). */
  val mutants: Set[String] = Set("no-decerr")

  /** The masters, as the `master` argument of [[port]]. */
  val I = 0
  val D = 1

  /** How many slave ports the crossbar of `regions` has. */
  def ports(regions: Seq[Region]): Int = regions.map(r => if (r.perMaster) 2 else 1).sum

  /** The index in `io.slaves` of the port of region `index` (for a `perMaster` region: of the
    * port that belongs to `master`, [[I]] or [[D]]).
    */
  def port(regions: Seq[Region], index: Int, master: Int = I): Int = {
    require(master == I || master == D, s"no master $master")
    ports(regions.take(index)) + (if (regions(index).perMaster) master else 0)
  }
}
