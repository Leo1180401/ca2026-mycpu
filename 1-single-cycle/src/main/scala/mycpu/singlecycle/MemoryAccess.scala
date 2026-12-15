// SPDX-License-Identifier: MIT
// MyCPU is freely redistributable under the MIT License. See the file
// "LICENSE" for information on usage and redistribution of this file.

package mycpu.singlecycle

import chisel3._
import chisel3.util._

/** Memory access: turns a load or store into a request on the data port and takes the answer.
  *
  * The data port is the bootcamp's `riscv.MemPort`: word-aligned addresses, one write strobe per
  * byte of the word, little-endian. A device may answer in the cycle of the request (the RAM
  * does) or later (the UART holds a write while its transmit FIFO is full); the request must be
  * held, unchanged, until `resp.valid`. A device acts on every request it answers, so a request
  * that should not be on the port writes memory, pops a FIFO or ends the simulation.
  *
  *   - `enable`: the core is running and has an instruction in this cycle.
  *   - `load`, `store`, `funct3`: from decode; `funct3` gives the size and, for loads, the
  *     extension.
  *   - `addr`: the byte address (from the ALU); `store_data`: register rs2.
  *   - `misaligned`: the instruction raises the ISA's address-misaligned exception of a load or
  *     store. This core halts on it (from T3 on it is a trap), and the access is not made.
  *   - `access`: the instruction has an access to make on the data port.
  *   - `done`: the instruction has nothing left to wait for on the data port.
  *   - `fault`: the access was answered, with an error (no device at that address).
  *   - `load_value`: the loaded value, extended to 32 bits (`riscv.LoadExtend`, bootcamp 5.4).
  *   - `access_bytes`, `access_data`: the retire record's view of the access (`TrapRetire.mem`):
  *     its size in bytes, and just the bytes of the access, starting at bit 0 with zeros above
  *     them: the bytes of rs2 that a store writes, or the bytes a load reads.
  */
class MemoryAccess extends Module {
  val io = IO(new Bundle {
    val enable       = Input(Bool())
    val load         = Input(Bool())
    val store        = Input(Bool())
    val funct3       = Input(UInt(3.W))
    val addr         = Input(UInt(32.W))
    val store_data   = Input(UInt(32.W))
    val dmem         = new riscv.MemPort
    val misaligned   = Output(Bool())
    val access       = Output(Bool())
    val done         = Output(Bool())
    val fault        = Output(Bool())
    val load_value   = Output(UInt(32.W))
    val access_bytes = Output(UInt(3.W))
    val access_data  = Output(UInt(32.W))
  })

  val size   = io.funct3(1, 0)     // 0: a byte, 1: a halfword, 2: a word
  val bytes  = (1.U << size)(2, 0) // 實際的Byte數，"1 << size"把編碼換成1, 2 or 4，最後的(2,0)取低三位，夠表示這三個數
  val offset = io.addr(1, 0)       // 是目標在word內的位置。the byte lane of the first byte

  // 1 byte: lb/sb；可以任意對其在任一byte "offset"都可以
  // 2 byte: lh/sh；只能對其在ofset 0、2 的位製，最低位offset(0)必須是0(因為half的位址必須是2的倍數，offset(0)必定為0)，如果是1那就是未對齊
  // 4 byte: lw/sw；只能對其在offset 0 的地方，最低兩位都必須是0，因為 word 的位址必須是 4 的倍數，所以最低兩個位元必須是00

  // The four byte lanes of the data port, lane 0 at bits 7..0: whether a store writes the lane,
  // and the byte it puts there.
  val rs2_bytes   = VecInit.tabulate(4)(i => io.store_data(8 * i + 7, 8 * i))
  val lane_strobe = Wire(Vec(4, Bool()))
  val lane_data   = Wire(Vec(4, UInt(8.W)))
  io.dmem.req.bits.addr  := io.addr(31, 2) ## 0.U(2.W)
  io.dmem.req.bits.wstrb := lane_strobe.asUInt
  io.dmem.req.bits.wdata := lane_data.asUInt

  // [CA26: Exercise 1.5] Alignment, and the byte lanes of a store
  // Contract: `misaligned` as the Unprivileged spec defines it for the address and size of a load
  // or store ("Load and Store Instructions"). A store writes its 1, 2 or 4 bytes, the low byte of
  // rs2 first, to consecutive byte addresses from `addr` on, all in the word that the port
  // addresses: `lane_strobe(i)` says whether lane i of that word is written, and `lane_data(i)`
  // is the byte that goes there. A lane that is not written may carry anything. A load writes no
  // lane, which is what makes its request a read (`riscv.MemReq`; bootcamp 2.8; handout §T1.4).

  // badAlignment 檢查 halfword(size = 1) 或 word(size = 2) 的位址條件
  // byte必定會對齊，half最低位元必定為0(因為2的倍數)，word最低兩位元必定為00(因為位址為4的倍數)
  val badAlignment =
    ((size === 1.U) && offset(0)) ||
    ((size === 2.U) && (offset =/= 0.U))

  // 只有load或是store的時候才需考慮對齊的問題
  io.misaligned := (io.load || io.store) && badAlignment

  // end:存取範圍的結尾，offset是起始byte的位置，end是結束位置(不含)。如從 byte 2 開始寫 2 個 byte，end = 2 + 2 = 4，就是寫 byte 2 和 byte 3。
  // +& 是 Chisel 的擴展加法，結果位寬會多一位，不會溢位。offset 只有 2 位元，bytes 是3 bits，所以offset + bytes 會是 3 bits，一般的 + 會把結果截成 2 位元（例如 3 + 4 = 7 會被截成 3），之後的比較就會出錯，所以要用 +&。
  val end = offset +& bytes

  // 對4個lane各自判斷，一個word有 4 個 byte lane。i <- 0 until 4 是 Scala 迴圈，在電路生成時展開成 4 份相同的硬體，lane 是 0、1、2、3 的 2 位元硬體常數。
  //
  for (i <- 0 until 4) {
    val lane = i.U(2.W)

    // lane_storbe: 這個lane要不要寫
    // 這是store指令，lane >= offset：不在起點之前。lane < end：不在終點之後。
    lane_strobe(i) := io.store && (lane >= offset) && (lane < end)

    // lane_data：這個 lane 要寫什麼，如果這個lane要寫，資料取rs2_bytes(lane - offset)；否則寫0
    // 為什麼是 lane - offset：store 要寫的資料在 rs2 的最低幾個 byte（sb 用 byte 0、sh 用 byte 0～1），但記憶體裡要放在 offset 開始的位置，所以要把資料往上搬 offset 格。lane 要放的資料，就是 rs2 的第 lane - offset 個 byte。
    lane_data(i)   := Mux(lane_strobe(i), rs2_bytes(lane - offset), 0.U(8.W))
  }

  val extend = Module(new riscv.LoadExtend)
  extend.io.funct3 := io.funct3
  extend.io.offset := offset
  extend.io.rdata  := io.dmem.resp.bits.rdata
  io.load_value    := extend.io.value
  io.access_bytes  := bytes
  // an answer says something only while it is valid (`riscv.MemPort`)
  io.fault := io.access && io.dmem.resp.valid && io.dmem.resp.bits.error

  // the word that the port answers with, moved so that the first byte of the access is at bit 0
  val read_bytes = io.dmem.resp.bits.rdata >> (offset ## 0.U(3.W))

  // [CA26: Exercise 1.6] Sending the request, waiting for the answer, and what the access moved
  // Contract: the port carries a request in exactly the cycles in which this instruction has an
  // access to make; see the note on stray requests above this class. `access`, `done` and
  // `access_data` are as the header of this class describes them; `access_data` is taken before
  // any sign extension (`TrapRetire` in common/Sim.scala; bootcamp 5.4; handout §T1.4, §T1.5).

  // 這條指令本身是否具有合法的記憶體存取需求。
  io.access := (io.load || io.store) && !io.misaligned

  // CPU 允許發送請求，而且指令具有存取需求時，才發送請求。
  io.dmem.req.valid := io.enable && io.access

  // 沒有記憶體存取需求，或者記憶體已經回覆，代表等待完成。
  io.done := !io.access || io.dmem.resp.valid

  // io.access_data紀錄"這條指令實際讀/寫了哪些bytes"
  // raw 判斷是store/load(read)
  val raw           = Mux(io.store, io.store_data, read_bytes)

  // 依照size，留下8、16或32 bits(高位補0)
  io.access_data    := MuxLookup(size, 0.U(32.W))(Seq(
    0.U -> raw(7, 0).pad(32),
    1.U -> raw(15, 0).pad(32),
    2.U -> raw(31, 0)
  ))
}
