// SPDX-License-Identifier: MIT
// MyCPU is freely redistributable under the MIT License. See the file
// "LICENSE" for information on usage and redistribution of this file.

package mycpu.singlecycle

import chisel3._
import chisel3.util._
import mycpu.common.MemMap

/** The data-side address decoder (D12 memory map): one port from the core, one port per device.
  *
  * `regions` lists each device's window as (base address, size in bytes); the windows do not
  * overlap. `io.devices(i)` belongs to `regions(i)`. The decoder is combinational and keeps no
  * state: the core holds its request until it is answered (`riscv.MemPort`).
  *
  * It differs from the bootcamp's `riscv.Bus` (5.8) in what it leaves to the core: it does not
  * register a request, so a device that answers in the same cycle costs no extra cycle.
  */
class DataBus(regions: Seq[(Long, Long)]) extends Module {
  require(regions.nonEmpty, "the bus needs at least one device")
  for (Seq((a, an), (b, _)) <- regions.sortBy(_._1).sliding(2))
    require(a + an <= b, f"the regions at 0x$a%08x and 0x$b%08x overlap")

  val io = IO(new Bundle {
    val core    = Flipped(new riscv.MemPort)
    val devices = Vec(regions.size, new riscv.MemPort)
  })

  val select = regions.map { case (base, size) => MemMap.in(io.core.req.bits.addr, base, size) }

  // [CA26: Exercise 1.7] Find the bug: address decode, and unmapped addresses
  // Contract: a request reaches exactly the device whose window holds its address, and that
  // device's answer (`ready`, `resp`) goes back to the core, in the same cycle if the device
  // answers in the same cycle. No device sees a request for an address outside its window. A
  // request for an address in no window is not left hanging: it is answered at once with
  // `error`, and it has no effect anywhere (bootcamp 5.8; handout §T1.5). The code below
  // compiles, but one line of it breaks this rule: find it with the specs, a retire log or a
  // waveform, fix it, and explain the fix in your report.

  // DataBus 負責把請求送對地方，再把回覆帶回來
  // 拿 sw 寫 UART 來看。T1.6 的 MemoryAccess 決定「這拍有沒有請求要送」；T1.7 的 DataBus 決定「請求要交給哪個裝置，它回覆了沒」。
  // "去程：CPU → 裝置": Bus 看請求的位址，算出 select。假設命中 UART，UART 的 hit 就是 true。
  // "for" 迴圈替每個裝置接上這條規則：
  // device.req.valid := io.core.req.valid && hit
  // 意思是「CPU 有提出請求，而且位址屬於你，你才處理它。」各裝置都接得到 req.bits 上的位址與資料，只有 req.valid 成立的裝置會處理這筆請求。

  // "回程：裝置 → CPU": Mux1H 用同一份 select，把命中裝置的 req.ready、`resp.valid` 和 resp.bits 接回 CPU。
  //  resp.valid：它要反映裝置是否真的回覆。 CPU 有請求時，UART 可能還忙著，所以請求有效和回覆有效可以隔好幾拍。
  // ".otherwise" 的用途：沒有裝置能回答時，Bus 當拍回報錯誤，所以那裡可以用 io.core.req.valid 來觸發錯誤回覆。命中裝置時，則由選到的裝置決定哪一拍回答。


  // io.devices.zip(select): 把每個裝置和它的位址命中訊號配成一對，例如 (UART, UART 的 hit)。
  // device.req.valid := io.core.req.valid && hit: CPU 有提出請求，而且位址命中這個裝置，這個裝置才會看到 req.valid = 1。
  // device.req.bits := io.core.req.bits: 把請求內容接到每個裝置，包含位址、寫入資料、byte strobes。裝置依自己的 req.valid 判斷這些內容何時有效。
  for ((device, hit) <- io.devices.zip(select)) {
    device.req.valid := io.core.req.valid && hit
    device.req.bits  := io.core.req.bits
  }

  // when 把命中裝置的訊號送回 CPU
  // select.reduce(_ || _) 把每個命中訊號用 OR 合在一起。假設有三個裝置，效果就是 hit0 || hit1 || hit2。只要有一個裝置命中，`when` 裡的接線就生效。
  when(select.reduce(_ || _)) {
    // io.devices.map(_.req.ready):從每個裝置各取出一個 req.ready。"_" 代表目前處理的裝置，寫成 io.devices.map(device => device.req.ready) 意思相同。
    // Mux1H(select, ...):用 select 的每一項對應同位置的候選值。`1H` 是 one-hot，意思是這裡預期只有一路被選中。假設選到 UART，CPU 端的 req.ready 就取 UART 的 req.ready，resp.bits 也取 UART 的 resp.bits。
    io.core.req.ready  := Mux1H(select, io.devices.map(_.req.ready))

    // io.core.resp.valid := io.core.req.valid
    // 這行會讓 CPU 一送出請求，就以為裝置已經回覆。
    // io.core.req.valid = 1，代表CPU 正在提出寫入請求。
    // 被選中的 UART 的 resp.valid = 0，UART 還沒回覆，這筆請求仍要等。
    // 這段程式送回 CPU 的 resp.valid = 1，CPU 提早收到「已回覆」的訊號。
    // T1.6 的 done 一看到 resp.valid = 1 就會結束等待。結果可能是 UART 還沒接收這筆寫入，CPU 就已經執行下一條指令。

    // 命中 UART 時，"resp.valid" 和 resp.bits 都來自 UART。UART 忙碌的那一拍，CPU 會看到 resp.valid = 0，繼續等待；UART 給出回覆的那一拍，CPU 才看到 resp.valid = 1。
    io.core.resp.valid := Mux1H(select, io.devices.map(_.resp.valid))
    io.core.resp.bits  := Mux1H(select, io.devices.map(_.resp.bits))
  }.otherwise {
    // req.ready := true.B:代表 Bus 可以當拍處理這筆請求。
    io.core.req.ready       := true.B

    // resp.valid := io.core.req.valid: 代表只要 CPU 有提出請求，Bus 就當拍給一筆回覆。
    io.core.resp.valid      := io.core.req.valid

    // "rdata := 0.U"以及"error := true.B": 代表回覆內容是錯誤。CPU 收到後可以結束等待，再依錯誤處理。"true.B" 是 Chisel 的硬體布林常數，"0.U" 是無號硬體常數。
    io.core.resp.bits.rdata := 0.U
    io.core.resp.bits.error := true.B
  }
}
