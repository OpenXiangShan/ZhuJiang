package zhujiang.device.bridge.axi

import chisel3._
import chisel3.util._
import zhujiang.axi._

/** Request-only hint transport. No CHI state, speculative AR, or read-data storage.
  * The caller may drop hints before admission; after admission AW, W and B must finish.
  */
class PrefetchTgtEnvelope(params: AxiParams, outstanding: Int) extends Module {
  require(outstanding > 0)
  require(params.idBits >= log2Ceil(outstanding + 1))
  require(params.userBits >= 1 && params.lastBits == 1 && params.dataBits >= 128)
  val io = IO(new Bundle {
    val hint = Flipped(Decoupled(UInt(params.addrBits.W)))
    val normalAw = Flipped(Decoupled(new AXFlit(params)))
    val normalW = Flipped(Decoupled(new WFlit(params)))
    val normalB = Decoupled(new BFlit(params))
    val aw = Decoupled(new AWFlit(params))
    val w = Decoupled(new WFlit(params))
    val b = Flipped(Decoupled(new BFlit(params)))
    val working = Output(Bool())
    val hintOutstanding = Output(Bool())
    val hintWFire = Output(Bool())
  })

  private val hintId = outstanding.U(params.idBits.W)
  private val hintValid = RegInit(false.B)
  private val hintAddr = Reg(UInt(params.addrBits.W))
  private val hintAwPending = RegInit(false.B)
  private val hintWDone = RegInit(false.B)
  private val hintAwDone = RegInit(false.B)
  io.hint.ready := !hintValid
  when(io.hint.fire) {
    assert(io.hint.bits(5, 0) === 0.U, "PrefetchTgt must retain a line-aligned physical address")
    hintAddr := io.hint.bits
    hintValid := true.B
    hintAwPending := true.B
    hintWDone := false.B
    hintAwDone := false.B
  }

  // No added normal AW stage. Reserve only W ownership on the first AW
  // offer; normal upstream acceptance remains the actual downstream handshake.
  // One hint plus outstanding normal CMs bounds the number of W owners.
  private val wOrder = Module(new Queue(Bool(), outstanding + 1, flow = true, pipe = true))
  private val offered = RegInit(false.B)
  private val offeredHint = RegInit(false.B)
  private val chooseHint = Mux(offered, offeredHint, !io.normalAw.valid && hintAwPending)
  io.aw.valid := Mux(chooseHint, hintAwPending, io.normalAw.valid)
  io.aw.bits := io.normalAw.bits.asTypeOf(new AWFlit(params))
  when(chooseHint) {
    io.aw.bits := 0.U.asTypeOf(new AWFlit(params))
    io.aw.bits.id := hintId
    io.aw.bits.addr := hintAddr
    io.aw.bits.user := 1.U
    io.aw.bits.len := 0.U
    io.aw.bits.size := math.min(5, log2Ceil(params.dataBits / 8)).U
    io.aw.bits.burst := 1.U
  }
  io.normalAw.ready := !chooseHint && io.aw.ready
  private val firstOffer = io.aw.valid && !offered
  wOrder.io.enq.valid := firstOffer
  wOrder.io.enq.bits := chooseHint
  when(firstOffer) {
    assert(wOrder.io.enq.ready, "W owners exceeded normal CM count plus one hint")
  }
  when(io.aw.valid && !io.aw.ready) { offered := true.B; offeredHint := chooseHint }
  when(io.aw.fire) {
    offered := false.B
    when(chooseHint) { hintAwPending := false.B; hintAwDone := true.B }
  }
  when(io.normalAw.fire) {
    assert(io.normalAw.bits.id < hintId)
    assert(!io.normalAw.bits.user(0), "Normal AW must not carry the hint marker")
  }

  private val hintW = wOrder.io.deq.bits
  io.w.valid := wOrder.io.deq.valid && (hintW || io.normalW.valid)
  io.w.bits := io.normalW.bits
  when(hintW) {
    io.w.bits := 0.U.asTypeOf(new WFlit(params))
    io.w.bits.last := 1.U
  }
  io.normalW.ready := io.w.ready && wOrder.io.deq.valid && !hintW
  wOrder.io.deq.ready := io.w.fire && io.w.bits._last
  io.hintOutstanding := hintValid
  io.hintWFire := io.w.fire && hintW
  when(io.w.fire && hintW) {
    assert(hintValid && !hintWDone)
    hintWDone := true.B
  }

  // Quick B is only a local hint disposal acknowledgment, never a CHI completion.
  private val hintB = io.b.bits.id === hintId
  io.normalB.valid := io.b.valid && !hintB
  io.normalB.bits := io.b.bits
  io.b.ready := Mux(hintB, hintValid && hintAwDone && hintWDone, io.normalB.ready)
  when(io.b.fire && hintB) {
    hintValid := false.B
  }
  when(io.b.valid) {
    assert(io.b.bits.id <= hintId)
    when(hintB) { assert(hintValid) }
  }
  io.working := hintValid || io.hint.valid || offered || wOrder.io.deq.valid
}
