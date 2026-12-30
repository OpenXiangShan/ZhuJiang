package zhujiang.device.home

import chisel3._
import chisel3.util._

/** Best-effort hint admission. Disabled filtering never touches the directory.
  * Once accepted by the forwarding queue, a hint stays there until transferred.
  */
class HomePrefetchIngress[T <: Data](gen: T, addressBits: Int, filterEnabled: Boolean,
                                    addressOf: T => UInt) extends Module {
  val io = IO(new Bundle {
    val in = Flipped(Decoupled(gen.cloneType))
    val out = Decoupled(gen.cloneType)
    val probe = Decoupled(UInt(addressBits.W))
    val filtered = Flipped(Valid(Bool()))
    val pending = Output(Bool())
    val ingressDrop = Output(Bool())
    val forwardDrop = Output(Bool())
  })
  val forward = Module(new Queue(gen.cloneType, 8))
  io.out <> forward.io.deq
  io.in.ready := true.B
  io.forwardDrop := forward.io.enq.valid && !forward.io.enq.ready
  if (filterEnabled) {
    val probeQueue = Module(new Queue(gen.cloneType, 8))
    val pending = RegInit(false.B)
    val request = Reg(gen.cloneType)
    probeQueue.io.enq.valid := io.in.valid
    probeQueue.io.enq.bits := io.in.bits
    io.ingressDrop := probeQueue.io.enq.valid && !probeQueue.io.enq.ready
    io.probe.valid := probeQueue.io.deq.valid && !pending
    io.probe.bits := addressOf(probeQueue.io.deq.bits)
    probeQueue.io.deq.ready := io.probe.ready && !pending
    when(io.probe.fire) { pending := true.B; request := probeQueue.io.deq.bits }
    forward.io.enq.valid := pending && io.filtered.valid && !io.filtered.bits
    forward.io.enq.bits := request
    when(io.filtered.valid) { assert(pending); pending := false.B }
    io.pending := pending || probeQueue.io.deq.valid
  } else {
    io.probe.valid := false.B
    io.probe.bits := 0.U
    io.pending := false.B
    io.ingressDrop := false.B
    forward.io.enq.valid := io.in.valid
    forward.io.enq.bits := io.in.bits
  }
}

/** ERQ is internal Decoupled: keep ordinary traffic on its original path.
  * A hint is consumed only when an idle ordinary slot actually transfers.
  */
object HomePrefetchNormalFirst {
  def apply[T <: Data](normal: DecoupledIO[T], hint: DecoupledIO[T]): DecoupledIO[T] = {
    val out = Wire(Decoupled(chiselTypeOf(normal.bits)))
    out.valid := normal.valid || hint.valid
    out.bits := Mux(normal.valid, normal.bits, hint.bits)
    normal.ready := out.ready
    hint.ready := out.ready && !normal.valid
    out
  }
}
