package zhujiang.device.bridge.axi

import chisel3._
import chisel3.util._

class SnReadReturnQueueIO[T <: Data](gen: T) extends Bundle {
    val enq = Flipped(Vec(2, Decoupled(gen)))
    val deq = Decoupled(gen)
}

/** Two registered beats with independent inputs and a single stable output. */
class SnReadReturnQueue[T <: Data](gen: T) extends Module {
    val io = IO(new SnReadReturnQueueIO(gen))
    private val head = Reg(gen)
    private val tail = Reg(gen)
    private val count = RegInit(0.U(2.W))
    private val preferSecond = RegInit(false.B)

    io.deq.valid := count =/= 0.U
    io.deq.bits := head
    private val remaining = count - io.deq.fire.asUInt
    private val space = 2.U - remaining
    io.enq(0).ready := space >= 2.U || (space === 1.U && (!io.enq(1).valid || !preferSecond))
    io.enq(1).ready := space >= 2.U || (space === 1.U && (!io.enq(0).valid || preferSecond))

    private val pushes = PopCount(io.enq.map(_.fire))
    private val firstFromSecond = io.enq(1).fire && (!io.enq(0).fire || preferSecond)
    private val first = Mux(firstFromSecond, io.enq(1).bits, io.enq(0).bits)
    private val second = Mux(preferSecond, io.enq(0).bits, io.enq(1).bits)
    when(io.enq(0).valid && io.enq(1).valid && pushes =/= 0.U) {
        preferSecond := !preferSecond
    }
    when(io.deq.fire && count === 2.U) {
        head := tail
    }
    when(pushes =/= 0.U) {
        when(remaining === 0.U) {
            head := first
        }.otherwise {
            tail := first
        }
    }
    when(pushes === 2.U) {
        tail := second
    }
    count := remaining + pushes
    assert(count <= 2.U)
    assert(pushes <= space)
}
