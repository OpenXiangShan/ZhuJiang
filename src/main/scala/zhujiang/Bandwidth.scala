package zhujiang

import chisel3._
import chisel3.util._

class MemoryOrigin extends Bundle {
    val txnID   = UInt(12.W)
    val ssqosid = UInt(10.W)
}

class MemoryBeat(beatBytes: Int) extends MemoryOrigin {
    val bytes  = UInt(log2Ceil(beatBytes + 1).W)
    val exempt = Bool()
}

class MemoryEvents(beatBytes: Int) extends Bundle {
    val writeReq = Valid(new MemoryOrigin)
    val read     = Valid(new MemoryBeat(beatBytes))
    val write    = Valid(new MemoryBeat(beatBytes))
    val error    = Bool()
}

class MemoryPort(beatBytes: Int) extends Bundle {
    val events = Output(new MemoryEvents(beatBytes))
    val reads  = Output(UInt(16.W))
    val urgent = Output(Bool())
    val grant  = Flipped(Valid(new Bundle {
        val urgent = Bool()
        val rcid   = UInt(4.W)
    }))
    val issued = Output(Bool())
}
