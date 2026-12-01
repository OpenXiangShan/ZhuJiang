package zhujiang.device.bridge.axi

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xijiang.Node
import zhujiang.ZJParametersKey
import zhujiang.axi.{ARFlit, AWFlit, AxiParams, BFlit, WFlit}
import zhujiang.chi.DatOpcode
import zhujiang.device.bridge.{BaseCtrlMachine, IcnIoDevCtrlOpVecCommon}

class AxiBridgeCtrlMachine(
    icnNode: Node,
    axiParams: AxiParams,
    outstanding: Int,
    compareTag: (UInt, UInt) => Bool
)(implicit p: Parameters)
    extends BaseCtrlMachine(
        genOpVec = new AxiBridgeCtrlOpVec,
        genInfo = new AxiCtrlInfo,
        genRsEntry = new AxiRsEntry,
        node = icnNode,
        outstanding = outstanding,
        ioDataBits = 64,
        slvBusDataBits = p(ZJParametersKey).dataBits,
        compareTag = compareTag
    ) {
    val axi = IO(new Bundle {
        val aw = Decoupled(new AWFlit(axiParams))
        val ar = Decoupled(new ARFlit(axiParams))
        val w  = Decoupled(new WFlit(axiParams))
        val b  = Flipped(Decoupled(new BFlit(axiParams)))
    })
    val dataBufferAlloc = IO(new Bundle {
        val req  = Decoupled(new DataBufferAllocReq(outstanding))
        val resp = Input(Bool())
    })

    val prefetch = IO(new Bundle {
        val allocate = Input(Bool())
        val release = Input(Bool())
        val completeHit = Input(Bool())
        val chiDone = Input(Bool())
        val take = Flipped(Decoupled(new AxiRsEntry))
        val give = Decoupled(new AxiRsEntry)
        val pure = Output(Bool())
        val key = Output(new zhujiang.chi.ReqFlit(true))
        val s1 = Output(Bool())
    })
    private val pure = RegInit(false.B)
    private val key = Reg(new zhujiang.chi.ReqFlit(true))
    private val s1 = RegNext(icn.rx.req.fire, false.B)
    private val responsePending = RegInit(false.B)
    when(icn.rx.req.fire) {
        pure := prefetch.allocate
        key := icn.rx.req.bits
    }.elsewhen(prefetch.take.fire || prefetch.release) {
        pure := false.B
    }
    when(io.readDataFire && io.readDataLast) { responsePending := true.B }
    when(prefetch.chiDone) { responsePending := false.B }
    ownerHold := (responsePending && !prefetch.chiDone) || (io.readDataFire && io.readDataLast) || pure
    suppressResponse := pure || ownerRelease
    ignoreWakeups := pure
    suppressOrder := pure
    suppressEnqueueOrder := prefetch.allocate
    ownerRelease := prefetch.release || prefetch.give.fire
    prefetch.pure := pure && valid
    prefetch.key := key
    prefetch.s1 := s1 && valid && !pure && io.waitNum === 0.U
    prefetch.give.valid := prefetch.s1 && payload.state.axiRaddr
    prefetch.give.bits := payloadMiscNext
    prefetch.take.ready := pure && valid
    ownerLoad.valid := prefetch.take.fire
    ownerLoad.bits := prefetch.take.bits
    // Keep the physical AR action already owned by this enhanced CM.
    ownerLoad.bits.state.d.raddr := payloadMiscNext.state.d.raddr
    when(prefetch.completeHit) { payloadMiscNext.state.d.raddr := true.B }
    when(s1 && pure) { waiting := 0.U }

    private val allocReqIssued = Reg(Bool())
    dataBufferAlloc.req.valid     := valid && !allocReqIssued && !payload.state.bufferAllocated && waiting === 0.U
    dataBufferAlloc.req.bits.size := payload.info.size
    dataBufferAlloc.req.bits.qos  := payload.info.qos
    if (dw == 128) {
        dataBufferAlloc.req.bits.dataIdOffset := payload.info.addr(5, 4)
    } else if (dw == 256) {
        dataBufferAlloc.req.bits.dataIdOffset := Cat(payload.info.addr(5), false.B)
    } else {
        dataBufferAlloc.req.bits.dataIdOffset := 0.U
    }

    when(icn.rx.req.fire) {
        allocReqIssued := false.B
    }.elsewhen(dataBufferAlloc.req.fire) {
        allocReqIssued := true.B
    }

    when(dataBufferAlloc.resp) {
        payloadMiscNext.state.bufferAllocated := true.B || payload.state.bufferAllocated
    }

    axi.b.ready := true.B
    private val plmnd = payloadMiscNext.state.d
    private val pld   = payload.state.d

    when(axi.b.valid) {
        plmnd.wresp := true.B
    }

    when(io.readDataFire) {
        plmnd.rdata := io.readDataLast || pld.rdata
    }

    private val busSize  = log2Ceil(axiParams.dataBits / 8).U
    private val largeLen = (1.U(8.W) << (payload.info.size - busSize)).asUInt
    private val len      = Mux(payload.info.size > busSize, largeLen - 1.U, 0.U)
    private val size     = Mux(payload.info.size > busSize, busSize, payload.info.size)
    private val cache    = Cat(false.B, false.B, !payload.info.device, payload.info.ewa)
    axi.aw.valid      := valid && payload.state.axiWaddr && !waiting.orR
    axi.aw.bits       := DontCare
    axi.aw.bits.id    := io.idx
    axi.aw.bits.addr  := payload.info.addr
    axi.aw.bits.len   := len
    axi.aw.bits.burst := 1.U
    axi.aw.bits.size  := size
    axi.aw.bits.cache := cache
    axi.aw.bits.qos   := payload.info.qos

    axi.ar.valid      := valid && payload.state.axiRaddr && !waiting.orR && !prefetch.completeHit
    axi.ar.bits       := 0.U.asTypeOf(axi.ar.bits)
    axi.ar.bits.id    := io.idx
    axi.ar.bits.addr  := payload.info.addr
    axi.ar.bits.len   := len
    axi.ar.bits.burst := 1.U
    axi.ar.bits.size  := size
    axi.ar.bits.cache := cache
    axi.ar.bits.qos   := payload.info.qos

    axi.w.valid := valid && payload.state.axiWdata && !waiting.orR
    axi.w.bits  := DontCare

    when(axi.aw.fire) {
        plmnd.waddr := true.B || pld.waddr
    }
    when(axi.ar.fire) {
        plmnd.raddr := true.B || pld.raddr
    }
    when(axi.w.fire) {
        plmnd.wdata := true.B || pld.wdata
    }
    when(icn.rx.data.valid && icn.rx.data.bits.Opcode === DatOpcode.WriteDataCancel) {
        plmnd.waddr := true.B || pld.waddr
        plmnd.wdata := true.B || pld.wdata
        plmnd.wresp := true.B || pld.wresp
    }
}
