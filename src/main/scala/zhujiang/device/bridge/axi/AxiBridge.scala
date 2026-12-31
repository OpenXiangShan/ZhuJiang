package zhujiang.device.bridge.axi

import chisel3._
import chisel3.util._
import freechips.rocketchip.util.MaskGen
import org.chipsalliance.cde.config.Parameters
import xijiang.{Node, NodeType}
import xijiang.router.base.DeviceIcnBundle
import xs.utils.arb.ConditionVipArbiter
import xs.utils.mbist.MbistPipeline
import zhujiang.perf.{HistogramRange, ZJPerf}
import xs.utils.PickOneLow
import zhujiang.ZJModule
import zhujiang.axi._
import zhujiang.chi.FlitHelper.connIcn
import zhujiang.chi.{DatOpcode, DataFlit, ReqFlit, ReqOpcode, RespFlit}

class AxiBridge(node: Node)(implicit p: Parameters) extends ZJModule {
    private val compareTagBits = 32
    private val tagOffset      = 6
    require(node.nodeType == NodeType.S)
    private val _axiP     = node.axiDevParams.get.extPortParams.getOrElse(AxiParams(idBits = log2Ceil(node.outstanding)))
    private val axiParams = _axiP.copy(dataBits = dw, addrBits = raw)

    val icn     = IO(new DeviceIcnBundle(node))
    val axi     = IO(new AxiBundle(axiParams))
    val working = IO(Output(Bool()))
    dontTouch(icn)
    dontTouch(axi)

    private def compareTag(addr0: UInt, addr1: UInt): Bool = {
        addr0(compareTagBits + tagOffset - 1, tagOffset) === addr1(compareTagBits + tagOffset - 1, tagOffset)
    }

    private val wakeups = Wire(Vec(node.outstanding, Valid(UInt(raw.W))))

    private def rspSelFunc(self: RespFlit, other: RespFlit): Bool = self.QoS >= other.QoS
    private val icnRspArb = Module(new ConditionVipArbiter(new RespFlit, node.outstanding, rspSelFunc))
    connIcn(icn.tx.resp.get, icnRspArb.io.out)

    private def axSelFunc(self: AXFlit, other: AXFlit): Bool = self.qos >= other.qos
    private val awArb = Module(new ConditionVipArbiter(new AXFlit(axiParams), node.outstanding, axSelFunc))
    axi.aw <> awArb.io.out

    val bandwidth = Option.when(zjParams.enableBandwidth)(IO(new zhujiang.MemoryPort(bew)))

    private val dataBuffer              = Module(new AxiDataBuffer(axiParams, node.outstanding, node.outstanding))
    private val dataBufferallocSelector = Module(new DataBufferAllocReqSelector(node.outstanding))
    dataBuffer.io.alloc     <> dataBufferallocSelector.io.out
    dataBuffer.io.icn.valid := icn.rx.data.get.valid
    dataBuffer.io.icn.bits  := icn.rx.data.get.bits.asTypeOf(dataBuffer.io.icn.bits)
    icn.rx.data.get.ready   := dataBuffer.io.icn.ready
    axi.w                   <> dataBuffer.io.axi

    private val cms = for (idx <- 0 until node.outstanding) yield {
        val cm = Module(new AxiBridgeCtrlMachine(node, axiParams, node.outstanding, compareTag))
        cm.suggestName(s"cm_$idx")
        cm.io.wakeupIns                    := wakeups.zipWithIndex.filterNot(_._2 == idx).map(_._1)
        wakeups(idx).valid                 := cm.io.wakeupOut.valid
        wakeups(idx).bits                  := cm.io.wakeupOut.bits
        cm.io.idx                          := idx.U
        icnRspArb.io.in(idx).valid         := cm.icn.tx.resp.valid
        icnRspArb.io.in(idx).bits          := cm.icn.tx.resp.bits.asTypeOf(icn.tx.resp.get.bits.cloneType)
        cm.icn.tx.resp.ready               := icnRspArb.io.in(idx).ready
        awArb.io.in(idx)                   <> cm.axi.aw
        dataBufferallocSelector.io.in(idx) <> cm.dataBufferAlloc.req
        cm.dataBufferAlloc.resp            := dataBufferallocSelector.io.out.fire && dataBufferallocSelector.io.out.bits.idxOH(idx)
        cm
    }
    private val chiTxV = icn.tx.elements.values.map({
        case chn: DecoupledIO[Data] => chn.valid
        case _                      => false.B
    })
    working := RegNext(Cat(cms.map(_.io.info.valid) ++ chiTxV).orR)

    private val wSeq    = cms.map(_.axi.w)
    private val awQueue = Module(new Queue(UInt(node.outstanding.W), entries = node.outstanding))
    awQueue.io.enq.valid := awArb.io.out.fire
    awQueue.io.enq.bits  := UIntToOH(awArb.io.chosen)
    when(awArb.io.out.fire) {
        assert(awQueue.io.enq.ready)
    }
    private val wSelValid = Mux1H(awQueue.io.deq.bits, wSeq.map(_.valid))
    awQueue.io.deq.ready               := dataBuffer.io.fromCmDat.ready && wSelValid
    dataBuffer.io.fromCmDat.valid      := awQueue.io.deq.valid && wSelValid
    dataBuffer.io.fromCmDat.bits.flit  := Mux1H(awQueue.io.deq.bits, wSeq.map(_.bits))
    dataBuffer.io.fromCmDat.bits.idxOH := awQueue.io.deq.bits
    wSeq.zipWithIndex.foreach({ case (w, i) => w.ready := dataBuffer.io.fromCmDat.ready && awQueue.io.deq.valid && awQueue.io.deq.bits(i) })

    private val shouldBeWaited    = cms.map(cm => cm.io.info.valid && !cm.io.wakeupOut.valid && cm.io.info.bits.isSnooped)
    private val cmAddrSeq         = cms.map(cm => cm.io.info.bits.addr)
    private val req               = icn.rx.req.get.bits.asTypeOf(new ReqFlit(true))
    private val isWriteReq        = req.Opcode =/= ReqOpcode.ReadNoSnp
    private val reqTagMatchVec    = VecInit(shouldBeWaited.zip(cmAddrSeq).map(elm => elm._1 && compareTag(elm._2, req.Addr)))
    private val reqTagMatchVecReg = RegEnable(reqTagMatchVec, icn.rx.req.get.fire)
    private val waitNum           = PopCount(reqTagMatchVecReg)

    private val busyEntries = cms.map(_.io.info.valid)
    private val enqCtrl     = PickOneLow(busyEntries)

    icn.rx.req.get.ready := enqCtrl.valid
    axi.b.ready          := true.B

    for ((cm, idx) <- cms.zipWithIndex) {
        cm.icn.rx.req.valid  := icn.rx.req.get.valid && enqCtrl.bits(idx)
        cm.icn.rx.req.bits   := icn.rx.req.get.bits.asTypeOf(new ReqFlit(true))
        cm.icn.rx.data.valid := dataBuffer.io.toCmDat.valid && dataBuffer.io.toCmDat.bits.TxnID === idx.U
        cm.icn.rx.data.bits  := dataBuffer.io.toCmDat.bits

        cm.axi.b.valid     := axi.b.valid && axi.b.bits.id === idx.U
        cm.axi.b.bits      := axi.b.bits
        cm.io.readDataFire := axi.r.fire && axi.r.bits.id === idx.U
        cm.io.readDataLast := axi.r.bits.last
        cm.io.waitNum      := waitNum
    }

    private val readDataPipe = Module(new Queue(gen = new DataFlit, entries = 1, pipe = true))
    private val ctrlVec      = VecInit(cms.map(_.io.info.bits))
    private val ctrlSel      = ctrlVec(axi.r.bits.id(log2Ceil(node.outstanding) - 1, 0))

    if (!zjParams.enableBandwidth) {
        val arArb = Module(new ConditionVipArbiter(new AXFlit(axiParams), node.outstanding, axSelFunc))
        arArb.io.in.zip(cms).foreach { case (input, machine) => input <> machine.axi.ar }
        axi.ar <> arArb.io.out
    } else {
        val port = bandwidth.get
        val requests = cms.map(_.axi.ar)
        val skid = Module(new Queue(new ARFlit(axiParams), 1, flow = true))
        axi.ar <> skid.io.deq
        val grant = port.grant
        val nominations = VecInit((0 to 16).map { group =>
            val candidates = VecInit(requests.zip(ctrlVec).map { case (request, info) =>
                val matches = if (group == 16) info.exempt.get
                              else !info.exempt.get && info.ssqosid.get(3, 0) === group.U
                request.valid && !request.fire && matches
            }).asUInt
            val mask = RegInit(0.U(node.outstanding.W))
            val choice = RegInit(0.U(node.outstanding.W))
            val granted = grant.valid && (if (group == 16) grant.bits.urgent
                                          else !grant.bits.urgent && grant.bits.rcid === group.U)
            val nextMask = Mux(granted, ~(choice | (choice - 1.U)), mask)
            val preferred = candidates & nextMask
            mask := nextMask
            choice := PriorityEncoderOH(Mux(preferred.orR, preferred, candidates))
            choice
        })
        port.reads := Mux(skid.io.enq.ready, VecInit(nominations.take(16).map(_.orR)).asUInt, 0.U)
        port.urgent := skid.io.enq.ready && nominations(16).orR
        val selected = nominations(Mux(grant.bits.urgent, 16.U, grant.bits.rcid))
        skid.io.enq.bits := Mux1H(selected, requests.map(_.bits))
        skid.io.enq.valid := grant.valid && selected.orR
        port.issued := skid.io.enq.fire
        requests.zipWithIndex.foreach { case (request, index) =>
            request.ready := port.issued && selected(index)
            when(request.ready) { assert(request.valid) }
        }
        when(grant.valid) {
            assert(port.issued && PopCount(selected) === 1.U)
            assert(Mux(grant.bits.urgent, port.urgent, port.reads(grant.bits.rcid)))
        }

        val events = port.events
        val writeInfo = ctrlVec(awArb.io.chosen)
        events.writeReq.valid := axi.aw.fire
        events.writeReq.bits.txnID := writeInfo.txnId
        events.writeReq.bits.ssqosid := writeInfo.ssqosid.get
        val origins = Module(new Queue(new zhujiang.MemoryOrigin, node.outstanding))
        origins.io.enq.valid := events.writeReq.valid
        origins.io.enq.bits := events.writeReq.bits
        origins.io.deq.ready := axi.w.fire && axi.w.bits._last
        events.write.valid := axi.w.fire && origins.io.deq.valid
        events.write.bits.txnID := origins.io.deq.bits.txnID
        events.write.bits.ssqosid := origins.io.deq.bits.ssqosid
        events.write.bits.bytes := PopCount(axi.w.bits.strb)
        events.write.bits.exempt := true.B

        val readHit = VecInit(cms.map(_.io.info.valid))(axi.r.bits.id(log2Ceil(node.outstanding) - 1, 0)) &&
            axi.r.bits.id < node.outstanding.U
        events.read.valid := axi.r.fire && readHit
        events.read.bits.txnID := ctrlSel.txnId
        events.read.bits.ssqosid := ctrlSel.ssqosid.get
        events.read.bits.bytes := Mux(ctrlSel.size >= log2Ceil(bew).U, bew.U, 1.U << ctrlSel.size)
        events.read.bits.exempt := ctrlSel.exempt.get
        events.error := (axi.aw.fire && !origins.io.enq.ready) || (axi.w.fire && !origins.io.deq.valid) ||
            (axi.r.fire && !readHit)
        assert(!events.error)
    }

    readDataPipe.io.enq.valid := axi.r.valid
    axi.r.ready               := readDataPipe.io.enq.ready

    readDataPipe.io.enq.bits        := DontCare
    readDataPipe.io.enq.bits.Data   := axi.r.bits.data
    readDataPipe.io.enq.bits.Opcode := DatOpcode.CompData
    if (dw == 512) {
        readDataPipe.io.enq.bits.DataID := 0.U
    } else if (dw == 256) {
        readDataPipe.io.enq.bits.DataID := Cat(ctrlSel.addr(5), false.B) + (ctrlSel.readCnt << 1)
    } else if (dw == 128) {
        readDataPipe.io.enq.bits.DataID := ctrlSel.addr(5, 4) + ctrlSel.readCnt
    } else {
        require(requirement = false, s"illegal DW $dw")
    }
    readDataPipe.io.enq.bits.TxnID   := ctrlSel.returnTxnId.get
    readDataPipe.io.enq.bits.SrcID   := 0.U
    readDataPipe.io.enq.bits.TgtID   := ctrlSel.returnNid.get
    readDataPipe.io.enq.bits.HomeNID := ctrlSel.srcId
    readDataPipe.io.enq.bits.DBID    := ctrlSel.txnId
    readDataPipe.io.enq.bits.Resp    := "b010".U
    readDataPipe.io.enq.bits.RespErr := axi.r.bits.resp
    readDataPipe.io.enq.bits.QoS     := ctrlSel.qos
    readDataPipe.io.enq.bits.BE      := Mux(ctrlSel.size === 6.U, Fill(bew, true.B), MaskGen(ctrlSel.addr, ctrlSel.size, bew))

    connIcn(icn.tx.data.get, readDataPipe.io.deq)

    ZJPerf.whenEnabled {
        val busyCmCount       = PopCount(busyEntries)
        val cycleTick         = RegInit(0.U(32.W))
        val arIssueTickVec    = Reg(Vec(node.outstanding, UInt(32.W)))
        val awIssueTickVec    = Reg(Vec(node.outstanding, UInt(32.W)))
        val readResponseFire  = axi.r.fire && axi.r.bits._last
        val writeResponseFire = axi.b.fire
        val arIssueOnResponse = axi.ar.fire && axi.ar.bits.id === axi.r.bits.id
        val awIssueOnResponse = axi.aw.fire && axi.aw.bits.id === axi.b.bits.id
        val arToLastRLatency  = cycleTick - Mux(arIssueOnResponse, cycleTick, arIssueTickVec(axi.r.bits.id))
        val awToBLatency      = cycleTick - Mux(awIssueOnResponse, cycleTick, awIssueTickVec(axi.b.bits.id))
        cycleTick := cycleTick + 1.U
        when(axi.ar.fire) {
            arIssueTickVec(axi.ar.bits.id) := cycleTick
        }
        when(axi.aw.fire) {
            awIssueTickVec(axi.aw.bits.id) := cycleTick
        }

        ZJPerf.accumulate(
            Seq(
                ("read_req_cnt", icn.rx.req.get.fire && !isWriteReq),
                ("write_req_cnt", icn.rx.req.get.fire && isWriteReq),
                ("zj_axi_rx_req_stall", icn.rx.req.get.valid && !icn.rx.req.get.ready),
                ("zj_axi_aw_fire", axi.aw.fire),
                ("zj_axi_aw_stall", axi.aw.valid && !axi.aw.ready),
                ("zj_axi_w_fire", axi.w.fire),
                ("zj_axi_w_stall", axi.w.valid && !axi.w.ready),
                ("zj_axi_ar_fire", axi.ar.fire),
                ("zj_axi_ar_stall", axi.ar.valid && !axi.ar.ready),
                ("zj_axi_r_fire", axi.r.fire),
                ("zj_axi_r_stall", axi.r.valid && !axi.r.ready),
                ("zj_axi_b_fire", axi.b.fire),
                ("zj_axi_b_stall", axi.b.valid && !axi.b.ready)
            )
        )
        ZJPerf.distribution(
            "zj_axi_busy_cm",
            busyCmCount,
            true.B,
            Seq(HistogramRange(0, node.outstanding + 1, 1))
        )
        ZJPerf.distribution("zj_axi_ar_to_last_r", arToLastRLatency, readResponseFire)
        ZJPerf.distribution("zj_axi_aw_to_b", awToBLatency, writeResponseFire)
    }
    MbistPipeline.PlaceMbistPipeline(1, "MbistPipelineSn", hasMbist)
}
