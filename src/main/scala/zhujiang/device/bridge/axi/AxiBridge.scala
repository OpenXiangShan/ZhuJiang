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
    // ID outstanding is reserved for the local request-only hint engine.
    // Root diplomacy master range must likewise be [0, outstanding + 1).
    private val axiParams = _axiP.copy(
        dataBits = dw, addrBits = raw,
        idBits = _axiP.idBits.max(log2Ceil(node.outstanding + 1)), userBits = _axiP.userBits.max(1)
    )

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
    private val hintEnvelope = Module(new PrefetchTgtEnvelope(axiParams, node.outstanding))
    hintEnvelope.io.normalAw <> awArb.io.out
    axi.aw <> hintEnvelope.io.aw
    axi.w <> hintEnvelope.io.w
    hintEnvelope.io.b <> axi.b
    hintEnvelope.io.normalB.ready := true.B
    private val hintQueue = Module(new Queue(UInt(raw.W), entries = 2))
    hintEnvelope.io.hint <> hintQueue.io.deq

    private val arArb = Module(new ConditionVipArbiter(new AXFlit(axiParams), node.outstanding, axSelFunc))
    axi.ar <> arArb.io.out

    private val dataBuffer              = Module(new AxiDataBuffer(axiParams, node.outstanding, node.outstanding))
    private val dataBufferallocSelector = Module(new DataBufferAllocReqSelector(node.outstanding))
    dataBuffer.io.alloc     <> dataBufferallocSelector.io.out
    dataBuffer.io.icn.valid := icn.rx.data.get.valid
    dataBuffer.io.icn.bits  := icn.rx.data.get.bits.asTypeOf(dataBuffer.io.icn.bits)
    icn.rx.data.get.ready   := dataBuffer.io.icn.ready
    hintEnvelope.io.normalW <> dataBuffer.io.axi

    private val snCBusy = Wire(UInt(3.W))
    private val cms = for (idx <- 0 until node.outstanding) yield {
        val cm = Module(new AxiBridgeCtrlMachine(node, axiParams, node.outstanding, compareTag))
        cm.suggestName(s"cm_$idx")
        cm.io.wakeupIns                    := wakeups.zipWithIndex.filterNot(_._2 == idx).map(_._1)
        wakeups(idx).valid                 := cm.io.wakeupOut.valid
        wakeups(idx).bits                  := cm.io.wakeupOut.bits
        cm.io.idx                          := idx.U
        icnRspArb.io.in(idx).valid         := cm.icn.tx.resp.valid
        icnRspArb.io.in(idx).bits          := cm.icn.tx.resp.bits.asTypeOf(icn.tx.resp.get.bits.cloneType)
        icnRspArb.io.in(idx).bits.CBusy    := snCBusy
        cm.icn.tx.resp.ready               := icnRspArb.io.in(idx).ready
        awArb.io.in(idx)                   <> cm.axi.aw
        arArb.io.in(idx)                   <> cm.axi.ar
        dataBufferallocSelector.io.in(idx) <> cm.dataBufferAlloc.req
        cm.dataBufferAlloc.resp            := dataBufferallocSelector.io.out.fire && dataBufferallocSelector.io.out.bits.idxOH(idx)
        cm
    }
    private val chiTxV = icn.tx.elements.values.map({
        case chn: DecoupledIO[Data] => chn.valid
        case _                      => false.B
    })
    working := RegNext(Cat(cms.map(_.io.info.valid) ++ chiTxV).orR, false.B) ||
        hintEnvelope.io.working || hintQueue.io.deq.valid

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
    private val isHint            = req.Opcode === ReqOpcode.PrefetchTgt
    private val isWriteReq        = !isHint && req.Opcode =/= ReqOpcode.ReadNoSnp
    hintQueue.io.enq.valid := icn.rx.req.get.valid && isHint
    hintQueue.io.enq.bits := req.Addr
    // Hints never block demand ingress or allocate a normal CM; overflow may drop.
    private val reqTagMatchVec    = VecInit(shouldBeWaited.zip(cmAddrSeq).map(elm => elm._1 && compareTag(elm._2, req.Addr)))
    private val reqTagMatchVecReg = RegEnable(reqTagMatchVec, icn.rx.req.get.fire)
    private val waitNum           = PopCount(reqTagMatchVecReg)

    private val busyEntries = cms.map(_.io.info.valid)
    // Preserve original SN occupancy semantics without restoring pure-prefetch CMs.
    private val busyCmCountForFeedback = PopCount(busyEntries)
    snCBusy := PriorityMux(Seq(
        (busyCmCountForFeedback * 2.U < node.outstanding.U) -> 0.U(3.W),
        (busyCmCountForFeedback * 4.U < (node.outstanding * 3).U) -> 1.U(3.W),
        (busyCmCountForFeedback * 10.U < (node.outstanding * 9).U) -> 2.U(3.W),
        true.B -> 3.U(3.W)))
    private val enqCtrl     = PickOneLow(busyEntries)

    icn.rx.req.get.ready := isHint || enqCtrl.valid

    for ((cm, idx) <- cms.zipWithIndex) {
        cm.icn.rx.req.valid  := icn.rx.req.get.valid && !isHint && enqCtrl.bits(idx)
        cm.icn.rx.req.bits   := icn.rx.req.get.bits.asTypeOf(new ReqFlit(true))
        cm.icn.rx.data.valid := dataBuffer.io.toCmDat.valid && dataBuffer.io.toCmDat.bits.TxnID === idx.U
        cm.icn.rx.data.bits  := dataBuffer.io.toCmDat.bits

        cm.axi.b.valid     := hintEnvelope.io.normalB.valid && hintEnvelope.io.normalB.bits.id === idx.U
        cm.axi.b.bits      := hintEnvelope.io.normalB.bits
        cm.io.readDataFire := axi.r.fire && axi.r.bits.id === idx.U
        cm.io.readDataLast := axi.r.bits.last
        cm.io.waitNum      := waitNum
    }

    private val readDataPipe = Module(new Queue(gen = new DataFlit, entries = 1, pipe = true))
    private val ctrlVec      = VecInit(cms.map(_.io.info.bits))
    private val ctrlSel      = ctrlVec(axi.r.bits.id(log2Ceil(node.outstanding) - 1, 0))

    readDataPipe.io.enq.valid := axi.r.valid
    axi.r.ready               := readDataPipe.io.enq.ready

    readDataPipe.io.enq.bits        := DontCare
    readDataPipe.io.enq.bits.Data   := axi.r.bits.data
    readDataPipe.io.enq.bits.Opcode := DatOpcode.CompData
    // Includes normal DDR and controller-local prefetch reuse.
    readDataPipe.io.enq.bits.DataSource := zhujiang.chi.ReturnDataSource.Memory.U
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
    readDataPipe.io.enq.bits.SrcID   := node.nodeId.U
    readDataPipe.io.enq.bits.TgtID   := ctrlSel.returnNid.get
    readDataPipe.io.enq.bits.HomeNID := ctrlSel.srcId
    readDataPipe.io.enq.bits.DBID    := ctrlSel.txnId
    readDataPipe.io.enq.bits.Resp    := "b010".U
    readDataPipe.io.enq.bits.RespErr := axi.r.bits.resp
    readDataPipe.io.enq.bits.QoS     := ctrlSel.qos
    readDataPipe.io.enq.bits.CBusy   := snCBusy
    readDataPipe.io.enq.bits.BE      := Mux(ctrlSel.size === 6.U, Fill(bew, true.B), MaskGen(ctrlSel.addr, ctrlSel.size, bew))

    connIcn(icn.tx.data.get, readDataPipe.io.deq)

    ZJPerf.whenEnabled {
        val busyCmCount       = PopCount(busyEntries)
        val cycleTick         = RegInit(0.U(32.W))
        val arIssueTickVec    = Reg(Vec(node.outstanding, UInt(32.W)))
        val awIssueTickVec    = Reg(Vec(node.outstanding, UInt(32.W)))
        val readResponseFire  = axi.r.fire && axi.r.bits._last
        val writeResponseFire = hintEnvelope.io.normalB.fire
        val arIssueOnResponse = axi.ar.fire && axi.ar.bits.id === axi.r.bits.id
        val awIssueOnResponse = axi.aw.fire && axi.aw.bits.id === axi.b.bits.id
        val arToLastRLatency  = cycleTick - Mux(arIssueOnResponse, cycleTick, arIssueTickVec(axi.r.bits.id))
        val awToBLatency      = cycleTick - Mux(awIssueOnResponse, cycleTick, awIssueTickVec(axi.b.bits.id(log2Ceil(node.outstanding) - 1, 0)))
        cycleTick := cycleTick + 1.U
        when(axi.ar.fire) {
            arIssueTickVec(axi.ar.bits.id) := cycleTick
        }
        when(axi.aw.fire && axi.aw.bits.id < node.outstanding.U) {
            awIssueTickVec(axi.aw.bits.id) := cycleTick
        }

        ZJPerf.accumulate(
            Seq(
                ("read_req_cnt", icn.rx.req.get.fire && !isWriteReq && !isHint),
                ("write_req_cnt", icn.rx.req.get.fire && isWriteReq),
                ("zj_prefetchtgt_received", icn.rx.req.get.fire && isHint),
                ("zj_prefetchtgt_ingress_drop", hintQueue.io.enq.valid && !hintQueue.io.enq.ready),
                ("zj_prefetchtgt_aw", axi.aw.fire && axi.aw.bits.id === node.outstanding.U),
                ("zj_prefetchtgt_b", axi.b.fire && axi.b.bits.id === node.outstanding.U),
                ("zj_axi_rx_req_stall", icn.rx.req.get.valid && !icn.rx.req.get.ready),
                ("sn_prefetchtgt_outstanding_cycles", hintEnvelope.io.hintOutstanding),
                ("sn_prefetchtgt_w", hintEnvelope.io.hintWFire),
                ("sn_normal_aw_blocked_by_prefetchtgt", awArb.io.out.valid && axi.aw.fire && axi.aw.bits.id === node.outstanding.U),
                ("sn_normal_w_blocked_by_prefetchtgt", hintEnvelope.io.normalW.valid && hintEnvelope.io.hintWFire),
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
