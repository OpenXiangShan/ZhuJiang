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

class SnArCandidate(axi: AxiParams) extends Bundle {
    val payload = new ARFlit(axi)
    val demand = Bool()
}

class SnChiReadResponse(total: Int)(implicit p: Parameters) extends Bundle {
    val flit = new DataFlit
    val cm = UInt(log2Ceil(total).W)
    val last = Bool()
}

class AxiBridge(node: Node)(implicit p: Parameters) extends ZJModule {
    private val tagOffset      = 6
    require(node.nodeType == NodeType.S)
    private val _axiP     = node.axiDevParams.get.extPortParams.getOrElse(AxiParams(idBits = log2Ceil(node.outstanding)))
    private val axiParams = _axiP.copy(dataBits = dw, addrBits = raw)
    private val hermesEntries = node.axiDevParams.get.hermesEntries
    private val hermesOutstanding = node.axiDevParams.get.hermesOutstanding
    private val hermesIdBase = node.outstanding - hermesOutstanding
    require(hermesOutstanding > 0 && hermesIdBase > 0)
    require(hermesOutstanding <= hermesEntries)
    private def isHermesId(id: UInt): Bool = id >= hermesIdBase.U && id < node.outstanding.U

    val icn     = IO(new DeviceIcnBundle(node))
    val axi     = IO(new AxiBundle(axiParams))
    val working = IO(Output(Bool()))
    dontTouch(icn)
    dontTouch(axi)

    private def compareTag(addr0: UInt, addr1: UInt): Bool = {
        addr0(raw - 1, tagOffset) === addr1(raw - 1, tagOffset)
    }

    private val wakeups = Wire(Vec(node.outstanding, Valid(UInt(raw.W))))

    private def rspSelFunc(self: RespFlit, other: RespFlit): Bool = self.QoS >= other.QoS
    private val icnRspArb = Module(new ConditionVipArbiter(new RespFlit, node.outstanding, rspSelFunc))
    connIcn(icn.tx.resp.get, icnRspArb.io.out)
    // Occupancy is computed after the CM array is built; drive CBusy from this wire.
    private val snCBusy = Wire(UInt(3.W))

    private def axSelFunc(self: AXFlit, other: AXFlit): Bool = self.qos >= other.qos
    private val awArb = Module(new ConditionVipArbiter(new AXFlit(axiParams), node.outstanding, axSelFunc))
    axi.aw <> awArb.io.out

    private val pureCM = Wire(Vec(node.outstanding, Bool()))
    private def readSelect(self: SnArCandidate, other: SnArCandidate): Bool =
        (self.demand && !other.demand) || (self.demand === other.demand && self.payload.qos >= other.payload.qos)
    private val arArb = Module(new ConditionVipArbiter(new SnArCandidate(axiParams), node.outstanding, readSelect))
    private val arQueue = Module(new Queue(new ARFlit(axiParams), 2))
    arQueue.io.enq.valid := arArb.io.out.valid
    arQueue.io.enq.bits := arArb.io.out.bits.payload
    arArb.io.out.ready := arQueue.io.enq.ready
    axi.ar <> arQueue.io.deq
    private val prefetchData = Module(new SnPrefetchDataBuffer(
        axiParams, node.outstanding, hermesOutstanding, hermesEntries,
        node.axiDevParams.get.hermesWays, node.axiDevParams.get.hermesAgeCycles
    ))
    private val readResponseArb = Module(new RRArbiter(new RFlit(axiParams), 2))
    private val readResponseQueue = Module(new Queue(new RFlit(axiParams), 2))
    readResponseQueue.io.enq <> readResponseArb.io.out
    private val readResponse = readResponseQueue.io.deq
    readResponseArb.io.in(1) <> prefetchData.io.response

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
        pureCM(idx) := cm.prefetch.pure
        icnRspArb.io.in(idx).valid         := cm.icn.tx.resp.valid
        icnRspArb.io.in(idx).bits          := cm.icn.tx.resp.bits.asTypeOf(icn.tx.resp.get.bits.cloneType)
        icnRspArb.io.in(idx).bits.CBusy    := snCBusy
        cm.icn.tx.resp.ready               := icnRspArb.io.in(idx).ready
        awArb.io.in(idx)                   <> cm.axi.aw
        arArb.io.in(idx).valid := cm.axi.ar.valid
        arArb.io.in(idx).bits.payload := cm.axi.ar.bits
        arArb.io.in(idx).bits.demand := !cm.prefetch.pure
        cm.axi.ar.ready := arArb.io.in(idx).ready
        dataBufferallocSelector.io.in(idx) <> cm.dataBufferAlloc.req
        cm.dataBufferAlloc.resp            := dataBufferallocSelector.io.out.fire && dataBufferallocSelector.io.out.bits.idxOH(idx)
        cm
    }
    private val chiTxV = icn.tx.elements.values.map({
        case chn: DecoupledIO[Data] => chn.valid
        case _                      => false.B
    })
    working := RegNext(Cat(cms.map(_.io.info.valid) ++ chiTxV :+ prefetchData.io.working).orR)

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

    private val req = icn.rx.req.get.bits.asTypeOf(new ReqFlit(true))
    private val isHermesReq = req.Opcode === ReqOpcode.PrefetchTgt
    private val isWriteReq = !isHermesReq && req.Opcode =/= ReqOpcode.ReadNoSnp
    private def supported(r: ReqFlit): Bool =
        r.Size === 6.U && r.Addr(5, 0) === 0.U && !r.MemAttr(1) && r.MemAttr(2) && !r.Excl &&
            r.Order <= 1.U && r.SecID1 === 0.U && r.MECID === 0.U && r.MPAM === 0.U && r.PBHA === 0.U
    private def key(r: ReqFlit): UInt = Cat(r.Addr(raw - 1, 6), r.MemAttr, r.SnpAttr)
    private def sameKey(a: ReqFlit, b: ReqFlit): Bool = key(a) === key(b)
    private val shouldBeWaited = cms.map(cm => cm.io.info.valid && !cm.prefetch.pure &&
        !cm.io.wakeupOut.valid && cm.io.info.bits.isSnooped)
    private val reqTagMatchVec = VecInit(cms.zip(shouldBeWaited).map { case (cm, waitFor) =>
        waitFor && compareTag(cm.io.info.bits.addr, req.Addr)
    })
    private val waitNum = PopCount(RegEnable(reqTagMatchVec, icn.rx.req.get.fire))
    private val busyEntries = cms.map(_.io.info.valid)
    private val enqCtrl = PickOneLow(busyEntries)
    private val hintCtrl = PickOneLow(busyEntries.zipWithIndex.map { case (busy, i) => busy || (i < hermesIdBase).B })
    private val duplicateCM = cms.map(cm =>
        cm.io.info.valid && compareTag(cm.io.info.bits.addr, req.Addr)).reduce(_ || _)
    prefetchData.io.duplicateKey := key(req)
    private val writeHazard = cms.map(cm => cm.io.info.valid && !cm.prefetch.pure &&
        cm.prefetch.key.Opcode =/= ReqOpcode.ReadNoSnp && compareTag(cm.io.info.bits.addr, req.Addr)).reduce(_ || _)
    private val busyCmCount = PopCount(busyEntries)
    snCBusy := PriorityMux(Seq(
        (busyCmCount * 2.U < node.outstanding.U) -> 0.U(3.W),
        (busyCmCount * 4.U < (node.outstanding * 3).U) -> 1.U(3.W),
        (busyCmCount * 10.U < (node.outstanding * 9).U) -> 2.U(3.W),
        true.B -> 3.U(3.W)
    ))
    private val hintSupported = supported(req) && req.Order === 0.U && req.TxnID === 0.U && !req.ExpCompAck
    private val hintFire = icn.rx.req.get.fire && isHermesReq
    private val hintDuplicate = duplicateCM || prefetchData.io.duplicate
    private val hintAccept = hintFire && hintSupported && !hintDuplicate && !writeHazard &&
        snCBusy < 2.U && hintCtrl.valid
    icn.rx.req.get.ready := isHermesReq || enqCtrl.valid
    prefetchData.io.invalidate.valid := icn.rx.req.get.fire && isWriteReq
    prefetchData.io.invalidate.bits := req.Addr(raw - 1, 6)

    // Only S1 requests without real predecessors can transfer. Nothing has yet
    // been displayed on CHI RSP or committed on the ordinary AXI AR path.
    private val decisions = VecInit(cms.map(cm => cm.prefetch.give.valid && supported(cm.prefetch.key)))
    private val decisionOH = PriorityEncoderOH(decisions.asUInt)
    private val decisionIdx = OHToUInt(decisionOH)
    private val decisionKey = Mux1H(decisionOH, cms.map(_.prefetch.key))
    private val decisionPayload = Mux1H(decisionOH, cms.map(_.prefetch.give.bits))
    private val mergeVec = VecInit((hermesIdBase until node.outstanding).map { i =>
        // S1 precedes the current ingress write in the architectural dependency chain.
        cms(i).prefetch.pure && prefetchData.io.reusable(i - hermesIdBase) &&
            sameKey(cms(i).prefetch.key, decisionKey)
    })
    private val mergeOH = PriorityEncoderOH(mergeVec.asUInt)
    private val canMerge = decisions.asUInt.orR && mergeVec.asUInt.orR
    prefetchData.io.query.valid := decisions.asUInt.orR && !canMerge
    prefetchData.io.query.bits.key := key(decisionKey)
    prefetchData.io.query.bits.cm := decisionIdx
    for ((cm, idx) <- cms.zipWithIndex) {
        val hintAllocate = hintAccept && hintCtrl.bits(idx)
        cm.prefetch.allocate := hintAllocate
        cm.icn.rx.req.valid := hintAllocate ||
            (icn.rx.req.get.valid && !isHermesReq && enqCtrl.valid && enqCtrl.bits(idx))
        cm.icn.rx.req.bits := req
        when(hintAllocate) { cm.icn.rx.req.bits.Opcode := ReqOpcode.ReadNoSnp }
        cm.icn.rx.data.valid := dataBuffer.io.toCmDat.valid && dataBuffer.io.toCmDat.bits.TxnID === idx.U
        cm.icn.rx.data.bits  := dataBuffer.io.toCmDat.bits

        cm.axi.b.valid     := axi.b.valid && axi.b.bits.id === idx.U
        cm.axi.b.bits      := axi.b.bits
        cm.io.readDataFire := readResponse.fire && readResponse.bits.id === idx.U
        cm.io.readDataLast := readResponse.bits._last
        cm.io.waitNum := waitNum
        cm.prefetch.completeHit := decisionOH(idx) && prefetchData.io.hit
        cm.prefetch.give.ready := decisionOH(idx) && canMerge
        cm.prefetch.take.valid := (if (idx < hermesIdBase) false.B else canMerge && mergeOH(idx - hermesIdBase))
        cm.prefetch.take.bits := decisionPayload
        cm.prefetch.release := (if (idx < hermesIdBase) false.B else prefetchData.io.finish(idx - hermesIdBase))
        if (idx >= hermesIdBase) {
            val i = idx - hermesIdBase
            prefetchData.io.start(i).valid := hintAllocate
            prefetchData.io.start(i).bits := key(req)
            prefetchData.io.claim(i) := cm.prefetch.take.fire
        }
    }
    private val enhancedRIndex = (axi.r.bits.id - hermesIdBase.U)(log2Ceil(hermesOutstanding).max(1) - 1, 0)
    private val claimedR = if (hermesOutstanding == 1) prefetchData.io.claimed(0)
        else prefetchData.io.claimed(enhancedRIndex)
    private val speculativeR = isHermesId(axi.r.bits.id) && (pureCM(axi.r.bits.id) || claimedR)
    prefetchData.io.memory.valid := axi.r.valid && speculativeR
    prefetchData.io.memory.bits := axi.r.bits
    readResponseArb.io.in(0).valid := axi.r.valid && !speculativeR
    readResponseArb.io.in(0).bits := axi.r.bits
    axi.r.ready := Mux(speculativeR, prefetchData.io.memory.ready, readResponseArb.io.in(0).ready)
    axi.b.ready := true.B
    private val outstandingRead = RegInit(VecInit(Seq.fill(node.outstanding)(false.B)))
    when(axi.ar.fire) {
        assert(!outstandingRead(axi.ar.bits.id), "AXI ID reused before last-R")
        outstandingRead(axi.ar.bits.id) := true.B
    }
    when(axi.r.valid) { assert(axi.r.bits.id < node.outstanding.U) }
    when(axi.r.fire) {
        assert(VecInit(cms.map(_.io.info.valid))(axi.r.bits.id))
        assert(outstandingRead(axi.r.bits.id) || (axi.ar.fire && axi.ar.bits.id === axi.r.bits.id))
        when(axi.r.bits._last) { outstandingRead(axi.r.bits.id) := false.B }
    }
    assert(PopCount(decisions) <= 1.U)
    assert(PopCount(mergeOH) <= 1.U)

    private val readDataPipe = Module(new Queue(new SnChiReadResponse(node.outstanding), entries = 1, pipe = true))
    private val ctrlVec      = VecInit(cms.map(_.io.info.bits))
    private val ctrlSel      = ctrlVec(readResponse.bits.id(log2Ceil(node.outstanding) - 1, 0))

    readDataPipe.io.enq.valid := readResponse.valid
    readResponse.ready        := readDataPipe.io.enq.ready

    readDataPipe.io.enq.bits.flit        := DontCare
    readDataPipe.io.enq.bits.flit.Data   := readResponse.bits.data
    readDataPipe.io.enq.bits.flit.Opcode := DatOpcode.CompData
    if (dw == 512) {
        readDataPipe.io.enq.bits.flit.DataID := 0.U
    } else if (dw == 256) {
        readDataPipe.io.enq.bits.flit.DataID := Cat(ctrlSel.addr(5), false.B) + (ctrlSel.readCnt << 1)
    } else if (dw == 128) {
        readDataPipe.io.enq.bits.flit.DataID := ctrlSel.addr(5, 4) + ctrlSel.readCnt
    } else {
        require(requirement = false, s"illegal DW $dw")
    }
    readDataPipe.io.enq.bits.flit.TxnID   := ctrlSel.returnTxnId.get
    readDataPipe.io.enq.bits.flit.SrcID   := node.nodeId.U
    readDataPipe.io.enq.bits.flit.TgtID   := ctrlSel.returnNid.get
    readDataPipe.io.enq.bits.flit.HomeNID := ctrlSel.srcId
    readDataPipe.io.enq.bits.flit.DBID    := ctrlSel.txnId
    readDataPipe.io.enq.bits.flit.Resp    := "b010".U
    readDataPipe.io.enq.bits.flit.RespErr := readResponse.bits.resp
    readDataPipe.io.enq.bits.flit.QoS     := ctrlSel.qos
    readDataPipe.io.enq.bits.flit.CBusy   := snCBusy
    readDataPipe.io.enq.bits.flit.BE :=
        Mux(ctrlSel.size === 6.U, Fill(bew, true.B), MaskGen(ctrlSel.addr, ctrlSel.size, bew))

    readDataPipe.io.enq.bits.cm := readResponse.bits.id
    readDataPipe.io.enq.bits.last := readResponse.bits._last
    icn.tx.data.get.valid := readDataPipe.io.deq.valid
    icn.tx.data.get.bits := readDataPipe.io.deq.bits.flit.asTypeOf(icn.tx.data.get.bits)
    readDataPipe.io.deq.ready := icn.tx.data.get.ready
    private val chiDone = readDataPipe.io.deq.fire && readDataPipe.io.deq.bits.last
    prefetchData.io.chiDone.valid := chiDone
    prefetchData.io.chiDone.bits := readDataPipe.io.deq.bits.cm
    cms.zipWithIndex.foreach { case (cm, i) =>
        cm.prefetch.chiDone := chiDone && readDataPipe.io.deq.bits.cm === i.U
    }

    ZJPerf.accumulate(Seq(
        ("zj_ddr_hermes_received", hintFire),
        ("zj_ddr_hermes_accepted", hintAccept),
        ("zj_ddr_hermes_reject_unsupported", hintFire && !hintSupported),
        ("zj_ddr_hermes_reject_duplicate", hintFire && hintSupported && hintDuplicate),
        ("zj_ddr_hermes_reject_write", hintFire && hintSupported && !hintDuplicate && writeHazard),
        ("zj_ddr_hermes_reject_busy", hintFire && hintSupported && !hintDuplicate && !writeHazard && snCBusy >= 2.U),
        ("zj_ddr_hermes_reject_no_cm",
            hintFire && hintSupported && !hintDuplicate && !writeHazard && snCBusy < 2.U && !hintCtrl.valid),
        ("zj_ddr_hermes_handoff", canMerge),
        ("zj_ddr_hermes_useful_bind", canMerge || prefetchData.io.hit),
        ("zj_ddr_hermes_buffer_hit", prefetchData.io.hit),
        ("zj_ddr_hermes_read_completed", prefetchData.io.filled),
        ("zj_ddr_hermes_installed", prefetchData.io.installed),
        ("zj_ddr_hermes_evicted_unused", prefetchData.io.evicted),
        ("zj_ddr_hermes_expired_unused", prefetchData.io.expired),
        ("zj_ddr_hermes_invalidated_unused", prefetchData.io.invalidated),
        ("zj_ddr_hermes_discarded_on_return", prefetchData.io.discarded),
        ("zj_ddr_hermes_consumed_before_data", prefetchData.io.consumedBefore),
        ("zj_ddr_hermes_consumed_partial", prefetchData.io.consumedPartial),
        ("zj_ddr_hermes_consumed_complete", prefetchData.io.consumedComplete),
        ("zj_ddr_hermes_error_unused", prefetchData.io.errorUnused),
        ("zj_ddr_hermes_error_beat", prefetchData.io.errored),
        ("zj_ddr_hermes_pinned_set_full", prefetchData.io.fullPinned)
    ))

    // The snapshot uses the state after this edge, matching accumulate's next-counter dump boundary.
    ZJPerf.snapshot("zj_ddr_hermes", prefetchData.io.live +& hintAccept - prefetchData.io.terminal)
    private val arClaimed = if (hermesOutstanding == 1) prefetchData.io.claimed(0)
        else prefetchData.io.claimed((axi.ar.bits.id - hermesIdBase.U)(log2Ceil(hermesOutstanding) - 1, 0))
    private val specArFire = axi.ar.fire && isHermesId(axi.ar.bits.id) && (pureCM(axi.ar.bits.id) || arClaimed)
    private val specLastR = axi.r.fire && speculativeR && axi.r.bits._last
    private val queuedCount = PopCount((0 until hermesOutstanding).map(i =>
        prefetchData.io.awaitingData(i) && !outstandingRead(hermesIdBase + i)))
    private val ddrCount = PopCount((0 until hermesOutstanding).map(i =>
        prefetchData.io.owned(i) && outstandingRead(hermesIdBase + i)))
    assert(prefetchData.io.live === queuedCount +& ddrCount +& prefetchData.io.completedCount)
    ZJPerf.snapshot("zj_ddr_hermes_queued", queuedCount +& hintAccept - specArFire)
    ZJPerf.snapshot("zj_ddr_hermes_ddr_inflight", ddrCount +& specArFire - specLastR)
    ZJPerf.snapshot("zj_ddr_hermes_complete", prefetchData.io.completedAfter)
    ZJPerf.snapshot("zj_ddr_hermes_bound", prefetchData.io.boundAfter)
    for ((name, count, cap) <- Seq(
        ("complete", prefetchData.io.completedCount, hermesEntries + hermesOutstanding),
        ("queued", queuedCount, hermesOutstanding),
        ("ddr_inflight", ddrCount, hermesOutstanding),
        ("bound", prefetchData.io.boundCount, node.outstanding)
    )) {
        ZJPerf.distribution(s"zj_ddr_hermes_${name}", count, true.B, Seq(HistogramRange(0, cap + 1, 1)))
    }
    for ((name, code) <- Seq("stream" -> 0, "l1_stride" -> 1, "l1_berti" -> 2, "sms" -> 3,
        "nl" -> 4, "vbop" -> 5, "pbop" -> 6, "tp" -> 7, "cdp" -> 8, "hermes_demand" -> 9, "unknown" -> 15)) {
        ZJPerf.accumulate(s"zj_ddr_hermes_source_$name", hintAccept && req.RSVDC === code.U)
    }

    ZJPerf.whenEnabled {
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
                ("read_req_cnt", icn.rx.req.get.fire && !isWriteReq && !isHermesReq),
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
