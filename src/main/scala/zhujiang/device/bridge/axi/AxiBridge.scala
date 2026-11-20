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
        addr0(compareTagBits + tagOffset - 1, tagOffset) === addr1(compareTagBits + tagOffset - 1, tagOffset)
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

    private val arArb = Module(new ConditionVipArbiter(new AXFlit(axiParams), node.outstanding, axSelFunc))
    private val hermes = Module(new HermesPrefetchBuffer(
        axiParams, hermesIdBase, hermesEntries, hermesOutstanding
    ))
    hermes.io.demandAr <> arArb.io.out
    axi.ar <> hermes.io.memoryAr
    hermes.io.memoryR <> axi.r
    private val readResponse = hermes.io.demandR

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
    working := RegNext(Cat(cms.map(_.io.info.valid) ++ chiTxV :+ hermes.io.working).orR)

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
    private val isHermesReq       = req.Opcode === ReqOpcode.PrefetchTgt
    private val isWriteReq        = !isHermesReq && req.Opcode =/= ReqOpcode.ReadNoSnp
    private val writeEntries      = RegInit(VecInit(Seq.fill(node.outstanding)(false.B)))
    private val writePending      = cms.zip(writeEntries).map { case (cm, wr) => cm.io.info.valid && wr }.reduce(_ || _)
    hermes.io.hint.valid := icn.rx.req.get.fire && isHermesReq
    hermes.io.hint.bits.addr := req.Addr
    hermes.io.invalidate := icn.rx.req.get.fire && isWriteReq
    hermes.io.writePending := writePending
    when(icn.rx.req.get.fire && isHermesReq) {
        assert(req.TxnID === 0.U, "PrefetchTgt must not allocate a transaction ID")
        assert(!req.ExpCompAck, "PrefetchTgt must not expect a completion acknowledgement")
    }
    private val reqTagMatchVec    = VecInit(shouldBeWaited.zip(cmAddrSeq).map(elm => elm._1 && compareTag(elm._2, req.Addr)))
    private val reqTagMatchVecReg = RegEnable(reqTagMatchVec, icn.rx.req.get.fire)
    private val waitNum           = PopCount(reqTagMatchVecReg)

    private val busyEntries = cms.map(_.io.info.valid)
    private val enqCtrl = PickOneLow(busyEntries.zipWithIndex.map { case (busy, i) =>
        if (i < hermesIdBase) busy else busy || hermes.io.readIdBusy(i - hermesIdBase)
    })
    hermes.io.demandIdReserved := VecInit((0 until hermesOutstanding).map { i =>
        val cmIdx = hermesIdBase + i
        cms(cmIdx).io.info.valid ||
            (icn.rx.req.get.valid && !isHermesReq && enqCtrl.valid && enqCtrl.bits(cmIdx))
    }).asUInt
    // CHI E.b CBusy uses the same 4-level occupancy encoding as HN PoS:
    // 0: <50%, 1: <75%, 2: <90%, 3: >=90%.
    private val busyCmCount = PopCount(busyEntries)
    private val busyReadResourceCount = busyCmCount + hermes.io.readIdsUsed
    snCBusy := PriorityMux(
        Seq(
            (busyReadResourceCount < (node.outstanding * 0.5).toInt.U)  -> 0.U(3.W),
            (busyReadResourceCount < (node.outstanding * 0.75).toInt.U) -> 1.U(3.W),
            (busyReadResourceCount < (node.outstanding * 0.9).toInt.U)  -> 2.U(3.W),
            true.B                                            -> 3.U(3.W)
        )
    )

    icn.rx.req.get.ready := isHermesReq || enqCtrl.valid
    axi.b.ready          := true.B

    for ((cm, idx) <- cms.zipWithIndex) {
        cm.icn.rx.req.valid  := icn.rx.req.get.valid && !isHermesReq && enqCtrl.bits(idx)
        cm.icn.rx.req.bits   := icn.rx.req.get.bits.asTypeOf(new ReqFlit(true))
        cm.icn.rx.data.valid := dataBuffer.io.toCmDat.valid && dataBuffer.io.toCmDat.bits.TxnID === idx.U
        cm.icn.rx.data.bits  := dataBuffer.io.toCmDat.bits

        cm.axi.b.valid     := axi.b.valid && axi.b.bits.id === idx.U
        cm.axi.b.bits      := axi.b.bits
        cm.io.readDataFire := readResponse.fire && readResponse.bits.id === idx.U
        cm.io.readDataLast := readResponse.bits.last
        cm.io.waitNum      := waitNum
        when(cm.icn.rx.req.fire) {
            writeEntries(idx) := isWriteReq
        }
    }

    private val readDataPipe = Module(new Queue(gen = new DataFlit, entries = 1, pipe = true))
    private val ctrlVec      = VecInit(cms.map(_.io.info.bits))
    private val ctrlSel      = ctrlVec(readResponse.bits.id(log2Ceil(node.outstanding) - 1, 0))

    readDataPipe.io.enq.valid := readResponse.valid
    readResponse.ready        := readDataPipe.io.enq.ready

    readDataPipe.io.enq.bits        := DontCare
    readDataPipe.io.enq.bits.Data   := readResponse.bits.data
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
    readDataPipe.io.enq.bits.SrcID   := node.nodeId.U
    readDataPipe.io.enq.bits.TgtID   := ctrlSel.returnNid.get
    readDataPipe.io.enq.bits.HomeNID := ctrlSel.srcId
    readDataPipe.io.enq.bits.DBID    := ctrlSel.txnId
    readDataPipe.io.enq.bits.Resp    := "b010".U
    readDataPipe.io.enq.bits.RespErr := readResponse.bits.resp
    readDataPipe.io.enq.bits.QoS     := ctrlSel.qos
    readDataPipe.io.enq.bits.CBusy   := snCBusy
    readDataPipe.io.enq.bits.BE      := Mux(ctrlSel.size === 6.U, Fill(bew, true.B), MaskGen(ctrlSel.addr, ctrlSel.size, bew))

    connIcn(icn.tx.data.get, readDataPipe.io.deq)

    private val hermesFire = icn.rx.req.get.fire && isHermesReq
    private val hermesRead = axi.ar.fire && isHermesId(axi.ar.bits.id)
    ZJPerf.accumulate(
        Seq(
            ("zj_ddr_hermes_received", hermesFire),
            ("zj_ddr_hermes_accepted", hermes.io.accepted),
            ("zj_ddr_hermes_dropped", hermes.io.dropped),
            ("zj_ddr_hermes_duplicate", hermes.io.duplicate),
            ("zj_ddr_hermes_read_issued", hermesRead),
            ("zj_ddr_hermes_read_completed", hermes.io.completed),
            ("zj_ddr_hermes_read_error", hermes.io.error),
            ("zj_ddr_hermes_useful", hermes.io.hit),
            ("zj_ddr_hermes_merge_before_data", hermes.io.mergeEmpty),
            ("zj_ddr_hermes_merge_partial_data", hermes.io.mergePartial),
            ("zj_ddr_hermes_hit_complete_data", hermes.io.hitComplete),
            ("zj_ddr_hermes_observed_cycles", true.B),
            ("zj_ddr_hermes_buffer_nonempty_cycles", hermes.io.occupancy =/= 0.U),
            ("zj_ddr_hermes_buffer_full_cycles", hermes.io.full),
            ("zj_ddr_hermes_buffer_full_drop", hermesFire && hermes.io.full),
            ("zj_ddr_hermes_read_limit_cycles", hermes.io.readLimitBlocked),
            ("zj_ddr_hermes_source_stream", hermes.io.accepted && req.RSVDC === 0.U),
            ("zj_ddr_hermes_source_stride", hermes.io.accepted && req.RSVDC === 1.U),
            ("zj_ddr_hermes_source_berti", hermes.io.accepted && req.RSVDC === 2.U),
            ("zj_ddr_hermes_source_sms", hermes.io.accepted && req.RSVDC === 3.U),
            ("zj_ddr_hermes_source_nl", hermes.io.accepted && req.RSVDC === 4.U),
            ("zj_ddr_hermes_source_vbop", hermes.io.accepted && req.RSVDC === 5.U),
            ("zj_ddr_hermes_source_pbop", hermes.io.accepted && req.RSVDC === 6.U),
            ("zj_ddr_hermes_source_tp", hermes.io.accepted && req.RSVDC === 7.U),
            ("zj_ddr_hermes_source_cdp", hermes.io.accepted && req.RSVDC === 8.U),
            ("zj_ddr_hermes_source_demand", hermes.io.accepted && req.RSVDC === 9.U),
            ("zj_ddr_hermes_source_unknown", hermes.io.accepted && req.RSVDC === 15.U)
        )
    )

    // Sums are entry-cycles. Histograms and maxima use the same all-cycle population.
    private val hermesOccupancies = Seq(
        ("buffer", hermes.io.occupancy, hermesEntries),
        ("queued", hermes.io.queuedCount, hermesEntries),
        ("partial", hermes.io.partialCount, hermesEntries),
        ("complete", hermes.io.completeCount, hermesEntries),
        ("bound", hermes.io.boundCount, hermesEntries),
        ("read_ids", hermes.io.readIdsUsed, hermesOutstanding),
        ("ddr_inflight", hermes.io.ddrOutstanding, hermesOutstanding)
    )
    for ((name, count, capacity) <- hermesOccupancies) {
        ZJPerf.max(s"zj_ddr_hermes_${name}_occupancy", count, true.B)
        ZJPerf.distribution(
            s"zj_ddr_hermes_${name}_occupancy", count, true.B,
            Seq(HistogramRange(0, capacity + 1, 1)), includeMinMax = false
        )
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
