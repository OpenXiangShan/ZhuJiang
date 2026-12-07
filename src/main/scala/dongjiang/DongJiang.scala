package dongjiang

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import zhujiang.chi._
import dongjiang.utils._
import dongjiang.bundle._
import dongjiang.frontend._
import dongjiang.backend._
import dongjiang.directory._
import dongjiang.data._
import dongjiang.prefetch.HnPBestOffsetPrefetch
import xijiang._
import xijiang.router.base.DeviceIcnBundle
import zhujiang.chi.FlitHelper.connIcn
import dongjiang.frontend.decode.Decode._
import xs.utils.debug.HardwareAssertion
import xs.utils.sram.SramPowerCtl
import zhujiang.ZJParametersKey
import zhujiang.utils.SramPwrCtlBoring
import zhujiang.perf.ZJPerf
import xs.utils.FileRegisters
import utility.{CBusyPolicy, CBusyPredictor, CBusyRuntimeConfig, Constantin}

class DJConfigIO(implicit p: Parameters) extends DJBundle {
    val ci       = Input(UInt(ciBits.W))
    val closeLLC = Input(Bool())
    val bankId   = Input(UInt(bankBits.W))
}

class DongJiang(lanNode: Node, bbnNode: Option[Node] = None)(implicit p: Parameters) extends DJModule with ImplicitClock with ImplicitReset {
    override def isTopModule: Boolean = true

    val io = IO(new Bundle {

        val flushCache = new DJBundle {
            val req = Input(Valid(UInt(nrBank.W)))
            val ack = Output(UInt(nrBank.W))
        }
        val working = Output(Bool())
        val prefetchProbe = Flipped(Decoupled(UInt(addrBits.W)))
        val prefetchProbeResp = Valid(new Bundle {
            val llcHit = Bool()
            val sfHit = Bool()
            val busy = Bool()
        })

        val config = new DJConfigIO()

        val lan       = new DeviceIcnBundle(lanNode)
        val bbnOpt    = if (hasBBN) Some(new DeviceIcnBundle(bbnNode.get)) else None
        val ramPwrCtl = new SramPowerCtl
    })

    io.flushCache.ack := DontCare

    var hnNodeSeq = Seq(lanNode)
    if (hasBBN) {
        require(bbnNode.nonEmpty)
        require(bbnNode.get.nodeType == NodeType.HX)
        hnNodeSeq = hnNodeSeq ++ Seq(bbnNode.get)
    } else {
        require(bbnNode.isEmpty)
    }
    require(lanNode.nodeType == NodeType.HF)

    def setRx(flit: Flit, t: Int): Flit = { val temp = WireInit(flit); temp.tgt := t.U; temp }
    val icnVec = Wire(MixedVec(hnNodeSeq.map(n => new DeviceIcnBundle(n))))

    icnVec.head <> io.lan
    icnVec.foreach(_.tx.debug.foreach(_ := DontCare))
    icnVec.head.rx.req.get.bits  := setRx(io.lan.rx.req.get.bits.asTypeOf(new ReqFlit(false)), LAN)
    icnVec.head.rx.resp.get.bits := setRx(io.lan.rx.resp.get.bits.asTypeOf(new RespFlit()), LAN)
    icnVec.head.rx.data.get.bits := setRx(io.lan.rx.data.get.bits.asTypeOf(new DataFlit()), LAN)
    if (hasHPR) {
        icnVec.head.rx.hpr.get.bits := setRx(io.lan.rx.hpr.get.bits.asTypeOf(new ReqFlit(false)), LAN)
    }

    if (hasBBN) {
        icnVec.last                   <> io.bbnOpt.get
        icnVec.last.rx.req.get.bits   := setRx(io.bbnOpt.get.rx.req.get.bits.asTypeOf(new ReqFlit(false)), BBN)
        icnVec.last.rx.snoop.get.bits := setRx(io.bbnOpt.get.rx.snoop.get.bits.asTypeOf(new SnoopFlit()), BBN)
        icnVec.last.rx.resp.get.bits  := setRx(io.bbnOpt.get.rx.resp.get.bits.asTypeOf(new RespFlit()), BBN)
        icnVec.last.rx.data.get.bits  := setRx(io.bbnOpt.get.rx.data.get.bits.asTypeOf(new DataFlit()), BBN)
        if (hasHPR) {
            icnVec.last.rx.hpr.get.bits := setRx(io.bbnOpt.get.rx.hpr.get.bits.asTypeOf(new ReqFlit(false)), BBN)
        }
    }

    val frontends = (0 until djparam.nrDirBank).map(i => Module(new Frontend(perfBankId = i)))
    val backend   = Module(new Backend())
    val directory = Module(new Directory())
    val dataBlock = Module(new DataBlock())
    val chiXbar   = Module(new ChiXbar())

    val workSftReg = RegInit(0.U((readDirLatency.max(readDsLatency) * 2).W))
    workSftReg := Cat(frontends.map(_.io.working).reduce(_ | _), workSftReg(workSftReg.getWidth - 1, 1))
    private val probePending = RegInit(false.B)
    private val probeAddr = Reg(UInt(addrBits.W))
    private val probeConflict = RegInit(false.B)
    private val probeQueryAddr = Mux(probePending, probeAddr, io.prefetchProbe.bits)
    private val probeQuery = Wire(new Addr)
    probeQuery.addr := io.prefetchProbe.bits
    private val probeBank = probeQuery.Addr.dirBank
    frontends.foreach(_.io.prefetchProbeAddr := probeQueryAddr)
    private val probeBusy = frontends.map(_.io.prefetchProbeBusy).reduce(_ || _)
    directory.io.probeVec.zipWithIndex.foreach { case (probe, i) =>
        probe.valid := io.prefetchProbe.valid && !probePending && probeBank === i.U
        probe.bits.addr := io.prefetchProbe.bits
    }
    io.prefetchProbe.ready := !probePending && Mux1H(
        (0 until djparam.nrDirBank).map(i => probeBank === i.U), directory.io.probeVec.map(_.ready)
    )
    private val probeResponses = directory.io.probeRespVec
    io.prefetchProbeResp.valid := probeResponses.map(_.valid).reduce(_ || _)
    io.prefetchProbeResp.bits.llcHit := probeResponses.map(r => r.valid && r.bits.llcHit).reduce(_ || _)
    io.prefetchProbeResp.bits.sfHit := probeResponses.map(r => r.valid && r.bits.sfHit).reduce(_ || _)
    io.prefetchProbeResp.bits.busy := probeConflict || probeBusy
    when(io.prefetchProbe.fire) {
        probePending := true.B
        probeAddr := io.prefetchProbe.bits
        probeConflict := probeBusy
    }.elsewhen(probePending) {
        probeConflict := probeConflict || probeBusy
    }
    when(io.prefetchProbeResp.valid) {
        probePending := false.B
        HardwareAssertion.withEn(probePending, io.prefetchProbeResp.valid)
    }
    private val pressureWorking = WireDefault(false.B)
    io.working := workSftReg.orR || probePending || io.prefetchProbe.valid || pressureWorking

    frontends.zipWithIndex.foreach { case (a, b) => a.io.dirBank := b.U }
    frontends.foreach(_.io.config := io.config)
    directory.io.config := io.config
    backend.io.config   := io.config

    val hnPbop = Module(new HnPBestOffsetPrefetch())
    val hnPbopThrottle = Wire(Bool())
    val snCBusy = RegInit(0.U(3.W))
    val snCBusyIdle = RegInit(0.U(10.W))
    val snHard = io.lan.tx.req.get.valid && !io.lan.tx.req.get.ready
    private val snPressureMode = CBusyRuntimeConfig.mode("hnCBusyMode")
    private val snPressurePredictor = Module(new CBusyPredictor(snNodeIdSeq.size))
    CBusyRuntimeConfig.connect(snPressurePredictor.io.config, "hnCbusy", "")
    pressureWorking := snPressureMode === 2.U && snPressurePredictor.io.working
    private val hnPbopCBusyGateEnable = Constantin.createRecord("hnPbopCBusyGateEnable", initValue = false)
    private val predictedSnPressure = CBusyPolicy.max(snPressurePredictor.io.state.toSeq)
    private val selectedSnPressure = CBusyPolicy.select(snPressureMode, snCBusy, predictedSnPressure)
    val snHint = hnPbopCBusyGateEnable && selectedSnPressure >= 2.U
    val snAdmitDemandOnly = snHint || snHard
    hnPbop.io.bankId := io.config.bankId

    val rxReqFromIcn = Wire(Vec(nrIcn, Decoupled(new ReqFlit(false))))
    rxReqFromIcn.zip(icnVec.map(_.rx.req.get)).foreach { case (a, b) => connIcn(a, b) }

    val demandTrainSel = VecInit(rxReqFromIcn.map { req =>
        val opcode = req.bits.Opcode
        req.fire && (
            opcode === ReqOpcode.ReadNotSharedDirty ||
            opcode === ReqOpcode.ReadUnique ||
            opcode === ReqOpcode.ReadShared ||
            opcode === ReqOpcode.ReadClean ||
            opcode === ReqOpcode.ReadOnce
        )
    })
    val demandTrainOH = PriorityEncoderOH(demandTrainSel)
    val pbopTrainBuf = Module(new Queue(UInt(addrBits.W), entries = 4))
    pbopTrainBuf.io.enq.valid := demandTrainSel.asUInt.orR
    pbopTrainBuf.io.enq.bits := Mux1H(demandTrainOH, rxReqFromIcn.map(_.bits.Addr))
    hnPbop.io.train <> pbopTrainBuf.io.deq

    val rxReqToXbar = Wire(Vec(nrIcn, Decoupled(new ReqFlit(false))))
    rxReqToXbar.zipWithIndex.foreach { case (out, i) =>
        val injectHere = (i == 0).B
        val takePbop = injectHere && hnPbop.io.req.valid && !rxReqFromIcn(i).valid && !hnPbopThrottle
        out.valid := Mux(takePbop, hnPbop.io.req.valid, rxReqFromIcn(i).valid)
        out.bits := Mux(takePbop, hnPbop.io.req.bits, rxReqFromIcn(i).bits)
        rxReqFromIcn(i).ready := Mux(takePbop, false.B, out.ready)
    }
    hnPbop.io.req.ready := rxReqToXbar.head.ready && !rxReqFromIcn.head.valid && !hnPbopThrottle
    chiXbar.io.rxReq.inVec.zip(rxReqToXbar).foreach { case (a, b) => a <> b }
    chiXbar.io.rxReq.outVec.zip(frontends.map(_.io.rxReq)).foreach { case (a, b) => a <> b }

    if (hasHPR) {
        chiXbar.io.rxHpr.inVec.get.zip(icnVec.map(_.rx.hpr.get)).foreach { case (hpr, icn) =>
            hpr.valid := icn.valid
            hpr.bits  := icn.bits.asTypeOf(hpr.bits)
            icn.ready := hpr.ready
        }
    }
    chiXbar.io.rxHpr.outVec.zip(frontends.map(_.io.rxHpr)).foreach { case (a, b) => a <> b }

    if (hasBBN) {
        connIcn(chiXbar.io.rxSnp.in.get, icnVec.last.rx.snoop.get)
        chiXbar.io.rxSnp.outVec.get.zip(frontends.map(_.io.rxSnp.get)).foreach { case (a, b) => a <> b }
    }

    val rxRspArb = Module(new Arbiter(new RespFlit, nrIcn))
    rxRspArb.io.in.zip(icnVec.map(_.rx.resp)).foreach { case (a, b) => a <> b.get }
    connIcn(backend.io.rxRsp, rxRspArb.io.out)

    val rxDatArb = Module(new Arbiter(new DataFlit, nrIcn))
    rxDatArb.io.in.zip(icnVec.map(_.rx.data)).foreach { case (a, b) => a <> b.get }
    connIcn(dataBlock.io.rxDat, rxDatArb.io.out)
    backend.io.rxDat.valid := rxDatArb.io.out.fire
    backend.io.rxDat.bits  := rxDatArb.io.out.bits

    chiXbar.io.txReq.in <> backend.io.txReq
    chiXbar.io.txReq.outVec.zip(icnVec.map(_.tx.req.get)).foreach { case (a, b) => connIcn(b, a) }

    chiXbar.io.txSnp.in <> backend.io.txSnp
    chiXbar.io.txSnp.outVec.zip(icnVec.map(_.tx.snoop.get)).foreach { case (a, b) => connIcn(b, a) }

    chiXbar.io.txRsp.in <> backend.io.txRsp
    chiXbar.io.txRsp.outVec.zip(icnVec.map(_.tx.resp.get)).foreach { case (a, b) => connIcn(b, a) }

    chiXbar.io.txDat.in <> dataBlock.io.txDat
    chiXbar.io.txDat.outVec.zip(icnVec.map(_.tx.data.get)).foreach { case (a, b) => connIcn(b, a) }

    val alrUsePos = frontends.map(_.io.alrUsePoS).reduce(_ +& _); dontTouch(alrUsePos)
    val posBusy = PriorityMux(
        Seq(
            (alrUsePos < (djparam.nrPoS * 0.5).toInt.U)  -> "b00".U,
            (alrUsePos < (djparam.nrPoS * 0.75).toInt.U) -> "b01".U,
            (alrUsePos < (djparam.nrPoS * 0.9).toInt.U)  -> "b10".U,
            true.B                                       -> "b11".U
        )
    )
    // Sample SN CBusy from CHI E.b RSP/DAT for local pBOP and QoS admission.
    // Decay a stale hint because DMT completions may never return to HN.
    // Do not fold SN occupancy into the CBusy sent back to RN.
    val rspFromSn = rxRspArb.io.out.fire && fromLanXNode(rxRspArb.io.out.bits.SrcID, snNodeIdSeq)
    val datFromSn = rxDatArb.io.out.fire && fromLanXNode(rxDatArb.io.out.bits.SrcID, snNodeIdSeq)
    Seq(
        (rspFromSn, rxRspArb.io.out.bits.SrcID, rxRspArb.io.out.bits.CBusy),
        (datFromSn, rxDatArb.io.out.bits.SrcID, rxDatArb.io.out.bits.CBusy)
    ).zipWithIndex.foreach { case ((fire, src, busy), lane) =>
        val matches = VecInit(snNodeIdSeq.map(id => src === id.U))
        snPressurePredictor.io.samples(lane).valid := fire && snPressureMode === 2.U
        snPressurePredictor.io.samples(lane).bits.endpoint := OHToUInt(matches)
        snPressurePredictor.io.samples(lane).bits.busy := busy
    }
    when(rspFromSn || datFromSn) {
        val rspCBusy = Mux(rspFromSn, rxRspArb.io.out.bits.CBusy, 0.U)
        val datCBusy = Mux(datFromSn, rxDatArb.io.out.bits.CBusy, 0.U)
        snCBusy := Mux(rspCBusy > datCBusy, rspCBusy, datCBusy)
        snCBusyIdle := 0.U
    }.elsewhen(snCBusy(1, 0) =/= 0.U) {
        // DMT completions may never return to HN. Decay a stale hint so
        // already-accepted prefetch can drain and demand cannot deadlock.
        when(snCBusyIdle === 1023.U) {
            snCBusy := 0.U
            snCBusyIdle := 0.U
        }.otherwise {
            snCBusyIdle := snCBusyIdle + 1.U
        }
    }
    val posCBusy = Cat(0.U(1.W), posBusy)
    val posHot = posBusy >= 2.U
    hnPbopThrottle := posHot || snAdmitDemandOnly
    hnPbop.io.enable := !hnPbopThrottle
    chiXbar.io.cBusy := RegNext(posCBusy)
    frontends.foreach(_.io.snAdmitDemandOnly := snAdmitDemandOnly)

    frontends.zipWithIndex.foreach { case (f, i) =>
        f.io.respDir   := directory.io.rRespVec(i)
        f.io.reqPosVec := backend.io.reqPosVec2(i)
        f.io.updPosTag := backend.io.updPosTag
        f.io.cleanPoS  := backend.io.cleanPoS
        f.io.getAddrVec.zip(backend.io.getAddrVec).foreach { case (a, b) => a.hnIdx := b.hnIdx }
        if (hasBBN) {
            f.io.updPosNest.get := backend.io.updPosNest.get
        }
    }

    directory.io.readVec.zip(frontends.map(_.io.readDir)).foreach { case (a, b) => a <> b }
    directory.io.write  <> backend.io.writeDir
    directory.io.unlock := backend.io.unlock

    backend.io.respDir  := directory.io.wResp
    backend.io.fastResp <> fastRRArb(frontends.map(_.io.fastResp))
    backend.io.dataResp := dataBlock.io.resp
    backend.io.cmtTaskVec.zip(frontends.map(_.io.cmtTask)).foreach { case (a, b) => a <> b }
    backend.io.getAddrVec.zip(frontends.map(_.io.getAddrVec).transpose).foreach { case (a, b) =>
        a.result := VecInit(b.map(_.result))(a.hnIdx.dirBank)
    }
    backend.io.posRespVec2.zip(frontends.map(_.io.posRespVec)).foreach { case (a, b) => a <> b }

    dataBlock.io.updHnTxnID := backend.io.updHnTxnID
    dataBlock.io.cleanDB    <> fastArb.validOut(Seq(fastRRArb(frontends.map(_.io.cleanDB)), backend.io.cleanDB))
    dataBlock.io.reqDB      <> fastArb(Seq(backend.io.reqDB, fastRRArb(frontends.map(_.io.reqDB_s3)), fastRRArb(frontends.map(_.io.reqDB_s1))))
    dataBlock.io.task       := fastArb.validOut(Seq(backend.io.dataTask, fastRRArb(frontends.map(_.io.fastData))))

    SramPwrCtlBoring.getSrc() := io.ramPwrCtl
    HardwareAssertion.placePipe(3)

    ZJPerf.whenEnabled {
        val hnIngressStall    = io.lan.rx.bundleMap.values.map(ch => ch.valid && !ch.ready).reduce(_ || _)
        val hnEgressStall     = io.lan.tx.bundleMap.values.map(ch => ch.valid && !ch.ready).reduce(_ || _)
        val hnTopDownPressure = hnIngressStall || hnEgressStall
        // Classify only from CHI payload opcodes visible at the HN LAN boundary.
        val txDatOp  = io.lan.tx.data.get.bits.asTypeOf(new DataFlit()).Opcode
        val txDatIsSnpResp = txDatOp === DatOpcode.SnpRespData || txDatOp === DatOpcode.SnpRespDataPtl ||
            txDatOp === DatOpcode.SnpRespDataFwded
        val txDatIsResp = txDatOp === DatOpcode.CompData || txDatOp === DatOpcode.DataSepResp || txDatIsSnpResp
        val txDatIsWrite = txDatOp === DatOpcode.CopyBackWriteData || txDatOp === DatOpcode.NonCopyBackWriteData ||
            txDatOp === DatOpcode.NCBWrDataCompAck
        val rxDatOp  = io.lan.rx.data.get.bits.asTypeOf(new DataFlit()).Opcode
        val rxDatIsSnpResp = rxDatOp === DatOpcode.SnpRespData || rxDatOp === DatOpcode.SnpRespDataPtl ||
            rxDatOp === DatOpcode.SnpRespDataFwded
        val rxDatIsWr = rxDatOp === DatOpcode.CopyBackWriteData || rxDatOp === DatOpcode.NonCopyBackWriteData ||
            rxDatOp === DatOpcode.NCBWrDataCompAck
        val txRspOp = io.lan.tx.resp.get.bits.asTypeOf(new RespFlit()).Opcode
        val rxRspOp = io.lan.rx.resp.get.bits.asTypeOf(new RespFlit()).Opcode
        val txRspIsSnpResp = txRspOp === RspOpcode.SnpResp || txRspOp === RspOpcode.SnpRespFwded
        val rxRspIsSnpResp = rxRspOp === RspOpcode.SnpResp || rxRspOp === RspOpcode.SnpRespFwded
        val txSnpReqStall = io.lan.tx.snoop.get.valid && !io.lan.tx.snoop.get.ready
        val rxSnpRespRspStall = io.lan.rx.resp.get.valid && !io.lan.rx.resp.get.ready && rxRspIsSnpResp
        val rxSnpRespDatStall = io.lan.rx.data.get.valid && !io.lan.rx.data.get.ready && rxDatIsSnpResp
        val rxSnpRespStall = rxSnpRespRspStall || rxSnpRespDatStall
        var xsPerfSeq = Seq(
            ("zj_hn_lan_rx_req_fire", io.lan.rx.req.get.fire),
            ("zj_hn_lan_rx_req_stall", io.lan.rx.req.get.valid && !io.lan.rx.req.get.ready),
            ("zj_hn_pbop_train", hnPbop.io.train.fire),
            ("zj_hn_pbop_req", hnPbop.io.req.fire),
            ("zj_hn_pbop_req_stall", hnPbop.io.req.valid && !hnPbop.io.req.ready),
            ("zj_hn_pbop_throttled", hnPbopThrottle),
            ("zj_hn_pbop_hold_by_sn", hnPbop.io.req.valid && snAdmitDemandOnly),
            ("zj_hn_pbop_hold_by_pos", hnPbop.io.req.valid && posHot && !snAdmitDemandOnly),
            ("zj_hn_sn_admit_demand_only", snAdmitDemandOnly),
            ("zj_hn_sn_hint", snHint),
            ("zj_hn_sn_hard", snHard),
            ("zj_hn_pos_hot", posHot),
            ("zj_hn_sn_cbusy_hot", snCBusy(1, 0) >= 2.U),
            ("zj_hn_sn_cbusy_sample", rspFromSn || datFromSn),
            ("zj_hn_sn_cbusy_decay", snCBusyIdle === 1023.U && snCBusy(1, 0) =/= 0.U),
            ("zj_hn_lan_rx_dat_fire", io.lan.rx.data.get.fire),
            ("zj_hn_lan_rx_dat_stall", io.lan.rx.data.get.valid && !io.lan.rx.data.get.ready),
            ("zj_hn_lan_rx_dat_stall_write", io.lan.rx.data.get.valid && !io.lan.rx.data.get.ready && rxDatIsWr),
            ("zj_hn_lan_rx_dat_stall_snp_resp", rxSnpRespDatStall),
            ("zj_hn_lan_rx_dat_stall_other", io.lan.rx.data.get.valid && !io.lan.rx.data.get.ready && !rxDatIsWr && !rxDatIsSnpResp),
            ("zj_hn_lan_rx_rsp_fire", io.lan.rx.resp.get.fire),
            ("zj_hn_lan_rx_rsp_stall", io.lan.rx.resp.get.valid && !io.lan.rx.resp.get.ready),
            ("zj_hn_lan_rx_rsp_stall_snp_resp", rxSnpRespRspStall),
            ("zj_hn_lan_rx_rsp_stall_other", io.lan.rx.resp.get.valid && !io.lan.rx.resp.get.ready && !rxRspIsSnpResp),
            ("zj_hn_lan_tx_req_fire", io.lan.tx.req.get.fire),
            ("zj_hn_lan_tx_req_stall", io.lan.tx.req.get.valid && !io.lan.tx.req.get.ready),
            ("zj_hn_lan_tx_dat_fire", io.lan.tx.data.get.fire),
            ("zj_hn_lan_tx_dat_stall", io.lan.tx.data.get.valid && !io.lan.tx.data.get.ready),
            ("zj_hn_lan_tx_dat_stall_resp", io.lan.tx.data.get.valid && !io.lan.tx.data.get.ready && txDatIsResp),
            ("zj_hn_lan_tx_dat_stall_snp_resp", io.lan.tx.data.get.valid && !io.lan.tx.data.get.ready && txDatIsSnpResp),
            ("zj_hn_lan_tx_dat_stall_write", io.lan.tx.data.get.valid && !io.lan.tx.data.get.ready && txDatIsWrite),
            ("zj_hn_lan_tx_dat_stall_other", io.lan.tx.data.get.valid && !io.lan.tx.data.get.ready && !txDatIsResp && !txDatIsWrite),
            ("zj_hn_lan_tx_rsp_fire", io.lan.tx.resp.get.fire),
            ("zj_hn_lan_tx_rsp_stall", io.lan.tx.resp.get.valid && !io.lan.tx.resp.get.ready),
            ("zj_hn_lan_tx_rsp_stall_snp_resp", io.lan.tx.resp.get.valid && !io.lan.tx.resp.get.ready && txRspIsSnpResp),
            ("zj_hn_lan_tx_snp_fire", io.lan.tx.snoop.get.fire),
            ("zj_hn_lan_tx_snp_stall", io.lan.tx.snoop.get.valid && !io.lan.tx.snoop.get.ready),
            ("zj_hn_snoop_req_stall", txSnpReqStall),
            ("zj_hn_snoop_resp_stall", rxSnpRespStall),
            ("zj_hn_snoop_resp_rsp_stall", rxSnpRespRspStall),
            ("zj_hn_snoop_resp_dat_stall", rxSnpRespDatStall),
            ("zj_hn_topdown_pressure_cycle", hnTopDownPressure)
        )
        if (hasHPR) {
            xsPerfSeq = xsPerfSeq ++ Seq(
                ("zj_hn_lan_rx_hpr_fire", io.lan.rx.hpr.get.fire),
                ("zj_hn_lan_rx_hpr_stall", io.lan.rx.hpr.get.valid && !io.lan.rx.hpr.get.ready)
            )
        }
        ZJPerf.accumulate(xsPerfSeq)
    }
}
