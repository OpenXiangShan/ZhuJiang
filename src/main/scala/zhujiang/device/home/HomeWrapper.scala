package zhujiang.device.home

import chisel3._
import chisel3.experimental.hierarchy.{instantiable, public}
import chisel3.util._
import dongjiang.DongJiang
import utility.Constantin
import org.chipsalliance.cde.config.Parameters
import xijiang.router.base.DeviceIcnBundle
import xijiang.{Node, NodeType}
import xs.utils.ResetRRArbiter
import xs.utils.debug.{HAssert, HardwareAssertion, HardwareAssertionKey}
import xs.utils.dft.{BaseTestBundle, PowerDomainTestBundle}
import xs.utils.mbist.MbistInterface
import xs.utils.sram.{SramCtrlBundle, SramHelper}
import zhujiang.chi.FlitHelper.{connIcn, hwaConn}
import zhujiang.chi._
import zhujiang.chi.ReqOpcode.PrefetchTgt
import zhujiang.perf.ZJPerf
import zhujiang.utils.DoubleCounterClockGate
import zhujiang.{ZJDftWires, ZJRawModule}

object HomePrefetchProbePolicy {
    def shouldFilter(llcHit: Bool, sfHit: Bool, busy: Bool): Bool = !busy && (llcHit || sfHit)
}

@instantiable
class HomeWrapper(nodes: Seq[Node], nrFriends: Int)(implicit p: Parameters) extends ZJRawModule with ImplicitClock with ImplicitReset {
    // HomeWrapper is elaborated once as a reusable Definition. Export its
    // child events so each parent Instance can be collected independently.
    ZJPerf.beginDefinition()

    private val node = nodes.head
    @public
    val io = IO(new Bundle {
        val lans    = MixedVec(nodes.map(new DeviceIcnBundle(_)))
        val friends = Input(Vec(nodes.size, Vec(nrFriends, UInt(niw.W))))
        val nids    = Input(Vec(nodes.size, UInt(niw.W)))
        val ci      = Input(UInt(ciIdBits.W))
        val bank    = Input(UInt(nodes.head.bankBits.W))
        val dfx     = new ZJDftWires
        val ramctl  = Input(new SramCtrlBundle)
    })
    @public val reset = IO(Input(AsyncReset()))
    @public val clock = IO(Input(Clock()))
    val implicitClock = clock
    val implicitReset = reset

    private val cg  = Module(new DoubleCounterClockGate(testctl = true))
    private val hnx = Module(new DongJiang(node))
    private val lanPipes = Seq.tabulate(nodes.length, zjParams.hnxPipelineDepth + 1) { case (i, j) =>
        val pipe = Module(new ChiBuffer(nodes(i)))
        pipe.suggestName(s"lan_${i}_pipe_$j")
    }
    require(zjParams.hnxPipelineDepth < 12)
    private val hnxLans = for (i <- nodes.indices) yield {
        for (j <- 1 until lanPipes(i).size) {
            lanPipes(i)(j).io.dev <> lanPipes(i)(j - 1).io.icn
        }
        lanPipes(i).head.io.dev <> io.lans(i)
        lanPipes(i).last.io.icn
    }

    private val inbound = hnxLans
        .map({ lan =>
            val reqv = lan.tx.req.map(_.valid).getOrElse(false.B)
            val hprv = lan.tx.hpr.map(_.valid).getOrElse(false.B)
            reqv | hprv
        })
        .reduce(_ | _)
    cg.io.te := io.dfx.cgen
    cg.io.test_on.foreach(_ := io.dfx.llc.clk_on)
    cg.io.test_off.foreach(_ := io.dfx.llc.clk_off)
    cg.io.inbound               := inbound
    cg.io.working               := hnx.io.working
    hnx.io.config.ci            := io.ci
    hnx.io.config.bankId        := io.bank
    hnx.clock                   := cg.io.ock
    hnx.io.flushCache.req.valid := false.B
    hnx.io.flushCache.req.bits  := DontCare
    hnx.io.config.closeLLC      := false.B
    hnx.io.ramPwrCtl.deact      := !cg.io.active
    hnx.io.ramPwrCtl.ret        := false.B
    hnx.io.ramPwrCtl.stop       := false.B

    // PrefetchTgt is a request-only RN-to-SN hint. Convert the physical
    // REQ/HPR ring to ERQ without allocating any DongJiang transaction.
    private val requestChannels = nodes.head.ejects.filter(c => c == "REQ" || (c == "HPR" && hasHprRing))
    private val hermesArb = Module(new Arbiter(new HReqFlit, requestChannels.size))
    private val hermesQueue = Module(new Queue(new HReqFlit, entries = 8))
    // Sample the mode at ingress; an outstanding probe keeps its handshake.
    private val probeEnable = Constantin.createRecord("snPrefetchHnProbeEnable", initValue = true)
    private val probeQueue = Module(new Queue(new Bundle {
        val req = new HReqFlit
        val probe = Bool()
    }, entries = 8))
    private val probePending = RegInit(false.B)
    private val probeReq = Reg(new HReqFlit)
    // Hints may be discarded under pressure; they must not hold up demand ingress.
    probeQueue.io.enq.valid := hermesArb.io.out.valid
    probeQueue.io.enq.bits.req := hermesArb.io.out.bits
    probeQueue.io.enq.bits.probe := probeEnable.orR
    hermesArb.io.out.ready := true.B
    hnx.io.prefetchProbe.valid := probeQueue.io.deq.valid && probeQueue.io.deq.bits.probe && !probePending
    hnx.io.prefetchProbe.bits := probeQueue.io.deq.bits.req.Addr
    probeQueue.io.deq.ready := !probePending && Mux(probeQueue.io.deq.bits.probe, hnx.io.prefetchProbe.ready, true.B)
    when(hnx.io.prefetchProbe.fire) {
        probePending := true.B
        probeReq := probeQueue.io.deq.bits.req
    }
    private val probeResp = hnx.io.prefetchProbeResp
    private val probeFiltered = HomePrefetchProbePolicy.shouldFilter(
        probeResp.bits.llcHit, probeResp.bits.sfHit, probeResp.bits.busy)
    private val bypassHint = probeQueue.io.deq.valid && !probeQueue.io.deq.bits.probe && !probePending
    hermesQueue.io.enq.valid := bypassHint || (probePending && probeResp.valid && !probeFiltered)
    hermesQueue.io.enq.bits := Mux(bypassHint, probeQueue.io.deq.bits.req, probeReq)
    when(probeResp.valid) {
        probePending := false.B
        HAssert(probePending)
    }
    // Keep the gated directory clock alive for queued and outstanding probes.
    cg.io.inbound := inbound || probeQueue.io.deq.valid || probePending
    ZJPerf.accumulate(Seq(
        ("zj_prefetchtgt_probe_received", hermesArb.io.out.fire),
        ("zj_prefetchtgt_probe_ingress_drop", probeQueue.io.enq.valid && !probeQueue.io.enq.ready),
        ("zj_prefetchtgt_probe_lookup", hnx.io.prefetchProbe.fire),
        ("zj_prefetchtgt_probe_llc_hit", probeResp.valid && !probeResp.bits.busy && probeResp.bits.llcHit),
        ("zj_prefetchtgt_probe_sf_hit",
            probeResp.valid && !probeResp.bits.busy && !probeResp.bits.llcHit && probeResp.bits.sfHit),
        (
            "zj_prefetchtgt_probe_inflight",
            probeResp.valid && probeResp.bits.busy
        ),
        ("zj_prefetchtgt_probe_miss", probeResp.valid && !probeResp.bits.busy && !probeFiltered),
        ("zj_prefetchtgt_bypass", bypassHint),
        ("zj_prefetchtgt_probe_forward_drop", hermesQueue.io.enq.valid && !hermesQueue.io.enq.ready),
        ("zj_prefetchtgt_probe_sent", hermesQueue.io.deq.fire)
    ))

    for (chn <- nodes.head.ejects.filterNot(_ == "DBG").filterNot(n => n == "HPR" && !hasHprRing)) {
        val rxSeq = hnxLans.map(_.tx.bundleMap(chn))
        val incoming = Wire(Decoupled(rxSeq.head.bits.cloneType))
        if (rxSeq.size == 1) {
            incoming <> rxSeq.head
        } else {
            val arb = ResetRRArbiter(rxSeq.head.bits.cloneType, rxSeq.size)
            arb.io.in.zip(rxSeq).foreach({ case (a, b) => a <> b })
            incoming <> arb.io.out
        }
        val homeInput = hnx.io.lan.rx.bundleMap(chn)
        if (requestChannels.contains(chn)) {
            val req = incoming.bits.asTypeOf(new RReqFlit)
            val isHermes = req.Opcode === PrefetchTgt
            val bypass = hermesArb.io.in(requestChannels.indexOf(chn))
            bypass.valid := incoming.valid && isHermes
            bypass.bits := 0.U.asTypeOf(new HReqFlit)
            for ((name, field) <- req.elements) {
                bypass.bits.elements(name) := field
            }
            bypass.bits.TxnID := 0.U
            bypass.bits.ExpCompAck := false.B
            bypass.bits.ReturnNID.get := 0.U
            bypass.bits.ReturnTxnID.get := 0.U
            homeInput.valid := incoming.valid && !isHermes
            homeInput.bits := incoming.bits
            incoming.ready := Mux(isHermes, bypass.ready, homeInput.ready)
        } else {
            homeInput <> incoming
        }
    }
    private val erqTgt = Wire(UInt(niw.W))
    dontTouch(erqTgt)
    private val mems = zjParams.island.filter(n => n.nodeType == NodeType.S)
    for (chn <- nodes.head.injects.filterNot(_ == "DBG").filterNot(n => n == "HPR" && !hasHprRing)) {
        val txBdSeq = hnxLans.map(_.rx.bundleMap(chn))
        val homeOutput = hnx.io.lan.tx.bundleMap(chn)
        val txBd = Wire(Decoupled(homeOutput.bits.cloneType))
        if (chn == "ERQ") {
            val arb = ResetRRArbiter(homeOutput.bits.cloneType, 2)
            arb.io.in(0) <> homeOutput
            arb.io.in(1).valid := hermesQueue.io.deq.valid
            arb.io.in(1).bits := hermesQueue.io.deq.bits.asTypeOf(homeOutput.bits)
            hermesQueue.io.deq.ready := arb.io.in(1).ready
            txBd <> arb.io.out
        } else {
            txBd <> homeOutput
        }
        val tgt = if (chn == "ERQ" && mems.nonEmpty) {
            val addr     = txBd.bits.asTypeOf(new HReqFlit).Addr.asTypeOf(new ReqAddrBundle)
            val memSelOH = mems.map(m => m.addrCheck(addr, io.ci))
            val memIds   = mems.map(_.nodeId.U(niw.W))
            when(txBd.valid) {
                HAssert(PopCount(memSelOH) === 1.U, cf"ERQ addr not match! @ 0x${addr.asUInt}%x")
            }
            Mux1H(memSelOH, memIds)
        } else {
            txBd.bits.asTypeOf(new RingFlit(txBd.bits.getWidth)).TgtID
        }

        val friendsHitVec = Wire(UInt(io.friends.size.W))
        friendsHitVec := Cat(io.friends.map(fs => Cat(fs.map(_ === tgt.asTypeOf(new NodeIdBundle).router)).orR).reverse)
        dontTouch(friendsHitVec)

        val srcId = Mux1H(friendsHitVec, io.nids)

        val txd = if (chn == "ERQ" && mems.nonEmpty) {
            val ori   = txBd.bits.asTypeOf(new HReqFlit)
            val res   = WireInit(ori)
            val noDmt = ori.ReturnNID.get.andR
            res.ReturnNID.get := Mux(noDmt, srcId, ori.ReturnNID.get)
            res.TgtID         := tgt
            erqTgt            := tgt
            res.asTypeOf(txBd.bits)
        } else if (chn == "DAT") {
            val ori = txBd.bits.asTypeOf(new DataFlit)
            val res = WireInit(ori)
            res.HomeNID := srcId
            res.TgtID   := tgt
            res.asTypeOf(txBd.bits)
        } else {
            val ori = txBd.bits.asTypeOf(new RingFlit(txBd.bits.getWidth))
            val res = WireInit(ori)
            res.TgtID := tgt
            res.asTypeOf(txBd.bits)
        }

        for (i <- txBdSeq.indices) {
            txBdSeq(i).valid := txBd.valid & friendsHitVec(i)
            txBdSeq(i).bits  := txd
        }
        txBd.ready := Mux1H(friendsHitVec, txBdSeq.map(_.ready))
        when(txBd.valid) {
            HAssert(PopCount(friendsHitVec) === 1.U, cf"$chn port friends not match!")
        }
    }

    hnx.io.lan.tx.debug.foreach(_ := DontCare)

    val mbistIntf = MbistInterface("NocHome", io.dfx, hasMbist)
    SramHelper.genSramCtrlBundleTop() := io.ramctl
    private val assertionNode = HardwareAssertion.placePipe(Int.MaxValue, moduleTop = true).map(_.head)
    HardwareAssertion.release(assertionNode, "hwa", "home")
    assertionNode.foreach(_.hassert.bus.get.ready := true.B)
    if (p(HardwareAssertionKey).enable) {
        val dbgTx = hnxLans.filter(_.node.hfpId == 0).head.rx.debug.get
        val dbgBd = WireInit(0.U.asTypeOf(Decoupled(new RingFlit(debugFlitBits))))
        if (assertionNode.isDefined) {
            dontTouch(assertionNode.get.hassert)
            hwaConn(dbgBd, assertionNode.get.hassert)
        }
        connIcn(dbgTx, dbgBd)
    }
    @public val perfEvents = ZJPerf.collect()
}
