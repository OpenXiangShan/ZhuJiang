package zhujiang.device.bridge.axi

import chisel3._
import chisel3.util._
import chisel3.simulator.scalatest.ChiselSim
import org.chipsalliance.cde.config.Parameters
import org.scalatest.flatspec.AnyFlatSpec
import xijiang.{Node, NodeParam, NodeType}
import xs.utils.debug.{HardwareAssertionKey, HwaParams}
import xs.utils.perf.{DebugOptions, DebugOptionsKey, PerfCounterOptions, PerfCounterOptionsKey, XSPerfLevel}
import zhujiang.{ZJParameters, ZJParametersKey}
import zhujiang.axi._
import zhujiang.chi.{HReqFlit, ReqOpcode}
import zhujiang.device.AxiDeviceParams

object PrefetchTgtTestConfig {
  def parameters: Parameters = Parameters.empty.alterPartial {
    case DebugOptionsKey => DebugOptions(EnablePerfDebug = false)
    case HardwareAssertionKey => HwaParams(enable = false)
    case PerfCounterOptionsKey => PerfCounterOptions(false, false, XSPerfLevel.NORMAL, 0)
    case ZJParametersKey => ZJParameters(
      ciSuffix = "PrefetchTgtUnit", tfbParams = None,
      nodeParams = Seq(NodeParam(nodeType = NodeType.CC), NodeParam(nodeType = NodeType.CC),
        NodeParam(nodeType = NodeType.HF, bankId = 0), NodeParam(nodeType = NodeType.HF, bankId = 1),
        NodeParam(nodeType = NodeType.HI, defaultHni = true), NodeParam(nodeType = NodeType.M),
        NodeParam(nodeType = NodeType.S)))
  }
}

class PrefetchTgtBridgeHarness extends Module {
  implicit val p: Parameters = PrefetchTgtTestConfig.parameters
  private val node = Node(nodeType = NodeType.S,
    axiDevParams = Some(AxiDeviceParams(outstanding = 4, extPortParams = Some(AxiParams(idBits = 2)))))
  private val bridge = withReset(reset.asAsyncReset) { Module(new AxiBridge(node)) }
  val io = IO(new Bundle {
    val req = Flipped(Decoupled(new Bundle {
      val addr = UInt(48.W)
      val opcode = UInt(7.W)
    }))
    val axi = new AxiBundle(bridge.axi.params)
    val working = Output(Bool())
    val chiResp = Output(Bool())
    val chiData = Output(Bool())
    val chiTxn = Output(UInt(12.W))
    val chiSource = Output(UInt(8.W))
    val chiBusy = Output(UInt(3.W))
  })
  private val req = WireDefault(0.U.asTypeOf(new HReqFlit))
  req.Addr := io.req.bits.addr
  req.Opcode := io.req.bits.opcode
  req.Size := 6.U
  req.ReturnNID.get := 8.U
  req.ReturnTxnID.get := "h123".U
  req.TxnID := io.req.bits.addr(11, 6)
  bridge.icn.rx.req.get.valid := io.req.valid
  bridge.icn.rx.req.get.bits := req.asTypeOf(bridge.icn.rx.req.get.bits)
  io.req.ready := bridge.icn.rx.req.get.ready
  bridge.icn.rx.data.get.valid := false.B
  bridge.icn.rx.data.get.bits := 0.U.asTypeOf(bridge.icn.rx.data.get.bits)
  bridge.icn.tx.resp.get.ready := true.B
  bridge.icn.tx.data.get.ready := true.B
  io.chiResp := bridge.icn.tx.resp.get.valid
  io.chiData := bridge.icn.tx.data.get.valid
  io.chiTxn := bridge.icn.tx.data.get.bits.asTypeOf(new zhujiang.chi.DataFlit).TxnID
  io.chiSource := bridge.icn.tx.data.get.bits.asTypeOf(new zhujiang.chi.DataFlit).DataSource
  io.chiBusy := bridge.icn.tx.data.get.bits.asTypeOf(new zhujiang.chi.DataFlit).CBusy
  io.axi <> bridge.axi
  io.working := bridge.working
}

class PrefetchTgtBridgeSpec extends AnyFlatSpec with ChiselSim {
  behavior of "SN PrefetchTgt integration"

  it should "drop hint overflow without allocating CMs, drain W/B, and return real CBusy with memory data" in {
    simulate(new PrefetchTgtBridgeHarness) { d =>
      d.io.req.valid.poke(false.B)
      d.io.req.bits.opcode.poke(ReqOpcode.PrefetchTgt)
      d.io.req.bits.addr.poke("h80001000".U)
      d.io.axi.aw.ready.poke(false.B)
      d.io.axi.w.ready.poke(false.B)
      d.io.axi.ar.ready.poke(true.B)
      d.io.axi.b.valid.poke(false.B)
      d.io.axi.b.bits.id.poke(4.U)
      d.io.axi.b.bits.resp.poke(0.U)
      d.io.axi.b.bits.user.poke(0.U)
      d.io.axi.r.valid.poke(false.B)
      d.io.axi.r.bits.id.poke(0.U)
      d.io.axi.r.bits.data.poke(0.U)
      d.io.axi.r.bits.resp.poke(0.U)
      d.io.axi.r.bits.last.poke(1.U)
      d.io.axi.r.bits.user.poke(0.U)
      for (i <- 0 until 12) {
        d.io.req.valid.poke(true.B)
        d.io.req.bits.addr.poke((0x80001000L + i * 64).U)
        d.io.req.ready.expect(true.B)
        d.io.chiResp.expect(false.B)
        d.io.chiData.expect(false.B)
        d.io.axi.ar.valid.expect(false.B)
        d.clock.step()
      }
      d.io.req.valid.poke(false.B)
      // More than the gate's idle window; pending hint keeps working asserted.
      for (_ <- 0 until 20) {
        d.io.working.expect(true.B)
        d.io.axi.aw.valid.expect(true.B)
        d.io.axi.aw.bits.id.expect(4.U) // Exposed ID grew from two to three bits.
        d.io.axi.aw.bits.addr.expect("h80001000".U)
        d.io.axi.aw.bits.user.expect(1.U) // Exposed USER grew from zero to one bit.
        d.clock.step()
      }
      var count = 0
      for (_ <- 0 until 3) { // Dedicated slot + two ingress entries survive, others drop.
        var wait = 0
        while (!d.io.axi.aw.valid.peek().litToBoolean && wait < 20) { d.clock.step(); wait += 1 }
        d.io.axi.aw.valid.expect(true.B)
        d.io.axi.aw.bits.addr.expect((0x80001000L + count * 64).U)
        d.io.axi.aw.ready.poke(true.B)
        d.clock.step()
        d.io.axi.aw.ready.poke(false.B)
        d.io.axi.w.valid.expect(true.B)
        d.io.axi.w.bits.strb.expect(0.U)
        d.io.axi.w.bits.last.expect(1.U)
        d.io.axi.w.ready.poke(true.B)
        d.clock.step()
        d.io.axi.w.ready.poke(false.B)
        d.io.axi.b.valid.poke(true.B)
        d.io.axi.b.ready.expect(true.B)
        d.clock.step()
        d.io.axi.b.valid.poke(false.B)
        count += 1
      }
      d.clock.step(8)
      d.io.axi.aw.valid.expect(false.B)
      d.io.working.expect(false.B)
      d.io.chiResp.expect(false.B)
      d.io.chiData.expect(false.B)
      // A demand still uses an ordinary CM/AR, with no marker.
      d.io.req.bits.opcode.poke(ReqOpcode.ReadNoSnp)
      d.io.req.bits.addr.poke("h80008000".U)
      d.io.req.valid.poke(true.B)
      d.io.req.ready.expect(true.B)
      d.clock.step()
      d.io.req.valid.poke(false.B)
      d.io.axi.ar.ready.poke(false.B)
      d.clock.step(4)
      d.io.axi.ar.valid.expect(true.B)
      d.io.axi.ar.bits.id.expect(0.U)
      d.io.axi.ar.bits.user.expect(0.U)
      d.io.axi.ar.ready.poke(true.B)
      d.clock.step()
      d.io.axi.r.valid.poke(true.B)
      d.io.axi.r.bits.last.poke(0.U)
      d.clock.step()
      d.io.axi.r.bits.last.poke(1.U)
      d.clock.step()
      d.io.axi.r.valid.poke(false.B)
      d.io.chiData.expect(true.B)
      d.io.chiTxn.expect("h123".U)
      d.io.chiSource.expect(7.U) // Memory service, including controller-local prefetch reuse.
      d.clock.step(8)
      d.io.working.expect(false.B)
      // SramProto caches hierarchy Definitions in JVM-global state. Keep both
      // scenarios in one elaboration (as HermesHnDataSourceSpec does), with a
      // reset boundary rather than reusing a Definition from another circuit.
      d.reset.poke(true.B)
      d.clock.step(4)
      d.reset.poke(false.B)
      d.clock.step(8)
      d.io.req.valid.poke(false.B)
      d.io.req.bits.opcode.poke(ReqOpcode.ReadNoSnp)
      d.io.req.bits.addr.poke("h80001000".U)
      d.io.axi.aw.ready.poke(true.B); d.io.axi.w.ready.poke(true.B)
      d.io.axi.ar.ready.poke(false.B)
      d.io.axi.b.valid.poke(false.B)
      d.io.axi.b.bits.id.poke(0.U); d.io.axi.b.bits.resp.poke(0.U); d.io.axi.b.bits.user.poke(0.U)
      d.io.axi.r.valid.poke(false.B)
      d.io.axi.r.bits.id.poke(0.U); d.io.axi.r.bits.resp.poke(0.U); d.io.axi.r.bits.user.poke(0.U)
      d.io.axi.r.bits.data.poke(123.U); d.io.axi.r.bits.last.poke(0.U)
      for (i <- 0 until 3) {
        d.io.req.valid.poke(true.B)
        d.io.req.bits.addr.poke((BigInt("80001000", 16) + i * 64).U)
        d.io.req.ready.expect(true.B)
        d.clock.step()
      }
      d.io.req.valid.poke(false.B)
      d.clock.step(5)
      d.io.axi.ar.valid.expect(true.B)
      val id = d.io.axi.ar.bits.id.peek().litValue
      d.io.axi.ar.ready.poke(true.B)
      d.clock.step()
      d.io.axi.ar.ready.poke(false.B)
      d.io.axi.r.bits.id.poke(id.U)
      d.io.axi.r.valid.poke(true.B)
      d.clock.step()
      d.io.axi.r.valid.poke(false.B)
      d.io.chiData.expect(true.B)
      d.io.chiSource.expect(7.U)
      d.io.chiBusy.expect(2.U) // Three of four ordinary CMs, no prefetch CM allocation.
    }
  }

}
