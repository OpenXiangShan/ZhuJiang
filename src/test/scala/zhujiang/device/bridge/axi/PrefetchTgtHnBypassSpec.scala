package zhujiang.device.bridge.axi

import chisel3._
import chisel3.util._
import chisel3.simulator.scalatest.ChiselSim
import org.scalatest.flatspec.AnyFlatSpec
import zhujiang.ZJParameters
import zhujiang.device.home.{HomePrefetchIngress, HomePrefetchNormalFirst}

class HnBypassTestHint extends Bundle {
  val addr = UInt(48.W)
  val data = UInt(16.W)
}
class HnNormalFirstHarness extends Module {
  val io = IO(new Bundle {
    val normal = Flipped(Decoupled(UInt(16.W)))
    val hint = Flipped(Decoupled(UInt(16.W)))
    val out = Decoupled(UInt(16.W))
  })
  io.out <> HomePrefetchNormalFirst(io.normal, io.hint)
}
class PrefetchTgtHnBypassSpec extends AnyFlatSpec with ChiselSim {
  private def init(d: HomePrefetchIngress[HnBypassTestHint]): Unit = {
    d.io.in.valid.poke(false.B)
    d.io.in.bits.addr.poke(0.U)
    d.io.in.bits.data.poke(0.U)
    d.io.out.ready.poke(false.B)
    d.io.probe.ready.poke(false.B)
    d.io.filtered.valid.poke(false.B)
    d.io.filtered.bits.poke(false.B)
  }
  behavior of "HN PrefetchTgt filtering bypass"
  it should "default to disabled filtering" in { assert(!ZJParameters().prefetchTgtHnFilter) }
  it should "forward without a directory probe even when its filter result says busy" in {
    simulate(new HomePrefetchIngress(new HnBypassTestHint, 48, false, (h: HnBypassTestHint) => h.addr)) { d =>
      init(d)
      d.io.in.valid.poke(true.B)
      d.io.in.bits.addr.poke("h80001000".U)
      d.io.in.bits.data.poke(11.U)
      d.io.filtered.valid.poke(true.B)
      d.io.filtered.bits.poke(true.B)
      d.io.in.ready.expect(true.B)
      d.io.probe.valid.expect(false.B)
      d.clock.step()
      d.io.in.valid.poke(false.B)
      for (_ <- 0 until 3) {
        d.io.out.valid.expect(true.B)
        d.io.out.bits.data.expect(11.U)
        d.io.probe.valid.expect(false.B)
        d.io.pending.expect(false.B)
        d.clock.step()
      }
      d.io.out.ready.poke(true.B)
      d.clock.step()
      d.io.out.valid.expect(false.B)
    }
  }
  it should "drop only on a full forwarding queue in bypass mode and never block ingress" in {
    simulate(new HomePrefetchIngress(new HnBypassTestHint, 48, false, (h: HnBypassTestHint) => h.addr)) { d =>
      init(d)
      for (n <- 0 until 10) {
        d.io.in.valid.poke(true.B)
        d.io.in.bits.addr.poke((0x80001000L + n * 64).U)
        d.io.in.bits.data.poke(n.U)
        d.io.in.ready.expect(true.B)
        d.io.probe.valid.expect(false.B)
        d.io.ingressDrop.expect(false.B)
        d.io.forwardDrop.expect((n >= 8).B)
        d.clock.step()
      }
      d.io.in.valid.poke(false.B)
      d.io.out.ready.poke(true.B)
      for (n <- 0 until 8) {
        d.io.out.valid.expect(true.B)
        d.io.out.bits.data.expect(n.U)
        d.clock.step()
      }
      d.io.out.valid.expect(false.B)
    }
  }
  it should "retain the optional probe and filtering behavior when explicitly enabled" in {
    simulate(new HomePrefetchIngress(new HnBypassTestHint, 48, true, (h: HnBypassTestHint) => h.addr)) { d =>
      init(d)
      d.io.probe.ready.poke(true.B)
      for ((n, filter) <- Seq((1, true), (2, false))) {
        d.io.in.valid.poke(true.B)
        d.io.in.bits.addr.poke((0x80001000L + n * 64).U)
        d.io.in.bits.data.poke(n.U)
        d.clock.step()
        d.io.in.valid.poke(false.B)
        d.io.probe.valid.expect(true.B)
        d.clock.step()
        d.io.filtered.valid.poke(true.B)
        d.io.filtered.bits.poke(filter.B)
        d.clock.step()
        d.io.filtered.valid.poke(false.B)
        d.io.out.valid.expect((!filter).B)
        if (!filter) {
          d.io.out.bits.data.expect(n.U)
          d.io.out.ready.poke(true.B)
          d.clock.step()
          d.io.out.ready.poke(false.B)
        }
      }
    }
  }
  it should "leave ordinary ERQ direct and let hints use only idle normal cycles" in {
    simulate(new HnNormalFirstHarness) { d =>
      d.io.normal.valid.poke(true.B)
      d.io.normal.bits.poke(21.U)
      d.io.hint.valid.poke(true.B)
      d.io.hint.bits.poke(11.U)
      d.io.out.ready.poke(false.B)
      d.io.out.valid.expect(true.B)
      d.io.out.bits.expect(21.U)
      d.io.normal.ready.expect(false.B)
      d.io.hint.ready.expect(false.B)
      d.clock.step(2)
      d.io.out.ready.poke(true.B)
      d.io.normal.ready.expect(true.B)
      d.io.hint.ready.expect(false.B)
      d.clock.step()
      d.io.normal.valid.poke(false.B)
      d.io.out.bits.expect(11.U)
      d.io.hint.ready.expect(true.B)
      d.clock.step()
      d.io.hint.valid.poke(false.B)
      d.io.out.valid.expect(false.B)
    }
  }
}
