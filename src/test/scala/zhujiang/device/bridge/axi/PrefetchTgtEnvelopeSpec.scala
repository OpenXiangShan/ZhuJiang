package zhujiang.device.bridge.axi

import chisel3._
import chisel3.simulator.scalatest.ChiselSim
import org.scalatest.flatspec.AnyFlatSpec
import zhujiang.axi._
import zhujiang.device.home.HomePrefetchProbePolicy

class PrefetchTgtProbePolicyHarness extends Module {
  val io = IO(new Bundle {
    val llcHit = Input(Bool())
    val sfHit = Input(Bool())
    val busy = Input(Bool())
    val filter = Output(Bool())
  })
  io.filter := HomePrefetchProbePolicy.shouldFilter(io.llcHit, io.sfHit, io.busy)
}

class PrefetchTgtEnvelopeSpec extends AnyFlatSpec with ChiselSim {
  private val params = AxiParams(addrBits = 48, idBits = 3, userBits = 2, dataBits = 256)
  private val outstanding = 4

  behavior of "PrefetchTgt AW envelope"

  it should "filter LLC, SF and inflight matches independently" in {
    simulate(new PrefetchTgtProbePolicyHarness) { d =>
      for (mask <- 0 until 8) {
        d.io.llcHit.poke(((mask & 1) != 0).B)
        d.io.sfHit.poke(((mask & 2) != 0).B)
        d.io.busy.poke(((mask & 4) != 0).B)
        d.io.filter.expect((mask != 0).B)
      }
    }
  }

  private def idle(d: PrefetchTgtEnvelope): Unit = {
    d.io.hint.valid.poke(false.B)
    d.io.hint.bits.poke(0.U)
    d.io.normalAw.valid.poke(false.B)
    d.io.normalW.valid.poke(false.B)
    d.io.normalB.ready.poke(true.B)
    d.io.aw.ready.poke(false.B)
    d.io.w.ready.poke(false.B)
    d.io.b.valid.poke(false.B)
    d.io.b.bits.id.poke(0.U)
    d.io.b.bits.resp.poke(0.U)
    d.io.b.bits.user.poke(0.U)
  }

  private def normalAw(d: PrefetchTgtEnvelope, id: Int): Unit = {
    d.io.normalAw.bits.id.poke(id.U)
    d.io.normalAw.bits.addr.poke((0x80000000L + id * 64).U)
    d.io.normalAw.bits.len.poke(1.U)
    d.io.normalAw.bits.size.poke(5.U)
    d.io.normalAw.bits.burst.poke(1.U)
    d.io.normalAw.bits.lock.poke(0.U)
    d.io.normalAw.bits.cache.poke(3.U)
    d.io.normalAw.bits.prot.poke(0.U)
    d.io.normalAw.bits.qos.poke(0.U)
    d.io.normalAw.bits.region.poke(0.U)
    d.io.normalAw.bits.user.poke(0.U)
    d.io.normalAw.valid.poke(true.B)
  }

  it should "preserve normal 128-bit writes and send a legal marked single-beat hint" in {
    simulate(new PrefetchTgtEnvelope(params.copy(dataBits = 128), outstanding)) { d =>
      idle(d)
      // No hint is active: the pre-existing 128-bit normal path must elaborate
      // and preserve its caller-selected transfer size, data, strobes and B.
      normalAw(d, 1)
      d.io.normalAw.bits.size.poke(4.U)
      d.io.normalAw.bits.len.poke(0.U)
      d.clock.step()
      d.io.normalW.valid.poke(true.B)
      d.io.normalW.bits.data.poke("h0123456789abcdeffedcba9876543210".U)
      d.io.normalW.bits.strb.poke("hffff".U)
      d.io.normalW.bits.last.poke(1.U)
      d.io.normalW.bits.user.poke(0.U)
      for (_ <- 0 until 3) {
        d.io.aw.valid.expect(true.B)
        d.io.aw.bits.id.expect(1.U)
        d.io.aw.bits.addr.expect("h80000040".U)
        d.io.aw.bits.user.expect(0.U)
        d.io.aw.bits.size.expect(4.U)
        d.io.aw.bits.len.expect(0.U)
        d.io.w.valid.expect(true.B)
        d.io.w.bits.data.expect("h0123456789abcdeffedcba9876543210".U)
        d.io.w.bits.strb.expect("hffff".U)
        d.io.w.bits.last.expect(1.U)
        d.clock.step()
      }
      d.io.w.ready.poke(true.B)
      d.clock.step() // Normal W may complete before AW acceptance.
      d.io.normalW.valid.poke(false.B)
      d.io.w.valid.expect(false.B)
      d.io.aw.valid.expect(true.B)
      d.io.aw.ready.poke(true.B)
      d.clock.step()
      d.io.normalAw.valid.poke(false.B)
      d.io.b.valid.poke(true.B)
      d.io.b.bits.id.poke(1.U)
      d.io.b.bits.resp.poke(2.U)
      d.io.normalB.ready.poke(false.B)
      for (_ <- 0 until 3) {
        d.io.normalB.valid.expect(true.B)
        d.io.normalB.bits.id.expect(1.U)
        d.io.normalB.bits.resp.expect(2.U)
        d.io.b.ready.expect(false.B)
        d.clock.step()
      }
      d.io.normalB.ready.poke(true.B)
      d.clock.step()
      d.io.b.valid.poke(false.B)
      d.io.aw.ready.poke(false.B)
      d.io.w.ready.poke(false.B)
      d.io.hint.valid.poke(true.B)
      d.io.hint.bits.poke("h80006000".U)
      d.io.hint.ready.expect(true.B)
      d.clock.step()
      d.io.hint.valid.poke(false.B)
      d.clock.step()
      for (_ <- 0 until 3) {
        d.io.aw.valid.expect(true.B)
        d.io.aw.bits.id.expect(outstanding.U)
        d.io.aw.bits.addr.expect("h80006000".U)
        d.io.aw.bits.user.expect(1.U)
        d.io.aw.bits.len.expect(0.U)
        d.io.aw.bits.size.expect(4.U) // 16 bytes: must not exceed the 128-bit bus beat.
        d.io.aw.bits.burst.expect(1.U)
        d.io.w.valid.expect(true.B)
        d.io.w.bits.data.expect(0.U)
        d.io.w.bits.strb.expect(0.U)
        d.io.w.bits.last.expect(1.U)
        d.io.working.expect(true.B)
        d.clock.step()
      }
      d.io.w.ready.poke(true.B)
      d.clock.step()
      d.io.w.valid.expect(false.B)
      d.io.aw.valid.expect(true.B)
      d.io.aw.ready.poke(true.B)
      d.clock.step()
      d.io.b.bits.id.poke(outstanding.U)
      d.io.b.bits.resp.poke(0.U)
      d.io.b.valid.poke(true.B)
      d.io.normalB.valid.expect(false.B)
      d.io.b.ready.expect(true.B)
      d.clock.step()
      d.io.b.valid.poke(false.B)
      d.io.hint.ready.expect(true.B)
      d.io.working.expect(false.B)
    }
  }

  it should "hold hint AW under stall, finish zero W then consume B without normal completion" in {
    simulate(new PrefetchTgtEnvelope(params, outstanding)) { d =>
      idle(d)
      d.io.hint.valid.poke(true.B)
      d.io.hint.bits.poke("h80001240".U)
      d.io.hint.ready.expect(true.B)
      d.clock.step()
      d.io.hint.valid.poke(false.B)
      d.clock.step()
      for (_ <- 0 until 3) {
        normalAw(d, 1) // Must not displace an already-offered hint.
        d.io.aw.valid.expect(true.B)
        d.io.aw.bits.id.expect(outstanding.U)
        d.io.aw.bits.addr.expect("h80001240".U)
        d.io.aw.bits.user.expect(1.U)
        d.io.aw.bits.len.expect(0.U)
        d.io.aw.bits.size.expect(5.U)
        d.io.aw.bits.burst.expect(1.U)
        d.io.working.expect(true.B)
        d.clock.step()
      }
      d.io.normalAw.valid.poke(false.B)
      d.io.aw.ready.poke(true.B)
      d.clock.step()
      d.io.aw.ready.poke(false.B)
      d.io.b.valid.poke(true.B) // Receiver may offer quick B while W is still stalled.
      d.io.b.bits.id.poke(outstanding.U)
      for (_ <- 0 until 3) {
        d.io.w.valid.expect(true.B)
        d.io.w.bits.strb.expect(0.U)
        d.io.w.bits.last.expect(1.U)
        d.io.w.bits.data.expect(0.U)
        d.io.b.ready.expect(false.B)
        d.io.normalB.valid.expect(false.B)
        d.io.hint.ready.expect(false.B)
        d.io.working.expect(true.B)
        d.clock.step()
      }
      d.io.w.ready.poke(true.B)
      d.clock.step()
      d.io.w.valid.expect(false.B)
      d.io.b.ready.expect(true.B)
      d.clock.step()
      d.io.b.valid.poke(false.B)
      d.io.hint.ready.expect(true.B)
      d.io.working.expect(false.B)
    }
  }

  it should "present W without waiting for AWREADY for both hint and demand" in {
    simulate(new PrefetchTgtEnvelope(params, outstanding)) { d =>
      idle(d)
      d.io.hint.valid.poke(true.B)
      d.io.hint.bits.poke("h80005000".U)
      d.clock.step()
      d.io.hint.valid.poke(false.B)
      d.clock.step()
      // A legal receiver may wait for WVALID before asserting AWREADY.
      d.io.aw.valid.expect(true.B)
      d.io.aw.ready.poke(false.B)
      d.io.w.valid.expect(true.B)
      d.io.w.bits.strb.expect(0.U)
      d.io.w.ready.poke(true.B)
      d.clock.step() // W accepted before AW.
      d.io.w.valid.expect(false.B)
      d.io.aw.valid.expect(true.B)
      d.io.aw.ready.poke(true.B)
      d.clock.step()
      d.io.b.valid.poke(true.B)
      d.io.b.bits.id.poke(outstanding.U)
      d.io.b.ready.expect(true.B)
      d.clock.step()
      d.io.b.valid.poke(false.B)
      d.io.aw.ready.poke(false.B)
      normalAw(d, 2)
      d.clock.step()
      d.io.normalW.valid.poke(true.B)
      d.io.normalW.bits.data.poke(55.U)
      d.io.normalW.bits.strb.poke(15.U)
      d.io.normalW.bits.last.poke(1.U)
      d.io.normalW.bits.user.poke(0.U)
      d.io.aw.valid.expect(true.B)
      d.io.w.valid.expect(true.B)
      d.io.w.bits.data.expect(55.U)
      d.clock.step()
      d.io.normalW.valid.poke(false.B)
      d.io.aw.valid.expect(true.B)
      d.io.aw.bits.id.expect(2.U)
      d.io.aw.ready.poke(true.B)
      d.clock.step()
      d.io.normalAw.valid.poke(false.B)
      d.io.working.expect(false.B)
    }
  }

  it should "prioritize demand and preserve AW/W burst order across an intervening hint" in {
    simulate(new PrefetchTgtEnvelope(params, outstanding)) { d =>
      idle(d)
      d.io.hint.valid.poke(true.B)
      d.io.hint.bits.poke("h80004000".U)
      d.clock.step()
      d.io.hint.valid.poke(false.B)
      normalAw(d, 0)
      d.io.normalAw.ready.expect(false.B)
      d.clock.step()
      d.io.aw.ready.poke(true.B)
      d.io.aw.bits.id.expect(0.U)
      d.io.aw.bits.user.expect(0.U)
      d.clock.step()
      d.io.normalAw.valid.poke(false.B)
      d.io.aw.bits.id.expect(outstanding.U)
      d.clock.step()
      normalAw(d, 1)
      d.io.normalAw.bits.len.poke(0.U)
      d.io.aw.bits.id.expect(1.U)
      d.io.normalAw.ready.expect(true.B)
      d.clock.step()
      d.io.normalAw.valid.poke(false.B)
      d.io.normalW.valid.poke(true.B)
      d.io.normalW.bits.data.poke(11.U)
      d.io.normalW.bits.strb.poke("hffffffff".U)
      d.io.normalW.bits.user.poke(0.U)
      d.io.normalW.bits.last.poke(0.U)
      d.io.w.ready.poke(true.B)
      d.io.w.bits.data.expect(11.U)
      d.clock.step()
      d.io.normalW.bits.data.poke(12.U)
      d.io.normalW.bits.last.poke(1.U)
      d.io.w.bits.data.expect(12.U)
      d.clock.step()
      d.io.w.bits.strb.expect(0.U)
      d.io.w.bits.last.expect(1.U)
      d.io.normalW.ready.expect(false.B)
      d.clock.step()
      d.io.normalW.bits.data.poke(21.U)
      d.io.w.bits.data.expect(21.U)
      d.io.normalW.ready.expect(true.B)
      d.clock.step()
      d.io.normalW.valid.poke(false.B)
      d.io.b.valid.poke(true.B)
      d.io.b.bits.id.poke(1.U)
      d.io.normalB.ready.poke(false.B)
      d.io.normalB.valid.expect(true.B)
      d.io.b.ready.expect(false.B)
      d.clock.step(2)
      d.io.normalB.ready.poke(true.B)
      d.clock.step()
      d.io.b.bits.id.poke(outstanding.U)
      d.io.normalB.valid.expect(false.B)
      d.io.b.ready.expect(true.B)
      d.clock.step()
      d.io.b.valid.poke(false.B)
      d.io.working.expect(false.B)
    }
  }
  it should "survive randomized independent AW/W/B stalls with a non-power-of-two ID range" in {
    simulate(new PrefetchTgtEnvelope(params, 3)) { d =>
      idle(d)
      val random = new scala.util.Random(0xabc321)
      for (round <- 0 until 60) {
        val hint = round % 3 == 0
        val id = if (hint) 3 else round % 3
        val beats = if (hint) 1 else random.nextInt(4) + 1
        val addr = 0x80010000L + round * 64
        d.io.aw.ready.poke(false.B)
        d.io.w.ready.poke(false.B)
        if (hint) {
          d.io.hint.valid.poke(true.B)
          d.io.hint.bits.poke(addr.U)
          d.io.hint.ready.expect(true.B)
        } else {
          normalAw(d, id)
          d.io.normalAw.bits.addr.poke(addr.U)
          d.io.normalAw.bits.len.poke((beats - 1).U)
          d.io.normalAw.ready.expect(false.B)
        }
        d.clock.step()
        d.io.hint.valid.poke(false.B)
        var awDone = false
        var wCount = 0
        var normalCount = 0
        var bDone = false
        var cycles = 0
        var stalledAw: Option[Seq[BigInt]] = None
        var stalledW: Option[Seq[BigInt]] = None
        def awBits = d.io.aw.bits.elements.values.map(_.asInstanceOf[UInt].peek().litValue).toSeq
        def wBits = d.io.w.bits.elements.values.map(_.asInstanceOf[UInt].peek().litValue).toSeq
        while (!bDone && cycles < 100) {
          val awReady = random.nextBoolean()
          val wReady = random.nextBoolean()
          d.io.aw.ready.poke(awReady.B)
          d.io.w.ready.poke(wReady.B)
          d.io.normalB.ready.poke(random.nextBoolean().B)
          d.io.normalW.valid.poke((!hint && normalCount < beats).B)
          d.io.normalW.bits.data.poke((round * 16 + normalCount + 1).U)
          d.io.normalW.bits.strb.poke("hffffffff".U)
          d.io.normalW.bits.last.poke((normalCount == beats - 1).B)
          d.io.normalW.bits.user.poke(2.U)
          d.io.b.valid.poke((awDone && wCount == beats).B)
          d.io.b.bits.id.poke(id.U)
          d.io.b.bits.resp.poke((round % 4).U)
          val av = d.io.aw.valid.peek().litToBoolean
          val wv = d.io.w.valid.peek().litToBoolean
          stalledAw.foreach { old => assert(av && awBits == old, "AW changed while stalled") }
          stalledW.foreach { old => assert(wv && wBits == old, "W changed while stalled") }
          if (av) {
            d.io.aw.bits.id.expect(id.U)
            d.io.aw.bits.addr.expect(addr.U)
            d.io.aw.bits.user.expect((if (hint) 1 else 0).U)
            if (awReady) { assert(!awDone); awDone = true }
          }
          if (wv && wReady) {
            d.io.w.bits.last.expect((wCount == beats - 1).B)
            d.io.w.bits.strb.expect((if (hint) BigInt(0) else BigInt("ffffffff", 16)).U)
            d.io.w.bits.data.expect((if (hint) 0 else round * 16 + wCount + 1).U)
            wCount += 1
          }
          if (!hint && d.io.normalW.valid.peek().litToBoolean && d.io.normalW.ready.peek().litToBoolean) {
            normalCount += 1
          }
          if (d.io.b.valid.peek().litToBoolean) {
            d.io.normalB.valid.expect((!hint).B)
            if (!hint) d.io.normalB.bits.resp.expect((round % 4).U)
            bDone = d.io.b.ready.peek().litToBoolean
          }
          stalledAw = if (av && !awReady) Some(awBits) else None
          stalledW = if (wv && !wReady) Some(wBits) else None
          d.clock.step()
          if (awDone && !hint) d.io.normalAw.valid.poke(false.B)
          cycles += 1
        }
        assert(bDone && awDone && wCount == beats, s"transaction $round failed to drain")
        d.io.b.valid.poke(false.B)
        d.io.normalW.valid.poke(false.B)
        d.io.working.expect(false.B)
      }
    }
  }

  it should "add no normal AW W or B stage and preserve upstream backpressure without a hint" in {
    simulate(new PrefetchTgtEnvelope(params, outstanding)) { d =>
      idle(d)
      normalAw(d, 1)
      d.io.normalAw.bits.len.poke(0.U)
      d.io.normalW.valid.poke(true.B)
      d.io.normalW.bits.data.poke(123.U)
      d.io.normalW.bits.strb.poke("hffffffff".U)
      d.io.normalW.bits.last.poke(1.U)
      d.io.normalW.bits.user.poke(0.U)
      d.io.aw.valid.expect(true.B)
      d.io.normalAw.ready.expect(false.B)
      d.io.w.valid.expect(true.B)
      d.io.normalW.ready.expect(false.B)
      d.clock.step(2)
      d.io.aw.ready.poke(true.B)
      d.io.w.ready.poke(true.B)
      d.io.normalAw.ready.expect(true.B)
      d.io.normalW.ready.expect(true.B)
      d.clock.step()
      d.io.normalAw.valid.poke(false.B)
      d.io.normalW.valid.poke(false.B)
      d.io.b.valid.poke(true.B)
      d.io.b.bits.id.poke(1.U)
      d.io.b.bits.resp.poke(2.U)
      d.io.normalB.ready.poke(false.B)
      d.io.normalB.valid.expect(true.B)
      d.io.normalB.bits.resp.expect(2.U)
      d.io.b.ready.expect(false.B)
      d.clock.step(2)
      d.io.normalB.ready.poke(true.B)
      d.io.b.ready.expect(true.B)
      d.clock.step()
      d.io.b.valid.poke(false.B)
      d.io.working.expect(false.B)
    }
  }

}
