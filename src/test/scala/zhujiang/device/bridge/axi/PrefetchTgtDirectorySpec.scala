package zhujiang.device.bridge.axi

import chisel3._
import chisel3.util._
import chisel3.simulator.scalatest.ChiselSim
import dongjiang.DJParam
import dongjiang.directory.DirectoryBase
import org.chipsalliance.cde.config.Parameters
import org.scalatest.flatspec.AnyFlatSpec
import zhujiang.ZJParametersKey

/** Test-only observability: probes must never mutate locks, reservations or PLRU. */
class PrefetchTgtObservedDirectory(kind: String)(implicit p: Parameters) extends DirectoryBase(kind, false) {
  val locked = IO(Output(UInt(8.W)))
  val reserved = IO(Output(UInt(8.W)))
  val replWrite = IO(Output(Bool()))
  locked := PopCount(lockTable.flatten.map(_.valid))
  reserved := PopCount(reservationTable.flatten.map(_.valid))
  replWrite := replArray.io.wreq.valid
}

class PrefetchTgtDirectoryHarness(kind: String) extends Module {
  private val base = PrefetchTgtTestConfig.parameters
  implicit val p: Parameters = base.alterPartial {
    case ZJParametersKey => base(ZJParametersKey).copy(djParamsOpt = Some(DJParam(
      llcSizeInB = 2048, sfSizeInB = 2048, llcWays = 4, sfWays = 4, nrPoS = 16)))
  }
  private val dir = withReset(reset.asAsyncReset) { Module(new PrefetchTgtObservedDirectory(kind)) }
  val io = IO(new Bundle {
    val addr = Input(UInt(48.W))
    val probe = Input(Bool())
    val read = Input(Bool())
    val install = Input(Bool())
    val unlock = Input(Bool())
    val probeReady = Output(Bool())
    val readReady = Output(Bool())
    val installReady = Output(Bool())
    val probeResp = Valid(Bool())
    val normalResp = Valid(Bool())
    val locked = Output(UInt(8.W))
    val reserved = Output(UInt(8.W))
    val replWrite = Output(Bool())
  })
  dir.io.config := 0.U.asTypeOf(dir.io.config)
  dir.io.dirBank := 0.U
  dir.io.probe.valid := io.probe
  dir.io.probe.bits.addr := io.addr
  dir.io.read.valid := io.read
  dir.io.read.bits := 0.U.asTypeOf(dir.io.read.bits)
  dir.io.read.bits.addr := io.addr
  dir.io.write.valid := io.install
  dir.io.write.bits := 0.U.asTypeOf(dir.io.write.bits)
  dir.io.write.bits.addr := io.addr
  dir.io.write.bits.directAlloc := true.B
  dir.io.write.bits.wayOH := 1.U
  dir.io.write.bits.metaVec.foreach(_.state := 1.U)
  dir.io.unlock.valid := io.unlock
  dir.io.unlock.bits := 0.U.asTypeOf(dir.io.unlock.bits)
  io.probeReady := dir.io.probe.ready
  io.readReady := dir.io.read.ready
  io.installReady := dir.io.write.ready
  io.probeResp <> dir.io.probeResp
  io.normalResp.valid := dir.io.resp.valid
  io.normalResp.bits := dir.io.resp.bits.hit
  io.locked := dir.locked
  io.reserved := dir.reserved
  io.replWrite := dir.replWrite
}

class PrefetchTgtDirectorySpec extends AnyFlatSpec with ChiselSim {
  behavior of "HN read-only directory probes"

  for (kind <- Seq("llc", "sf")) {
    it should s"probe $kind miss/hit without normal responses, lock/reservation/PLRU changes" in {
      simulate(new PrefetchTgtDirectoryHarness(kind)) { d =>
        d.io.addr.poke(0.U)
        d.io.probe.poke(false.B)
        d.io.read.poke(false.B)
        d.io.install.poke(false.B)
        d.io.unlock.poke(false.B)
        d.clock.step(40) // SRAM metadata reset.
        def probe(hit: Boolean): Unit = {
          d.io.probe.poke(true.B)
          var wait = 0
          while (!d.io.probeReady.peek().litToBoolean && wait < 20) { d.clock.step(); wait += 1 }
          d.io.probeReady.expect(true.B)
          d.clock.step()
          d.io.probe.poke(false.B)
          wait = 0
          while (!d.io.probeResp.valid.peek().litToBoolean && wait < 10) {
            d.io.normalResp.valid.expect(false.B)
            d.io.replWrite.expect(false.B)
            d.io.locked.expect(0.U)
            d.io.reserved.expect(0.U)
            d.clock.step()
            wait += 1
          }
          d.io.probeResp.valid.expect(true.B)
          d.io.probeResp.bits.expect(hit.B)
          d.io.normalResp.valid.expect(false.B)
          d.io.replWrite.expect(false.B)
          d.io.locked.expect(0.U)
          d.io.reserved.expect(0.U)
          d.clock.step(2)
        }
        probe(false)
        probe(false)
        // Normal miss establishes the SF owner reservation for direct allocation.
        d.io.read.poke(true.B)
        d.io.probe.poke(true.B)
        d.io.readReady.expect(true.B)
        d.io.probeReady.expect(false.B) // Demand always wins the shared SRAM port.
        d.clock.step()
        d.io.read.poke(false.B)
        d.io.probe.poke(false.B)
        d.clock.step(3)
        d.io.normalResp.valid.expect(true.B)
        d.io.normalResp.bits.expect(false.B)
        d.clock.step(2)
        d.io.install.poke(true.B)
        d.io.installReady.expect(true.B)
        d.clock.step()
        d.io.install.poke(false.B)
        d.clock.step(6)
        d.io.unlock.poke(true.B)
        d.clock.step()
        d.io.unlock.poke(false.B)
        d.clock.step(2)
        probe(true)
        probe(true)
        d.io.addr.poke("h10000".U)
        probe(false)
      }
    }
  }
}
