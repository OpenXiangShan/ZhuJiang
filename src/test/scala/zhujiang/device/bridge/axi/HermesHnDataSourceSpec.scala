package zhujiang.device.bridge.axi

import chisel3._
import chisel3.util._
import chisel3.simulator.scalatest.ChiselSim
import dongjiang.DJParam
import dongjiang.data.DataBuffer
import org.chipsalliance.cde.config.Parameters
import org.scalatest.flatspec.AnyFlatSpec
import zhujiang.ZJParametersKey
import zhujiang.chi.DatOpcode

class HermesHnDataSourceHarness extends Module {
  private val base = PrefetchTgtTestConfig.parameters
  implicit val p: Parameters = base.alterPartial {
    case ZJParametersKey => base(ZJParametersKey).copy(djParamsOpt = Some(DJParam(
      llcSizeInB = 2048, sfSizeInB = 2048, llcWays = 4, sfWays = 4, nrPoS = 16,
      dataBufSizeInByte = 256)))
  }
  private val buffer = withReset(reset.asAsyncReset) { Module(new DataBuffer(false)) }
  val io = IO(new Bundle {
    val clear = Input(Bool())
    val write = Input(Bool())
    val ds = Input(Bool())
    val opcode = Input(UInt(4.W))
    val source = Input(UInt(8.W))
    val mask = Input(UInt(32.W))
    val read = Input(Bool())
    val ready = Output(Bool())
    val out = Decoupled(UInt(8.W))
    val data = Output(UInt(256.W))
  })
  buffer.io.clean.valid := io.clear
  buffer.io.clean.bits := 0.U.asTypeOf(buffer.io.clean.bits)
  buffer.io.clean.bits.dataVec := 1.U.asTypeOf(buffer.io.clean.bits.dataVec)
  buffer.io.clean.bits.dbidVec(0) := 0.U
  buffer.io.clean.bits.dbidVec(1) := 1.U
  buffer.io.fromCHI.valid := io.write && !io.ds
  buffer.io.fromCHI.bits := 0.U.asTypeOf(buffer.io.fromCHI.bits)
  buffer.io.fromCHI.bits.dat.Opcode := io.opcode
  buffer.io.fromCHI.bits.dat.DataSource := io.source
  buffer.io.fromCHI.bits.dat.Data := "h11223344".U
  buffer.io.fromCHI.bits.dat.BE := io.mask
  buffer.io.dsResp.valid := io.write && io.ds
  buffer.io.dsResp.bits := 0.U.asTypeOf(buffer.io.dsResp.bits)
  buffer.io.dsResp.bits.beat := "h11223344".U
  buffer.io.readToCHI.valid := io.read
  buffer.io.readToCHI.bits := 0.U.asTypeOf(buffer.io.readToCHI.bits)
  io.ready := buffer.io.readToCHI.ready
  buffer.io.readToDS.valid := false.B
  buffer.io.readToDS.bits := 0.U.asTypeOf(buffer.io.readToDS.bits)
  buffer.io.writeDS.ready := true.B
  io.out.valid := buffer.io.toCHI.valid
  io.out.bits := buffer.io.toCHI.bits.dat.DataSource
  io.data := buffer.io.toCHI.bits.dat.Data
  buffer.io.toCHI.ready := io.out.ready
}

class HermesHnDataSourceSpec extends AnyFlatSpec with ChiselSim {
  behavior of "HN data-buffer return provenance"

  private def init(d: HermesHnDataSourceHarness): Unit = {
    d.io.clear.poke(true.B)
    d.io.write.poke(false.B)
    d.io.ds.poke(false.B)
    d.io.opcode.poke(DatOpcode.CompData)
    d.io.source.poke(7.U)
    d.io.mask.poke("hffffffff".U)
    d.io.read.poke(false.B)
    d.io.out.ready.poke(false.B)
    d.clock.step()
    d.io.clear.poke(false.B)
  }

  private def write(d: HermesHnDataSourceHarness): Unit = {
    d.io.write.poke(true.B)
    d.clock.step()
    d.io.write.poke(false.B)
    d.clock.step(4)
  }

  private def read(d: HermesHnDataSourceHarness, source: Int): Unit = {
    d.io.read.poke(true.B)
    d.io.ready.expect(true.B)
    d.clock.step()
    d.io.read.poke(false.B)
    var wait = 0
    while (!d.io.out.valid.peek().litToBoolean && wait < 12) { d.clock.step(); wait += 1 }
    d.io.out.valid.expect(true.B)
    d.io.out.bits.expect(source.U)
    d.io.data.expect("h11223344".U)
    d.clock.step(3)
    d.io.out.valid.expect(true.B)
    d.io.out.bits.expect(source.U)
    d.io.out.ready.poke(true.B)
    d.clock.step()
    d.io.out.ready.poke(false.B)
  }

  it should "preserve memory, classify DS and peer data, and discard stale or mixed provenance" in {
    // Keep SRAM scenarios in one elaboration: SramProto caches Definitions
    // globally and must not reuse one across independent simulator circuits.
    simulate(new HermesHnDataSourceHarness) { d =>
      init(d)
      def clear(): Unit = {
        d.io.clear.poke(true.B)
        d.clock.step()
        d.io.clear.poke(false.B)
      }
      write(d)
      read(d, 7)
      clear()
      d.io.opcode.poke(DatOpcode.SnpRespDataFwded)
      write(d)
      read(d, 1)
      clear()
      d.io.ds.poke(true.B)
      write(d)
      read(d, 3)
      clear()
      d.io.ds.poke(false.B)
      d.io.opcode.poke(DatOpcode.CompData)
      d.io.source.poke(15.U)
      write(d)
      read(d, 0)
      clear()
      d.io.opcode.poke(DatOpcode.NonCopyBackWriteData)
      d.io.mask.poke(1.U)
      write(d)
      d.io.opcode.poke(DatOpcode.CompData)
      d.io.mask.poke("hffffffff".U)
      d.io.source.poke(7.U)
      write(d)
      read(d, 0)
    }
  }
}
