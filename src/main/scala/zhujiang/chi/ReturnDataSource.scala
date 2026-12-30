package zhujiang.chi

import chisel3._
import chisel3.util._

/** Producer/consumer convention for this system's CompData/DataSepResp only.
  * Memory means service beyond the coherent caches, including an in-flight
  * prefetch or a completed prefetch-store hit, not necessarily a new DDR RD.
  * Other DAT opcodes reuse these bits as FwdState and must not be decoded here.
  * Unrecognised external encodings remain unknown; never truncate to classify.
  */
object ReturnDataSource {
  val Unknown = 0
  val PeerCache = 1
  val HomeCache = 3
  val Memory = 7

  def known(source: UInt): Bool =
    source === PeerCache.U || source === HomeCache.U || source === Memory.U

  def memory(source: UInt): Bool = source === Memory.U

  def canonical(source: UInt): UInt = Mux(known(source), source, Unknown.U)
}

/** Provenance sidecar for physical HN data-buffer beats, cleared on allocation.
  * No request credit, data mux, or pipeline stage is added.
  */
class ReturnDataSourceTable(entries: Int) extends Module {
  require(entries >= 2)
  private val indexBits = log2Ceil(entries)
  val io = IO(new Bundle {
    val clear = Input(Vec(entries, Bool()))
    val write = Flipped(Valid(new Bundle {
      val index = UInt(indexBits.W)
      val source = UInt(8.W)
    }))
    val read = Input(UInt(indexBits.W))
    val source = Output(UInt(8.W))
  })
  private val sources = RegInit(VecInit(Seq.fill(entries)(ReturnDataSource.Unknown.U(8.W))))
  for (i <- 0 until entries) {
    when(io.clear(i)) {
      sources(i) := ReturnDataSource.Unknown.U
    }.elsewhen(io.write.valid && io.write.bits.index === i.U) {
      sources(i) := ReturnDataSource.canonical(io.write.bits.source)
    }
  }
  io.source := sources(io.read)
}
