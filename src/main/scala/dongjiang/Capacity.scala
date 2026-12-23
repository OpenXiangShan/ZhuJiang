package dongjiang

import chisel3._
import chisel3.util._

class CapacityEvents extends Bundle {
    val insert = Valid(UInt(6.W))
    val remove = Valid(UInt(6.W))
    val eviction = Bool()
    val access = Valid(UInt(6.W))
    val miss = Bool()

    def active: Bool = insert.valid || remove.valid || access.valid
}

class CapacityIO(params: DJParam, homes: Int = 1) extends Bundle {
    require(params.llcWays <= 32)
    val wayMasks = Input(Vec(16, UInt(params.llcWays.W)))
    val events = Output(Vec(homes * params.nrDirBank, new CapacityEvents))
    val occupancy = Output(Vec(64, UInt(log2Ceil(homes * params.llcSets * params.llcWays + 1).W)))
}

class CapacityAdmission(ways: Int) extends Bundle {
    val drain = Bool()
    val limit = UInt(log2Ceil(ways + 1).W)
}

object CapacityPLRU {
    def apply(state: UInt, available: UInt): UInt = {
        val ways = available.getWidth
        require(isPow2(ways) && ways >= 2 && state.getWidth == ways - 1)
        val half = ways / 2
        val low = available(half - 1, 0)
        val high = available(ways - 1, half)
        val selectHigh = high.orR && (!low.orR || state(ways - 2))
        if (half == 1) selectHigh.asUInt
        else Cat(selectHigh, Mux(selectHigh,
            apply(state(ways - 3, half - 1), high),
            apply(state(half - 2, 0), low)))
    }
}
