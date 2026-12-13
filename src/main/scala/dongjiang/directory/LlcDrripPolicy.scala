package dongjiang.directory

import chisel3._
import chisel3.util._
import freechips.rocketchip.util.ReplacementPolicy
import org.chipsalliance.cde.config.Field

// Select once before requests start; replacement state is not converted on a live switch.
case object LlcDrripEnableKey extends Field[() => Bool](() => false.B)

object LlcDrripPolicy {
    def selectVictim(state: UInt, available: UInt, ways: Int, enabled: Bool): UInt = {
        val plru = ReplacementPolicy.fromString("plru", ways)
        Mux(enabled, victim(state, available, ways), plru.get_replace_way(state(plru.nBits - 1, 0)))
    }

    def selectUpdate(
        state: UInt,
        selected: UInt,
        available: UInt,
        insert: Bool,
        age: Bool,
        insertion: UInt,
        invalidate: Bool,
        ways: Int,
        enabled: Bool
    ): UInt = {
        val plru = ReplacementPolicy.fromString("plru", ways)
        val plruNext = plru.get_next_state(state(plru.nBits - 1, 0), selected)
        Mux(enabled, update(state, selected, available, insert, age, insertion, invalidate, ways),
            plruNext.pad(2 * ways))
    }

    def victim(state: UInt, available: UInt, ways: Int): UInt = {
        val values = (0 until ways).map(i => state(2 * i + 1, 2 * i))
        val oldest = values.zipWithIndex.map { case (value, i) =>
            available(i) && !(0 until ways).map(j => available(j) && values(j) > value).reduce(_ || _)
        }
        PriorityEncoder(VecInit(oldest))
    }

    def update(
        state: UInt,
        selected: UInt,
        available: UInt,
        insert: Bool,
        age: Bool,
        insertion: UInt,
        invalidate: Bool,
        ways: Int
    ): UInt = {
        val values = VecInit((0 until ways).map(i => state(2 * i + 1, 2 * i)))
        val increment = 3.U(2.W) - values(selected)
        val next = (0 until ways).map { i =>
            val aged = values(i) +& increment
            Mux(selected === i.U,
                Mux(invalidate, 3.U, Mux(insert, insertion, 0.U)),
                Mux(age && available(i), Mux(aged > 3.U, 3.U, aged(1, 0)), values(i)))
        }
        VecInit(next).asUInt
    }
}
