package dongjiang.directory

import chisel3._
import chisel3.util._

object LlcDrripPolicy {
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
