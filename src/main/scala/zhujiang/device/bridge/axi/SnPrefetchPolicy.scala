package zhujiang.device.bridge.axi

import chisel3._
import chisel3.util._

object SnPrefetchPolicy {
    def busyLevel(busy: UInt, total: Int): UInt = {
        require(total > 0)
        PriorityMux(Seq(
            (busy * 2.U < total.U) -> 0.U(3.W),
            (busy * 4.U < (total * 3).U) -> 1.U(3.W),
            (busy * 10.U < (total * 9).U) -> 2.U(3.W),
            true.B -> 3.U(3.W)
        ))
    }

    def admit(level: UInt, free: Bool, supported: Bool, duplicate: Bool, hazard: Bool): Bool =
        level < 2.U && free && supported && !duplicate && !hazard
}
