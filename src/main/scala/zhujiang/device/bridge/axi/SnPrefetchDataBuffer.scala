package zhujiang.device.bridge.axi

import chisel3._
import chisel3.util._
import zhujiang.axi.{AxiParams, RFlit}

/** Data ownership is independent of CM/AXI ownership after an unbound fill. */
class SnPrefetchDataBuffer(
    axi: AxiParams,
    total: Int,
    enhanced: Int,
    entries: Int,
    ways: Int = 4,
    ageCycles: Int = 4095
) extends Module {
    require(entries >= ways && isPow2(entries) && isPow2(ways) && ways >= 2)
    require(enhanced > 0 && enhanced < total)
    require(ageCycles > 0)
    private val sets = entries / ways
    private val slotBits = log2Ceil(entries)
    private val setBits = log2Ceil(sets)
    private val cmBits = log2Ceil(total)
    private val beats = 64 / (axi.dataBits / 8)
    private val beatBits = log2Ceil(beats + 1)
    private val base = total - enhanced
    // Nonzero security extensions are rejected at ingress; the key retains full physical line, MemAttr and SnpAttr.
    private val keyBits = axi.addrBits - 6 + 5
    val io = IO(new Bundle {
        val start = Vec(enhanced, Flipped(Valid(UInt(keyBits.W))))
        val claim = Input(Vec(enhanced, Bool()))
        val claimed = Output(Vec(enhanced, Bool()))
        val reusable = Output(Vec(enhanced, Bool()))
        val finish = Output(Vec(enhanced, Bool()))
        val query = Flipped(Valid(new Bundle {
            val key = UInt(keyBits.W)
            val cm = UInt(cmBits.W)
        }))
        val hit = Output(Bool())
        val duplicateKey = Input(UInt(keyBits.W))
        val duplicate = Output(Bool())
        val invalidate = Flipped(Valid(UInt((axi.addrBits - 6).W)))
        val memory = Flipped(Decoupled(new RFlit(axi)))
        val response = Decoupled(new RFlit(axi))
        val chiDone = Flipped(Valid(UInt(cmBits.W)))
        val occupancy = Output(UInt(log2Ceil(entries + 1).W))
        val owned = Output(Vec(enhanced, Bool()))
        val awaitingData = Output(Vec(enhanced, Bool()))
        val completedCount = Output(UInt(log2Ceil(entries + enhanced + 1).W))
        val completedAfter = Output(UInt(log2Ceil(entries + enhanced + 1).W))
        val boundAfter = Output(UInt(log2Ceil(total + 1).W))
        val boundCount = Output(UInt(log2Ceil(total + 1).W))
        val filled = Output(Bool())
        val installed = Output(Bool())
        val evicted = Output(Bool())
        val expired = Output(UInt(log2Ceil(entries + 1).W))
        val invalidated = Output(UInt(log2Ceil(entries + 1).W))
        val discarded = Output(Bool())
        val errored = Output(Bool())
        val fullPinned = Output(Bool())
        val live = Output(UInt(log2Ceil(entries + enhanced + 1).W))
        val terminal = Output(UInt(log2Ceil(entries + enhanced + 1).W))
        val consumedBefore = Output(Bool())
        val consumedPartial = Output(Bool())
        val consumedComplete = Output(Bool())
        val errorUnused = Output(Bool())
        val working = Output(Bool())
    })
    private val active = RegInit(VecInit(Seq.fill(enhanced)(false.B)))
    private val bindKind = Reg(Vec(enhanced, UInt(2.W)))
    private val bound = RegInit(VecInit(Seq.fill(enhanced)(false.B)))
    private val poisoned = RegInit(VecInit(Seq.fill(enhanced)(false.B)))
    private val bad = RegInit(VecInit(Seq.fill(enhanced)(false.B)))
    private val keys = Reg(Vec(enhanced, UInt(keyBits.W)))
    private val count = RegInit(VecInit(Seq.fill(enhanced)(0.U(beatBits.W))))
    private val replay = RegInit(VecInit(Seq.fill(enhanced)(0.U(beatBits.W))))
    private val data = Reg(Vec(enhanced, Vec(beats, UInt(axi.dataBits.W))))
    private val errors = Reg(Vec(enhanced, Vec(beats, UInt(2.W))))

    private val valid = RegInit(VecInit(Seq.fill(entries)(false.B)))
    private val pin = RegInit(VecInit(Seq.fill(entries)(false.B)))
    private val tags = Reg(Vec(entries, UInt(keyBits.W)))
    private val lines = Reg(Vec(entries, Vec(beats, UInt(axi.dataBits.W))))
    private val owners = Reg(Vec(entries, UInt(cmBits.W)))
    private val cursors = RegInit(VecInit(Seq.fill(entries)(0.U(beatBits.W))))
    private val age = Reg(Vec(entries, UInt(log2Ceil(ageCycles + 1).max(1).W)))
    private def line(key: UInt): UInt = key(keyBits - 1, 5)
    private def set(key: UInt): UInt = if (sets == 1) 0.U else line(key)(setBits - 1, 0)
    private def slot(key: UInt, way: Int): UInt =
        if (sets == 1) way.U(slotBits.W) else Cat(set(key), way.U(log2Ceil(ways).W))
    private def invalidating(key: UInt): Bool = io.invalidate.valid && line(key) === io.invalidate.bits
    private val matchWays = VecInit((0 until ways).map { w =>
        val i = slot(io.query.bits.key, w)
        valid(i) && !pin(i) && tags(i) === io.query.bits.key && !invalidating(tags(i))
    })
    private val selected = Mux1H(PriorityEncoderOH(matchWays.asUInt),
        (0 until ways).map(w => slot(io.query.bits.key, w)))
    io.hit := io.query.valid && matchWays.asUInt.orR
    io.duplicate := (0 until ways).map { w =>
        val i = slot(io.duplicateKey, w)
        valid(i) && tags(i) === io.duplicateKey
    }.reduce(_ || _) || active.zip(keys).map { case (a, k) => a && k === io.duplicateKey }.reduce(_ || _)
    when(io.hit) {
        pin(selected) := true.B
        owners(selected) := io.query.bits.cm
        cursors(selected) := 0.U
    }

    private val rIndex = (io.memory.bits.id - base.U)(log2Ceil(enhanced).max(1) - 1, 0)
    private val rSlot = if (enhanced == 1) 0.U else rIndex
    private val last = io.memory.fire && io.memory.bits._last
    io.memory.ready := true.B
    io.filled := last
    io.errored := io.memory.fire && io.memory.bits.resp =/= 0.U
    private val joined = bound(rSlot) || io.claim(rSlot)
    private val fillInvalidated = poisoned(rSlot) || invalidating(keys(rSlot))
    private val fillError = bad(rSlot) || io.memory.bits.resp =/= 0.U
    private val fillGood = !fillInvalidated && !fillError
    private val freeWays = VecInit((0 until ways).map { w =>
        val i = slot(keys(rSlot), w)
        !valid(i) && !pin(i)
    })
    private def eligible(w: Int): Bool = {
        val i = slot(keys(rSlot), w)
        !pin(i) && !(io.hit && selected === i)
    }
    private val oldestWays = VecInit((0 until ways).map { w =>
        val i = slot(keys(rSlot), w)
        eligible(w) && (0 until ways).filter(_ != w).map { other =>
            !eligible(other) || age(i) <= age(slot(keys(rSlot), other))
        }.reduce(_ && _)
    })
    private val canInstall = freeWays.asUInt.orR || oldestWays.asUInt.orR
    private val wayOH = PriorityEncoderOH(Mux(freeWays.asUInt.orR, freeWays.asUInt, oldestWays.asUInt))
    private val victim = Mux1H(wayOH, (0 until ways).map(w => slot(keys(rSlot), w)))
    io.installed := last && !joined && fillGood && canInstall
    io.evicted := io.installed && valid(victim)
    io.errorUnused := last && !joined && !fillInvalidated && fillError
    io.discarded := last && !joined && !fillInvalidated && !fillError && !io.installed
    io.fullPinned := last && !joined && fillGood && !canInstall
    when(io.installed) {
        valid(victim) := true.B
        pin(victim) := false.B
        tags(victim) := keys(rSlot)
        age(victim) := ageCycles.U
        for (b <- 0 until beats) {
            lines(victim)(b) := Mux(count(rSlot) === b.U, io.memory.bits.data, data(rSlot)(b))
        }
    }

    private val arb = Module(new RRArbiter(new RFlit(axi), enhanced + entries))
    private val inflightConsumed = Wire(Vec(enhanced, Bool()))
    private val completeConsumed = Wire(Vec(entries, Bool()))
    for (i <- 0 until enhanced) {
        val out = arb.io.in(i)
        out.valid := active(i) && bound(i) && replay(i) < count(i) && replay(i) < beats.U
        out.bits := 0.U.asTypeOf(out.bits)
        out.bits.id := (base + i).U
        out.bits.data := data(i)(if (beats == 1) 0.U else replay(i)(log2Ceil(beats) - 1, 0))
        out.bits.resp := errors(i)(if (beats == 1) 0.U else replay(i)(log2Ceil(beats) - 1, 0))
        out.bits.last := (replay(i) === (beats - 1).U).asUInt
        when(out.fire) { replay(i) := replay(i) + 1.U }
        io.claimed(i) := bound(i)
        io.reusable(i) := active(i) && !poisoned(i) && !bad(i)
        io.finish(i) := last && rSlot === i.U && !joined
        when(io.start(i).valid) {
            assert(!active(i))
            active(i) := true.B
            bound(i) := false.B
            poisoned(i) := false.B
            bad(i) := false.B
            count(i) := 0.U
            replay(i) := 0.U
            keys(i) := io.start(i).bits
        }
        when(active(i) && invalidating(keys(i))) { poisoned(i) := true.B }
        when(io.claim(i)) {
            bound(i) := true.B
            bindKind(i) := Mux(count(i) === 0.U, 0.U, Mux(count(i) === beats.U, 2.U, 1.U))
        }
        inflightConsumed(i) := io.chiDone.valid && io.chiDone.bits === (base + i).U && active(i) && bound(i)
        when(io.memory.fire && rSlot === i.U) {
            assert(active(i), "R beat has no enhanced CM owner")
            assert(count(i) < beats.U)
            assert(io.memory.bits._last === (count(i) === (beats - 1).U))
            for (b <- 0 until beats) {
                when(count(i) === b.U) {
                    data(i)(b) := io.memory.bits.data
                    errors(i)(b) := io.memory.bits.resp
                }
            }
            count(i) := count(i) + 1.U
            when(io.memory.bits.resp =/= 0.U) { bad(i) := true.B }
        }
        when(io.finish(i) || (io.chiDone.valid && io.chiDone.bits === (base + i).U && bound(i))) {
            active(i) := false.B
            bound(i) := false.B
        }
    }
    private val expire = Wire(Vec(entries, Bool()))
    private val invalidate = Wire(Vec(entries, Bool()))
    for (i <- 0 until entries) {
        val pinnedNow = pin(i) || (io.hit && selected === i.U)
        expire(i) := valid(i) && !pinnedNow && age(i) === 0.U &&
            !(io.installed && victim === i.U) && !invalidating(tags(i))
        invalidate(i) := valid(i) && !pinnedNow && invalidating(tags(i)) && !(io.installed && victim === i.U)
        when(valid(i) && !pinnedNow && !(io.installed && victim === i.U)) {
            age(i) := age(i) - 1.U
            when(expire(i) || invalidate(i)) { valid(i) := false.B }
        }
        val out = arb.io.in(enhanced + i)
        out.valid := valid(i) && pin(i) && cursors(i) < beats.U
        out.bits := 0.U.asTypeOf(out.bits)
        out.bits.id := owners(i)
        out.bits.data := lines(i)(if (beats == 1) 0.U else cursors(i)(log2Ceil(beats) - 1, 0))
        out.bits.last := (cursors(i) === (beats - 1).U).asUInt
        when(out.fire) { cursors(i) := cursors(i) + 1.U }
        completeConsumed(i) := io.chiDone.valid && valid(i) && pin(i) && owners(i) === io.chiDone.bits
        when(completeConsumed(i)) {
            valid(i) := false.B
            pin(i) := false.B
        }
    }
    // A FIFO commits the selected response; downstream backpressure cannot change VALID/data.
    private val queue = Module(new Queue(new RFlit(axi), 2))
    queue.io.enq <> arb.io.out
    io.response <> queue.io.deq
    io.occupancy := PopCount(valid)
    io.owned := active
    io.awaitingData := VecInit((0 until enhanced).map(i => active(i) && count(i) < beats.U))
    io.completedCount := PopCount(valid) +& PopCount((0 until enhanced).map(i => active(i) && count(i) === beats.U))
    io.boundCount := PopCount(bound) +& PopCount(pin)
    io.expired := PopCount(expire)
    io.invalidated := PopCount(invalidate) +& (last && !joined && fillInvalidated)
    io.consumedBefore := (0 until enhanced).map(i => inflightConsumed(i) && bindKind(i) === 0.U).reduce(_ || _)
    io.consumedPartial := (0 until enhanced).map(i => inflightConsumed(i) && bindKind(i) === 1.U).reduce(_ || _)
    io.consumedComplete := completeConsumed.asUInt.orR ||
        (0 until enhanced).map(i => inflightConsumed(i) && bindKind(i) === 2.U).reduce(_ || _)
    io.live := PopCount(active) +& PopCount(valid)
    io.terminal := PopCount(expire) +& io.invalidated +& io.evicted +& io.discarded +& io.errorUnused +&
        io.consumedBefore +& io.consumedPartial +& io.consumedComplete
    private val consumed = io.consumedBefore || io.consumedPartial || io.consumedComplete
    io.completedAfter := io.completedCount +& (last && (joined || io.installed)) -
        consumed - io.evicted - PopCount(expire) - PopCount(invalidate)
    io.boundAfter := io.boundCount +& PopCount(io.claim) +& io.hit - consumed
    private val expectedLive = RegNext(io.live +& PopCount(io.start.map(_.valid)) - io.terminal, 0.U)
    private val checkLedger = RegNext(!reset.asBool, false.B)
    when(checkLedger) {
        assert(io.live === expectedLive, "prefetch episode conservation violated")
        assert(PopCount(inflightConsumed) +& PopCount(completeConsumed) <= 1.U)
    }
    io.working := active.asUInt.orR || pin.asUInt.orR || queue.io.deq.valid
}
