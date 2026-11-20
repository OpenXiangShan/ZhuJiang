package zhujiang.device.bridge.axi

import chisel3._
import chisel3.util._
import zhujiang.axi.{ARFlit, AxiParams, RFlit}

/** Independent speculative AXI reads retain per-entry data and demand replay state. */
class HermesPrefetchBuffer(
    axiParams: AxiParams,
    prefetchIdBase: Int,
    entries: Int = 256,
    maxOutstanding: Int = 8,
    ways: Int = 4
) extends Module {
    private val lineBytes = 64
    private val beatBytes = axiParams.dataBits / 8
    private val beats = lineBytes / beatBytes
    private val slotBits = log2Ceil(entries).max(1)
    private val wayBits = log2Ceil(ways).max(1)
    private val sets = entries / ways
    private val setBits = log2Ceil(sets)
    private val readBits = log2Ceil(maxOutstanding).max(1)
    private val beatBits = log2Ceil(beats).max(1)
    require(entries >= 2 && isPow2(entries))
    require(ways > 0 && isPow2(ways) && entries >= ways && entries % ways == 0)
    require(isPow2(sets))
    require(maxOutstanding > 0 && maxOutstanding <= entries)
    require(beatBytes <= lineBytes && lineBytes % beatBytes == 0)
    require(prefetchIdBase >= 0 && BigInt(prefetchIdBase + maxOutstanding) <= (BigInt(1) << axiParams.idBits))

    val io = IO(new Bundle {
        val hint = Flipped(Valid(new Bundle {
            val addr = UInt(axiParams.addrBits.W)
        }))
        val writePending = Input(Bool())
        val invalidate = Input(Bool())
        val demandIdReserved = Input(UInt(maxOutstanding.W))
        val demandAr = Flipped(Decoupled(new ARFlit(axiParams)))
        val memoryAr = Decoupled(new ARFlit(axiParams))
        val memoryR = Flipped(Decoupled(new RFlit(axiParams)))
        val demandR = Decoupled(new RFlit(axiParams))
        val accepted = Output(Bool())
        val dropped = Output(Bool())
        val duplicate = Output(Bool())
        val hit = Output(Bool())
        val mergeEmpty = Output(Bool())
        val mergePartial = Output(Bool())
        val hitComplete = Output(Bool())
        val completed = Output(Bool())
        val error = Output(Bool())
        val occupancy = Output(UInt(log2Ceil(entries + 1).W))
        val queuedCount = Output(UInt(log2Ceil(entries + 1).W))
        val partialCount = Output(UInt(log2Ceil(entries + 1).W))
        val completeCount = Output(UInt(log2Ceil(entries + 1).W))
        val boundCount = Output(UInt(log2Ceil(entries + 1).W))
        val readIdsUsed = Output(UInt(log2Ceil(maxOutstanding + 1).W))
        val readIdBusy = Output(UInt(maxOutstanding.W))
        val ddrOutstanding = Output(UInt(log2Ceil(maxOutstanding + 1).W))
        val full = Output(Bool())
        val readLimitBlocked = Output(Bool())
        val working = Output(Bool())
    })

    private val occupied = RegInit(VecInit(Seq.fill(entries)(false.B)))
    private val queued = RegInit(VecInit(Seq.fill(entries)(false.B)))
    private val usable = RegInit(VecInit(Seq.fill(entries)(false.B)))
    private val received = RegInit(VecInit(Seq.fill(entries)(VecInit(Seq.fill(beats)(false.B)))))
    private val tags = Reg(Vec(entries, UInt((axiParams.addrBits - 6).W)))
    private val data = Reg(Vec(entries, Vec(beats, UInt(axiParams.dataBits.W))))
    private val errors = Reg(Vec(entries, Vec(beats, UInt(2.W))))
    private val age = Reg(Vec(entries, UInt(12.W)))

    // Reserve an AXI ID before AR enqueue, and release it only on the last R beat.
    private val readActive = RegInit(VecInit(Seq.fill(maxOutstanding)(false.B)))
    private val readIssued = RegInit(VecInit(Seq.fill(maxOutstanding)(false.B)))
    private val readSlot = Reg(Vec(maxOutstanding, UInt(slotBits.W)))
    private val refillBeat = RegInit(VecInit(Seq.fill(maxOutstanding)(0.U(beatBits.W))))
    private val freeRead = VecInit(readActive.zipWithIndex.map { case (active, i) =>
        !active && !io.demandIdReserved(i)
    })
    private val nextRead = if (maxOutstanding == 1) 0.U else PriorityEncoder(freeRead.asUInt)
    private def isPrefetchId(id: UInt): Bool = id >= prefetchIdBase.U && id < (prefetchIdBase + maxOutstanding).U
    private def demandIdIsReserved(index: UInt): Bool =
        if (maxOutstanding == 1) io.demandIdReserved(0) else io.demandIdReserved(index)
    private def readIndex(id: UInt): UInt = {
        if (maxOutstanding == 1) 0.U else (id - prefetchIdBase.U)(readBits - 1, 0)
    }

    // Demand metadata remains attached to its own entry, including partial lines.
    private val bound = RegInit(VecInit(Seq.fill(entries)(false.B)))
    private val responseId = Reg(Vec(entries, UInt(axiParams.idBits.W)))
    private val responseBeat = RegInit(VecInit(Seq.fill(entries)(0.U(beatBits.W))))
    private val hintTag = io.hint.bits.addr(axiParams.addrBits - 1, 6)
    private val demandTag = io.demandAr.bits.addr(axiParams.addrBits - 1, 6)
    private def setOf(tag: UInt): UInt =
        if (sets == 1) 0.U(1.W) else tag(setBits - 1, 0)
    private def setBase(set: UInt): UInt =
        if (sets == 1) 0.U(slotBits.W) else Cat(set, 0.U(wayBits.W))
    private def waySlot(base: UInt, way: UInt): UInt = base | way.pad(slotBits)
    private val demandSet = setOf(demandTag)
    private val hintSet = setOf(hintTag)
    private val demandBase = setBase(demandSet)
    private val hintBase = setBase(hintSet)
    private val demandMatches = VecInit((0 until ways).map { way =>
        val idx = waySlot(demandBase, way.U)
        occupied(idx) && usable(idx) && !bound(idx) && tags(idx) === demandTag
    })
    private val matchVec = demandMatches
    private val duplicate = VecInit((0 until ways).map { way =>
        val idx = waySlot(hintBase, way.U)
        occupied(idx) && tags(idx) === hintTag
    }).asUInt.orR
    private val freeWays = VecInit((0 until ways).map(way => !occupied(waySlot(hintBase, way.U))))
    private val hasFreeWay = freeWays.asUInt.orR
    private val freeWay = PriorityEncoder(freeWays.asUInt)
    private val activeSlotVec = VecInit((0 until entries).map { idx =>
        readActive.zip(readSlot).map { case (active, slot) => active && slot === idx.U }.reduce(_ || _)
    })
    private def victimCandidate(way: Int): Bool = {
        val idx = waySlot(hintBase, way.U)
        occupied(idx) && !bound(idx) && !activeSlotVec(idx)
    }
    private val victimWays = VecInit((0 until ways).map { way =>
        val idx = hintBase + way.U
        val oldest = (0 until ways).filter(_ != way).map { other =>
            val otherIdx = waySlot(hintBase, other.U)
            !victimCandidate(other) || age(idx) <= age(otherIdx)
        }
        victimCandidate(way) && oldest.reduce(_ && _)
    })
    private val hasVictim = victimWays.asUInt.orR
    private val victimWay = PriorityEncoder(victimWays.asUInt)
    private val allocSlot = waySlot(hintBase, Mux(hasFreeWay, freeWay, victimWay))
    private val canAllocate = hasFreeWay || hasVictim
    private val fullLineRead = io.demandAr.bits.addr(5, 0) === 0.U &&
        io.demandAr.bits.size === log2Ceil(beatBytes).U &&
        io.demandAr.bits.len === (beats - 1).U && io.demandAr.bits.burst === 1.U
    private val hit = matchVec.asUInt.orR && fullLineRead && !io.writePending && !io.invalidate
    private val hitSlot = waySlot(demandBase, PriorityEncoder(matchVec.asUInt))
    io.hit := io.demandAr.fire && hit
    io.mergeEmpty := io.hit && !received(hitSlot).asUInt.orR
    io.mergePartial := io.hit && received(hitSlot).asUInt.orR && !received(hitSlot).asUInt.andR
    io.hitComplete := io.hit && received(hitSlot).asUInt.andR
    private val sameCycleDemand = io.demandAr.valid && demandTag === hintTag
    io.accepted := io.hint.valid && canAllocate && !duplicate &&
        !io.writePending && !io.invalidate && !sameCycleDemand
    io.dropped := io.hint.valid && !io.accepted
    io.duplicate := io.hint.valid && duplicate

    when(io.accepted) {
        occupied(allocSlot) := true.B
        queued(allocSlot) := true.B
        usable(allocSlot) := true.B
        received(allocSlot) := VecInit(Seq.fill(beats)(false.B))
        tags(allocSlot) := hintTag
        age(allocSlot) := 4095.U
    }
    when(io.hit) {
        bound(hitSlot) := true.B
        responseId(hitSlot) := io.demandAr.bits.id
        responseBeat(hitSlot) := 0.U
    }

    // Already-bound reads must not wait behind a later write waiting on them.
    private val queueVec = VecInit(occupied.zip(queued).map { case (v, q) => v && q })
    private val boundQueue = VecInit(queueVec.zip(bound).map { case (q, b) => q && b })
    private val nextSlot = PriorityEncoder(Mux(boundQueue.asUInt.orR, boundQueue.asUInt, queueVec.asUInt))
    private val arQueue = Module(new Queue(new ARFlit(axiParams), entries = 2))
    io.memoryAr <> arQueue.io.deq
    private val demandMiss = io.demandAr.valid && !hit
    private val canIssue = (!io.writePending && !io.invalidate) || bound(nextSlot)
    private val prefetch = queueVec.asUInt.orR && freeRead.asUInt.orR && canIssue && !demandMiss
    private val issue = prefetch && arQueue.io.enq.ready
    arQueue.io.enq.valid := demandMiss || prefetch
    arQueue.io.enq.bits := io.demandAr.bits
    when(!demandMiss) {
        arQueue.io.enq.bits := 0.U.asTypeOf(new ARFlit(axiParams))
        arQueue.io.enq.bits.id := prefetchIdBase.U + nextRead
        arQueue.io.enq.bits.addr := Cat(tags(nextSlot), 0.U(6.W))
        arQueue.io.enq.bits.len := (beats - 1).U
        arQueue.io.enq.bits.size := log2Ceil(beatBytes).U
        arQueue.io.enq.bits.burst := 1.U
        arQueue.io.enq.bits.cache := 2.U
    }
    io.demandAr.ready := Mux(hit, true.B, arQueue.io.enq.ready)
    when(issue) {
        readActive(nextRead) := true.B
        readSlot(nextRead) := nextSlot
        refillBeat(nextRead) := 0.U
        queued(nextSlot) := false.B
    }
    private val memoryArReadIndex = readIndex(io.memoryAr.bits.id)
    when(io.memoryAr.fire && isPrefetchId(io.memoryAr.bits.id) && !demandIdIsReserved(memoryArReadIndex)) {
        readIssued(memoryArReadIndex) := true.B
    }

    // Ready entries arbitrate independently: a slow first line never blocks a
    // later completed line. The output FIFO owns data once a beat is enqueued.
    private val replayArb = Module(new RRArbiter(new RFlit(axiParams), entries))
    for (i <- 0 until entries) {
        val nextBeat = if (beats == 1) received(i)(0) else received(i)(responseBeat(i))
        val replay = replayArb.io.in(i)
        replay.valid := occupied(i) && bound(i) && nextBeat
        replay.bits := 0.U.asTypeOf(new RFlit(axiParams))
        replay.bits.id := responseId(i)
        replay.bits.data := (if (beats == 1) data(i)(0) else data(i)(responseBeat(i)))
        replay.bits.resp := (if (beats == 1) errors(i)(0) else errors(i)(responseBeat(i)))
        replay.bits.last := (responseBeat(i) === (beats - 1).U).asUInt
        when(replay.fire) {
            responseBeat(i) := responseBeat(i) + 1.U
            when(responseBeat(i) === (beats - 1).U) {
                bound(i) := false.B
                occupied(i) := false.B
                usable(i) := false.B
            }
        }
    }
    private val responseQueue = Module(new Queue(new RFlit(axiParams), entries = 2))
    private val responseArb = Module(new RRArbiter(new RFlit(axiParams), 2))
    private val memoryRReadIndex = readIndex(io.memoryR.bits.id)
    private val prefetchR = isPrefetchId(io.memoryR.bits.id) &&
        readIssued(memoryRReadIndex) && !demandIdIsReserved(memoryRReadIndex)
    responseArb.io.in(0).valid := io.memoryR.valid && !prefetchR
    responseArb.io.in(0).bits := io.memoryR.bits
    responseArb.io.in(1) <> replayArb.io.out
    responseQueue.io.enq <> responseArb.io.out
    io.demandR <> responseQueue.io.deq
    io.memoryR.ready := Mux(prefetchR, true.B, responseArb.io.in(0).ready)

    private val refill = io.memoryR.fire && prefetchR
    private val refillIndex = readIndex(io.memoryR.bits.id)
    private val refillSlot = readSlot(refillIndex)
    private val refillOffset = refillBeat(refillIndex)
    io.completed := refill && io.memoryR.bits._last
    io.error := refill && io.memoryR.bits.resp =/= 0.U
    when(refill) {
        assert(readActive(refillIndex), "Unexpected Hermes AXI response")
        assert(io.memoryR.bits._last === (refillOffset === (beats - 1).U), "Invalid Hermes AXI burst length")
        if (beats == 1) {
            data(refillSlot)(0) := io.memoryR.bits.data
            errors(refillSlot)(0) := io.memoryR.bits.resp
            received(refillSlot)(0) := true.B
        } else {
            data(refillSlot)(refillOffset) := io.memoryR.bits.data
            errors(refillSlot)(refillOffset) := io.memoryR.bits.resp
            received(refillSlot)(refillOffset) := true.B
        }
        refillBeat(refillIndex) := refillOffset + 1.U
        when(io.error) {
            usable(refillSlot) := false.B
        }
        when(io.completed) {
            readActive(refillIndex) := false.B
            readIssued(refillIndex) := false.B
            age(refillSlot) := 4095.U
            val demandJoined = bound(refillSlot) || (io.hit && hitSlot === refillSlot)
            when((!usable(refillSlot) || io.error || io.invalidate) && !demandJoined) {
                occupied(refillSlot) := false.B
            }
        }
    }

    for (i <- 0 until entries) {
        val isBound = bound(i) || (io.hit && hitSlot === i.U)
        val isActive = VecInit(readActive.zip(readSlot).map {
            case (v, s) => v && s === i.U
        }).asUInt.orR || (issue && nextSlot === i.U)
        when(occupied(i) && !isBound && !isActive) {
            age(i) := age(i) - 1.U
            when(age(i) === 0.U) {
                occupied(i) := false.B
                queued(i) := false.B
                usable(i) := false.B
            }
        }
        when(io.invalidate) {
            usable(i) := false.B
            when(!isBound && !isActive) {
                occupied(i) := false.B
                queued(i) := false.B
            }
        }
    }

    io.occupancy := PopCount(occupied)
    io.queuedCount := PopCount(queueVec)
    io.partialCount := PopCount(occupied.indices.map(i =>
        occupied(i) && received(i).asUInt.orR && !received(i).asUInt.andR
    ))
    io.completeCount := PopCount(occupied.indices.map(i => occupied(i) && received(i).asUInt.andR))
    io.boundCount := PopCount(bound)
    io.readIdsUsed := PopCount(readActive)
    io.readIdBusy := readActive.asUInt
    io.ddrOutstanding := PopCount(readIssued)
    io.full := occupied.asUInt.andR
    io.readLimitBlocked := queueVec.asUInt.orR && !freeRead.asUInt.orR
    io.working := readActive.asUInt.orR || bound.asUInt.orR || queueVec.asUInt.orR ||
        arQueue.io.deq.valid || responseQueue.io.deq.valid
    assert(io.readIdsUsed <= maxOutstanding.U)
    assert(io.ddrOutstanding <= io.readIdsUsed)
    assert(io.boundCount <= io.occupancy)
}
