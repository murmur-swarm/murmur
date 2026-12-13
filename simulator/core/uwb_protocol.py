"""Frame-level model of the interleaved DS-TWR ranging protocol.

Replaces the idealised range sampling of ``SensorEmulator`` (every pair at one
instant, at a fixed rate, delivered to every estimator copy) by the protocol
of the paper (Section "Interleaved Ranging Protocol"):

* one localization cycle = beacon block, N-1 ranging blocks, N report slots
  (Eq. (cycle_duration)); the cycle timing follows either the committed
  firmware (node_tdma.h) or the radio-anchored target of Table I;
* the blocks follow the balanced schedule of Algorithm 1 (sink = drone N,
  responders ascending, sub-slot = position in the list); this module's
  ``balanced_schedule`` is checked against the firmware C builder in tests;
* responder j measures its distance to initiator i at the transmission time
  of its RESPONSE (Proposition "Range instant"), using positions interpolated
  between simulation steps;
* every frame can be lost independently per receiver (Table V): BEACON,
  POLL, RESPONSE, FINAL, a late FINAL (whole block) and REPORT; optionally
  the physical link (``uwb_link.LinkChannel``) adds a loss that follows the
  received power, and the range error then also follows it;
* a range reaches estimator copy m only through the REPORT of the responder
  that computed it (or directly, if m is that responder), at the end of the
  responder's report slot;
* every active drone sends its REPORT each cycle (also without ranges: it is
  the per-cycle state report of R2); ``RangeDelivery.reports`` tells a copy
  whose REPORT reached it and when (used for the R2 inertial/baro sharing).

Drones are indexed 0..N-1 here (drone k+1 of the paper); index 0 is the
timing reference and index N-1 the sink.  Only ranges are modelled; inertial
and barometric data follow the ideal path unless the engine shares them
through the REPORTs (``runtime.swarm_imu_sharing='report'``, review item R2).
"""

from __future__ import annotations

import math
from bisect import bisect_left
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Sequence

import numpy as np

from simulator.core.uwb_link import (
    BEACON_PAYLOAD_BYTES,
    LinkChannel,
    RadioSetting,
    final_payload_bytes,
    report_payload_bytes,
)

PairKey = tuple[int, int]

# --- committed firmware timing constants (mirror node_tdma.h, see
# scripts/protocol_timing.py and tests/test_protocol_timing.py) -------------
FIRMWARE_SLOT_MS = 10.0             # NODE_TDMA_SLOT_MS (DEBUG_MODE = 1)
FIRMWARE_GUARD_MS = 5.0             # NODE_TDMA_GUARD_MS
FIRMWARE_TICK_MS = 0.5              # NODE_TIM_TICK_US
FIRMWARE_FINAL_TX_DELAY_MS = 1.667  # FINAL_TX_DELAY_US
FIRMWARE_Q_TX_OFFSET_MS = 1.0       # ILV_Q_TX_OFFSET_US
FIRMWARE_POST_RMARKER_MS = 0.15     # ILV_POST_RMARKER_AIRTIME_BUDGET_US
FIRMWARE_POLL_RMARKER_MS = 0.6      # SHR airtime: dispatch -> Poll RMARKER
FIRMWARE_TAU_MIN_MS = FIRMWARE_FINAL_TX_DELAY_MS + FIRMWARE_POST_RMARKER_MS
# Radio-derived timing: RX->TX turnaround and processing per phase, and the
# guard after a block, the beacon and each report slot [s].
RADIO_TURNAROUND_S = 0.0008
RADIO_GUARD_S = 0.0005


def balanced_schedule(node_count: int) -> list[tuple[int, list[int]]]:
    """Algorithm 1 with 1-based drone numbers: [(initiator, responders), ...].

    Block s (0-based) is owned by initiator s + 1; responders are ascending
    and a responder's sub-slot is its position in the list.
    """
    if node_count < 2:
        raise ValueError("node_count must be >= 2")
    n = node_count - 1
    reach = (n - 1) // 2 if n % 2 else n // 2 - 1
    rows: list[tuple[int, list[int]]] = []
    for i in range(1, n + 1):
        responders = {node_count}
        responders.update((i - 1 + q) % n + 1 for q in range(1, reach + 1))
        if n % 2 == 0:
            opposite = (i - 1 + n // 2) % n + 1
            if i < opposite:
                responders.add(opposite)
        rows.append((i, sorted(responders)))
    return rows


@dataclass(frozen=True)
class ProtocolTiming:
    """Cycle timing for one swarm size [s]."""

    node_count: int
    beacon_s: float          # T_B
    slot_s: float            # T_slot (active part of a block)
    guard_s: float           # T_guard
    report_s: float          # T_rep
    phase_s: float           # T_slot / (C + 2)
    poll_offset_s: float     # block start -> POLL timestamp
    response_offset_s: float  # POLL RX -> RESPONSE(k = 0) timestamp
    final_offset_s: float    # POLL TX + C phases -> FINAL timestamp
    # Largest number of responders in a block; None = all pairs (ceil(N/2)).
    # A rigid pair subset (ranging_graph.py) needs fewer.
    responders_cap: int | None = None

    @property
    def cap(self) -> int:
        if self.responders_cap is not None:
            return int(self.responders_cap)
        return (self.node_count + 1) // 2

    @property
    def block_s(self) -> float:
        return self.slot_s + self.guard_s

    @property
    def cycle_s(self) -> float:
        n = self.node_count
        return self.beacon_s + (n - 1) * self.block_s + n * self.report_s

    @classmethod
    def firmware(cls, node_count: int, cap: int | None = None) -> "ProtocolTiming":
        """Committed firmware timing; the slot grows when C + 2 phases no longer fit."""
        override = cap
        cap = (node_count + 1) // 2 if cap is None else int(cap)
        need_ms = math.ceil((cap + 2) * FIRMWARE_TAU_MIN_MS / FIRMWARE_TICK_MS) * FIRMWARE_TICK_MS
        slot_ms = max(FIRMWARE_SLOT_MS, need_ms)
        block_ms = slot_ms + FIRMWARE_GUARD_MS
        phase_ms = math.floor(slot_ms * 1000.0 / (cap + 2)) / 1000.0
        return cls(
            node_count=node_count,
            beacon_s=block_ms / 1000.0,                     # beacon block = one block
            slot_s=slot_ms / 1000.0,
            guard_s=FIRMWARE_GUARD_MS / 1000.0,
            report_s=math.floor(block_ms / 2.0) / 1000.0,   # ILV_D_REPORT_SLOT_MS
            phase_s=phase_ms / 1000.0,
            poll_offset_s=FIRMWARE_POLL_RMARKER_MS / 1000.0,
            response_offset_s=FIRMWARE_Q_TX_OFFSET_MS / 1000.0,
            final_offset_s=FIRMWARE_FINAL_TX_DELAY_MS / 1000.0,
            responders_cap=override,
        )

    @classmethod
    def radio_anchored(cls, node_count: int, cap: int | None = None) -> "ProtocolTiming":
        """Radio-anchored target of Table I (1 ms phases, 0.5 ms guard)."""
        override = cap
        cap = (node_count + 1) // 2 if cap is None else int(cap)
        return cls(
            node_count=node_count,
            beacon_s=0.002,
            slot_s=(cap + 2) * 0.001,
            guard_s=0.0005,
            report_s=0.0035,
            phase_s=0.001,
            poll_offset_s=0.0006,
            response_offset_s=0.00085,
            final_offset_s=0.00085,
            responders_cap=override,
        )

    @classmethod
    def radio(
        cls,
        node_count: int,
        setting: RadioSetting,
        *,
        turnaround_s: float = RADIO_TURNAROUND_S,
        guard_s: float = RADIO_GUARD_S,
        cap: int | None = None,
    ) -> "ProtocolTiming":
        """Timing derived from the frame airtime of a radio setting.

        A phase holds the longest frame of a block (the FINAL with C + 2
        timestamps) plus the turnaround; the beacon and each report slot hold
        their frame plus turnaround and guard. With 6.8 Mbps / 128 symbols the
        phase is about 1 ms, i.e. close to the radio-anchored target.
        """
        if turnaround_s <= 0.0 or guard_s < 0.0:
            raise ValueError("turnaround_s must be > 0 and guard_s >= 0")
        override = cap
        cap = (node_count + 1) // 2 if cap is None else int(cap)
        phase = setting.airtime_s(final_payload_bytes(cap)) + turnaround_s
        offset = setting.shr_s + turnaround_s
        return cls(
            node_count=node_count,
            beacon_s=setting.airtime_s(BEACON_PAYLOAD_BYTES) + turnaround_s + guard_s,
            slot_s=(cap + 2) * phase,
            guard_s=guard_s,
            report_s=setting.airtime_s(report_payload_bytes(node_count)) + turnaround_s + guard_s,
            phase_s=phase,
            poll_offset_s=setting.shr_s,
            response_offset_s=offset,
            final_offset_s=offset,
            responders_cap=override,
        )

    @classmethod
    def preset(
        cls,
        name: str,
        node_count: int,
        setting: RadioSetting | None = None,
        *,
        turnaround_s: float = RADIO_TURNAROUND_S,
        cap: int | None = None,
    ) -> "ProtocolTiming":
        if name == "firmware":
            return cls.firmware(node_count, cap)
        if name == "anchored":
            return cls.radio_anchored(node_count, cap)
        if name == "radio":
            if setting is None:
                raise ValueError("timing preset 'radio' needs a radio setting")
            return cls.radio(node_count, setting, turnaround_s=turnaround_s, cap=cap)
        raise ValueError(f"unknown ranging timing preset {name!r} (firmware | anchored | radio)")


@dataclass(frozen=True)
class FrameLoss:
    """Independent loss probability per frame and receiver (Table V)."""

    beacon: float = 0.0     # BEACON missed by a drone
    poll: float = 0.0       # POLL missed by one responder
    response: float = 0.0   # RESPONSE missed by the initiator
    final: float = 0.0      # FINAL missed by one responder
    final_late: float = 0.0  # initiator misses the delayed-TX deadline (block lost)
    report: float = 0.0     # REPORT missed by one receiver

    def __post_init__(self) -> None:
        for name in ("beacon", "poll", "response", "final", "final_late", "report"):
            p = float(getattr(self, name))
            if not 0.0 <= p <= 1.0:
                raise ValueError(f"loss probability {name} must be in [0, 1]")


@dataclass(frozen=True)
class LinkRange:
    """UWB communication range: per-link loss probability versus distance.

    No extra loss up to ``soft_fraction * max_range_m``, then linearly up to
    certain loss at ``max_range_m`` (``soft_fraction = 1``: hard cutoff).
    Applies to every frame on the link, in addition to ``FrameLoss``.
    """

    max_range_m: float = math.inf
    soft_fraction: float = 1.0

    def __post_init__(self) -> None:
        if not self.max_range_m > 0.0:
            raise ValueError("max_range_m must be > 0")
        if not 0.0 < self.soft_fraction <= 1.0:
            raise ValueError("soft_fraction must be in (0, 1]")

    def loss_probability(self, distance_m: float) -> float:
        if not math.isfinite(self.max_range_m):
            return 0.0
        start = self.soft_fraction * self.max_range_m
        if distance_m <= start:
            return 0.0
        if distance_m >= self.max_range_m:
            return 1.0
        return (distance_m - start) / (self.max_range_m - start)


@dataclass
class ProtocolStats:
    """Counters over all simulated cycles (protocol metrics, Table IX)."""

    cycles: int = 0
    blocks_run: int = 0             # ranging blocks whose FINAL time has passed
    scheduled_ranges: int = 0       # pairs scheduled in those blocks
    measured_ranges: int = 0        # ranges a responder formed
    delivered: np.ndarray | None = None  # [copy] ranges delivered to each copy
    beacons_missed: int = 0
    polls_lost: int = 0
    responses_lost: int = 0
    finals_lost: int = 0
    finals_late: int = 0
    blocks_abandoned: int = 0       # no RESPONSE at all -> no FINAL
    partial_finals: int = 0         # FINAL with some RESPONSE bits cleared
    reports_sent: int = 0
    reports_lost: int = 0           # (report, receiver) pairs lost
    link_losses: int = 0            # frames lost to the communication range

    @property
    def ranging_ratio(self) -> float:
        """Measured pair-cycles over scheduled pair-cycles (rho of Table IX)."""
        return self.measured_ranges / self.scheduled_ranges if self.scheduled_ranges else 0.0


@dataclass(frozen=True)
class RangeDelivery:
    """Ranges that reached one estimator copy during one simulation step."""

    ranges: dict[PairKey, float] = field(default_factory=dict)
    instants: dict[PairKey, float] = field(default_factory=dict)  # t_Q of each range
    cycles: dict[PairKey, int] = field(default_factory=dict)      # cycle index of each range
    # REPORTs that reached this copy: sender -> (cycle index, end of its report slot)
    reports: dict[int, tuple[int, float]] = field(default_factory=dict)


RangeNoise = Callable[[int, int, float], float]  # (i, j, true distance) -> measured


@dataclass
class _Block:
    initiator: int                 # 0-based
    responders: list[int]          # 0-based, sub-slot order
    t_poll: float                  # offsets within the cycle [s]
    t_response: list[float]
    t_final: float


@dataclass
class _Cycle:
    index: int
    start: float
    has_beacon: np.ndarray         # per drone: schedule known this cycle
    enabled: np.ndarray            # communication mask at cycle start
    next_block: int = 0
    rows: dict[int, dict[PairKey, tuple[float, float]]] = field(default_factory=dict)
    reported: bool = False


class InterleavedRangingProtocol:
    """Event-level emulation of the interleaved protocol for one swarm.

    Call :meth:`advance` once per simulation step with the step's time and the
    drones' true positions at that time; it returns, for every estimator copy,
    the ranges whose REPORT reached it since the previous call.
    """

    def __init__(
        self,
        node_count: int,
        timing: ProtocolTiming,
        loss: FrameLoss,
        rng: np.random.Generator,
        measure: RangeNoise,
        *,
        holdover: bool = False,
        responder_without_beacon: bool = False,
        start_time_s: float = 0.0,
        link_range: LinkRange = LinkRange(),
        link_channel: LinkChannel | None = None,
        schedule: list[tuple[int, list[int]]] | None = None,
    ) -> None:
        if timing.node_count != node_count:
            raise ValueError("timing was built for a different node_count")
        self.node_count = int(node_count)
        self.timing = timing
        self.loss = loss
        self.rng = rng
        self.measure = measure
        self.holdover = bool(holdover)
        # firmware semantics: the POLL carries all a responder needs, so an
        # enabled drone answers it even without this cycle's beacon
        self.responder_without_beacon = bool(responder_without_beacon)
        self.silenced: set[int] = set()   # drones whose radio is off (0-based)
        self.link_range = link_range
        self.link_channel = link_channel   # physical link (uwb_link.py); None = off
        # Blocks (1-based initiator, responders); None = all pairs (Algorithm 1).
        self.schedule = balanced_schedule(node_count) if schedule is None else schedule
        if max(len(r) for _, r in self.schedule) > timing.cap:
            raise ValueError("timing.cap is smaller than the largest block of the schedule")
        self.stats = ProtocolStats(delivered=np.zeros(node_count, dtype=int))
        self.blocks = self._build_blocks()
        self._next_cycle_start = float(start_time_s)
        self._cycles: deque[_Cycle] = deque()
        self._history_t: deque[float] = deque()
        self._history_p: deque[np.ndarray] = deque()
        self._pending: list[tuple[float, int, int, dict[PairKey, tuple[float, float]], np.ndarray]] = []
        self._ever_had_beacon = np.zeros(node_count, dtype=bool)
        self._cycle_count = 0
        self._open_cycle_ends: deque[tuple[int, float]] = deque()

    # -- schedule ---------------------------------------------------------------
    def _build_blocks(self) -> list[_Block]:
        t = self.timing
        blocks: list[_Block] = []
        for s, (initiator, responders) in enumerate(self.schedule):
            block_start = t.beacon_s + s * t.block_s
            t_poll = block_start + t.poll_offset_s
            t_resp = [t_poll + k * t.phase_s + t.response_offset_s for k in range(len(responders))]
            t_final = t_poll + t.cap * t.phase_s + t.final_offset_s
            blocks.append(_Block(initiator - 1, [r - 1 for r in responders], t_poll, t_resp, t_final))
        return blocks

    def report_offset(self, drone: int) -> float:
        """End of ``drone``'s report slot, relative to the cycle start."""
        t = self.timing
        return t.beacon_s + (self.node_count - 1) * t.block_s + (drone + 1) * t.report_s

    # -- position history ---------------------------------------------------------
    def _position_at(self, time_s: float) -> np.ndarray:
        times = self._history_t
        if not times:
            raise RuntimeError("no position history")
        if time_s <= times[0]:
            return self._history_p[0]
        if time_s >= times[-1]:
            return self._history_p[-1]
        hi = bisect_left(times, time_s)
        lo = hi - 1
        t0, t1 = times[lo], times[hi]
        w = (time_s - t0) / (t1 - t0)
        return (1.0 - w) * self._history_p[lo] + w * self._history_p[hi]

    def _trim_history(self, now: float) -> None:
        keep_from = now - 2.0 * self.timing.cycle_s
        if self._cycles:
            keep_from = min(keep_from, self._cycles[0].start)
        while len(self._history_t) > 2 and self._history_t[1] <= keep_from:
            self._history_t.popleft()
            self._history_p.popleft()

    # -- main entry ----------------------------------------------------------------
    def advance(
        self,
        time_s: float,
        positions: np.ndarray,
        enabled: Sequence[bool] | None = None,
    ) -> list[RangeDelivery]:
        """Advance to ``time_s`` and return each copy's newly delivered ranges."""
        n = self.node_count
        positions = np.asarray(positions, dtype=float)
        if positions.shape[0] != n:
            raise ValueError("positions must have one row per drone")
        mask = np.ones(n, dtype=bool) if enabled is None else np.asarray(enabled, dtype=bool).copy()
        for drone in self.silenced:      # radio off (experiment E5 dropout)
            mask[int(drone)] = False
        if self._history_t and time_s < self._history_t[-1]:
            raise ValueError("time must not decrease")
        if not self._history_t or time_s > self._history_t[-1]:
            self._history_t.append(float(time_s))
            self._history_p.append(positions.copy())

        while self._next_cycle_start <= time_s:
            cycle = self._open_cycle(self._next_cycle_start, mask)
            self._cycles.append(cycle)
            self._open_cycle_ends.append((cycle.index, cycle.start + self.timing.cycle_s))
            self._next_cycle_start += self.timing.cycle_s

        for cycle in self._cycles:
            self._run_blocks(cycle, time_s)
            if not cycle.reported and cycle.next_block >= len(self.blocks):
                self._queue_reports(cycle)
        while self._cycles and self._cycles[0].reported:
            self._cycles.popleft()

        deliveries = [RangeDelivery() for _ in range(n)]
        still_pending = []
        for item in self._pending:
            t_rep, sender, cycle_index, row, receivers = item
            if t_rep > time_s:
                still_pending.append(item)
                continue
            for m in np.flatnonzero(receivers):
                d = deliveries[int(m)]
                d.reports[int(sender)] = (int(cycle_index), float(t_rep))
                for key, (value, instant) in row.items():
                    d.ranges[key] = value
                    d.instants[key] = instant
                    d.cycles[key] = cycle_index
                self.stats.delivered[int(m)] += len(row)
        self._pending = still_pending
        self._trim_history(time_s)
        return deliveries

    def pop_closed_cycles(self, time_s: float) -> list[tuple[int, float]]:
        """(index, end time) of cycles whose report phase ended by ``time_s``, each once."""
        closed = []
        while self._open_cycle_ends and self._open_cycle_ends[0][1] <= time_s:
            closed.append(self._open_cycle_ends.popleft())
        return closed

    # -- link model ---------------------------------------------------------------
    def _link_ok(self, a: int, b: int, time_s: float) -> bool:
        """Whether a frame between ``a`` and ``b`` survives the communication range
        and, if enabled, the physical link (received power -> PER)."""
        channel = self.link_channel
        if not math.isfinite(self.link_range.max_range_m) and channel is None:
            return True
        p = self._position_at(time_s)
        distance = float(np.linalg.norm(p[a] - p[b]))
        if math.isfinite(self.link_range.max_range_m):
            q = self.link_range.loss_probability(distance)
            if q >= 1.0 or (q > 0.0 and self.rng.random() < q):
                self.stats.link_losses += 1
                return False
        if channel is not None and not channel.frame_ok(a, b, distance, time_s):
            self.stats.link_losses += 1
            return False
        return True

    # -- cycle internals ------------------------------------------------------------
    def _open_cycle(self, start: float, enabled: np.ndarray) -> _Cycle:
        n = self.node_count
        self.stats.cycles += 1
        reference_on = bool(enabled[0])
        has_beacon = np.zeros(n, dtype=bool)
        for k in range(n):                     # fixed order -> reproducible
            heard = reference_on and enabled[k] and (
                k == 0 or (self.rng.random() >= self.loss.beacon and self._link_ok(0, k, start))
            )
            if not heard and k != 0 and reference_on and enabled[k]:
                self.stats.beacons_missed += 1
            if heard:
                has_beacon[k] = True
            elif self.holdover and enabled[k] and self._ever_had_beacon[k]:
                has_beacon[k] = True          # extrapolate the schedule (R9)
        self._ever_had_beacon |= has_beacon
        index = self._cycle_count
        self._cycle_count += 1
        return _Cycle(index=index, start=start, has_beacon=has_beacon, enabled=enabled.copy(),
                      rows={k: {} for k in range(n)})

    def _run_blocks(self, cycle: _Cycle, now: float) -> None:
        while cycle.next_block < len(self.blocks):
            block = self.blocks[cycle.next_block]
            if cycle.start + block.t_final > now:
                return
            cycle.next_block += 1
            self.stats.blocks_run += 1
            self.stats.scheduled_ranges += len(block.responders)
            self._run_block(cycle, block)

    def _run_block(self, cycle: _Cycle, block: _Block) -> None:
        i = block.initiator
        if not block.responders:
            return                                    # empty block (pair subset)
        active = cycle.has_beacon & cycle.enabled
        if not active[i]:
            return                                    # no POLL this block
        loss = self.loss
        received: list[tuple[int, float]] = []        # (responder, t_Q) with a valid bit
        responding = cycle.enabled if self.responder_without_beacon else active
        for j, t_q in zip(block.responders, block.t_response):
            if not responding[j]:
                continue
            if self.rng.random() < loss.poll or not self._link_ok(i, j, cycle.start + block.t_poll):
                self.stats.polls_lost += 1
                continue
            if self.rng.random() < loss.response or not self._link_ok(i, j, cycle.start + t_q):
                self.stats.responses_lost += 1
                continue
            received.append((j, t_q))
        if not received:
            self.stats.blocks_abandoned += 1
            return
        if len(received) < len(block.responders):
            self.stats.partial_finals += 1
        if self.rng.random() < loss.final_late:
            self.stats.finals_late += 1
            return
        for j, t_q in received:
            if self.rng.random() < loss.final or not self._link_ok(i, j, cycle.start + block.t_final):
                self.stats.finals_lost += 1
                continue
            instant = cycle.start + t_q
            p = self._position_at(instant)
            true_distance = float(np.linalg.norm(p[j] - p[i]))
            raw = true_distance
            if self.link_channel is not None:      # noise, RSL bias, outliers
                raw += self.link_channel.range_error_m(i, j, true_distance, instant)
            value = float(self.measure(i, j, raw))
            cycle.rows[j][(min(i, j), max(i, j))] = (value, instant)
            self.stats.measured_ranges += 1

    def _queue_reports(self, cycle: _Cycle) -> None:
        n = self.node_count
        active = cycle.has_beacon & cycle.enabled
        for j in range(n):
            if not active[j]:
                continue                               # no report slot this cycle
            receivers = np.zeros(n, dtype=bool)
            receivers[j] = True                        # own ranges, no radio needed
            self.stats.reports_sent += 1
            for m in range(n):
                if m == j or not cycle.enabled[m]:
                    continue
                t_report = cycle.start + self.report_offset(j)
                if self.rng.random() < self.loss.report or not self._link_ok(j, m, t_report):
                    self.stats.reports_lost += 1
                else:
                    receivers[m] = True
            # sent also without ranges: the REPORT is the per-cycle state report (R2)
            self._pending.append(
                (cycle.start + self.report_offset(j), j, cycle.index, cycle.rows[j], receivers)
            )
        cycle.reported = True


def quantize_range(value_m: float, mode: str) -> float:
    """Firmware distance encoding: 'truncate_cm' (node_ranging.c), 'round_cm', 'none'."""
    if mode == "none":
        return value_m
    if mode == "truncate_cm":
        return math.trunc(value_m * 100.0) / 100.0
    if mode == "round_cm":
        return round(value_m * 100.0) / 100.0
    raise ValueError(f"unknown range quantization {mode!r}")
