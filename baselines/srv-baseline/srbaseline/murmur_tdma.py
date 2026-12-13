"""Murmur's interleaved DS-TWR protocol through the same medium as SRv1/SRv2.

Frame schedule (mirrors murmur/simulator/core/uwb_protocol.py @ be30394,
Apache-2.0, "radio" timing preset; balanced_schedule = Algorithm 1):

* cycle = BEACON (drone 1) + N-1 ranging blocks + N REPORT slots;
* block s: initiator s+1 sends POLL; responder k (ascending list, sub-slot k)
  sends RESPONSE at POLL + k*phase + offset; the initiator sends FINAL with its
  POLL TX, FINAL TX and every RESPONSE RX stamp; each responder computes its
  distance to the initiator by DS-TWR (range instant = its RESPONSE TX);
* in its REPORT slot every drone broadcasts the ranges it computed this cycle;
  a copy knows a range when it computed it or received that REPORT.

Same PHY airtime, collision / half-duplex / capture / link-loss rules, clocks
and timestamp noise as the SRv1/SRv2 medium (``medium.SwarmRangingMedium``).
Scheduling assumes the beacon-anchored TDMA keeps every drone inside the
guard (no clock drift on slot times; beacon loss = holdover).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable

import numpy as np

from srbaseline.medium import C, DW_TICK_S, DW_WRAP, SHR_S, MediumConfig, airtime_s

TURNAROUND_S = 0.0008     # RADIO_TURNAROUND_S in Murmur
GUARD_S = 0.0005          # RADIO_GUARD_S in Murmur
BEACON_PAYLOAD_BYTES = 12


def final_payload_bytes(cap: int) -> int:
    return 10 + 5 * (2 + int(cap))


def report_payload_bytes(n: int) -> int:
    return 10 + 3 * (int(n) - 1)


POLL_PAYLOAD_BYTES = 10
RESPONSE_PAYLOAD_BYTES = 10


def balanced_schedule(node_count: int) -> list[tuple[int, list[int]]]:
    """Algorithm 1 (1-based): [(initiator, responders ascending), ...]."""
    n = node_count - 1
    reach = (n - 1) // 2 if n % 2 else n // 2 - 1
    rows = []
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
class Timing:
    n: int
    cap: int
    phase_s: float
    beacon_s: float
    slot_s: float
    report_s: float
    poll_offset_s: float
    response_offset_s: float
    final_offset_s: float

    @property
    def block_s(self) -> float:
        return self.slot_s + GUARD_S

    @property
    def cycle_s(self) -> float:
        return self.beacon_s + (self.n - 1) * self.block_s + self.n * self.report_s

    @classmethod
    def radio(cls, n: int) -> "Timing":
        cap = (n + 1) // 2
        phase = airtime_s(final_payload_bytes(cap)) + TURNAROUND_S
        offset = SHR_S + TURNAROUND_S
        return cls(n=n, cap=cap, phase_s=phase,
                   beacon_s=airtime_s(BEACON_PAYLOAD_BYTES) + TURNAROUND_S + GUARD_S,
                   slot_s=(cap + 2) * phase,
                   report_s=airtime_s(report_payload_bytes(n)) + TURNAROUND_S + GUARD_S,
                   poll_offset_s=SHR_S, response_offset_s=offset, final_offset_s=offset)


@dataclass
class MurmurRange:
    t_instant: float      # responder RESPONSE TX (range instant)
    t_computed: float     # FINAL reception at the responder
    responder: int        # 1-based
    initiator: int
    distance_m: float
    true_m: float         # true distance at the range instant
    known_at: dict = field(default_factory=dict)   # copy (1-based) -> time it knows the range


@dataclass
class MurmurStats:
    n: int
    cycle_s: float
    cycles: int
    scheduled: int
    ranges: list[MurmurRange]
    airtime_s: float
    duration_s: float
    frames_sent: int
    frames_lost: int


def _ds_twr_ticks(tp, rp, tr, rr, tf, rf) -> float:
    """Asymmetric DS-TWR as in swarm_ranging.c computeDistance (ticks, wrapped)."""
    w = DW_WRAP
    round1 = (rr - tp) % w
    reply1 = (tr - rp) % w
    round2 = (rf - tr) % w
    reply2 = (tf - rr) % w
    return (round1 * round2 - reply1 * reply2) / (round1 + round2 + reply1 + reply2)


class MurmurTDMAMedium:
    def __init__(self, n: int, positions: Callable[[float], np.ndarray], cfg: MediumConfig | None = None):
        self.cfg = cfg or MediumConfig()
        self.n = n
        self.positions = positions
        self.rng = np.random.default_rng(self.cfg.seed)
        self.clock_skew = 1.0 + self.rng.normal(0.0, self.cfg.clock_ppm_std, size=n) * 1e-6
        self.clock_phase = self.rng.uniform(0.0, DW_WRAP * DW_TICK_S, size=n)
        self.timing = Timing.radio(n)
        self.schedule = balanced_schedule(n)

    def _ticks(self, k: int, t: float) -> int:
        return int(round((t * self.clock_skew[k] + self.clock_phase[k]) / DW_TICK_S)) % DW_WRAP

    def _frames_of_cycle(self, t0: float):
        """[(t_start, sender0, kind, info, bytes)] for one cycle."""
        tm, n = self.timing, self.n
        frames = [(t0, 0, "beacon", None, BEACON_PAYLOAD_BYTES)]
        for s, (ini, resp) in enumerate(self.schedule):
            bs = t0 + tm.beacon_s + s * tm.block_s
            t_poll_rm = bs + tm.poll_offset_s                # POLL RMARKER
            frames.append((t_poll_rm - SHR_S, ini - 1, "poll", (s,), POLL_PAYLOAD_BYTES))
            for k, j in enumerate(resp):
                t_rm = t_poll_rm + k * tm.phase_s + tm.response_offset_s
                frames.append((t_rm - SHR_S, j - 1, "response", (s, k), RESPONSE_PAYLOAD_BYTES))
            t_fin_rm = t_poll_rm + tm.cap * tm.phase_s + tm.final_offset_s
            frames.append((t_fin_rm - SHR_S, ini - 1, "final", (s,), final_payload_bytes(len(resp))))
        rep0 = t0 + tm.beacon_s + (n - 1) * tm.block_s
        for m in range(n):
            frames.append((rep0 + m * tm.report_s, m, "report", None, report_payload_bytes(n)))
        return frames

    def run(self, duration_s: float, warmup_s: float = 1.0) -> MurmurStats:
        cfg, n, tm = self.cfg, self.n, self.timing
        ranges: list[MurmurRange] = []
        airtime = 0.0
        sent = lost = scheduled = cycles = 0
        t0 = float(self.rng.uniform(0.0, tm.cycle_s))
        end = warmup_s + duration_s
        while t0 + tm.cycle_s <= end:
            frames = self._frames_of_cycle(t0)
            spans = [(fs, fs + airtime_s(b), snd) for (fs, snd, _, _, b) in frames]
            counting = t0 >= warmup_s
            # who received which frame
            rx: dict[tuple[int, int], int | None] = {}   # (frame idx, receiver0) -> rx ticks
            rx_ok = {}
            for idx, (fs, snd, kind, info, b) in enumerate(frames):
                fe = spans[idx][1]
                if counting:
                    sent += 1
                    airtime += fe - fs
                for r in range(n):
                    if r == snd:
                        continue
                    ok = self._received(r, idx, spans)
                    rx_ok[(idx, r)] = ok
                    if counting and not ok:
                        lost += 1
            have_beacon = [k == 0 or rx_ok[(0, k)] for k in range(n)]   # holdover handled below
            # ranging blocks
            idx = 1
            cycle_rows: dict[int, list[MurmurRange]] = {m: [] for m in range(n)}
            pos_cache = {}
            for s, (ini, resp) in enumerate(self.schedule):
                i = ini - 1
                poll_idx = idx
                resp_idx = list(range(idx + 1, idx + 1 + len(resp)))
                fin_idx = idx + 1 + len(resp)
                idx = fin_idx + 1
                t_poll = frames[poll_idx][0] + SHR_S
                t_fin = frames[fin_idx][0] + SHR_S
                tp = self._ticks(i, t_poll)
                tf = self._ticks(i, t_fin)
                for k, jj in enumerate(resp):
                    j = jj - 1
                    if counting:
                        scheduled += 1
                    if not (rx_ok[(poll_idx, j)] and rx_ok[(resp_idx[k], i)] and rx_ok[(fin_idx, j)]):
                        continue
                    t_r = frames[resp_idx[k]][0] + SHR_S
                    P_p, P_r, P_f = self.positions(t_poll), self.positions(t_r), self.positions(t_fin)
                    d_p = float(np.linalg.norm(P_p[i] - P_p[j]))
                    d_r = float(np.linalg.norm(P_r[i] - P_r[j]))
                    d_f = float(np.linalg.norm(P_f[i] - P_f[j]))
                    noise = lambda: self.rng.normal(0.0, cfg.range_noise_std_m) / C
                    rp = self._ticks(j, t_poll + d_p / C + noise())
                    tr = self._ticks(j, t_r)
                    rr = self._ticks(i, t_r + d_r / C + noise())
                    rf = self._ticks(j, t_fin + d_f / C + noise())
                    tof = _ds_twr_ticks(tp, rp, tr, rr, tf, rf)
                    dist = round(tof * DW_TICK_S * C * 100.0) / 100.0          # cm, as SRv2 reports
                    t_done = frames[fin_idx][0] + airtime_s(frames[fin_idx][4])
                    r = MurmurRange(t_r, t_done, j + 1, i + 1, dist, d_r, {j + 1: t_done})
                    cycle_rows[j].append(r)
            # reports
            rep_first = idx
            for m in range(n):
                fidx = rep_first + m
                t_known = spans[fidx][1]
                for r in cycle_rows[m]:
                    for c in range(n):
                        if c != m and rx_ok[(fidx, c)]:
                            r.known_at[c + 1] = t_known
            if counting:
                cycles += 1
                for m in range(n):
                    ranges.extend(cycle_rows[m])
            t0 += tm.cycle_s
        return MurmurStats(n, tm.cycle_s, cycles, scheduled, ranges, airtime, cycles * tm.cycle_s, sent, lost)

    def _received(self, r: int, idx: int, spans) -> bool:
        cfg = self.cfg
        ts, te, snd = spans[idx]
        survive = 1.0
        for k, (s, e, kk) in enumerate(spans):
            if k == idx or e < ts - cfg.rx_reenable_s or s > te:
                continue
            if kk == r:
                return False
            if s < ts:
                return False
            survive *= cfg.capture_probability
        if survive < 1.0 and self.rng.random() >= survive:
            return False
        if cfg.link_per > 0.0 and self.rng.random() < cfg.link_per:
            return False
        return True
