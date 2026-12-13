"""IEEE 802.15.4z-style scheduled ranging rounds in the same medium as SRv2 / Murmur.

Quick-and-dirty host model of the standard's scheduled ("controller") ranging:
a controller (drone 1) opens every ranging round with a ranging control
message (RCM, ~20 B payload: round index, initiator, responder list); the
round is one DS-TWR exchange (POLL, RESPONSE(s), FINAL with all timestamps),
the same frames, turnaround and guard constants as Murmur's ranging block.

Knobs
  schedule  o2m       one-to-many rounds, naive assignment "initiator i ranges
                      every j > i": N-1 rounds, the first with N-1 responders
                      (no balancing, round length follows its responder count)
            pairwise  N(N-1)/2 unicast DS-TWR rounds (= pairwise TDMA)
            balanced  Murmur's Algorithm 1 blocks (only to cross-check the engine
                      against ``murmur_tdma`` with control='beacon')
  control   rcm       an RCM before every round; a drone that misses it sits
                      the round out (initiator: no POLL; responder: no RESPONSE)
            beacon    one beacon per cycle, holdover on loss (Murmur)
  sharing   local     a range is known only at the responder that computed it
                      (4z default; the initiator's result report is ignored)
            shared    after the rounds, one RCM + one REPORT per drone per
                      cycle with the ranges it computed (as Murmur's REPORT)

Range instant = the responder's RESPONSE TX (as Murmur). Not modelled: STS /
security, contention-based ranging phases, controller hand-over, result
report messages, inertial data (shared ideally by the caller, as for SRv2).
"""

from __future__ import annotations

import bisect
import heapq
from dataclasses import dataclass
from typing import Callable

import numpy as np

from srbaseline.medium import C, DW_TICK_S, DW_WRAP, SHR_S, MediumConfig, airtime_s
from srbaseline.murmur_tdma import (BEACON_PAYLOAD_BYTES, GUARD_S, POLL_PAYLOAD_BYTES, RESPONSE_PAYLOAD_BYTES,
                                    TURNAROUND_S, MurmurRange, MurmurStats, _ds_twr_ticks, balanced_schedule,
                                    final_payload_bytes, report_payload_bytes)

RCM_PAYLOAD_BYTES = 20


def rounds_for(n: int, schedule: str) -> list[tuple[int, list[int]]]:
    """[(initiator, responders)] (1-based) for one cycle."""
    if schedule == "o2m":
        return [(i, list(range(i + 1, n + 1))) for i in range(1, n)]
    if schedule == "pairwise":
        return [(i, [j]) for i in range(1, n) for j in range(i + 1, n + 1)]
    if schedule == "balanced":
        return balanced_schedule(n)
    raise ValueError(schedule)


def _phase(m: int) -> float:
    return airtime_s(final_payload_bytes(m)) + TURNAROUND_S


def ctrl_s() -> float:
    return airtime_s(RCM_PAYLOAD_BYTES) + TURNAROUND_S + GUARD_S


def beacon_s() -> float:
    return airtime_s(BEACON_PAYLOAD_BYTES) + TURNAROUND_S + GUARD_S


def report_bytes(k: int) -> int:
    return 10 + 3 * int(k)


def cycle_time_s(n: int, schedule: str, control: str = "rcm", sharing: str = "shared") -> float:
    """Analytical cycle length (same constants as the simulation)."""
    rows = rounds_for(n, schedule)
    cap = max(len(r) for _, r in rows) if schedule == "balanced" else None
    t = beacon_s() if control == "beacon" else 0.0
    counts = np.zeros(n + 1, dtype=int)
    for _, resp in rows:
        m = cap or len(resp)
        t += (ctrl_s() if control == "rcm" else 0.0) + (m + 2) * _phase(m) + GUARD_S
        for j in resp:
            counts[j] += 1
    if sharing == "shared":
        if control == "rcm":
            t += ctrl_s()
        if schedule == "balanced":
            t += n * (airtime_s(report_payload_bytes(n)) + TURNAROUND_S + GUARD_S)
        else:
            t += sum(airtime_s(report_bytes(counts[k])) + TURNAROUND_S + GUARD_S for k in range(1, n + 1))
    return t


@dataclass
class _Frame:
    t: float            # frame start (preamble)
    sender: int         # 0-based
    kind: str           # ctrl | poll | response | final | report
    nbytes: int
    rnd: int = -1       # round index (ctrl of the report phase: -1)
    k: int = -1         # responder sub-slot

    @property
    def end(self) -> float:
        return self.t + airtime_s(self.nbytes)


class IEEE4zMedium:
    def __init__(self, n: int, positions: Callable[[float], np.ndarray], cfg: MediumConfig | None = None,
                 schedule: str = "o2m", control: str = "rcm", sharing: str = "shared",
                 handover_s: float | None = None, controller: int = 0):
        if control not in ("rcm", "beacon") or sharing not in ("local", "shared"):
            raise ValueError("control rcm|beacon, sharing local|shared")
        self.cfg = cfg or MediumConfig()
        self.n, self.positions = n, positions
        self.schedule_name, self.control, self.sharing = schedule, control, sharing
        self.rng = np.random.default_rng(self.cfg.seed)
        self.clock_skew = 1.0 + self.rng.normal(0.0, self.cfg.clock_ppm_std, size=n) * 1e-6
        self.clock_phase = self.rng.uniform(0.0, DW_WRAP * DW_TICK_S, size=n)
        self.rounds = rounds_for(n, schedule)
        self.cap = max(len(r) for _, r in self.rounds) if schedule == "balanced" else None
        self.cycle_s = cycle_time_s(n, schedule, control, sharing)
        self.counts = np.zeros(n, dtype=int)
        for _, resp in self.rounds:
            for j in resp:
                self.counts[j - 1] += 1
        self.silenced: set[int] = set()
        # controller (rcm) / timing reference (beacon); with handover_s, the
        # lowest-indexed live drone takes over after the controller has been
        # silent for handover_s (not in the standard's scope; optional)
        self.ctrl = int(controller)
        self.handover_s = handover_s
        self._ctrl_lost_at = None
        self.handovers = 0
        # incremental state
        self._events: list = []
        self._seq = 0
        self._next_cycle = None
        self.stats_sent = self.stats_lost = self.stats_sched = 0
        self.stats_air = 0.0

    # ---------------------------------------------------------------- frames
    def frames_of_cycle(self, t0: float) -> list[_Frame]:
        fr: list[_Frame] = []
        t = t0
        if self.control == "beacon":
            fr.append(_Frame(t, self.ctrl, "ctrl", BEACON_PAYLOAD_BYTES))
            t += beacon_s()
        for s, (ini, resp) in enumerate(self.rounds):
            m = self.cap or len(resp)
            ph = _phase(m)
            if self.control == "rcm":
                fr.append(_Frame(t, self.ctrl, "ctrl", RCM_PAYLOAD_BYTES, rnd=s))
                t += ctrl_s()
            poll_rm = t + SHR_S
            fr.append(_Frame(poll_rm - SHR_S, ini - 1, "poll", POLL_PAYLOAD_BYTES, rnd=s))
            for k, j in enumerate(resp):
                fr.append(_Frame(poll_rm + k * ph + TURNAROUND_S, j - 1, "response", RESPONSE_PAYLOAD_BYTES,
                                 rnd=s, k=k))
            fr.append(_Frame(poll_rm + m * ph + TURNAROUND_S, ini - 1, "final", final_payload_bytes(len(resp)),
                             rnd=s))
            t += (m + 2) * ph + GUARD_S
        if self.sharing == "shared":
            if self.control == "rcm":
                fr.append(_Frame(t, self.ctrl, "ctrl", RCM_PAYLOAD_BYTES, rnd=-1))
                t += ctrl_s()
            for q in range(self.n):
                b = report_payload_bytes(self.n) if self.schedule_name == "balanced" else report_bytes(self.counts[q])
                fr.append(_Frame(t, q, "report", b))
                t += airtime_s(b) + TURNAROUND_S + GUARD_S
        return fr

    def _ticks(self, k: int, t: float) -> int:
        return int(round((t * self.clock_skew[k] + self.clock_phase[k]) / DW_TICK_S)) % DW_WRAP

    def _received(self, r: int, idx: int, frames, starts, ends) -> bool:
        cfg = self.cfg
        ts, te = starts[idx], ends[idx]
        survive = 1.0
        lo = bisect.bisect_left(starts, ts - 0.01)
        hi = bisect.bisect_right(starts, te)
        for k in range(lo, hi):
            if k == idx or ends[k] < ts - cfg.rx_reenable_s:
                continue
            if frames[k].sender == r:
                return False
            if starts[k] < ts:
                return False
            survive *= cfg.capture_probability
        if survive < 1.0 and self.rng.random() >= survive:
            return False
        if cfg.link_per > 0.0 and self.rng.random() < cfg.link_per:
            return False
        return True

    def _plan_cycle(self, t0: float, counting: bool):
        """Decide receptions for one cycle; return range jobs and report events."""
        n = self.n
        if self.ctrl in self.silenced:
            if self._ctrl_lost_at is None:
                self._ctrl_lost_at = t0
            live = [k for k in range(n) if k not in self.silenced]
            if self.handover_s is not None and live and t0 - self._ctrl_lost_at >= self.handover_s:
                self.ctrl = live[0]
                self._ctrl_lost_at = None
                self.handovers += 1
        else:
            self._ctrl_lost_at = None
        ctrl = self.ctrl
        frames = self.frames_of_cycle(t0)
        starts = [f.t for f in frames]
        ends = [f.end for f in frames]
        rx = {}
        for idx, f in enumerate(frames):
            for r in range(n):
                if r != f.sender and r not in self.silenced:
                    rx[(idx, r)] = self._received(r, idx, frames, starts, ends)
                else:
                    rx[(idx, r)] = False
        # who takes part: RCM per round, or the cycle beacon with holdover
        ctrl_of: dict[int, int] = {}
        cyc_ctrl = None
        for idx, f in enumerate(frames):
            if f.kind == "ctrl":
                if self.control == "beacon":
                    cyc_ctrl = idx
                else:
                    ctrl_of[f.rnd] = idx

        def active(node: int, rnd: int) -> bool:
            if node in self.silenced:
                return False
            if self.control == "beacon" or node == ctrl:
                return True                       # controller / holdover
            return ctrl not in self.silenced and rx[(ctrl_of[rnd], node)]

        sent = [False] * len(frames)
        for idx, f in enumerate(frames):
            if f.kind == "ctrl":
                sent[idx] = ctrl not in self.silenced
            elif f.kind == "report":
                sent[idx] = active(f.sender, -1)
            else:
                sent[idx] = active(f.sender, f.rnd)
        ok = lambda idx, r: sent[idx] and rx[(idx, r)]
        if counting:
            for idx, f in enumerate(frames):
                if sent[idx]:
                    self.stats_sent += 1
                    self.stats_air += ends[idx] - starts[idx]
                    self.stats_lost += sum(1 for r in range(n) if r != f.sender and not rx[(idx, r)])
        jobs = []
        by_round: dict[int, dict] = {}
        for idx, f in enumerate(frames):
            if f.rnd >= 0 and f.kind != "ctrl":
                d = by_round.setdefault(f.rnd, {"resp": {}})
                if f.kind == "response":
                    d["resp"][f.k] = idx
                else:
                    d[f.kind] = idx
        for s, (ini, resp) in enumerate(self.rounds):
            d = by_round[s]
            i = ini - 1
            for k, jj in enumerate(resp):
                j = jj - 1
                if counting:
                    self.stats_sched += 1
                pi, ri, fi = d["poll"], d["resp"][k], d["final"]
                if ok(pi, j) and ok(ri, i) and ok(fi, j):
                    jobs.append((ends[fi], "range", (i, j, starts[pi] + SHR_S, starts[ri] + SHR_S,
                                                     starts[fi] + SHR_S)))
        reports = []
        for idx, f in enumerate(frames):
            if f.kind == "report" and sent[idx]:
                reports.append((ends[idx], "report", (f.sender, [r for r in range(n) if ok(idx, r)])))
        return jobs, reports

    def _range(self, i, j, t_poll, t_r, t_fin, t_done) -> MurmurRange:
        P_p, P_r, P_f = self.positions(t_poll), self.positions(t_r), self.positions(t_fin)
        d_p = float(np.linalg.norm(P_p[i] - P_p[j]))
        d_r = float(np.linalg.norm(P_r[i] - P_r[j]))
        d_f = float(np.linalg.norm(P_f[i] - P_f[j]))
        sd = self.cfg.range_noise_std_m
        noise = lambda: self.rng.normal(0.0, sd) / C
        tp, tf = self._ticks(i, t_poll), self._ticks(i, t_fin)
        rp = self._ticks(j, t_poll + d_p / C + noise())
        tr = self._ticks(j, t_r)
        rr = self._ticks(i, t_r + d_r / C + noise())
        rf = self._ticks(j, t_fin + d_f / C + noise())
        tof = _ds_twr_ticks(tp, rp, tr, rr, tf, rf)
        dist = round(tof * DW_TICK_S * C * 100.0) / 100.0
        return MurmurRange(t_r, t_done, j + 1, i + 1, dist, d_r, {j + 1: t_done})

    # ------------------------------------------------------------- batch run
    def run(self, duration_s: float, warmup_s: float = 1.0) -> MurmurStats:
        ranges: list[MurmurRange] = []
        t0 = float(self.rng.uniform(0.0, self.cycle_s))
        end = warmup_s + duration_s
        cycles = 0
        while t0 + self.cycle_s <= end:
            counting = t0 >= warmup_s
            jobs, reports = self._plan_cycle(t0, counting)
            mine: dict[int, list[MurmurRange]] = {q: [] for q in range(self.n)}
            for (t_done, _, (i, j, tp, tr, tf)) in jobs:
                r = self._range(i, j, tp, tr, tf, t_done)
                mine[j].append(r)
            for (t_end, _, (snd, rcv)) in reports:
                for r in mine[snd]:
                    for c in rcv:
                        r.known_at[c + 1] = t_end
            if counting:
                cycles += 1
                for q in range(self.n):
                    ranges.extend(mine[q])
            t0 += self.cycle_s
        return MurmurStats(self.n, self.cycle_s, cycles, self.stats_sched, ranges, self.stats_air,
                           cycles * self.cycle_s, self.stats_sent, self.stats_lost)

    # ------------------------------------------------------- incremental run
    def begin(self, t0: float):
        self._next_cycle = float(t0) + float(self.rng.uniform(0.0, self.cycle_s))
        self._mine: dict[tuple[float, int], list[MurmurRange]] = {}

    def step_until(self, t: float):
        """Process everything that has happened by ``t``.
        Returns [(copy0, MurmurRange, t_known)] newly known by a copy."""
        while self._next_cycle <= t:
            c0 = self._next_cycle
            jobs, reports = self._plan_cycle(c0, True)
            for ev in jobs + reports:
                heapq.heappush(self._events, (ev[0], self._seq, c0, ev))
                self._seq += 1
            self._next_cycle += self.cycle_s
        out = []
        while self._events and self._events[0][0] <= t:
            t_ev, _, c0, (_, kind, data) = heapq.heappop(self._events)
            if kind == "range":
                i, j, tp, tr, tf = data
                r = self._range(i, j, tp, tr, tf, t_ev)
                self._mine.setdefault((c0, j), []).append(r)
                out.append((j, r, t_ev))
            else:
                snd, rcv = data
                for r in self._mine.pop((c0, snd), []):
                    for c in rcv:
                        r.known_at[c + 1] = t_ev
                        out.append((c, r, t_ev))
        # forget old cycles that had no report
        old = [k for k in self._mine if k[0] < t - 2 * self.cycle_s - 1.0]
        for k in old:
            del self._mine[k]
        return out
