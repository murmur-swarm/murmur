"""Discrete-event UWB medium that runs SEU-NetSI swarm ranging (SRv1 / SRv2)
unmodified, one host-library instance per drone.

Model
-----
* Each drone broadcasts a ranging message every ``period`` (random per drone,
  uniform in ``period_range_s``; firmware ``vTaskDelay`` after each send, so a
  small processing jitter is added).
* Frame airtime: DW3000 channel 5, 64 MHz PRF, 128-symbol preamble, 6.8 Mbps
  (adhocdeck.h), with the same PHY arithmetic as Murmur's ``uwb_link``.
* Reception of frame j at drone i fails if
    - i transmits during j or within ``rx_reenable_s`` before it (half duplex),
    - i was still receiving / re-arming after another frame (``rx_reenable_s``),
    - another frame started before j and overlaps it (i is locked on it),
    - another frame starts during j: j survives with ``capture_probability``,
    - the link drops it (independent ``link_per``).
* Timestamps: per-drone crystal offset (ppm) and phase on the 40-bit DW clock
  (15.65 ps ticks); RX timestamp = receiver clock at the RMARKER arrival
  (transmit RMARKER + time of flight) + Gaussian ranging noise.

The protocol code decides message contents and computes the distances; the
medium only decides who hears what, when, and with which timestamps.
"""

from __future__ import annotations

import ctypes
import heapq
import os
import shutil
import tempfile
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import numpy as np

C = 299_792_458.0
DW_TICK_S = 1.0 / (499.2e6 * 128.0)
DW_WRAP = 1 << 40

# DW3000 ch5, PRF 64 (code 9), PLEN 128, SFD 8, 6.8 Mbps, standard PHR at 850 kb/s
PREAMBLE_SYMBOL_S = 1.01763e-6
PREAMBLE_SYMBOLS = 128
SFD_SYMBOLS = 8
PHR_S = 21 / 850e3
DATA_RATE = 6.8e6
REED_SOLOMON = 330.0 / 282.0
CRC_BYTES = 2
SHR_S = (PREAMBLE_SYMBOLS + SFD_SYMBOLS) * PREAMBLE_SYMBOL_S


def effective_ranges(events, node: int, peer: int) -> int:
    """Distances that carry new information: regular ones plus the first
    compensatory one after each regular (Lemma 1 of Hou et al.: later
    consecutive compensatory distances repeat the first)."""
    count, after_comp = 0, False
    for e in events:
        if e.node != node or e.peer != peer:
            continue
        if e.source == 2:
            if not after_comp:
                count += 1
            after_comp = True
        else:
            count += 1
            after_comp = False
    return count


def airtime_s(frame_bytes: int) -> float:
    return SHR_S + PHR_S + 8.0 * (frame_bytes + CRC_BYTES) * REED_SOLOMON / DATA_RATE


@dataclass
class MediumConfig:
    period_range_s: tuple[float, float] = (0.040, 0.080)
    tx_jitter_s: float = 0.001          # processing between vTaskDelay and TX
    rx_reenable_s: float = 0.0          # receiver dead time after RX/TX
    capture_probability: float = 0.0    # j survives a frame that starts during it
    link_per: float = 0.0
    range_noise_std_m: float = 0.05
    clock_ppm_std: float = 5.0
    seed: int = 1


@dataclass
class RangeEvent:
    t: float
    node: int            # address that computed the distance
    peer: int
    distance_m: float
    source: int          # 1 regular, 2 compensatory
    true_m: float


@dataclass
class RunStats:
    sent: np.ndarray                      # [N+1] messages sent per address
    received: np.ndarray                  # [N+1, N+1] received[i, j]: i heard j
    ranges: np.ndarray                    # [N+1, N+1] distances i computed towards j
    ranges_comp: np.ndarray               # compensatory subset
    events: list[RangeEvent] = field(default_factory=list)
    frame_bytes: list[int] = field(default_factory=list)
    duration_s: float = 0.0


class _Node:
    """One drone: a private copy of the protocol library."""

    def __init__(self, lib_path: Path, address: int, workdir: Path):
        copy = workdir / f"node{address}.so"
        shutil.copyfile(lib_path, copy)
        self.lib = ctypes.CDLL(str(copy), mode=os.RTLD_LOCAL)
        L = self.lib
        L.shim_init.argtypes = [ctypes.c_uint16, ctypes.c_uint32]
        L.shim_tick.argtypes = [ctypes.c_uint32]
        L.shim_build_tx.argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_int]
        L.shim_build_tx.restype = ctypes.c_int
        L.shim_tx_done.argtypes = [ctypes.c_uint64]
        L.shim_rx.argtypes = [ctypes.c_uint32, ctypes.c_char_p, ctypes.c_int, ctypes.c_uint64]
        L.shim_rx.restype = ctypes.c_int
        L.shim_get_distance_cm.argtypes = [ctypes.c_uint16]
        L.shim_get_distance_cm.restype = ctypes.c_int16
        L.shim_get_distance_source.argtypes = [ctypes.c_uint16]
        L.shim_set_kinematics.argtypes = [ctypes.c_float] * 6
        self.address = address
        self.buf = ctypes.create_string_buffer(2048)


class SwarmRangingMedium:
    def __init__(self, lib_path: str | Path, n: int, positions: Callable[[float], np.ndarray],
                 cfg: MediumConfig | None = None):
        self.cfg = cfg or MediumConfig()
        self.n = n
        self.positions = positions          # t -> (n, 3) array, row k = address k+1
        self.rng = np.random.default_rng(self.cfg.seed)
        self._tmp = tempfile.TemporaryDirectory(prefix="srv_nodes_")
        self.nodes = [_Node(Path(lib_path), a, Path(self._tmp.name)) for a in range(1, n + 1)]
        lo, hi = self.cfg.period_range_s
        self.period = self.rng.uniform(lo, hi, size=n)
        self.clock_skew = 1.0 + self.rng.normal(0.0, self.cfg.clock_ppm_std, size=n) * 1e-6
        self.clock_phase = self.rng.uniform(0.0, DW_WRAP * DW_TICK_S, size=n)

    def close(self):
        self._tmp.cleanup()

    # -- clocks --
    def _ticks(self, k: int, t: float) -> int:
        return int(round((t * self.clock_skew[k] + self.clock_phase[k]) / DW_TICK_S)) % DW_WRAP

    def run(self, duration_s: float, warmup_s: float = 1.0, start_spread_s: float | None = None,
            period_override: dict[int, float] | None = None) -> RunStats:
        """Batch run with the open-loop ``positions(t)`` callable."""
        self.begin(warmup_s=warmup_s, start_spread_s=start_spread_s, period_override=period_override)
        self.step_until(warmup_s + duration_s)
        self.stats.duration_s = duration_s
        return self.stats

    # -- stepped interface (closed loop) --
    def begin(self, t0: float = 0.0, warmup_s: float = 1.0, start_spread_s: float | None = None,
              period_override: dict[int, float] | None = None, share_ranges: bool = False) -> None:
        """Start the protocol at ``t0``. ``share_ranges``: every message also carries the
        distances its sender computed since its previous message (3 bytes each, counted in
        the airtime); receivers get them as shared range events (source 3)."""
        n = self.n
        if period_override:
            for addr, p in period_override.items():
                self.period[addr - 1] = p
        for nd in self.nodes:
            nd.lib.shim_init(nd.address, int(t0 * 1000.0))
        self.stats = RunStats(sent=np.zeros(n + 1, int), received=np.zeros((n + 1, n + 1), int),
                              ranges=np.zeros((n + 1, n + 1), int), ranges_comp=np.zeros((n + 1, n + 1), int))
        self.warmup_s = t0 + warmup_s
        self.share_ranges = share_ranges
        self._pending_share = [[] for _ in range(n)]     # per sender: (peer, dist, t)
        self.shared_events: list[RangeEvent] = []        # node received peer pair distance from sender
        spread = float(np.max(self.period)) if start_spread_s is None else start_spread_s
        self._events = []
        self._seq = 0
        for k in range(n):
            heapq.heappush(self._events, (t0 + float(self.rng.uniform(0.0, spread)), self._seq, 0, k)); self._seq += 1
        self._recent = deque()
        self.silenced: set[int] = set()                   # 0-based drones with radio off

    def _push(self, t, kind, payload):
        heapq.heappush(self._events, (t, self._seq, kind, payload)); self._seq += 1

    def step_until(self, t_limit: float) -> list[RangeEvent]:
        """Process every event up to ``t_limit``; returns the new range events
        (own distances, and with ``share_ranges`` the shared ones, source 3)."""
        cfg, n, stats = self.cfg, self.n, self.stats
        new_events: list[RangeEvent] = []
        recent = self._recent
        while self._events and self._events[0][0] <= t_limit:
            t, _, kind, payload = heapq.heappop(self._events)
            now_ms = int(t * 1000.0)
            if kind == 0:                                        # TX start of drone k
                k = payload
                nxt = t + self.period[k] + self.rng.uniform(0.0, cfg.tx_jitter_s)
                self._push(nxt, 0, k)
                if k in self.silenced:
                    continue
                nd = self.nodes[k]
                p = self.positions(t)
                v = (self.positions(t + 1e-3)[k] - p[k]) / 1e-3
                nd.lib.shim_set_kinematics(*(float(x) for x in v), *(float(x) for x in p[k]))
                length = nd.lib.shim_build_tx(now_ms, nd.buf, len(nd.buf))
                frame = bytes(nd.buf.raw[:length])
                shared = self._pending_share[k] if self.share_ranges else []
                self._pending_share[k] = []
                dur = airtime_s(length + 3 * len(shared))
                nd.lib.shim_tx_done(self._ticks(k, t + SHR_S))
                counting = t >= self.warmup_s
                if counting:
                    stats.sent[k + 1] += 1
                    stats.frame_bytes.append(length + 3 * len(shared))
                recent.append((t, t + dur, k))
                self._push(t + dur, 1, (k, t, t + dur, frame, counting, shared))
            else:                                                # end of frame: deliveries
                k, ts, te, frame, counting, shared = payload
                while recent and recent[0][1] < ts - 0.01:
                    recent.popleft()
                pos = self.positions(ts)
                for i in range(n):
                    if i == k or i in self.silenced:
                        continue
                    if not self._received(i, k, ts, te, recent):
                        continue
                    d = float(np.linalg.norm(pos[i] - pos[k]))
                    t_arr = ts + SHR_S + d / C
                    noise_s = self.rng.normal(0.0, cfg.range_noise_std_m) / C
                    rx_ts = self._ticks(i, t_arr + noise_s)
                    nd = self.nodes[i]
                    got = nd.lib.shim_rx(int(te * 1000.0), frame, len(frame), rx_ts)
                    if counting:
                        stats.received[i + 1, k + 1] += 1
                    for (peer, dist, t_c) in shared:
                        if peer != i + 1:
                            ev = RangeEvent(te, i + 1, peer, dist, 3, float("nan"))
                            ev.via = k + 1
                            self.shared_events.append(ev) if counting else None
                            new_events.append(ev)
                    if got:
                        src = nd.lib.shim_get_distance_source(k + 1)
                        dist = nd.lib.shim_get_distance_cm(k + 1) / 100.0
                        ev = RangeEvent(te, i + 1, k + 1, dist, int(src), d)
                        new_events.append(ev)
                        if self.share_ranges:
                            self._pending_share[i].append((k + 1, dist, te))
                        if counting:
                            stats.ranges[i + 1, k + 1] += 1
                            if src == 2:
                                stats.ranges_comp[i + 1, k + 1] += 1
                            stats.events.append(ev)
        return new_events

    def _received(self, i: int, k: int, ts: float, te: float, recent) -> bool:
        cfg = self.cfg
        guard = cfg.rx_reenable_s
        survive = 1.0
        for (s, e, kk) in recent:
            if kk == k and s == ts:
                continue
            if e < ts - guard or s > te:
                continue                       # no overlap (incl. re-arm guard)
            if kk == i:
                return False                   # half duplex: i was transmitting
            if s < ts or e < ts:
                return False                   # locked on an earlier frame / re-arming
            survive *= cfg.capture_probability  # frame starting during j
        if survive < 1.0 and self.rng.random() >= survive:
            return False
        if cfg.link_per > 0.0 and self.rng.random() < cfg.link_per:
            return False
        return True
