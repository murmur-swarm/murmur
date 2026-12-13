"""SRv2 as the ranging layer of Murmur's closed-loop simulator.

``SRv2Protocol`` has the interface Murmur's engine expects from its protocol
model (``advance(time_s, positions, enabled) -> list[RangeDelivery]``,
``pop_closed_cycles``, ``silenced``), so a Murmur run can swap its interleaved
TDMA protocol for SRv2 running in the shared medium. Murmur is used as a
library (Apache-2.0); set MURMUR_PATH to its checkout.

Variants
  local   each drone's filter copy gets only the distances it computed itself
  shared  every SRv2 message also carries the distances its sender computed
          since its previous message (3 bytes each, airtime counted); a copy
          also gets those when it receives the message

The engine runs in its per-step ('immediate') estimator mode with ideal IMU
sharing, i.e. the same estimator and controller as Murmur, fed by SRv2.
"""

from __future__ import annotations

import os
import sys
from bisect import bisect_left

import numpy as np

MURMUR_PATH = os.environ.get("MURMUR_PATH", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", ".."))
if MURMUR_PATH not in sys.path:
    sys.path.insert(0, MURMUR_PATH)

from simulator.core.uwb_protocol import RangeDelivery  # noqa: E402

from srbaseline.medium import MediumConfig, SwarmRangingMedium  # noqa: E402


class SRv2Protocol:
    def __init__(self, lib_path: str, n: int, *, variant: str = "local", cfg: MediumConfig | None = None,
                 effective_only: bool = True):
        if variant not in ("local", "shared"):
            raise ValueError("variant must be 'local' or 'shared'")
        self.n = n
        self.variant = variant
        self.effective_only = effective_only
        self._t: list[float] = []
        self._p: list[np.ndarray] = []
        self.medium = SwarmRangingMedium(lib_path, n, self._position_at, cfg or MediumConfig(capture_probability=0.7))
        self._started = False
        self._last_comp: dict[tuple[int, int], bool] = {}
        self.silenced: set[int] = set()
        self.delivered = np.zeros(n, dtype=int)

    def close(self):
        self.medium.close()

    def _position_at(self, t: float) -> np.ndarray:
        ts = self._t
        if t <= ts[0]:
            return self._p[0]
        if t >= ts[-1]:
            return self._p[-1]
        k = bisect_left(ts, t)
        t0, t1 = ts[k - 1], ts[k]
        w = (t - t0) / (t1 - t0)
        return (1.0 - w) * self._p[k - 1] + w * self._p[k]

    def advance(self, time_s: float, positions, enabled=None) -> list[RangeDelivery]:
        positions = np.asarray(positions, dtype=float)
        if positions.shape[1] < 3:
            positions = np.column_stack([positions, np.zeros((positions.shape[0], 3 - positions.shape[1]))])
        if not self._t or time_s > self._t[-1]:
            self._t.append(float(time_s))
            self._p.append(positions.copy())
        if len(self._t) > 400:                     # keep ~a few seconds of history
            del self._t[:200], self._p[:200]
        if not self._started:
            self.medium.begin(t0=float(time_s), warmup_s=0.0, share_ranges=(self.variant == "shared"))
            self._started = True
        self.medium.silenced = {int(k) for k in self.silenced}
        deliveries = [RangeDelivery() for _ in range(self.n)]
        for e in self.medium.step_until(float(time_s)):
            if e.source == 3:                      # shared distance via a received message
                a, b = sorted((e.via - 1, e.peer - 1))
            else:
                key = (e.node, e.peer)
                if self.effective_only and e.source == 2:
                    if self._last_comp.get(key):
                        continue                   # repeated compensatory distance (Lemma 1)
                    self._last_comp[key] = True
                else:
                    self._last_comp[key] = False
                a, b = sorted((e.node - 1, e.peer - 1))
            if e.distance_m <= 0.0:
                continue
            d = deliveries[e.node - 1]
            d.ranges[(a, b)] = float(e.distance_m)
            d.instants[(a, b)] = float(e.t)
            self.delivered[e.node - 1] += 1
        return deliveries

    def pop_closed_cycles(self, time_s: float):
        return []

    # attributes Murmur's campaign.run_spec reads from a protocol model
    link_channel = None

    @property
    def stats(self):
        st = self.medium.stats
        sent = max(int(st.sent[1:].sum()) * (self.n - 1), 1)
        return _Stats(ranging_ratio=float(st.ranges[1:, 1:].sum()) / sent)

    @property
    def timing(self):
        lo, hi = self.medium.cfg.period_range_s
        return _Timing(cycle_s=0.5 * (lo + hi))     # mean SRv2 message period


class _Stats:
    def __init__(self, ranging_ratio):
        self.ranging_ratio = ranging_ratio
        self.link_losses = None
        self.reports_lost = None
        self.blocks_abandoned = None


class _Timing:
    def __init__(self, cycle_s):
        self.cycle_s = cycle_s


class IEEE4zProtocol:
    """IEEE 802.15.4z scheduled ranging (srbaseline.ieee4z) behind the same
    interface as ``SRv2Protocol``: schedule o2m|pairwise, sharing local|shared,
    a controller RCM before every round. Per-step estimator, ideal IMU sharing."""

    def __init__(self, n: int, *, schedule: str = "o2m", sharing: str = "shared", cfg: MediumConfig | None = None,
                 control: str = "rcm", handover_s: float | None = None, controller: int = 0):
        from srbaseline.ieee4z import IEEE4zMedium
        self.n = n
        self._t: list[float] = []
        self._p: list[np.ndarray] = []
        self.medium = IEEE4zMedium(n, self._position_at, cfg or MediumConfig(capture_probability=0.7),
                                   schedule=schedule, control=control, sharing=sharing, handover_s=handover_s,
                                   controller=controller)
        self._started = False
        self.silenced: set[int] = set()
        self.delivered = np.zeros(n, dtype=int)

    _position_at = SRv2Protocol._position_at

    def close(self):
        pass

    def advance(self, time_s: float, positions, enabled=None) -> list[RangeDelivery]:
        positions = np.asarray(positions, dtype=float)
        if positions.shape[1] < 3:
            positions = np.column_stack([positions, np.zeros((positions.shape[0], 3 - positions.shape[1]))])
        if not self._t or time_s > self._t[-1]:
            self._t.append(float(time_s))
            self._p.append(positions.copy())
        if len(self._t) > 2000:
            del self._t[:1000], self._p[:1000]
        if not self._started:
            self.medium.begin(float(time_s))
            self._started = True
        self.medium.silenced = {int(k) for k in self.silenced}
        deliveries = [RangeDelivery() for _ in range(self.n)]
        for copy, r, t_known in self.medium.step_until(float(time_s)):
            a, b = sorted((r.responder - 1, r.initiator - 1))
            if r.distance_m <= 0.0:
                continue
            d = deliveries[copy]
            d.ranges[(a, b)] = float(r.distance_m)
            d.instants[(a, b)] = float(r.t_instant)
            self.delivered[copy] += 1
        return deliveries

    def pop_closed_cycles(self, time_s: float):
        return []

    link_channel = None

    @property
    def stats(self):
        m = self.medium
        return _Stats(ranging_ratio=float(self.delivered.sum()) / max(m.stats_sched, 1))

    @property
    def timing(self):
        return _Timing(cycle_s=self.medium.cycle_s)
