"""Asynchronous, cycle-synchronous swarm EKF copy (review item R4).

Paper Section "Asynchronous Operation and Lost Packets": the shared filter
runs once per protocol cycle, one cycle behind real time, and fuses each
range at the instant it describes (Proposition "Range instant": the
transmission time of its RESPONSE). It applies whatever has arrived; there is
no barrier that waits for completeness. For control, each drone propagates
the shared estimate to the present with the held accelerations; this local
propagation never feeds back into the shared filter.

Implementation for one drone's copy:

* ``shared``: a ``SwarmEKF`` whose clock lags. Inertial and barometric
  samples are buffered with their time stamps and applied to ``shared`` only
  when a cycle closes. When cycle c closes (its report phase is over), the
  ranges of c that reached this copy are fused in order of their instants,
  each after the buffered samples that precede it, and ``shared`` is then
  advanced with the remaining samples up to the end of cycle c. The next
  cycle's ranges all describe later instants, so everything is applied in
  time order and no measurement is ever applied out of sequence.
* ``control``: a copy of ``shared`` taken after each cycle close and
  advanced with every newer acceleration sample as it arrives (state
  prediction only; its covariance stays that of the last shared update, and
  barometers are fused by ``shared`` at the next close). Guidance reads this
  copy.

Ranges whose instants lie within ``time_resolution_s`` of each other (the
responses of one block) are fused as one batch at the mean of their instants;
with 4 ms this moves a range by at most 2 ms, i.e. 0.2 mm at 0.1 m/s.

Copies stay bit-identical when they receive the same data; lost REPORTs make
them differ, which ``pair_distance_divergence`` measures.
"""

from __future__ import annotations

import copy
from collections import deque
from dataclasses import dataclass, field
from typing import Mapping, Sequence

import numpy as np

from .swarm_ekf import PairKey, SwarmEKF, SwarmFeedResult


@dataclass
class _Sample:
    time_s: float
    accelerations: dict[int, np.ndarray]
    barometers: dict[int, float]


@dataclass
class CycleSwarmEstimator:
    shared: SwarmEKF
    control: SwarmEKF = field(init=False)
    _samples: deque = field(default_factory=deque, init=False)       # not yet in ``shared``
    _ranges: dict = field(default_factory=dict, init=False)          # cycle -> [(t, key, z)]
    _control_time_s: float = field(default=-np.inf, init=False)
    time_resolution_s: float = 0.004
    fused_cycles: int = field(default=0, init=False)
    fused_ranges: int = field(default=0, init=False)
    # Time of the latest buffered sample (R2: report samples are kept in order).
    last_sample_time_s: float = field(default=-np.inf, init=False)

    def __post_init__(self) -> None:
        self.control = self.shared.copy()
        self._control_time_s = float(self.shared.filter_time_s)

    # -- inputs ------------------------------------------------------------------
    def push(
        self,
        time_s: float | None,
        *,
        accelerations: Mapping[int, np.ndarray],
        barometers: Mapping[int, float],
        ranges: Mapping[PairKey, float],
        instants: Mapping[PairKey, float],
        cycles: Mapping[PairKey, int],
    ) -> None:
        """Buffer one step's samples and the ranges that reached this copy.

        ``time_s=None``: ranges only, no inertial/baro sample (R2 sharing,
        where the samples come with the REPORTs at their own times).
        """
        if time_s is not None:
            t = float(time_s)
            self.last_sample_time_s = max(self.last_sample_time_s, t)
            sample = _Sample(
                t,
                {int(k): np.asarray(v, dtype=float).copy() for k, v in accelerations.items()},
                {int(k): float(v) for k, v in barometers.items()},
            )
            if not self._samples or t > self._samples[-1].time_s:
                self._samples.append(sample)          # in order (the usual case)
            else:
                # R2: samples from REPORTs arrive out of order; keep the buffer
                # sorted and merge samples of the same time (so that the
                # barometers of one cycle form one batch of differences).
                index = len(self._samples)
                while index > 0 and self._samples[index - 1].time_s > t:
                    index -= 1
                if index > 0 and self._samples[index - 1].time_s == t:
                    target = self._samples[index - 1]
                    target.accelerations.update(sample.accelerations)
                    target.barometers.update(sample.barometers)
                else:
                    self._samples.insert(index, sample)
        for key, value in ranges.items():
            self._ranges.setdefault(int(cycles[key]), []).append(
                (float(instants[key]), (int(key[0]), int(key[1])), float(value))
            )

    # -- shared filter: one update per closed cycle ---------------------------------
    def close_cycles(self, closed: Sequence[tuple[int, float]]) -> frozenset[PairKey]:
        """Fuse every closed cycle (index, end time); returns the fused pairs."""
        fused: set[PairKey] = set()
        for index, end_s in sorted(closed):
            batch = sorted(self._ranges.pop(int(index), []))
            for instant, group in self._groups(batch):
                self._advance_shared(instant)
                result = self.shared.apply_broadcast(instant, ranges=group)
                fused |= set(result.range_pairs)
            self._advance_shared(float(end_s))
            self.fused_cycles += 1
            self.fused_ranges += len(batch)
        # Drop ranges of cycles that can no longer close (should not happen).
        if closed:
            self.control = self.shared.copy()
            self._control_time_s = float(self.shared.filter_time_s)
        return frozenset(fused)

    def _groups(self, batch):
        """Consecutive ranges within ``time_resolution_s`` -> (mean instant, ranges)."""
        group: list = []
        for item in batch:
            if group and item[0] - group[0][0] > self.time_resolution_s:
                yield float(np.mean([g[0] for g in group])), {g[1]: g[2] for g in group}
                group = []
            group.append(item)
        if group:
            yield float(np.mean([g[0] for g in group])), {g[1]: g[2] for g in group}

    def _advance_shared(self, until_s: float) -> None:
        while self._samples and self._samples[0].time_s <= until_s:
            sample = self._samples.popleft()
            if sample.time_s < self.shared.filter_time_s:
                continue  # already covered by a later prediction
            self.shared.apply_broadcast(
                sample.time_s,
                accelerations=sample.accelerations,
                barometers=sample.barometers,
            )

    # -- control copy -----------------------------------------------------------------
    def sync_control(self) -> SwarmFeedResult:
        """Advance ``control`` with every buffered sample newer than it."""
        accelerations: set[int] = set()
        barometers: set[int] = set()
        control = self.control
        for sample in self._samples:
            if sample.time_s <= self._control_time_s:
                continue
            # Same order as apply_broadcast: propagate with the held samples, then hold.
            if control.cfg.acceleration_sample_covers_elapsed_interval:
                for k in sorted(sample.accelerations):
                    control.set_acceleration(k, sample.accelerations[k])
                control.predict_mean_to(sample.time_s)
            else:
                control.predict_mean_to(sample.time_s)
                for k in sorted(sample.accelerations):
                    control.set_acceleration(k, sample.accelerations[k])
            accelerations |= set(sample.accelerations)
            barometers |= set(sample.barometers)
            self._control_time_s = sample.time_s
        return SwarmFeedResult(
            acceleration_drones=frozenset(accelerations),
            range_pairs=frozenset(),
            barometer_drones=frozenset(barometers),
        )


    def control_at(self, time_s: float) -> SwarmEKF:
        """The control copy's state predicted to ``time_s`` (held accelerations).

        A shallow copy: the covariance and caches are shared (read-only), the
        state is rebound by the prediction. Used when the samples lag real time
        (R2: per-cycle reports), like the firmware app's control copy.
        """
        view = copy.copy(self.control)
        if float(time_s) > view.filter_time_s:
            view.predict_mean_to(float(time_s))
        return view


def pair_distance_divergence(filters: Sequence[SwarmEKF]) -> float:
    """Largest difference of any estimated pair distance between two copies [m]."""
    if len(filters) < 2:
        return 0.0
    n = filters[0].n_points
    rows = []
    for f in filters:
        p = np.vstack([f.position_of(k) for k in range(n)])
        iu, ju = np.triu_indices(n, k=1)
        rows.append(np.linalg.norm(p[ju] - p[iu], axis=1))
    stacked = np.vstack(rows)
    return float(np.max(stacked.max(axis=0) - stacked.min(axis=0)))
