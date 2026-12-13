"""Drone geometry and collision bookkeeping.

The simulator treats drones as points; this module gives them a body for the
safety evaluation (experiment plan E1-E4).

Body model (``DroneGeometry``): a vertical cylinder of radius ``radius_m``
(half the tip-to-tip span including propellers) and half-height
``half_height_m``. Default: a 450 mm-class PX4 quadrotor with 10-inch
propellers spans about 0.5 m, so radius 0.25 m; frame, propellers and the UWB
mast give a body height of about 0.2 m, so half-height 0.10 m.

Two bodies touch when their horizontal centre distance is below 2 r and their
vertical centre distance below 2 h (cylinder overlap). In 2-D operation the
vertical distance is zero, so only the horizontal test applies.

``SafetyMonitor`` evaluates every simulation step and counts EVENTS, not
steps: a collision (or near-miss) is counted once when a pair enters the
condition and again only after the pair has left it. The run continues after a
collision (the dynamics have no contact model), so later events are still
recorded and reported separately.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np


@dataclass(frozen=True)
class DroneGeometry:
    radius_m: float = 0.25
    half_height_m: float = 0.10

    def __post_init__(self) -> None:
        if not (self.radius_m > 0.0 and np.isfinite(self.radius_m)):
            raise ValueError("radius_m must be finite and > 0")
        if not (self.half_height_m > 0.0 and np.isfinite(self.half_height_m)):
            raise ValueError("half_height_m must be finite and > 0")

    @property
    def collision_distance_m(self) -> float:
        """Horizontal centre distance at which two bodies touch (2 r)."""
        return 2.0 * self.radius_m

    def bodies_overlap(self, delta: np.ndarray) -> np.ndarray:
        """Overlap test for centre offsets ``delta`` (..., 2 or 3)."""
        delta = np.asarray(delta, dtype=float)
        horizontal = np.linalg.norm(delta[..., :2], axis=-1)
        overlap = horizontal < self.collision_distance_m
        if delta.shape[-1] >= 3:
            overlap &= np.abs(delta[..., 2]) < 2.0 * self.half_height_m
        return overlap


@dataclass
class SafetyReport:
    collisions: int = 0                 # collision events (all pairs)
    near_misses: int = 0                # entries below the near-miss distance
    colliding_pairs: set = field(default_factory=set)
    min_separation_m: float = float("inf")       # min centre distance
    min_clearance_m: float = float("inf")        # min centre distance - 2 r
    time_below_safety_s: float = 0.0    # pair-seconds below the safety distance
    first_collision_s: float | None = None
    steps: int = 0

    @property
    def collision_free(self) -> bool:
        return self.collisions == 0


class SafetyMonitor:
    """Counts collision and near-miss events over a run."""

    def __init__(
        self,
        point_count: int,
        geometry: DroneGeometry,
        *,
        near_miss_distance_m: float,
        safety_distance_m: float,
        dt_s: float,
        start_time_s: float = 0.0,
    ) -> None:
        if near_miss_distance_m < geometry.collision_distance_m:
            raise ValueError("near_miss_distance_m must be >= the collision distance 2 r")
        if safety_distance_m < near_miss_distance_m:
            raise ValueError("safety_distance_m must be >= near_miss_distance_m")
        self.geometry = geometry
        self.near_miss_distance_m = float(near_miss_distance_m)
        self.safety_distance_m = float(safety_distance_m)
        self.dt_s = float(dt_s)
        self.time_s = float(start_time_s)
        self._iu, self._ju = np.triu_indices(int(point_count), k=1)
        self._in_collision = np.zeros(self._iu.size, dtype=bool)
        self._in_near_miss = np.zeros(self._iu.size, dtype=bool)
        self.report = SafetyReport()

    def update(self, positions: np.ndarray, active: np.ndarray | None = None) -> None:
        """Evaluate one step; ``active`` masks drones that are out of the run."""
        p = np.asarray(positions, dtype=float)
        delta = p[self._ju] - p[self._iu]
        distance = np.linalg.norm(delta, axis=1)
        valid = np.ones(self._iu.size, dtype=bool)
        if active is not None:
            mask = np.asarray(active, dtype=bool)
            valid = mask[self._iu] & mask[self._ju]
        collision = self.geometry.bodies_overlap(delta) & valid
        near = (distance < self.near_miss_distance_m) & valid
        report = self.report
        new_collisions = collision & ~self._in_collision
        if new_collisions.any():
            report.collisions += int(new_collisions.sum())
            for k in np.flatnonzero(new_collisions):
                report.colliding_pairs.add((int(self._iu[k]), int(self._ju[k])))
            if report.first_collision_s is None:
                report.first_collision_s = self.time_s
        report.near_misses += int((near & ~self._in_near_miss).sum())
        self._in_collision = collision
        self._in_near_miss = near
        if valid.any():
            d = distance[valid]
            report.min_separation_m = min(report.min_separation_m, float(d.min()))
            report.min_clearance_m = min(
                report.min_clearance_m, float(d.min()) - self.geometry.collision_distance_m
            )
            report.time_below_safety_s += float((d < self.safety_distance_m).sum()) * self.dt_s
        report.steps += 1
        self.time_s += self.dt_s
