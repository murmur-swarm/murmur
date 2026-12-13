"""Additional experiments (Oct 29, 2026): random start, heading errors, drop-out.

These experiments ADD to the paper campaigns (E1v3, E2v3, E4, E5, PD5); they
do not change them. Everything here is opt-in: the existing campaign code
paths (campaign.run_spec, vehicle_sweep) are not modified.

What is new
-----------
* Random start: the drones take off at random positions (uniform in a square
  with one drone per spacing^2, minimum separation) instead of the commanded
  formation plus a small perturbation.
* Start-up strategies for the swarm EKF:
    - ``naive``: the filter starts at the commanded formation (the paper's
      Assumption: known start), which is now wrong by metres.
    - ``mds``: classical multidimensional scaling of the all-pairs ranges of
      the first 0.5 s gives the shape; its rotation (and mirror) relative to
      the common inertial frame is unknown, the filter takes one guess
      (rotation 0, no mirror).
    - ``bank``: MDS plus a bank of hypotheses (12 rotations x 2 mirrors). All
      hypotheses are copies of drone 0's cycle-synchronous estimator fed with
      exactly the same data during the pre-start hover, in which every drone
      flies only its dither (the murmur). At the end of the window the
      hypothesis with the smallest range negative log-likelihood is copied to
      every drone (like the existing rejoin state transfer). The rotation cap
      is off inside the bank and restored afterwards.
* Slot assignment: ``fixed`` (drone k takes slot k) or ``shared`` (every
  drone solves the same assignment on the shared estimate: minimum total
  squared displacement over permutations and rigid rotations/reflections of
  the template, Hungarian algorithm on a 5-degree grid).
* Heading errors: each drone's own frame is turned by e_k (drone 0 defines
  the common frame, e_0 = 0); its reported acceleration is R(-e_k) a and its
  commands and dither are applied as R(e_k) a. Optional heading drift
  (residual gyro bias) per drone. The filter does NOT model e_k (it assumes
  aligned frames); this measures the tolerance to heading misalignment.
* Drop-out: drone k's radio goes off for good at time t (``silent``: it
  keeps flying on its own picture; ``lands``: it leaves the formation area).
  Formation metrics then use the remaining drones.
* Rotation-aware metrics: the estimate frame's rotation relative to the true
  formation (copy 0), and the RMS error of the estimated relative position
  VECTORS (not only distances), at the end and as maxima after the start.

CLI (one configuration x seeds; one JSON row per run appended to --out):

    python -m simulator.experiments.random_start --tag RS --structure ring:6 \
        --spacing 3 --seeds 1-30 --strategy bank --assign shared --window 5 \
        --duration 90 --out rs.jsonl
"""
from __future__ import annotations

import argparse
import copy as _copy
import json
import math
import time
from dataclasses import asdict, dataclass, replace

import numpy as np
from scipy.optimize import linear_sum_assignment

from simulator.experiments import campaign
from simulator.experiments.ekf_ladder_diagnostic import (
    LadderEngine,
    _rotation_and_shape,
    _spin_rate_dps,
    build_runner,
)
from simulator.estimation.swarm_ekf import SwarmEKF
from simulator.estimation.swarm_ekf_heading import HeadingSwarmEKF, heading_filter_like

MDS_TIME_S = 0.5          # ranges of the first 0.5 s form the MDS input
BANK_ANGLES = 12          # rotation hypotheses (30 deg apart)
BANK_POSITION_STD_M = 0.15
BANK_ROTATION_STD_DEG = 15.0
BANK_VELOCITY_STD_MPS = 0.2
NLL_SETTLE_S = 0.5        # ignore the first 0.5 s of the bank in the score


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------

def rot2(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def classical_mds(dist: np.ndarray, dim: int = 2) -> np.ndarray:
    """Classical (Torgerson) MDS of a full distance matrix -> (n, dim) centred."""
    d2 = np.asarray(dist, float) ** 2
    n = d2.shape[0]
    J = np.eye(n) - np.ones((n, n)) / n
    B = -0.5 * J @ d2 @ J
    w, V = np.linalg.eigh(0.5 * (B + B.T))
    order = np.argsort(w)[::-1][:dim]
    lam = np.clip(w[order], 0.0, None)
    return V[:, order] * np.sqrt(lam)


def best_rigid_fit(src: np.ndarray, dst: np.ndarray) -> tuple[float, bool, float]:
    """2-D Procrustes of centred src onto centred dst over rotations and
    reflections: returns (angle, mirrored, rms residual)."""
    a = src - src.mean(axis=0)
    b = dst - dst.mean(axis=0)
    best = (0.0, False, float("inf"))
    for mirrored in (False, True):
        a_m = a * np.array([1.0, -1.0]) if mirrored else a
        H = a_m.T @ b
        theta = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        res = float(np.sqrt(np.mean(np.sum((a_m @ rot2(theta).T - b) ** 2, axis=1))))
        if res < best[2]:
            best = (theta, mirrored, res)
    return best


def wrap_deg(x: float) -> float:
    return (float(x) + 180.0) % 360.0 - 180.0


def random_layout(n: int, spacing: float, rng: np.random.Generator, axes: int,
                  z_range: tuple[float, float]) -> np.ndarray:
    """n points uniform in a square of side spacing*sqrt(n), min separation
    0.5*spacing (horizontal), centred; z uniform in z_range for 3-D."""
    side = spacing * math.sqrt(n)
    dmin = 0.5 * spacing
    for _ in range(2000):
        pts: list[np.ndarray] = []
        tries = 0
        while len(pts) < n and tries < 20000:
            tries += 1
            p = rng.uniform(-side / 2, side / 2, size=2)
            if all(np.linalg.norm(p - q) >= dmin for q in pts):
                pts.append(p)
        if len(pts) == n:
            xy = np.asarray(pts)
            xy -= xy.mean(axis=0)
            out = np.zeros((n, 3))
            out[:, :2] = xy
            if axes == 3:
                out[:, 2] = rng.uniform(z_range[0], z_range[1], size=n)
            return out
    raise RuntimeError("could not place a random layout")


def shared_assignment(est: np.ndarray, template: np.ndarray, axes: int) -> list[int]:
    """Slot of every drone: minimum total squared displacement over the
    permutations and the rigid rotations/reflections of the (distance-defined)
    template. Deterministic, so every drone computes the same answer."""
    n = est.shape[0]
    X = est[:, :2] - est[:, :2].mean(axis=0)
    Y = template[:, :2] - template[:, :2].mean(axis=0)
    zx = (est[:, 2] - est[:, 2].mean()) if axes == 3 else np.zeros(n)
    zy = (template[:, 2] - template[:, 2].mean()) if axes == 3 else np.zeros(n)
    best_cost, best_perm = float("inf"), list(range(n))
    for mirrored in (False, True):
        Ym = Y * np.array([1.0, -1.0]) if mirrored else Y
        for k in range(72):
            Yr = Ym @ rot2(math.radians(5.0 * k)).T
            cost = (np.sum((X[:, None, :] - Yr[None, :, :]) ** 2, axis=2)
                    + (zx[:, None] - zy[None, :]) ** 2)
            rows, cols = linear_sum_assignment(cost)
            c = float(cost[rows, cols].sum())
            if c < best_cost - 1e-12:
                best_cost, best_perm = c, [int(cols[i]) for i in np.argsort(rows)]
    return best_perm


# ---------------------------------------------------------------------------
# Filter with a likelihood score (bank members)
# ---------------------------------------------------------------------------

class _ScoreMixin:
    """Accumulates the range negative log-likelihood (bank members)."""

    def update_range(self, a, b, measured_distance):
        out = super().update_range(a, b, measured_distance)
        if out is not None and getattr(self, "score_on", False):
            innovation, S = out
            if np.isfinite(innovation) and S > 0.0:
                self.nll += innovation * innovation / S + math.log(S)
                self.nll_count += 1
        return out


class ScoredSwarmEKF(_ScoreMixin, SwarmEKF):
    pass


class ScoredHeadingSwarmEKF(_ScoreMixin, HeadingSwarmEKF):
    pass


def hypothesis_state(template: SwarmEKF, rel: np.ndarray, *, position_std: float,
                     velocity_std: float, rotation_std_deg: float) -> tuple[np.ndarray, np.ndarray]:
    """(x, P) of a fresh filter with relative positions ``rel`` (n x d,
    drone 0 at the origin), zero velocity and bias, and an extra variance
    along the common rotation."""
    cfg = replace(template.cfg, initial_position_std=position_std, initial_velocity_std=velocity_std)
    d = template.spatial_dimension
    if isinstance(template, HeadingSwarmEKF):
        fresh = heading_filter_like(template, initial_positions=rel[:, :d], cfg=cfg,
                                    heading_std_rad=template.heading_std0, heading_walk=template.heading_walk)
    else:
        fresh = SwarmEKF(initial_positions=rel[:, :d], spatial_dimension=d, cfg=cfg)
    fresh.accelerations = np.zeros_like(template.accelerations)
    gen = fresh.rotation_generator()
    s = math.radians(rotation_std_deg)
    P = fresh.P + (s * s) * np.outer(gen, gen)
    return fresh.x.copy(), 0.5 * (P + P.T)


def transplant(estimator, x: np.ndarray, P: np.ndarray, cfg=None, scored: bool = False) -> None:
    """Put state (x, P) into a CycleSwarmEstimator's shared filter, keeping its
    clock, held accelerations and buffers; rebuild the control copy."""
    sh = estimator.shared
    if scored and not isinstance(sh, _ScoreMixin):
        sh.__class__ = ScoredHeadingSwarmEKF if isinstance(sh, HeadingSwarmEKF) else ScoredSwarmEKF
    sh.x = np.array(x, float)
    sh.P = np.array(P, float)
    sh._oc_pre_update_state = None
    sh._oc_batch_generator = None
    if cfg is not None:
        sh.cfg = cfg
    if scored:
        sh.nll, sh.nll_count, sh.score_on = 0.0, 0, False
    estimator.control = sh.copy()
    estimator._control_time_s = float(sh.filter_time_s)


class BankProxy:
    """Stands in for drone 0's cycle estimator during the alignment window:
    every call goes to all bank members (same data, same order); drone 0
    itself keeps using ``primary``."""

    def __init__(self, primary, members):
        self.primary = primary
        self.members = members

    def push(self, *args, **kwargs):
        self.primary.push(*args, **kwargs)
        for m in self.members:
            m.push(*args, **kwargs)

    def close_cycles(self, closed):
        out = self.primary.close_cycles(closed)
        for m in self.members:
            try:
                m.close_cycles(closed)
            except (ValueError, np.linalg.LinAlgError, FloatingPointError):
                m.shared.nll = float("inf")
        return out

    def sync_control(self):
        out = self.primary.sync_control()
        for m in self.members:
            try:
                m.sync_control()
            except (ValueError, np.linalg.LinAlgError, FloatingPointError):
                m.shared.nll = float("inf")
        return out

    def control_at(self, time_s):
        return self.primary.control_at(time_s)

    def __getattr__(self, name):          # control, shared, last_sample_time_s, ...
        return getattr(self.primary, name)


# ---------------------------------------------------------------------------
# Engine with heading errors and start-up data capture
# ---------------------------------------------------------------------------

class StartEngine(LadderEngine):
    def start_setup(self, *, headings0: np.ndarray, heading_rates: np.ndarray, capture_until_s: float,
                    lands: set[int] | None = None):
        self._head0 = np.asarray(headings0, float)
        self._head_rate = np.asarray(heading_rates, float)
        self._capture_until = float(capture_until_s)
        self._cap_ranges: dict[tuple[int, int], list[float]] = {}
        self._cap_baro: dict[int, list[float]] = {}
        self.landed: set[int] = set(lands or ())
        self.land_after_s: float | None = None

    def heading_of(self, k: int, t: float | None = None) -> float:
        t = self._step_index * float(self.cfg.runtime.dt) if t is None else t
        return float(self._head0[k] + self._head_rate[k] * t)

    def _headings_active(self) -> bool:
        return bool(np.any(self._head0 != 0.0) or np.any(self._head_rate != 0.0))

    def _update_cycle_estimators(self, timestamp, updated_points, accelerations, barometers, deliveries):
        if self._headings_active():
            rotated = {}
            for k, a in accelerations.items():
                a = np.asarray(a, float).copy()
                a[:2] = rot2(-self.heading_of(int(k), timestamp)) @ a[:2]
                rotated[k] = a
            accelerations = rotated
        if timestamp <= self._capture_until and deliveries is not None:
            for key, value in deliveries[0].ranges.items():
                self._cap_ranges.setdefault((int(key[0]), int(key[1])), []).append(float(value))
            for k, h in barometers.items():
                self._cap_baro.setdefault(int(k), []).append(float(h))
        return super()._update_cycle_estimators(timestamp, updated_points, accelerations, barometers, deliveries)

    def _update_point_control(self, point_index, point):
        if self._uses_heading_states():
            return self._control_with_heading_states(point_index, point)
        super()._update_point_control(point_index, point)
        if self._headings_active():
            a = np.asarray(point.desired_acceleration, float).copy()
            a[:2] = rot2(self.heading_of(point_index)) @ a[:2]
            point.desired_acceleration = a

    # -- heading states: commands and dither offsets through the estimated heading --
    def _uses_heading_states(self) -> bool:
        return bool(self.swarm_filters) and isinstance(self.swarm_filters[0], HeadingSwarmEKF)

    def _heading_dither_offset(self, key, filt):
        if self._dither is None:
            return None
        t = self._dither_time()
        axes = self.cfg.spatial_dimension.axis_count
        out = []
        for idx in key:
            p, v = (np.asarray(x, float).copy() for x in self._dither.derivatives(idx, t)[:2])
            r = rot2(filt.heading_of(idx))
            p[:2] = r @ p[:2]
            v[:2] = r @ v[:2]
            out.append((p, v))
        (pa, va), (pb, vb) = out
        return (pb - pa)[:axes], (vb - va)[:axes]

    def _ekf_filters_for_point(self, point_index):
        if not self._uses_heading_states() or self._dither is None:
            return super()._ekf_filters_for_point(point_index)
        own = self.swarm_filters[point_index]
        out = {}
        for other in range(len(self.points)):
            if other != point_index:
                key = (min(point_index, other), max(point_index, other))
                out[key] = own.pair_view(*key, reference_offset=self._heading_dither_offset(key, own))
        return out

    def filter_used_by(self, pair_key, point_index):
        if not self._uses_heading_states():
            return super().filter_used_by(pair_key, point_index)
        own = self.swarm_filters[point_index]
        return own.pair_view(*pair_key, reference_offset=self._heading_dither_offset(pair_key, own))

    def _control_with_heading_states(self, point_index, point):
        # guidance (common frame, held between control updates) -> own frame via
        # the own copy's heading estimate; dither feed-forward is in the own frame
        held = self._guidance_acc.get(point_index)
        if held is not None:
            point.desired_acceleration = held.copy()
        super(LadderEngine, self)._update_point_control(point_index, point)
        guidance = np.asarray(point.desired_acceleration, float).copy()
        self._guidance_acc[point_index] = guidance.copy()
        own = guidance.copy()
        own[:2] = rot2(-self.swarm_filters[point_index].heading_of(point_index)) @ guidance[:2]
        if self._dither is not None:
            t_next = self._dither_time() + float(self.cfg.runtime.dt)
            ff = self._dither.feedforward(point_index, t_next, float(self.cfg.runtime.acceleration_lag_tau))
            own = own + ff
            stop = self._dither.stop_time_s
            if stop is None or t_next < stop:
                self.dither_accel_sq_sum += float(ff[:2] @ ff[:2])
                self.dither_accel_samples += 1
        if self.tilt_physical:
            tilt = self.points[0].sensor_emulator.attitude_error_of(point_index)
            if tilt is not None:
                own[:2] -= 9.80665 * tilt
        if self._vehicle_ratio is not None:
            own[:2] = self._vehicle_ratio[point_index] * own[:2] + self._vehicle_kick[point_index]
        world = own.copy()
        world[:2] = rot2(self.heading_of(point_index)) @ own[:2]
        point.desired_acceleration = world

    def step(self):
        out = super().step()
        if self.landed and self.land_after_s is not None and self._step_index * float(self.cfg.runtime.dt) >= self.land_after_s:
            for k in self.landed:      # it has left: far away, at rest
                p = self.points[k]
                p.position = np.array([1000.0 + 10.0 * k, 1000.0, 0.0])
                p.velocity = np.zeros(3)
        return out


# ---------------------------------------------------------------------------
# One run
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class StartSpec:
    random_start: bool = True
    strategy: str = "bank"          # naive | mds | bank
    assign: str = "shared"          # fixed | shared
    window_s: float = 5.0           # pre-start hover with dither only (guidance start)
    heading_deg: float = 0.0        # e_k uniform in +-heading_deg (k >= 1)
    heading_drift_dps: float = 0.0  # std of the per-drone heading drift rate [deg/s]
    dropout_drone: int | None = None
    dropout_time_s: float = 30.0
    dropout_mode: str = "silent"    # silent | lands
    heading_states: bool = False    # estimate the heading offsets (HeadingSwarmEKF)
    heading_std0_deg: float = 0.0   # initial std of the heading states (0: = heading_deg / sqrt(3), min 5)
    heading_walk_dps: float = 0.02  # heading random walk of the filter [deg/sqrt(s)]


def run(case, start: StartSpec, *, scenario: str = "hold", label: str = "") -> dict:
    started = time.perf_counter()
    runner, engine = build_runner(case)
    engine.__class__ = StartEngine
    cfg = engine.cfg
    dt = float(cfg.runtime.dt)
    n = len(engine.points)
    axes = cfg.spatial_dimension.axis_count
    three_d = axes == 3
    rng = np.random.default_rng(50_000 + int(case.seed))
    head0 = np.zeros(n)
    if start.heading_deg > 0.0:
        head0[1:] = np.radians(rng.uniform(-start.heading_deg, start.heading_deg, size=n - 1))
    rates = np.zeros(n)
    if start.heading_drift_dps > 0.0:
        rates[1:] = np.radians(rng.normal(0.0, start.heading_drift_dps, size=n - 1))
    lands = {int(start.dropout_drone)} if (start.dropout_drone is not None and start.dropout_mode == "lands") else set()
    engine.start_setup(headings0=head0, heading_rates=rates, capture_until_s=MDS_TIME_S, lands=lands)
    if start.heading_states:
        std0 = start.heading_std0_deg or max(5.0, start.heading_deg / math.sqrt(3.0))
        init = np.asarray(runner.simulation_inputs.targets.desired_points, float)
        engine.swarm_filters = [
            heading_filter_like(f, initial_positions=init[:, :axes], heading_std_rad=math.radians(std0),
                                heading_walk=math.radians(start.heading_walk_dps))
            for f in engine.swarm_filters
        ]
        for f in engine.swarm_filters:
            f.heading_std0 = math.radians(std0)
            f.heading_walk = math.radians(start.heading_walk_dps)
    if lands:
        engine.land_after_s = float(start.dropout_time_s)

    targets = runner.simulation_inputs.targets
    template = np.asarray(targets.desired_points, float)
    base_d = np.asarray(targets.desired_distances, float)
    base_h = np.asarray(targets.desired_relative_altitudes, float)
    active = {"d": base_d, "h": base_h}

    if start.random_start:
        z_rng = (float(template[:, 2].min()), float(template[:, 2].max())) if three_d else (0.0, 0.0)
        layout = random_layout(n, float(case.spacing_m), rng, axes, z_rng)
        centre = template.mean(axis=0)
        for k, p in enumerate(engine.points):
            pos = np.asarray(p.position, float).copy()
            pos[:2] = centre[:2] + layout[k, :2]
            if three_d:
                pos[2] = layout[k, 2]
            p.position = pos
            p.velocity = np.zeros(3)

    original_goal = engine._update_point_goal

    def goal_with_targets(point_index, point):
        original_goal(point_index, point)
        if active["d"] is not base_d:
            point.desired_distances = active["d"][point_index].copy()
            point.desired_relative_altitudes = active["h"][point_index].copy()
            if engine._uses_native_guidance_runtime:
                engine.controllers[point_index].configure_native_runtime(
                    point.desired_distances, point.desired_relative_altitudes
                )

    engine._update_point_goal = goal_with_targets

    steps = int(round(case.duration_s / dt))
    every = max(1, int(round(0.1 / dt)))
    guidance_start = float(case.guidance_start_s)
    decide_at = max(MDS_TIME_S + 0.2, guidance_start - 0.2)
    info: dict = dict(alpha_true_deg=None, mirror_true=None, alpha_chosen_deg=None, mirror_chosen=None,
                      mds_residual_m=None, bank_nll=None, permutation=None, permuted=False)
    remaining = [k for k in range(n) if k != start.dropout_drone] if start.dropout_drone is not None else list(range(n))
    rem_i, rem_j = np.triu_indices(len(remaining), k=1)
    rem = np.asarray(remaining)
    iu, ju = np.triu_indices(n, k=1)

    times, rms = [], []
    frame_angles, relpos_err = [], []
    min_sep_pre, min_sep_post = float("inf"), float("inf")
    path_len = np.zeros(n)
    prev_pos = None
    failure, diverged = "", False
    spin_max = 0.0
    bank = None
    did_mds = did_decide = False
    for k_step in range(steps):
        t = k_step * dt
        # -- start-up: MDS (+ bank) -------------------------------------------------
        if start.random_start and not did_mds and t >= MDS_TIME_S and start.strategy in ("mds", "bank"):
            did_mds = True
            bank = _start_up(engine, start, info, n, axes)
        if start.random_start and not did_decide and t >= decide_at:
            did_decide = True
            if bank is not None:
                _decide(engine, bank, info)
                bank = None
            if start.assign == "shared":
                est = np.vstack([engine.swarm_filters[0].position_of(i) for i in range(n)])
                full = np.zeros((n, 3))
                full[:, :axes] = est[:, :axes]
                try:
                    perm = shared_assignment(full, template, axes)
                except ValueError:          # non-finite estimate: keep the fixed slots
                    perm = list(range(n))
                info["permutation"] = perm
                if perm != list(range(n)):
                    P = np.asarray(perm)
                    active["d"] = base_d[np.ix_(P, P)]
                    active["h"] = base_h[np.ix_(P, P)]
                    info["permuted"] = True
        if start.dropout_drone is not None and engine.ranging_protocol is not None:
            engine.ranging_protocol.silenced = {int(start.dropout_drone)} if t >= start.dropout_time_s else set()
        try:
            points = engine.step()
        except Exception as exc:
            failure = f"{type(exc).__name__} @ {t:.2f}s: {exc}"[:200]
            diverged = True
            break
        pos_all = np.asarray([p.position for p in points], float)
        if prev_pos is not None:
            path_len += np.linalg.norm((pos_all - prev_pos)[:, :axes], axis=1)
        prev_pos = pos_all.copy()
        if k_step % every:
            continue
        tt = (k_step + 1) * dt
        pos = pos_all.copy()
        if not three_d:
            pos[:, 2] = 0.0
        if not np.all(np.isfinite(pos)):
            diverged, failure = True, "non-finite state"
            break
        pr = pos[rem]
        sep = float(np.min(np.linalg.norm(pr[rem_j] - pr[rem_i], axis=1))) if len(rem) > 1 else float("inf")
        if tt < guidance_start:
            min_sep_pre = min(min_sep_pre, sep)
        else:
            min_sep_post = min(min_sep_post, sep)
        # rotation-aware estimation error (copy 0 vs truth), after the start
        if engine.swarm_filters is not None and tt >= max(guidance_start, 5.0):
          try:
            est0 = np.vstack([engine.swarm_filters[0].position_of(i) for i in range(n)])[:, :axes]
            posa = pos[:, :axes]
            er = est0[rem] - est0[rem[0]]
            tr = posa[rem] - posa[rem[0]]
            angle, _ = _rotation_and_shape(er[1:], tr[1:])
            frame_angles.append(float(angle))
            relpos_err.append(float(np.sqrt(np.mean(np.sum(
                ((est0[rem][rem_j] - est0[rem][rem_i]) - (posa[rem][rem_j] - posa[rem][rem_i])) ** 2, axis=1)))))
            vel = np.asarray([p.velocity for p in points], float)
            spin_max = max(spin_max, abs(_spin_rate_dps(pos[rem], vel[rem])))
          except (np.linalg.LinAlgError, ValueError, FloatingPointError):
            frame_angles.append(180.0)
            relpos_err.append(float("inf"))
        dither = engine._dither
        if dither is not None:
            offs = np.asarray([dither.derivatives(i, tt)[0] for i in range(n)])
            if engine._headings_active():
                for i in range(n):
                    offs[i, :2] = rot2(engine.heading_of(i, tt)) @ offs[i, :2]
            pos = pos.copy()
            pos[:, : offs.shape[1]] -= offs
        d_act, h_act = active["d"], active["h"]
        rel = pos[rem][rem_j] - pos[rem][rem_i]
        err = np.linalg.norm(rel, axis=1) - d_act[rem[rem_i], rem[rem_j]]
        sq = err ** 2
        if three_d:
            sq = np.concatenate([sq, (rel[:, 2] - h_act[rem[rem_i], rem[rem_j]]) ** 2])
        value = float(np.sqrt(sq.mean()))
        times.append(tt)
        rms.append(value)
        if value > 100.0:
            diverged, failure = True, "formation error > 100 m"
            break

    rms_arr = np.asarray(rms) if rms else np.asarray([np.inf])
    times_arr = np.asarray(times) if times else np.asarray([0.0])
    tail = rms_arr[times_arr >= 0.8 * case.duration_s] if rms else rms_arr
    final_rms = float(np.median(tail)) if tail.size else float("inf")
    diverged = diverged or final_rms > campaign.DIVERGED_RMS_M
    converged = (not diverged) and final_rms <= campaign.CONVERGED_RMS_M
    after = times_arr >= guidance_start
    above = np.flatnonzero((rms_arr > campaign.CONVERGED_RMS_M) & after)
    settle = (float(times_arr[above[-1]] - guidance_start) if above.size else 0.0) if converged else None
    fa = np.asarray(frame_angles) if frame_angles else np.asarray([np.nan])
    rp = np.asarray(relpos_err) if relpos_err else np.asarray([np.nan])
    ftail = slice(int(0.8 * len(fa)), None)
    safety = engine.safety_monitor.report
    heading_err = None
    if engine._uses_heading_states():
        f0 = engine.swarm_filters[0]
        tt_end = steps * dt
        heading_err = [round(wrap_deg(math.degrees(f0.heading_of(k) - engine.heading_of(k, tt_end))), 2)
                       for k in range(1, n)]
    return dict(heading_err_final_deg=heading_err,
                heading_err_max_abs_deg=max((abs(e) for e in heading_err), default=None) if heading_err else None,
                
        label=label, structure=case.structure, seed=int(case.seed), n=n, scenario=scenario,
        converged=bool(converged), diverged=bool(diverged), final_rms_m=final_rms,
        settle_time_s=settle, collisions=int(safety.collisions),
        min_separation_m=float(safety.min_separation_m),
        min_sep_prestart_m=None if not np.isfinite(min_sep_pre) else min_sep_pre,
        min_sep_guided_m=None if not np.isfinite(min_sep_post) else min_sep_post,
        final_frame_angle_deg=float(np.nanmedian(np.abs(fa[ftail]))),
        max_frame_angle_deg=float(np.nanmax(np.abs(fa))),
        final_relpos_rms_m=float(np.nanmedian(rp[ftail])),
        max_relpos_rms_m=float(np.nanmax(rp)),
        true_spin_max_dps=spin_max,
        path_mean_m=float(np.mean(path_len[rem])), path_max_m=float(np.max(path_len[rem])),
        failure=failure, start=asdict(start), headings0_deg=[round(math.degrees(h), 2) for h in head0],
        wall_time_s=time.perf_counter() - started, **info,
    )


def _start_up(engine: StartEngine, start: StartSpec, info: dict, n: int, axes: int):
    """MDS from the captured ranges; either set every copy to the single
    guess (``mds``) or start the hypothesis bank on drone 0's data (``bank``)."""
    D = np.zeros((n, n))
    missing = []
    for a in range(n):
        for b in range(a + 1, n):
            vals = engine._cap_ranges.get((a, b))
            if vals:
                D[a, b] = D[b, a] = float(np.median(vals))
            else:
                missing.append((a, b))
    if missing:                                   # rare: fill with the mean range
        fill = float(np.mean(D[D > 0])) if np.any(D > 0) else 1.0
        for a, b in missing:
            D[a, b] = D[b, a] = fill
    heights = np.zeros(n)
    if axes == 3 and engine._cap_baro:
        for k in range(n):
            if engine._cap_baro.get(k):
                heights[k] = float(np.mean(engine._cap_baro[k]))
        dh = heights[None, :] - heights[:, None]
        D = np.sqrt(np.clip(D ** 2 - dh ** 2, 0.0, None))
    X = classical_mds(D, 2)
    truth = np.asarray([p.position for p in engine.points], float)[:, :2]
    alpha_true, mirror_true, resid = best_rigid_fit(X, truth)
    info.update(alpha_true_deg=round(math.degrees(alpha_true), 2), mirror_true=bool(mirror_true),
                mds_residual_m=round(resid, 4))
    estimators = engine.cycle_estimators
    if estimators is None:
        raise RuntimeError("start-up needs the cycle-synchronous estimator (swarm_update_mode='cycle')")
    base_cfg = estimators[0].shared.cfg

    def rel_for(theta: float, mirrored: bool) -> np.ndarray:
        Xm = X * np.array([1.0, -1.0]) if mirrored else X
        xy = Xm @ rot2(theta).T
        rel = np.zeros((n, 3))
        rel[:, :2] = xy - xy[0]
        rel[:, 2] = heights - heights[0]
        return rel

    if start.strategy == "mds":
        x, P = hypothesis_state(estimators[0].shared, rel_for(0.0, False), position_std=BANK_POSITION_STD_M,
                                velocity_std=BANK_VELOCITY_STD_MPS, rotation_std_deg=180.0 / math.sqrt(3.0))
        for est in estimators:
            transplant(est, x, P)
        engine.swarm_filters = [e.control for e in estimators]
        info.update(alpha_chosen_deg=0.0, mirror_chosen=False)
        return None
    no_cap = replace(base_cfg, rotation_std_cap_deg=0.0)
    members, labels = [], []
    for mirrored in (False, True):
        for k in range(BANK_ANGLES):
            theta = 2.0 * math.pi * k / BANK_ANGLES
            x, P = hypothesis_state(estimators[0].shared, rel_for(theta, mirrored),
                                    position_std=BANK_POSITION_STD_M, velocity_std=BANK_VELOCITY_STD_MPS,
                                    rotation_std_deg=BANK_ROTATION_STD_DEG)
            m = _copy.deepcopy(estimators[0])
            transplant(m, x, P, cfg=no_cap, scored=True)
            members.append(m)
            labels.append((math.degrees(theta), mirrored))
    estimators[0] = BankProxy(estimators[0], members)
    engine._bank_started = engine._step_index * float(engine.cfg.runtime.dt)
    return dict(members=members, labels=labels, cfg=base_cfg)


def _decide(engine: StartEngine, bank: dict, info: dict) -> None:
    members, labels = bank["members"], bank["labels"]
    scores = []
    for m in members:
        sh = m.shared
        scores.append(float(sh.nll) if np.isfinite(getattr(sh, "nll", np.inf)) else float("inf"))
    best = int(np.argmin(scores))
    winner = members[best]
    winner.shared.cfg = bank["cfg"]
    winner.control.cfg = bank["cfg"]
    estimators = engine.cycle_estimators
    if isinstance(estimators[0], BankProxy):
        estimators[0] = estimators[0].primary
    for i in range(len(estimators)):
        estimators[i] = _copy.deepcopy(winner)
    engine.swarm_filters = [e.control for e in estimators]
    alpha, mirrored = labels[best]
    info.update(alpha_chosen_deg=round(alpha, 1), mirror_chosen=bool(mirrored),
                bank_nll=[round(s, 1) if np.isfinite(s) else None for s in scores])


# Bank members start scoring NLL_SETTLE_S after they were created.
_orig_proxy_push = BankProxy.push


def _scoring_push(self, *args, **kwargs):
    for m in self.members:
        sh = m.shared
        if not getattr(sh, "score_on", False):
            sh._push_calls = getattr(sh, "_push_calls", 0) + 1
            # REPORT-mode pushes come several per step; switch on after ~0.5 s of data
            t = args[0] if args and args[0] is not None else None
            if t is not None:
                sh._t_first = getattr(sh, "_t_first", t)
                if t - sh._t_first >= NLL_SETTLE_S:
                    sh.score_on = True
    return _orig_proxy_push(self, *args, **kwargs)


BankProxy.push = _scoring_push


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--structure", default="ring:6")
    ap.add_argument("--spacing", type=float, default=3.0)
    ap.add_argument("--seeds", default="1-10")
    ap.add_argument("--duration", type=float, default=90.0)
    ap.add_argument("--fixed-start", action="store_true", help="commanded formation + perturbation (paper start)")
    ap.add_argument("--strategy", default="bank", choices=["naive", "mds", "bank"])
    ap.add_argument("--assign", default="shared", choices=["fixed", "shared"])
    ap.add_argument("--window", type=float, default=5.0, help="pre-start hover with dither only [s]")
    ap.add_argument("--heading-deg", type=float, default=0.0)
    ap.add_argument("--heading-drift-dps", type=float, default=0.0)
    ap.add_argument("--dropout", default="", help="drone@time, e.g. 2@30")
    ap.add_argument("--dropout-mode", default="silent", choices=["silent", "lands"])
    ap.add_argument("--heading-states", action="store_true", help="estimate heading offsets (HeadingSwarmEKF)")
    ap.add_argument("--heading-std0-deg", type=float, default=0.0)
    ap.add_argument("--heading-walk-dps", type=float, default=0.02)
    ap.add_argument("--preset", default="paper")
    ap.add_argument("--out", required=True)
    ap.add_argument("overrides", nargs="*")
    args = ap.parse_args()
    from simulator.experiments.vehicle_sweep import parse_value, seeds_of
    overrides = {k: parse_value(v) for k, v in (kv.split("=", 1) for kv in args.overrides)}
    drop, drop_t = None, 30.0
    if args.dropout:
        a, b = args.dropout.split("@")
        drop, drop_t = int(a), float(b)
    start = StartSpec(random_start=not args.fixed_start, strategy=args.strategy, assign=args.assign,
                      window_s=args.window, heading_deg=args.heading_deg,
                      heading_drift_dps=args.heading_drift_dps, dropout_drone=drop,
                      dropout_time_s=drop_t, dropout_mode=args.dropout_mode,
                      heading_states=args.heading_states, heading_std0_deg=args.heading_std0_deg,
                      heading_walk_dps=args.heading_walk_dps)
    guidance_start = args.window if not args.fixed_start else float(overrides.pop("guidance_start_s", 0.0))
    for seed in seeds_of(args.seeds):
        t0 = time.time()
        case = campaign.make_case(args.structure, seed, args.duration, spacing_m=args.spacing,
                                  preset=args.preset, guidance_start_s=guidance_start, **overrides)
        if start.random_start:
            case = replace(case, velocity_perturbation_mps=0.0)
        try:
            row = run(case, start, label=args.tag)
        except Exception as exc:
            row = {"failure": f"{type(exc).__name__}: {exc}"[:300], "converged": False, "diverged": True}
        row.update(tag=args.tag, structure=args.structure, seed=seed, spacing_m=args.spacing,
                   duration_s=args.duration, overrides=overrides, wall_s=round(time.time() - t0, 1))
        with open(args.out, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(row, default=str) + "\n")
        print(json.dumps({k: row.get(k) for k in ("tag", "seed", "converged", "final_rms_m", "alpha_true_deg",
                                                  "alpha_chosen_deg", "mirror_true", "mirror_chosen",
                                                  "final_frame_angle_deg", "min_sep_prestart_m", "failure",
                                                  "wall_s")}, default=str), flush=True)


if __name__ == "__main__":
    main()
