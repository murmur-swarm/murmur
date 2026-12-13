"""Diagnostic 1 (R17 ladder, step "oracle"): relative-state guidance law fed
with TRUE relative states (no estimator in the loop).

For every structure and gain combination it reports

* the linearized closed-loop spectral radius at the target formation
  (per-drone first-order acceleration lag, zero-order hold at the control
  rate, rigid-body modes removed), and
* a nonlinear simulation from a perturbed formation through the regular
  engine/dynamics (lag, ZOH, speed/acceleration clamps), with true-state
  formation error metrics.

WP2 step 4 (``--sweep integral`` / ``integral_gm``): integral action k_i on the pair errors.
The linearization then carries one integrator per pair (range, and height in
3-D) as extra states; the nonlinear runs can add a constant per-drone
horizontal disturbance g * tilt (``disturbance_tilt_deg``, physical tilt
held fixed; ``integral_gm``: Gauss-Markov tilt, tau 20 s, 90 s runs, stiffer
k_p/k_v/k_i too) to show the steady formation offset with and without k_i.

WP2 step 5 (``--sweep integral_ff``): tilt feedforward with the TRUE relative
tilt (perfect estimate). ``feedforward='drone1'`` adds g (tilt_k - tilt_0) to
drone k's command, leaving -g tilt_0 on every drone; ``'mean'`` adds
g (tilt_k - mean tilt), leaving -g mean(tilt) (the no-feedforward common
mode). The feedforward is an exogenous input, so the linearization (and the
spectral radius) is unchanged; the runs show the steady offset and the
common-mode drift, with the speed clamp on (4 m/s) and off.

Run from the repository root:

    python -m simulator.experiments.oracle_controller_diagnostic [--quick] [--sweep gains|integral]
"""

from __future__ import annotations

import argparse
import itertools
import json
import logging
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
from scipy.linalg import expm

from simulator.config import (
    EkfBackend,
    EkfInitializationMode,
    GuidanceBackend,
    GuidanceRuntimeBackend,
    GuidanceStateSource,
    SimulationConfig,
    SpatialDimension,
)
from simulator.control import LocalPairGuidanceInput, calculate_relative_pair_acceleration
from simulator.core.runner import SimulationRunConfiguration
from simulator.core.simulation_runner import SimulationRunner
from simulator.core.structures import StructureType
from simulator.scenarios import prepare_simulation_inputs_for_scenario
from simulator.scenarios.models import InitialStateSpec, PointPlan, Scenario

STRUCTURES = {
    # name: (predefined structure, spatial dimension)
    "hexagon_2d": ("hexagon", SpatialDimension.TWO_D),
    "hexagram_2d": ("hexagram", SpatialDimension.TWO_D),
    "pyramid_3d": ("pyramid", SpatialDimension.THREE_D),
}


@dataclass(frozen=True)
class Case:
    structure: str
    speed_coef: float
    position_gain: float
    velocity_gain: float
    relative_altitude_weight: float = 1.0
    seed: int = 1
    duration_s: float = 60.0
    position_perturbation_m: float = 1.0
    velocity_perturbation_mps: float = 0.5
    integral_gain: float = 0.0  # k_i (runtime.guidance_integral_gain)
    # Constant per-drone horizontal disturbance -g * tilt, tilt ~ N(0, this) per axis.
    disturbance_tilt_deg: float = 0.0
    # > 0: the tilt is a first-order Gauss-Markov process with this time
    # constant [s] (stationary std disturbance_tilt_deg) instead of constant.
    disturbance_time_constant_s: float = 0.0
    integral_error_band_m: float = 1.0  # runtime.guidance_integral_error_band
    integral_limit: float = 1.0  # runtime.guidance_integral_limit
    # WP2 step 5: perfect tilt feedforward "off" | "drone1" | "mean" (see module docstring).
    feedforward: str = "off"
    max_speed_mps: float = 4.0  # runtime.max_speed (per-drone speed clamp)
    # runtime.speed_limit_reference ("absolute" reproduces earlier sweeps;
    # "formation" never limits the common motion, WP2 step 6).
    speed_limit_reference: str = "absolute"


GRAVITY = 9.80665
STEADY_WINDOW_S = 30.0


@dataclass
class CaseResult:
    case: Case
    n_points: int
    linear_spectral_radius: float
    linear_settling_time_s: float
    initial_rms_m: float
    final_rms_m: float
    max_rms_last_10s_m: float
    rms_growth_last_vs_prev_10s: float
    settling_time_s: float
    min_separation_m: float
    centroid_drift_m: float
    centroid_speed_final_mps: float
    speed_saturated_fraction: float
    verdict: str
    wall_time_s: float
    # RMS of the formation error over the last 30 s (steady offset).
    late_rms_m: float = float("nan")
    # WP2 step 5: RMS (last 30 s) of the horizontal disturbance left after the
    # feedforward, common to all drones (mean) and differential (minus mean),
    # and the largest centroid speed.
    late_common_disturbance_rms_mps2: float = float("nan")
    late_diff_disturbance_rms_mps2: float = float("nan")
    centroid_speed_max_mps: float = float("nan")


def build_config(case: Case) -> SimulationConfig:
    structure_name, spatial_dimension = STRUCTURES[case.structure]
    del structure_name
    cfg = SimulationConfig(seed=case.seed)
    cfg.spatial_dimension = spatial_dimension
    cfg.logging.log_level = logging.WARNING
    cfg.visualization.plot = False
    cfg.structure.scale = 12.0
    cfg.runtime.dt = 0.01
    cfg.runtime.control_update_rate_hz = 10.0
    cfg.runtime.max_iterations = int(round(case.duration_s / cfg.runtime.dt))
    cfg.runtime.acceleration_lag_tau = 0.2
    cfg.runtime.max_speed = case.max_speed_mps
    cfg.runtime.speed_limit_reference = case.speed_limit_reference
    cfg.runtime.max_acceleration = 25.0
    cfg.runtime.ekf_backend = EkfBackend.PYTHON
    cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
    cfg.runtime.guidance_backend = GuidanceBackend.PYTHON
    cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.PYTHON
    cfg.runtime.guidance_state_source = GuidanceStateSource.ORACLE
    cfg.runtime.speed_coef = case.speed_coef
    cfg.runtime.guidance_position_gain = case.position_gain
    cfg.runtime.guidance_velocity_gain = case.velocity_gain
    cfg.runtime.guidance_integral_gain = case.integral_gain
    cfg.runtime.guidance_integral_error_band = case.integral_error_band_m
    cfg.runtime.guidance_integral_limit = case.integral_limit
    cfg.runtime.relative_altitude_weight = case.relative_altitude_weight
    return cfg


def build_runner(case: Case) -> SimulationRunner:
    cfg = build_config(case)
    structure_name, _ = STRUCTURES[case.structure]
    scenario = Scenario(
        name=f"oracle_{case.structure}",
        structure=StructureType.Predefined(structure_name),
        initialization=InitialStateSpec(mode="desired"),
        defaults=PointPlan(initial_mode="algorithm"),
    )
    inputs = prepare_simulation_inputs_for_scenario(
        SimulationRunConfiguration(cfg=cfg, scenario=scenario)
    )
    runner = SimulationRunner(
        inputs,
        compute_point_error=False,
        collect_ekf_diagnostics=False,
    )
    # Start airborne near the commanded formation (R-scope): perturb the true
    # states with zero-mean noise (mean removed so the centroid starts still).
    axes = cfg.spatial_dimension.axis_count
    rng = np.random.default_rng(10_000 + case.seed)
    n = len(runner.engine.points)
    dp = np.zeros((n, 3))
    dv = np.zeros((n, 3))
    dp[:, :axes] = rng.normal(0.0, case.position_perturbation_m, size=(n, axes))
    dv[:, :axes] = rng.normal(0.0, case.velocity_perturbation_mps, size=(n, axes))
    dp -= dp.mean(axis=0)
    dv -= dv.mean(axis=0)
    for point, dpi, dvi in zip(runner.engine.points, dp, dv, strict=True):
        point.position = np.asarray(point.position, dtype=float) + dpi
        point.velocity = np.asarray(point.velocity, dtype=float) + dvi
    return runner


def _formation_errors(
    positions: np.ndarray,
    desired_distances: np.ndarray,
    desired_relative_altitudes: np.ndarray,
    three_d: bool,
) -> tuple[np.ndarray, np.ndarray]:
    """Return (RMS error per frame, min separation per frame)."""
    n = positions.shape[1]
    iu, ju = np.triu_indices(n, k=1)
    rel = positions[:, ju, :] - positions[:, iu, :]
    dist = np.linalg.norm(rel, axis=2)
    err = dist - desired_distances[iu, ju][None, :]
    sq = err**2
    if three_d:
        # desired_relative_altitudes[i, j] = h*_j - h*_i
        alt_err = rel[:, :, 2] - desired_relative_altitudes[iu, ju][None, :]
        sq = np.concatenate([sq, alt_err**2], axis=1)
    return np.sqrt(sq.mean(axis=1)), dist.min(axis=1)


def linear_analysis(case: Case, runner: SimulationRunner) -> tuple[float, float]:
    """Closed-loop spectral radius per control period at the target formation.

    State per drone: (p, v, a) on the active axes; a' = (u - a)/tau_i;
    u = K x held over one control period T. Rigid-body modes (|lambda - 1|
    tiny: translation, free rotation) are excluded.
    """
    cfg = runner.cfg
    axes = cfg.spatial_dimension.axis_count
    targets = runner.simulation_inputs.targets
    desired_points = np.asarray(targets.desired_points, dtype=float)
    desired_distances = np.asarray(targets.desired_distances, dtype=float)
    desired_alt = np.asarray(targets.desired_relative_altitudes, dtype=float)
    n = desired_points.shape[0]
    taus = np.asarray(runner.engine.dynamics.lag_taus, dtype=float)
    period = 1.0 / float(cfg.runtime.control_update_rate_hz)

    def control(p: np.ndarray, v: np.ndarray) -> np.ndarray:
        states = {
            (a, b): (p[b] - p[a], v[b] - v[a])
            for a in range(n)
            for b in range(a + 1, n)
        }
        out = np.zeros((n, axes))
        for i in range(n):
            gi = LocalPairGuidanceInput(
                point_index=i,
                dimension=3,
                spatial_dimension=axes,
                speed_coef=case.speed_coef,
                current_velocity=np.zeros(3),
                dt=float(cfg.runtime.dt),
                desired_distances=desired_distances[i],
                desired_relative_altitudes=desired_alt[i],
                relative_altitude_weight=case.relative_altitude_weight,
                position_gain=case.position_gain,
                velocity_gain=case.velocity_gain,
                ekf_filters={},
                ekf_ready_by_pair={},
                oracle_relative_states=states,
            )
            out[i] = calculate_relative_pair_acceleration(gi)[:axes]
        return out.reshape(-1)

    p0 = desired_points[:, :axes].copy()
    v0 = np.zeros_like(p0)
    m = n * axes
    gain = np.zeros((m, 3 * m))
    h = 1e-6
    for k in range(m):
        dpk = np.zeros(m)
        dpk[k] = h
        gain[:, k] = (
            control(p0 + dpk.reshape(n, axes), v0)
            - control(p0 - dpk.reshape(n, axes), v0)
        ) / (2 * h)
        gain[:, m + k] = (
            control(p0, v0 + dpk.reshape(n, axes))
            - control(p0, v0 - dpk.reshape(n, axes))
        ) / (2 * h)

    inv_tau = np.repeat(1.0 / np.maximum(taus, 1e-6), axes)
    a_mat = np.zeros((4 * m, 4 * m))  # [p, v, a, u]
    a_mat[0:m, m : 2 * m] = np.eye(m)
    a_mat[m : 2 * m, 2 * m : 3 * m] = np.eye(m)
    a_mat[2 * m : 3 * m, 2 * m : 3 * m] = -np.diag(inv_tau)
    a_mat[2 * m : 3 * m, 3 * m : 4 * m] = np.diag(inv_tau)
    phi = expm(a_mat * period)
    closed = phi[: 3 * m, : 3 * m] + phi[: 3 * m, 3 * m :] @ gain
    if case.integral_gain > 0.0:
        # Integrators I (per pair: range, + height in 3-D), advanced before
        # use: I+ = I + T E p, u = K x + G I+, with E = d e / d p and
        # G = -s k_i W E^T (W = lambda on height rows).
        rows, weights = [], []
        for a in range(n):
            for b in range(a + 1, n):
                r = p0[b] - p0[a]
                row = np.zeros(m)
                row[a * axes : (a + 1) * axes] = -r / np.linalg.norm(r)
                row[b * axes : (b + 1) * axes] = r / np.linalg.norm(r)
                rows.append(row)
                weights.append(1.0)
                if axes == 3:
                    row = np.zeros(m)
                    row[a * axes + 2], row[b * axes + 2] = -1.0, 1.0
                    rows.append(row)
                    weights.append(case.relative_altitude_weight)
        E = np.asarray(rows)
        G = -case.speed_coef * case.integral_gain * (E.T * np.asarray(weights))
        q = E.shape[0]
        select_p = np.zeros((m, 3 * m))
        select_p[:, :m] = np.eye(m)
        top = np.hstack([closed + period * phi[: 3 * m, 3 * m :] @ G @ E @ select_p, phi[: 3 * m, 3 * m :] @ G])
        bottom = np.hstack([period * E @ select_p, np.eye(q)])
        closed = np.vstack([top, bottom])
    eig = np.linalg.eigvals(closed)
    nontrivial = eig[np.abs(eig - 1.0) > 1e-4]
    rho = float(np.max(np.abs(nontrivial))) if nontrivial.size else 0.0
    settling = float("inf") if rho >= 1.0 else float(
        period * np.log(0.01) / np.log(max(rho, 1e-12))
    )
    return rho, settling


def _add_constant_disturbance(engine, disturbance: np.ndarray) -> None:
    """Subtract a constant per-drone horizontal acceleration from every command.

    The guidance output is held between control updates, so the disturbance
    is applied on top of the held value every step (not accumulated).
    """
    original = engine._update_point_control
    held: dict[int, np.ndarray] = {}

    def update(point_index, point):
        if point_index in held:
            point.desired_acceleration = held[point_index].copy()
        original(point_index, point)
        held[point_index] = np.asarray(point.desired_acceleration, float).copy()
        out = held[point_index].copy()
        out[:2] -= disturbance[point_index]
        point.desired_acceleration = out

    engine._update_point_control = update


def run_case(case: Case) -> CaseResult:
    started = time.perf_counter()
    runner = build_runner(case)
    rho, linear_settling = linear_analysis(case, runner)
    if case.disturbance_tilt_deg > 0.0:
        rng = np.random.default_rng(40_000 + case.seed)
        n_points = len(runner.engine.points)
        sigma = np.radians(case.disturbance_tilt_deg)
        tilt = rng.normal(0.0, sigma, size=(n_points, 2))
        disturbance = np.zeros_like(tilt)  # updated in place below if Gauss-Markov

        def refresh_disturbance() -> None:
            # Left after a perfect feedforward of the observable relative tilt.
            reference = {"off": None, "drone1": tilt[0], "mean": tilt.mean(axis=0)}[case.feedforward]
            left = tilt if reference is None else np.broadcast_to(reference, tilt.shape)
            disturbance[:] = GRAVITY * left

        refresh_disturbance()
        _add_constant_disturbance(runner.engine, disturbance)
        if case.disturbance_time_constant_s > 0.0:
            phi = float(np.exp(-float(runner.cfg.runtime.dt) / case.disturbance_time_constant_s))
            engine_step = runner.engine.step

            def step_with_tilt_process():
                out = engine_step()
                tilt[:] = phi * tilt + np.sqrt(1.0 - phi * phi) * rng.normal(0.0, sigma, size=tilt.shape)
                refresh_disturbance()
                return out

            runner.engine.step = step_with_tilt_process
    cfg = runner.cfg
    targets = runner.simulation_inputs.targets
    desired_distances = np.asarray(targets.desired_distances, dtype=float)
    desired_alt = np.asarray(targets.desired_relative_altitudes, dtype=float)
    three_d = cfg.spatial_dimension is SpatialDimension.THREE_D

    positions = [np.asarray([p.position for p in runner.engine.points], dtype=float)]
    velocities = [np.asarray([p.velocity for p in runner.engine.points], dtype=float)]
    disturbance_sq = []  # (common^2, differential^2 mean) per step
    diverged = False
    for _ in range(int(cfg.runtime.max_iterations)):
        if case.disturbance_tilt_deg > 0.0:
            # Applied this step: -disturbance on every drone.
            common = disturbance.mean(axis=0)
            disturbance_sq.append(
                (float(common @ common), float(np.mean(np.sum((disturbance - common) ** 2, axis=1))))
            )
        points = runner.engine.step()
        pos = np.asarray([p.position for p in points], dtype=float)
        vel = np.asarray([p.velocity for p in points], dtype=float)
        positions.append(pos)
        velocities.append(vel)
        if not np.all(np.isfinite(pos)) or np.max(np.abs(pos)) > 1e4:
            diverged = True
            break
    positions_arr = np.asarray(positions)
    velocities_arr = np.asarray(velocities)
    rms, min_sep = _formation_errors(positions_arr, desired_distances, desired_alt, three_d)

    dt = float(cfg.runtime.dt)
    window = int(round(10.0 / dt))
    last = rms[-window:]
    prev = rms[-2 * window : -window] if rms.size >= 2 * window else rms[:window]
    growth = float(np.sqrt(np.mean(last**2)) / max(np.sqrt(np.mean(prev**2)), 1e-12))
    threshold = 0.05
    above = np.flatnonzero(rms > threshold)
    if above.size == 0:
        settling = 0.0
    elif above[-1] == rms.size - 1:
        settling = float("inf")
    else:
        settling = float((above[-1] + 1) * dt)
    centroid = positions_arr.mean(axis=1)
    centroid_drift = float(np.linalg.norm(centroid[-1] - centroid[0]))
    centroid_speed = float(np.linalg.norm(velocities_arr[-1].mean(axis=0)))
    speeds = np.linalg.norm(velocities_arr, axis=2)
    saturated = float(np.mean(speeds >= float(cfg.runtime.max_speed) - 1e-9))

    final_rms = float(rms[-1])
    late_steps = int(round(STEADY_WINDOW_S / dt))
    late_rms = float(np.sqrt(np.mean(rms[-late_steps:] ** 2)))
    dsq = np.asarray(disturbance_sq[-late_steps:]) if disturbance_sq else np.full((1, 2), np.nan)
    centroid_speeds = np.linalg.norm(velocities_arr.mean(axis=1), axis=1)
    if diverged or not np.isfinite(final_rms) or final_rms > 2.0 * rms[0] or min_sep.min() < 0.3:
        verdict = "UNSTABLE"
    elif final_rms <= threshold and growth < 1.0:
        verdict = "converged"
    elif growth >= 0.98:
        verdict = "oscillating"
    else:
        verdict = "slow"
    return CaseResult(
        case=case,
        n_points=int(positions_arr.shape[1]),
        linear_spectral_radius=rho,
        linear_settling_time_s=linear_settling,
        initial_rms_m=float(rms[0]),
        final_rms_m=final_rms,
        max_rms_last_10s_m=float(np.max(last)),
        rms_growth_last_vs_prev_10s=growth,
        settling_time_s=settling,
        min_separation_m=float(min_sep.min()),
        centroid_drift_m=centroid_drift,
        centroid_speed_final_mps=centroid_speed,
        speed_saturated_fraction=saturated,
        verdict=verdict,
        wall_time_s=time.perf_counter() - started,
        late_rms_m=late_rms,
        late_common_disturbance_rms_mps2=float(np.sqrt(np.mean(dsq[:, 0]))),
        late_diff_disturbance_rms_mps2=float(np.sqrt(np.mean(dsq[:, 1]))),
        centroid_speed_max_mps=float(np.max(centroid_speeds)),
    )


def sweep_cases(quick: bool) -> list[Case]:
    cases: list[Case] = []
    speed_coef = 0.25
    kps = [0.25, 1.0] if quick else [0.1, 0.25, 0.5, 1.0, 2.0]
    kvs = [0.0, 1.0] if quick else [0.0, 0.25, 0.5, 1.0, 2.0, 4.0]
    seeds = [1] if quick else [1, 2]
    for structure in ("hexagram_2d", "pyramid_3d"):
        for kp, kv, seed in itertools.product(kps, kvs, seeds):
            cases.append(Case(structure, speed_coef, kp, kv, seed=seed))
    if not quick:
        for lam in (0.25, 0.5, 2.0, 4.0):
            cases.append(Case("pyramid_3d", speed_coef, 0.5, 1.0, relative_altitude_weight=lam))
        for kp, kv in itertools.product([0.25, 1.0], [0.0, 0.5, 1.0, 2.0, 4.0]):
            cases.append(Case("hexagon_2d", speed_coef, kp, kv))
    return cases


INTEGRAL_GAINS = (0.0, 0.05, 0.1, 0.2, 0.3, 0.5, 1.0)


def integral_cases(quick: bool) -> list[Case]:
    """k_p = k_v = 1: k_i sweep, without and with a 1 deg tilt disturbance."""
    gains = (0.0, 0.2) if quick else INTEGRAL_GAINS
    seeds = [1] if quick else [1, 2]
    return [
        Case(structure, 0.25, 1.0, 1.0, seed=seed, integral_gain=ki, disturbance_tilt_deg=tilt)
        for structure in ("hexagon_2d", "hexagram_2d", "pyramid_3d")
        for tilt in (0.0, 1.0)
        for ki in gains
        for seed in seeds
    ]


# (k_p, k_v, k_i) under a Gauss-Markov tilt disturbance (1 deg, tau 20 s).
GM_GAINS = ((1.0, 1.0, 0.0), (1.0, 1.0, 0.2), (2.0, 2.0, 0.5), (2.0, 2.0, 1.0), (4.0, 4.0, 0.0), (4.0, 4.0, 2.0), (8.0, 4.0, 2.0))


def integral_gm_cases(quick: bool) -> list[Case]:
    seeds = [1] if quick else [1, 2]
    return [
        Case(
            structure, 0.25, kp, kv, seed=seed, duration_s=90.0, integral_gain=ki,
            disturbance_tilt_deg=1.0, disturbance_time_constant_s=20.0,
        )
        for structure in ("hexagon_2d", "hexagram_2d", "pyramid_3d")
        for kp, kv, ki in GM_GAINS
        for seed in seeds
    ]


# WP2 step 5: (k_p, k_v, k_i) x perfect tilt feedforward x speed clamp on/off.
FF_GAINS = ((1.0, 1.0, 0.0), (1.0, 1.0, 0.2), (4.0, 4.0, 2.0))
FF_MODES = ("off", "drone1", "mean")
FF_MAX_SPEEDS = (4.0, 1000.0)


def integral_ff_cases(quick: bool) -> list[Case]:
    seeds = [1] if quick else [1, 2]
    return [
        Case(
            structure, 0.25, kp, kv, seed=seed, duration_s=90.0, integral_gain=ki,
            disturbance_tilt_deg=1.0, disturbance_time_constant_s=20.0,
            feedforward=ff, max_speed_mps=vmax,
        )
        for structure in ("hexagon_2d", "hexagram_2d", "pyramid_3d")
        for kp, kv, ki in FF_GAINS
        for ff in FF_MODES
        for vmax in FF_MAX_SPEEDS
        for seed in seeds
    ]


def format_ff_table(results: list[CaseResult]) -> str:
    rows = [
        "| structure | k_p / k_v / k_i | feedforward | speed clamp [m/s] | seed | rho_lin | "
        "steady offset, last 30 s [cm] | differential disturbance left [m/s^2] | "
        "common-mode disturbance left [m/s^2] | centroid drift @90 s [m] | max centroid speed [m/s] | "
        "drone-steps at clamp [%] | verdict |",
        "|" + "---|" * 13,
    ]
    for r in results:
        c = r.case
        rows.append(
            f"| {c.structure} | {c.position_gain:g} / {c.velocity_gain:g} / {c.integral_gain:g} | "
            f"{c.feedforward} | {c.max_speed_mps:g} | {c.seed} | {r.linear_spectral_radius:.4f} | "
            f"{100 * r.late_rms_m:.2f} | {r.late_diff_disturbance_rms_mps2:.3f} | "
            f"{r.late_common_disturbance_rms_mps2:.3f} | {r.centroid_drift_m:.3g} | "
            f"{r.centroid_speed_max_mps:.2f} | {100 * r.speed_saturated_fraction:.1f} | {r.verdict} |"
        )
    return "\n".join(rows)


def _fmt(value: float) -> str:
    if value == float("inf"):
        return "inf"
    return f"{value:.3g}"


def format_table(results: list[CaseResult]) -> str:
    header = (
        "| structure | N | s | k_p | k_v | k_i | lambda | tilt dist. [deg] | seed | rho_lin | T_lin [s] | "
        "RMS0 [m] | RMS_end [m] | RMS last 30 s [m] | max RMS last 10 s | growth | T_settle(<5 cm) [s] | "
        "min sep [m] | centroid drift [m] | verdict |"
    )
    sep = "|" + "---|" * 20
    rows = [header, sep]
    for r in results:
        c = r.case
        rows.append(
            f"| {c.structure} | {r.n_points} | {c.speed_coef:g} | {c.position_gain:g} | "
            f"{c.velocity_gain:g} | {c.integral_gain:g} | {c.relative_altitude_weight:g} | "
            f"{c.disturbance_tilt_deg:g} | {c.seed} | "
            f"{r.linear_spectral_radius:.4f} | {_fmt(r.linear_settling_time_s)} | "
            f"{r.initial_rms_m:.3f} | {r.final_rms_m:.3g} | {r.late_rms_m:.3g} | {r.max_rms_last_10s_m:.3g} | "
            f"{r.rms_growth_last_vs_prev_10s:.3g} | {_fmt(r.settling_time_s)} | "
            f"{r.min_separation_m:.2f} | {r.centroid_drift_m:.3g} | {r.verdict} |"
        )
    return "\n".join(rows)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--quick", action="store_true")
    parser.add_argument(
        "--sweep", choices=("gains", "integral", "integral_gm", "integral_ff"), default="gains"
    )
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    cases = {
        "integral": integral_cases,
        "integral_gm": integral_gm_cases,
        "integral_ff": integral_ff_cases,
        "gains": sweep_cases,
    }[args.sweep](args.quick)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        results = list(pool.map(run_case, cases))
    table = format_ff_table(results) if args.sweep == "integral_ff" else format_table(results)
    print(table)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.with_suffix(".md").write_text(table + "\n", encoding="utf-8")
        args.out.with_suffix(".json").write_text(
            json.dumps(
                [
                    {**asdict(r), "case": asdict(r.case)}
                    for r in results
                ],
                indent=2,
                default=lambda x: None if x == float("inf") else x,
            ),
            encoding="utf-8",
        )


if __name__ == "__main__":
    main()
