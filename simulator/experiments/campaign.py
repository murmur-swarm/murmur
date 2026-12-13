"""Simulation campaign E1-E7 (docs/experiment_plan.md).

Every run uses the WP2 step-6 loop (swarm EKF + dither + OC updates + 5 deg
rotation cap, Gauss-Markov tilt states with tilt feedforward, k_p/k_v/k_i =
4/4/2, speed limit relative to the formation) on the frame-level ranging
protocol (simulator/core/uwb_protocol.py) with the cycle-synchronous filter
(review item R4) and collision avoidance (R16), unless the experiment varies
exactly that. Nominal: 2-D ring of 6 drones, 3 m nearest-neighbour spacing,
radio-anchored timing, no frame loss, physical tilt 0.5 deg, 60 s.

Usage (nothing runs without an explicit experiment):
    python -m simulator.experiments.campaign --experiment E1 --dry-run
    python -m simulator.experiments.campaign --experiment E1 --seeds 20 --workers 2
    python -m simulator.experiments.campaign --experiment pilot --workers 2
    python -m simulator.experiments.campaign --experiment all --workers 8

Each finished run is appended to <out-dir>/<experiment>.jsonl immediately, so
an interrupted campaign resumes where it stopped (runs already in the file are
skipped). A summary table with 95% Wilson intervals is written to
<out-dir>/<experiment>.md.

Each worker is limited to one math-library thread (OMP/OpenBLAS/MKL/...),
because the runs themselves are parallel: one worker per core is faster than
several workers each starting several BLAS threads. The limits are set in the
environment that the worker processes start with (spawned, on every platform),
so they apply before NumPy loads its libraries. A value already set in the
environment is kept.
"""

from __future__ import annotations

import argparse
import json
import math
import multiprocessing
import os
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path

import numpy as np

from simulator.core.uwb_protocol import ProtocolTiming
from simulator.experiments.ekf_ladder_diagnostic import (
    Case,
    _rotation_and_shape,
    _spin_rate_dps,
    build_runner,
    resolve_structure,
)

# v2 (2026-10-15): tuned collision avoidance (damping, integrator hold, softer
# barrier). v3 (2026-10-16): softer barrier again (k 0.08, cap 2 m/s^2) and a
# separate 10 m/s^2 emergency push. Results of different versions must not be
# mixed, so each version writes to its own folder. v4 (2026-10-16): final
# avoidance = v2 strength shared among close neighbours + sideways passing push
# + 10 m/s^2 emergency push (chosen by the "tune" experiment). v5 (2026-10-17):
# emergency push back to 3 m/s^2 (10 m/s^2 fired falsely on uncalibrated ranges).
RESULTS_DIR = Path(__file__).resolve().parent / "results" / "campaign_v6"
CONVERGED_RMS_M = 0.05
DIVERGED_RMS_M = 5.0

# Thread-count variables of the numerical libraries NumPy/SciPy may use.
MATH_THREAD_VARIABLES = (
    "OMP_NUM_THREADS",
    "OPENBLAS_NUM_THREADS",
    "MKL_NUM_THREADS",
    "BLIS_NUM_THREADS",
    "VECLIB_MAXIMUM_THREADS",
    "NUMEXPR_NUM_THREADS",
)


def limit_math_threads(threads: int = 1) -> None:
    """Set the math-library thread limit for worker processes started after this call."""
    for name in MATH_THREAD_VARIABLES:
        os.environ.setdefault(name, str(threads))


def _worker_init() -> None:
    """Runs in each worker: also cap pools already loaded (if threadpoolctl is installed)."""
    try:
        from threadpoolctl import threadpool_limits
    except ImportError:
        return
    threadpool_limits(limits=1)

STEP6 = dict(
    variant="imu_dither_oc",
    tilt_deg=0.5,
    tilt_tuned=True,
    tilt_physical=True,
    integral_gain=2.0,
    tilt_feedforward="mean",
    speed_limit_reference="formation",
    position_gain=4.0,
    velocity_gain=4.0,
    rotation_cap_deg=5.0,
    dither_amplitude_m=0.02,
    dither_base_hz=0.25,
    dither_step_hz=0.02,
)
NOMINAL = dict(
    ranging_protocol="interleaved",
    ranging_timing="anchored",
    swarm_update_mode="cycle",
    collision_avoidance=True,
    collision_min_distance_m=0.6,
    collision_safety_distance_m=1.2,
    collision_uncertainty_sigmas=2.0,
    collision_gain=0.15,
    collision_max_acceleration=3.0,
    collision_damping=3.0,
    collision_freeze_integral=True,
    collision_emergency_acceleration=3.0,
    collision_share_among_neighbours=True,
    collision_tangential=1.5,
    # v6 (2026-10-19, experiments S3/S3b): command recomputed every control
    # period from the copy's estimate (no readiness gate), braking condition,
    # silent radio stops IMU sharing, rejoin by state transfer after 0.5 s
    # without ranges. Lost-link velocity-only pairs and d_min 0.7 were tried
    # in S3b and not adopted.
    guidance_requires_fresh_pairs=False,
    collision_braking_deceleration=1.5,
    collision_braking_gain=4.0,
    collision_braking_max_acceleration=3.0,
    silent_radio_blocks_imu_sharing=True,
    rejoin_state_transfer_after_s=0.5,
    # v6 addition after S4/S4b (2026-10-20): N = 12 swaps chattered head-on at
    # 10-16 m/s^2 (formation pull summed over 11 pairs vs capped avoidance) ->
    # pair range/height errors saturated at 0.5 m in the formation law, and
    # braking has priority over it. (A 2 m/s^2 bound on each drone's summed
    # formation command, tried in S4b, broke the equal-and-opposite pair terms
    # and let one 6-drone shrink run away; not used.)
    # 0.5 m (S5) stalled swaps in 6-drone rings and two-layer 12-drone
    # formations (the pull became too weak to pass); 1.0 m passes them.
    formation_error_saturation_m=1.0,
    collision_braking_priority=True,
    # v6 addition after F (2026-10-21): an isolated drone holds course
    # (F: a silent 12-drone run collided when the silent drone steered on its
    # dead-reckoned picture of the swarm).
    isolated_hold_course=True,
)
# Campaign v5 nominal (for the S3 / S3b comparisons, which start from it).
V5_OVERRIDES = dict(
    guidance_requires_fresh_pairs=True,
    collision_braking_deceleration=0.0,
    silent_radio_blocks_imu_sharing=False,
    rejoin_state_transfer_after_s=0.0,
    isolated_hold_course=False,
    formation_error_saturation_m=0.0,
    collision_braking_priority=False,
)


@dataclass(frozen=True)
class RunSpec:
    """One run: a harness Case plus a target-change scenario."""

    experiment: str
    label: str            # configuration label (rows of the summary table)
    case: Case
    scenario: str = "hold"            # hold | shrink | swap | squeeze
    switch_time_s: float = 20.0       # when the targets change
    scenario_param: float = 0.5       # shrink factor / squeeze spacing [m]
    silence_drone: int | None = None  # radio of this drone off during the window
    silence_window_s: tuple[float, float] = (20.0, 25.0)
    # Gradual formation change (small-swarm study, Dec 13 2026): 0 = the
    # targets jump at switch_time_s (legacy). > 0: the target SHAPE moves
    # along a path between the old and new slot positions over this many
    # seconds (cosine profile); drones that change slots get a lateral
    # offset of target_lateral x their displacement at mid-path, so that
    # crossing drones pass side by side and every intermediate target is a
    # realizable, non-degenerate shape. Deterministic in time and template,
    # so every drone can compute it from shared data.
    target_ramp_s: float = 0.0
    target_lateral: float = 0.25

    @property
    def run_id(self) -> str:
        c = self.case
        return f"{self.experiment}|{self.label}|{c.structure}|seed{c.seed}"


# Crazyflie reference configuration for the paper (Phase D close, Oct 26 2026):
# the Python counterpart of the CrazySim/firmware build build_swarm_v13 --
# R2 report sharing, Crazyflie vehicle limits, complementary onboard estimator
# (slow tilt leak, attitude/acceleration coupling), physical radio model with
# radio-derived timing and APS011-corrected ranges, per-neighbour gain scaling.
# Applied on top of NOMINAL; explicit overrides still win. Global defaults are
# left unchanged so earlier results and tests stay reproducible.
PRESETS = {
    "paper": dict(
        imu_sharing="report",
        acceleration_lag_tau_s=0.07,
        max_acceleration_mps2=3.6,
        true_acceleration_bias_std=0.115,
        dither_amplitude_m=0.05,
        true_tilt_deg=0.5,
        true_tilt_time_constant_s=20.0,
        true_tilt_rate_std_dps=0.025,
        true_tilt_leak_tau_s=30.0,
        attitude_accel_coupling=1.0,
        attitude_accel_time_constant_s=30.0,
        vehicle_height_offset_std_m=0.05,
        link_model=True,
        radio="6m8_p128",
        ranging_timing="radio",
        ranging_frame_loss=0.005,
        rsl_bias="aps011_corrected",
        # firmware ranging semantics (murmur_uwb, hardware and SITL): holdover
        # (R9) on, responders answer POLLs also without the cycle's beacon
        ranging_holdover=True,
        ranging_responder_without_beacon=True,
        speed_coef_ref_neighbours=5.0,
        # Crazyflie 2.1 body: ~0.135 m tip to tip with propellers (92 mm motor
        # spacing + 45 mm props), ~6 cm tall with decks
        drone_radius_m=0.07,
        drone_half_height_m=0.03,
        # Crazyflie-sized avoidance (firmware defaults since Oct 26 2026)
        collision_min_distance_m=0.3,
        collision_safety_distance_m=0.6,
        collision_emergency_distance_m=0.3,
        # cap on the uncertainty margin (firmware default since Oct 26 2026)
        collision_max_uncertainty_margin_m=0.15,
    ),
}


def make_case(structure: str, seed: int, duration_s: float, spacing_m: float = 3.0,
              preset: str | None = None, **overrides) -> Case:
    """Nominal campaign case; the initial perturbation scales with the spacing.
    ``preset`` (a PRESETS key, e.g. "paper") is applied after NOMINAL."""
    base = dict(STEP6)
    base.update(NOMINAL)
    if preset:
        if preset not in PRESETS:
            raise ValueError(f"unknown preset {preset!r} (known: {sorted(PRESETS)})")
        base.update(PRESETS[preset])
    base.update(
        spacing_m=spacing_m,
        position_perturbation_m=min(0.5, 0.1 * spacing_m),
        velocity_perturbation_mps=0.2,
    )
    base.update(overrides)
    mode = base.pop("mode", "swarm")   # "shared" = per-pair EKF baseline (WP1)
    return Case(structure, 3, mode, seed=seed, duration_s=duration_s, **base)


# ---------------------------------------------------------------------------
# Experiment definitions
# ---------------------------------------------------------------------------

_V2 = dict(collision_gain=0.15, collision_max_acceleration=3.0, collision_damping=3.0,
           collision_freeze_integral=True, collision_emergency_acceleration=10.0,
           collision_share_among_neighbours=False, collision_tangential=0.0)
_V3 = dict(_V2, collision_gain=0.08, collision_max_acceleration=2.0)
AVOIDANCE_CANDIDATES = {
    "A v2": _V2,
    "B v3 soft": _V3,
    "C v2 shared": dict(_V2, collision_share_among_neighbours=True),
    "D v2 shared sideways": dict(_V2, collision_share_among_neighbours=True, collision_tangential=1.5),
    "E v3 sideways": dict(_V3, collision_tangential=1.5),
    "F v2 sideways": dict(_V2, collision_tangential=1.5),
}


# Zero-collision measures (step 3, 2026-10-18), compared in experiment S3.
BRAKING = dict(collision_braking_deceleration=1.5, collision_braking_gain=4.0,
               collision_braking_max_acceleration=3.0)
LOST_LINK = dict(lost_link_timeout_s=0.5)
SAFETY_CONFIGS = {
    "v5": V5_OVERRIDES,
    "braking": dict(V5_OVERRIDES, **BRAKING),
    "braking + lost link": dict(V5_OVERRIDES, **BRAKING, **LOST_LINK),
}
# S3b (2026-10-19): S3 showed that the legacy readiness gate (a drone's command
# is recomputed only once ALL its pairs have a new range) froze commands under
# frame loss and during a radio silence, which hid the effect of the lost-link
# behaviour and caused most loss failures. S3b repeats S3 with the gate off.
NO_GATE = dict(guidance_requires_fresh_pairs=False)
SAFETY_CONFIGS_B = {
    "v5": V5_OVERRIDES,
    "no gate": dict(V5_OVERRIDES, **NO_GATE),
    "no gate + braking": dict(V5_OVERRIDES, **NO_GATE, **BRAKING),
    "no gate + braking + lost link": dict(V5_OVERRIDES, **NO_GATE, **BRAKING, **LOST_LINK),
    "no gate + braking + lost link, d_min 0.7": dict(
        V5_OVERRIDES, **NO_GATE, **BRAKING, **LOST_LINK, collision_min_distance_m=0.7,
        collision_emergency_distance_m=0.7, collision_safety_distance_m=1.3),
}
# A collision counts against the avoidance only while the structure is intact:
# every copy's pair-distance estimates within this RMS of the truth.
STRUCTURE_LOST_RMS_M = 0.5
# The filters start from a perturbed state; ignore the first seconds.
STRUCTURE_GRACE_S = 5.0
# Formation failure for the time-to-failure metric (baseline comparison).
FAILURE_RMS_M = 1.0


def _formations(n: int) -> list[str]:
    return [f"ring:{n}"] + ([f"layers:{n}"] if n >= 4 else [])


def experiment_specs(name: str, seeds: list[int], duration_s: float) -> list[RunSpec]:
    specs: list[RunSpec] = []

    def add(label, structure, scenario="hold", **kw):
        extra = {k: kw.pop(k) for k in list(kw) if k in ("switch_time_s", "scenario_param", "silence_drone")}
        for seed in seeds:
            specs.append(
                RunSpec(name, label, make_case(structure, seed, duration_s, **kw), scenario, **extra)
            )

    if name == "E1":  # swarm size x timing x loss, both formation families
        for n in (3, 4, 5, 6, 8, 10, 12, 16):
            for structure in _formations(n):
                add(f"{structure} ideal", structure, ranging_protocol="ideal", swarm_update_mode="immediate")
                for timing in ("firmware", "anchored"):
                    for loss in (0.0, 0.05):
                        add(f"{structure} {timing} loss {loss:g}", structure,
                            ranging_timing=timing, ranging_frame_loss=loss)
    elif name == "E2":  # spacing (with/without the uncalibrated DW1000 bias) and radio range
        for n in (6, 10):
            for spacing in (1.0, 1.5, 2.0, 3.0, 5.0, 8.0):
                for profile in ("none", "bp400_empirical"):
                    add(f"N={n} spacing {spacing:g} m bias {profile}", f"ring:{n}",
                        spacing_m=spacing, range_bias_profile=profile)
            # Communication range relative to the formation diameter (3 m spacing).
            diameter = 3.0 / (2.0 * math.sin(math.pi / n)) * 2.0
            for factor in (1.5, 1.0, 0.75, 0.5):
                add(f"N={n} radio range {factor:g} x diameter", f"ring:{n}",
                    ranging_max_range_m=factor * diameter, ranging_range_soft_fraction=0.8)
    elif name == "E3":  # safety distance and uncertainty margin
        for spacing in (1.5, 3.0):
            add(f"spacing {spacing:g} m, no avoidance", "ring:6", spacing_m=spacing, collision_avoidance=False)
            for d_s in (0.8, 1.0, 1.5, 2.0):
                for sigmas in (0.0, 2.0, 3.0):
                    add(f"spacing {spacing:g} m, d_s {d_s:g} m, margin {sigmas:g} sigma", "ring:6",
                        spacing_m=spacing, collision_safety_distance_m=d_s,
                        collision_uncertainty_sigmas=sigmas)
    elif name == "E4":  # stress scenarios that provoke conflicts
        for n in (6, 10):
            for avoidance in (False, True):
                tag = "avoidance" if avoidance else "no avoidance"
                add(f"N={n} shrink x0.5 @20 s, {tag}", f"ring:{n}", "shrink",
                    collision_avoidance=avoidance, scenario_param=0.5)
                add(f"N={n} swap 1<->2 @20 s, {tag}", f"ring:{n}", "swap", collision_avoidance=avoidance)
                add(f"N={n} squeeze to 0.9 m @20 s, {tag}", f"ring:{n}", "squeeze",
                    collision_avoidance=avoidance, scenario_param=0.9)
                add(f"N={n} spacing 1 m hold, {tag}", f"ring:{n}", spacing_m=1.0,
                    collision_avoidance=avoidance)
    elif name == "E5":  # frame loss, holdover, temporary radio silence
        for n in (6, 10):
            for loss in (0.0, 0.02, 0.05, 0.10, 0.20):
                add(f"N={n} loss {loss:g}", f"ring:{n}", ranging_frame_loss=loss)
            add(f"N={n} loss 0.05 + holdover", f"ring:{n}", ranging_frame_loss=0.05, ranging_holdover=True)
            add(f"N={n} drone 2 silent 20-25 s", f"ring:{n}", silence_drone=1)
            add(f"N={n} loss 0.05, immediate filter", f"ring:{n}", ranging_frame_loss=0.05,
                swarm_update_mode="immediate")
    elif name == "E6":  # sensor realism
        for tilt in (0.0, 0.5, 1.0, 1.5):
            add(f"tilt {tilt:g} deg", "ring:6", tilt_deg=tilt)
        for noise in (0.02, 0.04, 0.07, 0.10):
            add(f"range noise {noise * 100:g} cm", "ring:6", range_noise_std=noise)
        add("uncalibrated DW1000 bias", "ring:6", range_bias_profile="bp400_empirical")
        add("node delay residual 5 cm", "ring:6", node_bias_std=0.05)
    elif name == "E7":  # ablation
        for n in (6, 10):
            s = f"ring:{n}"
            add(f"N={n} swarm EKF plain", s, variant="imu", dither_amplitude_m=0.0, rotation_cap_deg=0.0,
                tilt_feedforward="off", integral_gain=0.0)
            add(f"N={n} + dither", s, variant="imu_dither", rotation_cap_deg=0.0, tilt_feedforward="off",
                integral_gain=0.0)
            add(f"N={n} + OC", s, rotation_cap_deg=0.0, tilt_feedforward="off", integral_gain=0.0)
            add(f"N={n} + cap", s, tilt_feedforward="off", integral_gain=0.0)
            add(f"N={n} + tilt feedforward", s, integral_gain=0.0)
            add(f"N={n} + integral (full)", s)
            add(f"N={n} full, immediate filter", s, swarm_update_mode="immediate")
    elif name == "tune":  # collision-avoidance candidates on the hardest conflicts
        for cand, settings in AVOIDANCE_CANDIDATES.items():
            add(f"{cand} | N=10 swap", "ring:10", "swap", **settings)
            add(f"{cand} | N=10 squeeze 0.9 m", "ring:10", "squeeze", scenario_param=0.9, **settings)
            add(f"{cand} | N=6 squeeze 0.9 m", "ring:6", "squeeze", scenario_param=0.9, **settings)
            add(f"{cand} | N=6 swap", "ring:6", "swap", **settings)
            add(f"{cand} | N=10 hold 1 m", "ring:10", spacing_m=1.0, **settings)
    elif name == "S3":  # zero collisions in intact formations: v5 vs braking vs lost-link behaviour
        for cfg_name, settings in SAFETY_CONFIGS.items():
            common = dict(settings, silent_radio_blocks_imu_sharing=True)
            for n in (6, 10):
                s = f"ring:{n}"
                add(f"{cfg_name} | N={n} swap", s, "swap", **common)
                add(f"{cfg_name} | N={n} squeeze 0.9 m", s, "squeeze", scenario_param=0.9, **common)
                add(f"{cfg_name} | N={n} shrink x0.5", s, "shrink", scenario_param=0.5, **common)
                add(f"{cfg_name} | N={n} drone 2 silent 20-25 s", s, silence_drone=1, **common)
                add(f"{cfg_name} | N={n} loss 0.05", s, ranging_frame_loss=0.05, **common)
    elif name == "S3b":  # S3 again with the readiness gate removed, plus loss levels
        for cfg_name, settings in SAFETY_CONFIGS_B.items():
            common = dict(settings, silent_radio_blocks_imu_sharing=True)
            for n in (6, 10):
                s = f"ring:{n}"
                add(f"{cfg_name} | N={n} swap", s, "swap", **common)
                add(f"{cfg_name} | N={n} squeeze 0.9 m", s, "squeeze", scenario_param=0.9, **common)
                add(f"{cfg_name} | N={n} shrink x0.5", s, "shrink", scenario_param=0.5, **common)
                add(f"{cfg_name} | N={n} drone 2 silent 20-25 s", s, silence_drone=1, **common)
                for loss in (0.02, 0.05, 0.10):
                    add(f"{cfg_name} | N={n} loss {loss:g}", s, ranging_frame_loss=loss, **common)
    elif name == "S3c":  # confirmation of the v6 nominal (no gate + braking + rejoin)
        for n in (6, 10):
            s = f"ring:{n}"
            add(f"v6 | N={n} swap", s, "swap")
            add(f"v6 | N={n} squeeze 0.9 m", s, "squeeze", scenario_param=0.9)
            add(f"v6 | N={n} shrink x0.5", s, "shrink", scenario_param=0.5)
            add(f"v6 | N={n} drone 2 silent 20-25 s", s, silence_drone=1)
            for loss in (0.02, 0.05, 0.10):
                add(f"v6 | N={n} loss {loss:g}", s, ranging_frame_loss=loss)
    elif name == "S4":  # 10-12 drones at >= 10 Hz: shorter turnaround and/or a rigid pair subset
        radio = dict(ranging_timing="radio", radio="6m8_p128")
        # Per-pair rate at N = 12 (ring): 7.3 / 8.6 / 11.6 / 12.3 / 10.8 / 14.5 Hz;
        # ranges per second: 480 / 567 / 767 / 296 / 388 / 522.
        configs = {
            "all pairs, anchored": {},
            "all pairs, radio 0.8 ms": dict(radio, ranging_turnaround_s=0.0008),
            "all pairs, radio 0.5 ms": dict(radio, ranging_turnaround_s=0.0005),
            "rigid k2, radio 0.8 ms": dict(radio, ranging_turnaround_s=0.0008, ranging_pairs="rigid"),
            "rigid k6, radio 0.8 ms": dict(radio, ranging_turnaround_s=0.0008, ranging_pairs="rigid",
                                           ranging_min_neighbours=6),
            "rigid k6, radio 0.5 ms": dict(radio, ranging_turnaround_s=0.0005, ranging_pairs="rigid",
                                           ranging_min_neighbours=6),
        }
        for cfg_name, settings in configs.items():
            for structure in ("ring:10", "ring:12", "layers:12"):
                add(f"{cfg_name} | {structure} hold", structure, **settings)
                add(f"{cfg_name} | {structure} swap", structure, "swap", **settings)
                add(f"{cfg_name} | {structure} loss 0.05", structure, ranging_frame_loss=0.05, **settings)
    elif name in ("S4b", "S4c"):  # S4b: per-drone bound (superseded); S4c: final v6 (saturation + priority)
        if name == "S4b":
            specs_extra = dict(formation_max_acceleration=2.0, formation_error_saturation_m=0.0)
        else:
            specs_extra = {}
        for structure in ("ring:6", "ring:10", "ring:12", "layers:12"):
            label = f"v6 | {structure}"
            add(f"{label} hold", structure, **specs_extra)
            add(f"{label} swap", structure, "swap", **specs_extra)
            add(f"{label} squeeze 0.9 m", structure, "squeeze", scenario_param=0.9, **specs_extra)
            add(f"{label} shrink x0.5", structure, "shrink", scenario_param=0.5, **specs_extra)
            add(f"{label} drone 2 silent 20-25 s", structure, silence_drone=1, **specs_extra)
            add(f"{label} loss 0.05", structure, ranging_frame_loss=0.05, **specs_extra)
        fast = dict(ranging_timing="radio", radio="6m8_p128", ranging_turnaround_s=0.0005)
        for scen, kw in (("hold", {}), ("swap", {}), ("loss 0.05", dict(ranging_frame_loss=0.05))):
            add(f"v6 radio 0.5 ms | ring:12 {scen}", "ring:12", "swap" if scen == "swap" else "hold",
                **fast, **kw, **specs_extra)
    elif name == "S5":  # final checks in one run: S4c + small swarms (step 5) + consistency/baseline (step 6)
        for structure in ("ring:6", "ring:10", "ring:12", "layers:12"):
            label = f"v6 | {structure}"
            add(f"{label} hold", structure)
            add(f"{label} swap", structure, "swap")
            add(f"{label} squeeze 0.9 m", structure, "squeeze", scenario_param=0.9)
            add(f"{label} shrink x0.5", structure, "shrink", scenario_param=0.5)
            add(f"{label} drone 2 silent 20-25 s", structure, silence_drone=1)
            add(f"{label} loss 0.05", structure, ranging_frame_loss=0.05)
        fast = dict(ranging_timing="radio", radio="6m8_p128", ranging_turnaround_s=0.0005)
        add("v6 radio 0.5 ms | ring:12 hold", "ring:12", **fast)
        add("v6 radio 0.5 ms | ring:12 swap", "ring:12", "swap", **fast)
        add("v6 radio 0.5 ms | ring:12 loss 0.05", "ring:12", ranging_frame_loss=0.05, **fast)
        # Step 5: 3-4 drones -- attitude (tilt) error and dither amplitude.
        for structure in ("ring:3", "ring:4"):
            for tilt in (0.0, 0.5, 1.0):
                for dither in (0.02, 0.05):
                    add(f"small | {structure} tilt {tilt:g} deg dither {dither * 100:g} cm", structure,
                        tilt_deg=tilt, dither_amplitude_m=dither)
        add("small | ring:4 swap, tilt 0.5 deg dither 5 cm", "ring:4", "swap", dither_amplitude_m=0.05)
        # Step 6: per-pair EKF baseline vs swarm EKF (same ideal 10 Hz ranging), and v6.
        for structure in ("ring:6", "ring:10"):
            ideal = dict(ranging_protocol="ideal", swarm_update_mode="immediate")
            # Per-pair range-only EKFs with accelerometer prediction ("imu"); WP1
            # found them diverging under range noise (bearing drift per pair).
            add(f"baseline | {structure} per-pair EKF, ideal 10 Hz", structure, mode="shared",
                variant="imu", guidance_requires_fresh_pairs=True, **ideal)
            add(f"baseline | {structure} swarm EKF, ideal 10 Hz", structure, **ideal)
    elif name == "F":  # final v6 campaign (step 7): design rules for N = 3-12
        # F1 swarm size (nominal, radio-anchored timing, all pairs)
        for structure in ("ring:3", "ring:4", "ring:5", "ring:6", "ring:8", "ring:10", "ring:12",
                          "layers:6", "layers:12"):
            small = int(structure.split(":")[1]) <= 4
            add(f"F1 size | {structure}", structure, **(dict(dither_amplitude_m=0.05) if small else {}))
        # F2 TDMA timing (per-pair update rate)
        for structure in ("ring:6", "ring:10", "ring:12"):
            for turnaround in (0.0008, 0.0005):
                add(f"F2 timing | {structure} radio 6.8M/128 turnaround {turnaround * 1000:g} ms", structure,
                    ranging_timing="radio", radio="6m8_p128", ranging_turnaround_s=turnaround)
            add(f"F2 timing | {structure} firmware", structure, ranging_timing="firmware")
        # F3 distance-independent frame loss
        for structure in ("ring:4", "ring:6", "ring:10", "ring:12"):
            small = dict(dither_amplitude_m=0.05) if structure == "ring:4" else {}
            for loss in (0.01, 0.02, 0.05, 0.10, 0.20):
                add(f"F3 loss | {structure} {loss:g}", structure, ranging_frame_loss=loss, **small)
        # F4 physical link: radio setting x formation size (airtime -> cycle, RSL -> loss/noise/bias)
        for structure in ("ring:6", "ring:12"):
            for radio in ("6m8_p128", "6m8_p512", "850k_p1024", "110k_p1024"):
                for spacing in (3.0, 8.0):
                    add(f"F4 link | {structure} {radio} spacing {spacing:g} m", structure, spacing_m=spacing,
                        link_model=True, radio=radio, ranging_timing="radio", ranging_frame_loss=0.005)
        # F5 sensor and ranging realism (physical link at 6.8M/128, 3 m spacing)
        link = dict(link_model=True, radio="6m8_p128", ranging_timing="radio", ranging_frame_loss=0.005)
        for structure in ("ring:6", "ring:10"):
            add(f"F5 sensors | {structure} link nominal", structure, **link)
            add(f"F5 sensors | {structure} link, APS011 bias corrected", structure, rsl_bias="aps011_corrected", **link)
            add(f"F5 sensors | {structure} link, noise floor 5 cm", structure, noise_floor_m=0.05, **link)
            add(f"F5 sensors | {structure} link, antenna delay residual 5 cm", structure, node_bias_std=0.05, **link)
            for tilt in (0.0, 1.0):
                add(f"F5 sensors | {structure} link, tilt {tilt:g} deg", structure, tilt_deg=tilt, **link)
            add(f"F5 sensors | {structure} link, manoeuvre tilt coupling 0.3", structure,
                attitude_accel_coupling=0.3, **link)
            add(f"F5 sensors | {structure} link, barometer offset 0.3 m", structure, barometer_offset_std=0.3, **link)
        # F6 safety scenarios
        for structure in ("ring:6", "ring:10", "ring:12", "layers:12"):
            add(f"F6 safety | {structure} swap", structure, "swap")
            add(f"F6 safety | {structure} squeeze 0.9 m", structure, "squeeze", scenario_param=0.9)
            add(f"F6 safety | {structure} shrink x0.5", structure, "shrink", scenario_param=0.5)
            add(f"F6 safety | {structure} drone 2 silent 20-25 s", structure, silence_drone=1)
        # F7 baseline: per-pair EKF vs swarm EKF, same ideal 10 Hz ranging
        ideal = dict(ranging_protocol="ideal", swarm_update_mode="immediate")
        for structure in ("ring:6", "ring:10"):
            add(f"F7 baseline | {structure} per-pair EKF", structure, mode="shared", variant="imu",
                guidance_requires_fresh_pairs=True, **ideal)
            add(f"F7 baseline | {structure} swarm EKF", structure, **ideal)
        # F8 ablation of the v6 additions and the WP2 estimator steps
        for structure in ("ring:6", "ring:10"):
            add(f"F8 ablation | {structure} v6 full", structure)
            add(f"F8 ablation | {structure} full, swap", structure, "swap")
            add(f"F8 ablation | {structure} - braking, swap", structure, "swap", collision_braking_deceleration=0.0,
                collision_braking_priority=False)
            add(f"F8 ablation | {structure} - readiness fix (v5 gate)", structure,
                guidance_requires_fresh_pairs=True, ranging_frame_loss=0.05)
            add(f"F8 ablation | {structure} full, 5% loss", structure, ranging_frame_loss=0.05)
            add(f"F8 ablation | {structure} - tilt states/feedforward", structure, tilt_feedforward="off")
            add(f"F8 ablation | {structure} - OC", structure, variant="imu_dither")
            add(f"F8 ablation | {structure} - dither", structure, variant="imu", dither_amplitude_m=0.0)
    elif name == "pilot":  # quick sanity pass over the main factors
        for n in (4, 6, 10):
            add(f"N={n} anchored", f"ring:{n}")
            add(f"N={n} firmware", f"ring:{n}", ranging_timing="firmware")
        add("layers:6 anchored", "layers:6")
        add("swap, avoidance", "ring:6", "swap")
        add("shrink, no avoidance", "ring:6", "shrink", collision_avoidance=False)
    else:
        raise ValueError(f"unknown experiment {name!r}")
    return specs


# ---------------------------------------------------------------------------
# One run
# ---------------------------------------------------------------------------

def _scenario_targets(spec: RunSpec, base_d: np.ndarray, base_h: np.ndarray):
    """Target matrices after the switch (desired distances, relative altitudes)."""
    if spec.scenario == "shrink":
        return base_d * spec.scenario_param, base_h * spec.scenario_param
    if spec.scenario == "squeeze":
        n = base_d.shape[0]
        smallest = float(base_d[np.triu_indices(n, k=1)].min())
        factor = spec.scenario_param / smallest
        return base_d * factor, base_h * factor
    if spec.scenario == "swap":
        n = base_d.shape[0]
        perm = np.arange(n)
        perm[[0, 1]] = perm[[1, 0]]   # drones 1 and 2 exchange places
        return base_d[np.ix_(perm, perm)], base_h[np.ix_(perm, perm)]
    raise ValueError(spec.scenario)


def _scenario_positions(spec: RunSpec, p0: np.ndarray) -> np.ndarray:
    """Template slot positions after the switch (for the gradual change)."""
    if spec.scenario == "swap":
        perm = np.arange(len(p0))
        perm[[0, 1]] = perm[[1, 0]]
        return p0[perm]
    if spec.scenario in ("shrink", "squeeze"):
        d = np.linalg.norm(p0[:, None, :] - p0[None, :, :], axis=2)
        n = len(p0)
        factor = (spec.scenario_param if spec.scenario == "shrink"
                  else spec.scenario_param / float(d[np.triu_indices(n, k=1)].min()))
        c = p0.mean(axis=0)
        return c + factor * (p0 - c)
    raise ValueError(spec.scenario)


def _ramp_targets(p0: np.ndarray, p1: np.ndarray, lateral: float, s: float):
    """Distance and relative-altitude targets of the intermediate shape at s in [0, 1]."""
    disp = p1 - p0
    side = np.zeros_like(disp)
    side[:, 0], side[:, 1] = -disp[:, 1], disp[:, 0]      # horizontal normal, same sense for all
    p = (1.0 - s) * p0 + s * p1 + np.sin(np.pi * s) * lateral * side
    d = np.linalg.norm(p[:, None, :] - p[None, :, :], axis=2)
    h = p[None, :, 2] - p[:, None, 2]
    return d, h


def run_spec(spec: RunSpec) -> dict:
    started = time.perf_counter()
    runner, engine = build_runner(spec.case)
    cfg = engine.cfg
    dt = float(cfg.runtime.dt)
    n = len(engine.points)
    iu, ju = np.triu_indices(n, k=1)
    targets = runner.simulation_inputs.targets
    base_d = np.asarray(targets.desired_distances, dtype=float)
    base_h = np.asarray(targets.desired_relative_altitudes, dtype=float)
    active_d, active_h = base_d, base_h
    switched = spec.scenario == "hold"
    ramping = False
    new_targets = None if switched else _scenario_targets(spec, base_d, base_h)
    three_d = cfg.spatial_dimension.axis_count == 3

    original_goal = engine._update_point_goal

    def goal_with_scenario(point_index, point):
        original_goal(point_index, point)
        if active_d is not base_d:
            point.desired_distances = active_d[point_index].copy()
            point.desired_relative_altitudes = active_h[point_index].copy()
            if engine._uses_native_guidance_runtime:
                engine.controllers[point_index].configure_native_runtime(
                    point.desired_distances, point.desired_relative_altitudes
                )

    engine._update_point_goal = goal_with_scenario

    steps = int(round(spec.case.duration_s / dt))
    every = max(1, int(round(0.1 / dt)))
    times, rms = [], []
    structure_lost_s = None       # first time a copy's estimate no longer matched the swarm
    collisions_intact = 0         # collisions at samples where every copy's estimate was intact
    structure_lost_total_s = 0.0  # time with some copy's estimate off by more than the threshold
    nees_values: list[float] = []
    time_to_failure = None        # first time the formation RMS exceeded FAILURE_RMS_M (after 5 s)
    intact_now = True
    estimate_error_max = 0.0
    seen_collisions = 0
    failure = ""
    diverged = False
    spin_max = 0.0
    frame_angle_max = 0.0
    for k in range(steps):
        t = k * dt
        if not switched and t >= spec.switch_time_s:
            if spec.target_ramp_s > 0.0:
                ramp_p0 = np.asarray(targets.desired_points, dtype=float)
                ramp_p1 = _scenario_positions(spec, ramp_p0)
                ramping = True
            else:
                active_d, active_h = new_targets
            switched = True
        if ramping:
            tau = (t - spec.switch_time_s) / spec.target_ramp_s
            if tau >= 1.0:
                active_d, active_h = new_targets
                ramping = False
            else:
                s_ramp = 0.5 * (1.0 - np.cos(np.pi * max(0.0, tau)))
                active_d, active_h = _ramp_targets(ramp_p0, ramp_p1, spec.target_lateral, s_ramp)
        if spec.silence_drone is not None and engine.ranging_protocol is not None:
            t0, t1 = spec.silence_window_s
            engine.ranging_protocol.silenced = (
                {int(spec.silence_drone)} if t0 <= t < t1 else set()
            )
        try:
            points = engine.step()
        except Exception as exc:  # guidance refuses unusable estimates
            failure = f"{type(exc).__name__} @ {t:.2f}s: {exc}"[:200]
            diverged = True
            break
        if k % every:
            continue
        pos = np.asarray([p.position for p in points], dtype=float)
        if not three_d:
            pos[:, 2] = 0.0   # vehicle effects give 2-D drones a height (slant ranges only)
        if not np.all(np.isfinite(pos)):
            diverged = True
            failure = "non-finite state"
            break
        if engine.swarm_filters is not None:
            true_d = np.linalg.norm(pos[ju] - pos[iu], axis=1)
            worst = 0.0
            for copy in engine.swarm_filters:
                est = np.vstack([copy.position_of(i) for i in range(n)])
                est_d = np.linalg.norm(est[ju] - est[iu], axis=1)
                worst = max(worst, float(np.sqrt(np.mean((est_d - true_d) ** 2))))
            estimate_error_max = max(estimate_error_max, worst)
            # Real formation spin and the estimate frame's angle to the world
            # (copy 0; the spin study's failure signature).
            if (k + 1) * dt >= 5.0:
                vel = np.asarray([p.velocity for p in points], dtype=float)
                spin_max = max(spin_max, abs(_spin_rate_dps(pos, vel)))
                axes_n = cfg.spatial_dimension.axis_count
                est0 = np.vstack([engine.swarm_filters[0].position_of(i) for i in range(n)])
                angle, _ = _rotation_and_shape(
                    (est0[1:] - est0[0])[:, :axes_n], (pos[1:] - pos[0])[:, :axes_n]
                )
                frame_angle_max = max(frame_angle_max, angle)
            # Consistency (NEES / dof of copy 0's position-velocity state), once
            # per second after the start-up transient.
            if (k + 1) * dt >= 10.0 and k % (10 * every) == 0:
                vel = np.asarray([p.velocity for p in points], dtype=float)
                axes = cfg.spatial_dimension.axis_count
                copy0 = engine.swarm_filters[0]
                try:
                    value = copy0.nees(pos[:, :axes], vel[:, :axes]) / (2 * (n - 1) * axes)
                    if np.isfinite(value):
                        nees_values.append(float(value))
                except (np.linalg.LinAlgError, ValueError):
                    pass
            intact_now = worst <= STRUCTURE_LOST_RMS_M or (k + 1) * dt < STRUCTURE_GRACE_S
            if not intact_now:
                structure_lost_total_s += every * dt
                if structure_lost_s is None:
                    structure_lost_s = (k + 1) * dt
        total = int(engine.safety_monitor.report.collisions)
        if total > seen_collisions:
            if intact_now:
                collisions_intact += total - seen_collisions
            seen_collisions = total
        dither = engine._dither
        if dither is not None:
            offsets = np.asarray([dither.derivatives(i, (k + 1) * dt)[0] for i in range(n)])
            pos = pos.copy()
            pos[:, : offsets.shape[1]] -= offsets
        rel = pos[ju] - pos[iu]
        err = np.linalg.norm(rel, axis=1) - active_d[iu, ju]
        sq = err**2
        if three_d:
            sq = np.concatenate([sq, (rel[:, 2] - active_h[iu, ju]) ** 2])
        value = float(np.sqrt(sq.mean()))
        times.append((k + 1) * dt)
        rms.append(value)
        if time_to_failure is None and (k + 1) * dt >= 5.0 and value > FAILURE_RMS_M:
            time_to_failure = (k + 1) * dt
        if value > 100.0:
            diverged = True
            failure = "formation error > 100 m"
            break

    rms_arr = np.asarray(rms) if rms else np.asarray([np.inf])
    times_arr = np.asarray(times) if times else np.asarray([0.0])
    tail = rms_arr[times_arr >= 0.8 * spec.case.duration_s] if len(rms) else rms_arr
    final_rms = float(np.median(tail)) if tail.size else float("inf")
    diverged = diverged or final_rms > DIVERGED_RMS_M
    converged = (not diverged) and final_rms <= CONVERGED_RMS_M
    # Settling: last time the error was above the threshold (after the switch).
    t_ref = 0.0 if spec.scenario == "hold" else spec.switch_time_s
    after = times_arr >= t_ref
    above = np.flatnonzero((rms_arr > CONVERGED_RMS_M) & after)
    settle = float(times_arr[above[-1]] - t_ref) if converged and above.size else (0.0 if converged else None)

    safety = engine.safety_monitor.report
    protocol = engine.ranging_protocol
    proto = {}
    if protocol is not None:
        stats = protocol.stats
        proto = dict(
            ranging_ratio=stats.ranging_ratio,
            update_rate_hz=1.0 / protocol.timing.cycle_s,
            link_losses=stats.link_losses,
            reports_lost=stats.reports_lost,
            blocks_abandoned=stats.blocks_abandoned,
            ranged_pairs=len(getattr(engine, "ranged_pairs", [])) or n * (n - 1) // 2,
        )
        channel = protocol.link_channel
        if channel is not None:      # physical link model (uwb_link.py)
            link = channel.stats
            proto.update(
                link_frames=link.frames,
                link_loss_ratio=link.loss_ratio,
                link_mean_margin_db=(link.margin_sum_db / link.frames) if link.frames else None,
                link_min_margin_db=link.min_margin_db if link.frames else None,
                range_outliers=link.outliers,
            )
    return dict(
        run_id=spec.run_id,
        experiment=spec.experiment,
        label=spec.label,
        structure=spec.case.structure,
        seed=spec.case.seed,
        n=n,
        scenario=spec.scenario,
        converged=bool(converged),
        diverged=bool(diverged),
        final_rms_m=final_rms,
        max_rms_after_10s_m=float(rms_arr[times_arr >= 10.0].max()) if np.any(times_arr >= 10.0) else None,
        settle_time_s=settle,
        collisions=int(safety.collisions),
        collisions_intact=int(collisions_intact) if engine.swarm_filters is not None else None,
        structure_lost_s=structure_lost_s if not (diverged and structure_lost_s is None) else (
            times[-1] if times else 0.0),
        estimate_error_max_m=estimate_error_max if engine.swarm_filters is not None else None,
        structure_lost_total_s=structure_lost_total_s if engine.swarm_filters is not None else None,
        near_misses=int(safety.near_misses),
        min_separation_m=float(safety.min_separation_m),
        min_clearance_m=float(safety.min_clearance_m),
        time_below_safety_s=float(safety.time_below_safety_s),
        first_collision_s=safety.first_collision_s,
        copy_divergence_max_m=float(engine.copy_divergence_max_m),
        time_to_failure_s=time_to_failure,
        nees_per_dof_mean=float(np.mean(nees_values)) if nees_values else None,
        nees_per_dof_median=float(np.median(nees_values)) if nees_values else None,
        copy_divergence_rms_m=float(engine.copy_divergence_rms_m),
        rejoin_transfers=int(engine.rejoin_transfers),
        failure=failure,
        true_spin_max_dps=spin_max,
        frame_angle_max_deg=frame_angle_max,
        vehicle_events=list(engine.vehicle.events) if getattr(engine, "vehicle", None) is not None else None,
        attitude_resets=[(round(t, 2), i) for t, i in engine.points[0].sensor_emulator.attitude_resets]
        if engine.points and engine.points[0].sensor_emulator is not None else None,
        wall_time_s=time.perf_counter() - started,
        case=asdict(spec.case),
        **proto,
    )


# ---------------------------------------------------------------------------
# Statistics and summary
# ---------------------------------------------------------------------------

def wilson(successes: int, trials: int, z: float = 1.96) -> tuple[float, float]:
    """95% Wilson score interval of a proportion."""
    if trials == 0:
        return (0.0, 1.0)
    p = successes / trials
    denom = 1.0 + z * z / trials
    centre = (p + z * z / (2 * trials)) / denom
    half = z * math.sqrt(p * (1 - p) / trials + z * z / (4 * trials * trials)) / denom
    return (max(0.0, centre - half), min(1.0, centre + half))


def _pct(k: int, n: int) -> str:
    lo, hi = wilson(k, n)
    return f"{k}/{n} ({lo * 100:.0f}-{hi * 100:.0f}%)"


def _quartiles(values) -> str:
    values = [v for v in values if v is not None and np.isfinite(v)]
    if not values:
        return "--"
    q1, q2, q3 = np.percentile(values, [25, 50, 75])
    return f"{q2:.2f} [{q1:.2f}, {q3:.2f}]"


def _count(rows: list[dict], key: str) -> str:
    """Sum of a metric that older result files (before 2026-10-18) do not have."""
    values = [r.get(key) for r in rows]
    if any(v is None for v in values):
        return "-"
    return str(int(sum(values)))


def summarize(rows: list[dict]) -> str:
    labels = list(dict.fromkeys(r["label"] for r in rows))
    out = [
        "| configuration | runs | converged (95% CI) | collision-free runs (95% CI) | collisions total | "
        "near-misses total | min separation [m] median [IQR] | final formation RMS [cm] median [IQR] | "
        "inter-copy divergence max [cm] median | time below d_s [pair-s] median | "
        "collisions with intact structure | structure lost (runs) |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for label in labels:
        rs = [r for r in rows if r["label"] == label]
        k = len(rs)
        out.append(
            f"| {label.replace('|', '/')} | {k} | {_pct(sum(r['converged'] for r in rs), k)} | "
            f"{_pct(sum(r['collisions'] == 0 for r in rs), k)} | {sum(r['collisions'] for r in rs)} | "
            f"{sum(r['near_misses'] for r in rs)} | {_quartiles([r['min_separation_m'] for r in rs])} | "
            f"{_quartiles([r['final_rms_m'] * 100 for r in rs if not r['diverged']])} | "
            f"{np.median([r['copy_divergence_max_m'] * 100 for r in rs]):.3g} | "
            f"{np.median([r['time_below_safety_s'] for r in rs]):.1f} | "
            f"{_count(rs, 'collisions_intact')} | "
            f"{sum(r.get('structure_lost_s') is not None for r in rs) if 'structure_lost_s' in rs[0] else '-'} |"
        )
    return "\n".join(out)


def estimate_wall_s(spec: RunSpec, workers: int) -> float:
    """Rough wall time [s] from WP3 timings (N = 6: ~0.36 s, N = 12: ~1.9 s per simulated s)."""
    _, dimension = resolve_structure(spec.case.structure)
    n = int(spec.case.structure.split(":")[1]) if ":" in spec.case.structure else 6
    factor = 0.013 * n * n * (1.6 if dimension.axis_count == 3 else 1.0)
    return factor * spec.case.duration_s / max(1, workers)


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

EXPERIMENTS = ("E1", "E2", "E3", "E4", "E5", "E6", "E7", "pilot", "tune", "S3", "S3b", "S3c", "S4", "S4b", "S4c", "S5", "F")
# Short experiments first, so results arrive early; E1 (the longest) last.
ALL_ORDER = ("pilot", "E6", "E3", "E4", "E5", "E7", "E2", "E1")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--experiment", required=True, choices=EXPERIMENTS + ("all",),
                        help="one experiment, or 'all' (runs " + ", ".join(ALL_ORDER) + " in that order)")
    parser.add_argument("--seeds", type=int, default=10, help="seeds 1..S per configuration")
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--out-dir", type=Path, default=RESULTS_DIR)
    parser.add_argument("--dry-run", action="store_true", help="list the runs and the time estimate only")
    parser.add_argument("--filter", default="", help="only labels containing this text")
    parser.add_argument(
        "--reuse-from", type=Path, default=None,
        help="results folder of an earlier campaign version: copy runs that the avoidance change "
             "cannot have affected (avoidance off, or no pair ever closer than --reuse-min-separation)",
    )
    parser.add_argument("--reuse-min-separation", type=float, default=None,
                        help="[m] reuse threshold (default 1.5 for --reuse-change avoidance, 0.95 for emergency)")
    parser.add_argument(
        "--reuse-change", choices=("avoidance", "emergency"), default="avoidance",
        help="what changed since the reused version: 'avoidance' (any avoidance term; a run is reused "
             "only if no pair came within d_s + margin) or 'emergency' (only the raw-range emergency push, "
             "which fires below 0.6 m raw range = at most ~0.91 m true with the -19 cm DW1000 bias and noise)",
    )
    args = parser.parse_args()

    names = ALL_ORDER if args.experiment == "all" else (args.experiment,)
    total_h = 0.0
    for name in names:
        total_h += run_experiment(name, args)
    if len(names) > 1:
        print(f"all experiments: estimated {total_h:.1f} h with {args.workers} workers"
              + ("" if args.dry_run else " (finished)"), flush=True)


def _reuse_rows(
    path: Path, specs: list[RunSpec], done: set, min_separation: float, emergency_only: bool = False
) -> list[dict]:
    """Rows of an earlier version that the collision-avoidance change cannot have changed.

    Avoidance acts only on pairs inside d_s (plus the uncertainty margin) or
    with a raw range below the emergency distance. A run with avoidance off,
    or whose true minimum separation stayed above ``min_separation`` (> d_s +
    margin), followed exactly the same trajectory, so its row is reused. The
    row keeps the case of its own version and is marked ``reused_from``.
    """
    if not path.exists():
        return []
    wanted = {s.run_id: s for s in specs if s.run_id not in done}
    out = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        spec = wanted.get(row["run_id"])
        if spec is None or row.get("failure"):
            continue
        if spec.case.collision_avoidance and not row["min_separation_m"] >= min_separation:
            continue
        if (not emergency_only and spec.case.collision_avoidance
                and spec.case.collision_safety_distance_m + 0.2 > min_separation):
            continue  # threshold too close to this run's d_s: rerun
        row = dict(row, reused_from=str(path.parent.name))
        out.append(row)
        wanted.pop(row["run_id"])
    return out


def run_experiment(name: str, args) -> float:
    """Run (or, with --dry-run, list) one experiment; returns its estimated hours."""
    specs = [
        s for s in experiment_specs(name, list(range(1, args.seeds + 1)), args.duration)
        if args.filter in s.label
    ]
    args.out_dir.mkdir(parents=True, exist_ok=True)
    log = args.out_dir / f"{name}.jsonl"
    done = set()
    rows: list[dict] = []
    if log.exists():
        for line in log.read_text(encoding="utf-8").splitlines():
            if line.strip():
                row = json.loads(line)
                done.add(row["run_id"])
                rows.append(row)
    if getattr(args, "reuse_from", None) is not None:
        emergency_only = args.reuse_change == "emergency"
        threshold = args.reuse_min_separation
        if threshold is None:
            threshold = 0.95 if emergency_only else 1.5
        reused = _reuse_rows(args.reuse_from / f"{name}.jsonl", specs, done, threshold, emergency_only)
        if reused:
            if not args.dry_run:          # a dry run only counts them
                with log.open("a", encoding="utf-8") as fh:
                    for row in reused:
                        fh.write(json.dumps(row, default=float) + "\n")
            rows += reused
            done |= {row["run_id"] for row in reused}
            print(f"{name}: {'would reuse' if args.dry_run else 'reused'} {len(reused)} unaffected runs "
                  f"from {args.reuse_from}", flush=True)
    todo = [s for s in specs if s.run_id not in done]
    estimate_h = sum(estimate_wall_s(s, args.workers) for s in todo) / 3600.0
    labels = len(dict.fromkeys(s.label for s in specs))
    print(f"{name}: {len(specs)} runs in {labels} configurations, {len(done)} already done, "
          f"{len(todo)} to run, estimated {estimate_h:.1f} h with {args.workers} workers", flush=True)
    if args.dry_run:
        return estimate_h

    started = time.time()
    failed = 0
    limit_math_threads(1)   # inherited by the spawned workers before they import NumPy
    context = multiprocessing.get_context("spawn")
    with ProcessPoolExecutor(max_workers=args.workers, mp_context=context, initializer=_worker_init) as pool, \
            log.open("a", encoding="utf-8") as fh:
        futures = {pool.submit(run_spec, s): s for s in todo}
        for count, future in enumerate(as_completed(futures), start=1):
            spec = futures[future]
            try:
                row = future.result()
            except Exception as exc:  # not written: a rerun retries this run
                failed += 1
                print(f"[{count}/{len(todo)}] {spec.label} seed {spec.case.seed}: ERROR {type(exc).__name__}: {exc}",
                      flush=True)
                continue
            fh.write(json.dumps(row, default=float) + "\n")
            fh.flush()
            rows.append(row)
            print(
                f"[{name} {count}/{len(todo)} {(time.time() - started) / 60:.1f} min] {row['label']} "
                f"seed {row['seed']}: {'converged' if row['converged'] else 'diverged' if row['diverged'] else 'not converged'}, "
                f"{row['final_rms_m'] * 100:.1f} cm, collisions {row['collisions']}, "
                f"min sep {row['min_separation_m']:.2f} m",
                flush=True,
            )
    table = summarize([r for r in rows if r["run_id"] in {s.run_id for s in specs}])
    (args.out_dir / f"{name}.md").write_text(
        f"# Campaign {name}\n\nSeeds 1-{args.seeds}, {args.duration:g} s. "
        f"Converged: final formation RMS (median of the last 20%) <= {CONVERGED_RMS_M * 100:g} cm. "
        f"Collision: cylinder overlap (r = 0.25 m, h = 0.1 m).\n\n{table}\n",
        encoding="utf-8",
    )
    print(table)
    if failed:
        print(f"{name}: {failed} runs failed with an error; run the same command again to retry them", flush=True)
    return estimate_h

if __name__ == "__main__":
    main()
