"""Diagnostic 2 (WP1 step 2): the EXISTING per-pair EKF back in the loop
with the relative-state guidance law (k_p = k_v = 1), one rung at a time.

Rungs (each adds one thing):

1. EKF with noise-free measurements
2. + range noise (0.04 m)
3. + barometer noise (0.08 m; only matters for the 3D pyramid)
4. + packet loss and latency (emulated here; the simulator has no
   per-message loss/latency model, only a whole-node communication mask)

The EKF code and its tuning are NOT changed: every rung uses the same EKF
configuration (R_range = 0.04 m, R_alt = sqrt(2) * 0.08 m, Q = 0.35 m/s^2);
only the TRUE sensor noise changes. Accelerometer noise is 0 on every rung.

Estimator ownership modes:

* ``shared`` -- stock simulator: the lower-index drone ``a`` owns the only
  filter of pair (a, b), fed by its own measurements, and BOTH endpoints
  read that one filter. Pair forces cancel by construction.
* ``split``  -- each endpoint runs its own copy of the (a, b) filter.
  Broadcast data (accelerometer, barometer) carry identical values to both
  copies; each drone does its own ranging (independent range noise) and
  has its own packet loss.
* ``swarm``  -- WP2 step 1: every drone runs its own copy of the swarm-level
  EKF (``simulator.estimation.swarm_ekf``), initialized from the COMMANDED
  formation (R3). All copies get the same broadcast values (own
  accelerometer/barometer of each drone, ranges measured by the lower-index
  initiator); on rung 4 each copy has its own loss and latency.
* ``swarm_true`` -- same, but initialized at the TRUE perturbed state like the
  per-pair filters (isolates the effect of the initialization).

WP2 step 2 (``--variants``, swarm modes only; ``step1`` reproduces step 1):

* ``imu`` -- realistic accelerometer on every rung (white noise + slowly
  varying bias, 100 Hz; see IMU_* below), swarm EKF with relative bias
  states and process noise from that model only (no 0.35 m/s^2).
* ``imu_dither`` -- + known per-drone horizontal dither (3 cm circles,
  0.5 + 0.04 k Hz), feed-forward with lag compensation; the guidance law
  reads the estimate minus the known dither.
* ``imu_dither_oc`` -- + observability-constrained updates along the common
  rotation (``SwarmEKFConfig.observability_constrained``).
* ``imu_dither_ocp`` / ``imu_ocp`` -- OC with the Jacobian projection only.

Run from the repository root:

    python -m simulator.experiments.ekf_ladder_diagnostic [--quick] [--check] [--attribution]
        [--modes shared split swarm swarm_true] [--variants step1 imu imu_dither imu_dither_oc]
        [--rungs 1 2 3 4] [--velocity-perturbation 0.5]
"""

from __future__ import annotations

import argparse
import json
import logging
import time
from types import SimpleNamespace
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import numpy as np

from simulator.config import (
    RangeBiasProfile,
    EkfBackend,
    EkfInitializationMode,
    EstimatorStructure,
    GuidanceBackend,
    GuidanceRuntimeBackend,
    GuidanceStateSource,
    SimulationConfig,
    SpatialDimension,
)
from simulator.control import LocalPairGuidanceInput, calculate_relative_pair_acceleration
from simulator.control.dither import FormationDither
from simulator.core.engine import SimulationEngine
from simulator.core.geometry import dynamic_range_bias
from simulator.core.runner import SimulationRunConfiguration
from simulator.core.simulation_runner import SimulationRunner
from simulator.core.structures import StructureType, get_structure
from simulator.core.vehicle_effects import VehicleEffects, VehicleEffectsConfig
from simulator.core.engine import effective_speed_coef
from simulator.estimation.relative_range_ekf import RelativeRangeEKF, RelativeRangeEKFConfig
from simulator.estimation.swarm_ekf import SwarmEKFConfig, build_replicated_swarm_ekfs
from simulator.experiments.oracle_controller_diagnostic import STRUCTURES, _formation_errors
from simulator.scenarios import prepare_simulation_inputs_for_scenario
from simulator.scenarios.models import InitialStateSpec, PointPlan, Scenario

# Realistic sensor levels (SensorConfig defaults) and the fixed EKF tuning.
RANGE_NOISE_STD = 0.04
BARO_NOISE_STD = 0.08
EKF_CFG = RelativeRangeEKFConfig(
    process_acceleration_std=0.35,
    measurement_range_std=RANGE_NOISE_STD,
    measurement_relative_altitude_std=float(np.sqrt(2.0) * BARO_NOISE_STD),
)
# Swarm EKF with the same tuning: one PAIR sees the per-pair process noise;
# initial std per drone = the perturbation applied to the true start.
SWARM_CFG = SwarmEKFConfig(
    process_acceleration_std=0.35,
    acceleration_noise_std=0.0,  # true accelerometer noise is 0 on every rung
    measurement_range_std=RANGE_NOISE_STD,
    barometer_noise_std=BARO_NOISE_STD,
    initial_position_std=1.0,
    initial_velocity_std=0.5,
)
# WP2 step 2: realistic accelerometer (per drone and axis, small-drone MEMS
# IMU in flight). White noise per 100 Hz sample (~500 ug/sqrt(Hz): datasheet
# density 70-200 ug/sqrt(Hz) raised for propeller vibration), turn-on bias
# residual after calibration (~5 mg, also covers ~0.3 deg of tilt error
# times g) and a bias random walk (bias instability scale).
IMU_RATE_HZ = 100.0
IMU_NOISE_STD = 0.05  # [m/s^2] per sample
IMU_BIAS_STD = 0.05  # [m/s^2]
IMU_BIAS_RANDOM_WALK = 1e-3  # [m/s^2/sqrt(s)]
DITHER_AMPLITUDE_M = 0.03
# Filter/feed variants (WP2 step 2); "step1" reproduces WP2 step 1.
VARIANTS = {
    "step1": dict(imu=False, dither=False, oc=False),
    "imu": dict(imu=True, dither=False, oc=False),
    "imu_dither": dict(imu=True, dither=True, oc=False),
    "imu_dither_oc": dict(imu=True, dither=True, oc=True),
    # OC with the Jacobian projection only (no transition change).
    "imu_dither_ocp": dict(imu=True, dither=True, oc="projection"),
    "imu_ocp": dict(imu=True, dither=False, oc="projection"),
}


GRAVITY = 9.80665


def tilt_bias_tuning(tilt_deg: float, time_constant_s: float) -> tuple[float, float]:
    """Extra horizontal bias (turn-on std, random walk) matching g * tilt.

    The tilt term is Gauss-Markov (std s, time constant tau); the filter's
    bias model is constant + random walk, so match the stationary std and the
    short-term intensity sqrt(2 s^2 / tau).
    """
    s = GRAVITY * np.radians(float(tilt_deg))
    return s, float(np.sqrt(2.0 * s * s / float(time_constant_s)))


def swarm_cfg_for(
    variant: str,
    initial_velocity_std: float = 0.5,
    *,
    tilt: tuple[float, float] | None = None,
    rotation_cap_deg: float = 0.0,
    tilt_gauss_markov: bool = True,
) -> SwarmEKFConfig:
    """Swarm EKF tuning of one variant (Q from the accelerometer model for imu*).

    ``tilt`` = (std deg, time constant s) to match the bias Q to; None = IMU only.
    ``tilt_gauss_markov``: model that extra bias as separate Gauss-Markov states
    (stationary std g * tilt, the tilt time constant) instead of a random walk.
    """
    v = VARIANTS[variant]
    if not v["imu"]:
        return SwarmEKFConfig(
            process_acceleration_std=0.35,
            acceleration_noise_std=0.0,
            measurement_range_std=RANGE_NOISE_STD,
            barometer_noise_std=BARO_NOISE_STD,
            initial_position_std=1.0,
            initial_velocity_std=initial_velocity_std,
        )
    extra_std, extra_walk = tilt_bias_tuning(*tilt) if tilt is not None else (0.0, 0.0)
    gm_tau = 0.0
    if tilt is not None and tilt_gauss_markov:
        extra_walk, gm_tau = 0.0, float(tilt[1])
    return SwarmEKFConfig(
        process_acceleration_std=0.0,
        acceleration_noise_std=IMU_NOISE_STD,
        acceleration_sample_period_s=1.0 / IMU_RATE_HZ,
        measurement_range_std=RANGE_NOISE_STD,
        barometer_noise_std=BARO_NOISE_STD,
        initial_position_std=1.0,
        initial_velocity_std=initial_velocity_std,
        estimate_acceleration_bias=True,
        acceleration_bias_std=IMU_BIAS_STD,
        acceleration_bias_random_walk=IMU_BIAS_RANDOM_WALK,
        horizontal_bias_extra_std=extra_std,
        horizontal_bias_extra_random_walk=extra_walk,
        horizontal_bias_time_constant_s=gm_tau,
        acceleration_sample_covers_elapsed_interval=True,
        observability_constrained=bool(v["oc"]),
        observability_constrained_transition=v["oc"] is True,
        rotation_std_cap_deg=float(rotation_cap_deg),
    )


SWARM_MODES = ("swarm", "swarm_true")
MODES = ("shared", "split") + SWARM_MODES
PACKET_LOSS = 0.10
LATENCY_S = 0.05

RUNGS = {
    1: dict(label="noise-free", range_std=0.0, baro_std=0.0, loss=0.0, latency_s=0.0),
    2: dict(label="+range noise", range_std=RANGE_NOISE_STD, baro_std=0.0, loss=0.0, latency_s=0.0),
    3: dict(label="+baro noise", range_std=RANGE_NOISE_STD, baro_std=BARO_NOISE_STD, loss=0.0, latency_s=0.0),
    4: dict(
        label="+loss/latency",
        range_std=RANGE_NOISE_STD,
        baro_std=BARO_NOISE_STD,
        loss=PACKET_LOSS,
        latency_s=LATENCY_S,
    ),
}
STEADY_WINDOW_S = 30.0  # EKF error statistics over the last 30 s
EARLY_WINDOW_S = (10.0, 20.0)  # ... and before any divergence (after settling)
DIVERGENCE_RMS_M = 0.5


@dataclass(frozen=True)
class Case:
    structure: str
    rung: int
    mode: str  # "shared" | "split" | "swarm" | "swarm_true"
    seed: int = 1
    duration_s: float = 60.0
    position_gain: float = 1.0
    velocity_gain: float = 1.0
    speed_coef: float = 0.25
    speed_coef_ref_neighbours: float = 0.0   # firmware app default 5
    position_perturbation_m: float = 1.0
    velocity_perturbation_mps: float = 0.5
    stock_estimator: bool = False  # True: engine's own estimator path (self-check)
    variant: str = "step1"  # WP2 step 2 filter/feed variant (VARIANTS)
    # WP2 step 3 (robustness; defaults reproduce step 2):
    dither_amplitude_m: float = DITHER_AMPLITUDE_M
    dither_base_hz: float = 0.5
    dither_step_hz: float = 0.04
    dither_stop_s: float | None = None  # dither switched off abruptly at this time
    tilt_deg: float = 0.0  # attitude-estimate error std per drone (roll, pitch)
    tilt_time_constant_s: float = 20.0
    tilt_tuned: bool = False  # filter bias Q matched to the tilt process
    tilt_physical: bool = False  # also apply the matching -g*tilt to the real drone
    rotation_cap_deg: float = 0.0  # SwarmEKFConfig.rotation_std_cap_deg
    # WP2 step 4 (defaults reproduce step 3):
    integral_gain: float = 0.0  # guidance k_i (runtime.guidance_integral_gain)
    integral_band_factor: float = 0.0  # runtime.guidance_integral_error_band_factor
    # Tuned tilt bias as Gauss-Markov states (default since WP2 step 5; False
    # = step-3 random walk, set explicitly by the step-3 groups).
    tilt_gauss_markov: bool = True
    # runtime.guidance_tilt_feedforward ("mean" | "drone1" | "off"); default
    # "mean" since WP2 step 6 (a no-op without Gauss-Markov tilt states).
    tilt_feedforward: str = "mean"
    max_speed_mps: float = 4.0  # runtime.max_speed (per-drone speed clamp)
    # runtime.speed_limit_reference: "formation" (WP2 step 6 evaluation
    # setting, set by its sweep group) never limits the swarm's common
    # motion; "absolute" reproduces steps 1-5.
    speed_limit_reference: str = "absolute"
    # Ranging protocol model (sensors.ranging_protocol; "ideal" reproduces
    # WP1-WP2). "interleaved" runs the frame-level protocol of the paper:
    # timing preset, one loss probability for every frame type and receiver
    # (beacon, poll, response, final, report; late final = 0), holdover.
    ranging_protocol: str = "ideal"
    ranging_timing: str = "firmware"
    ranging_frame_loss: float = 0.0
    ranging_holdover: bool = False
    ranging_responder_without_beacon: bool = False
    # Experiment campaign (docs/experiment_plan.md; defaults reproduce WP3 step 1):
    # formation size via the nearest-neighbour spacing (None = scale 12 as
    # before; structure may also be "ring:N" (2-D) or "layers:N" (3-D)),
    # UWB communication range (0 = unlimited), cycle-synchronous swarm EKF
    # (R4), and collision avoidance (R16).
    spacing_m: float | None = None
    ranging_max_range_m: float = 0.0
    ranging_range_soft_fraction: float = 1.0
    swarm_update_mode: str = "immediate"
    # runtime.swarm_imu_sharing: "ideal" (all samples at once) or "report" (R2)
    imu_sharing: str = "ideal"
    # Vehicle authority: runtime.max_acceleration (25 = no practical limit;
    # a Crazyflie at a 20 deg tilt limit has ~3.6 m/s^2).
    max_acceleration_mps2: float = 25.0
    # First-order acceleration lag of the vehicle [s] (runtime.acceleration_lag_tau).
    acceleration_lag_tau_s: float = 0.2
    # True accelerometer turn-on bias std per axis [m/s^2]; None = IMU_BIAS_STD.
    # (CrazySim BMI088: uniform +-20 mg, i.e. std ~0.11 m/s^2.) The filter's
    # tuning keeps IMU_BIAS_STD.
    true_acceleration_bias_std: float | None = None
    collision_avoidance: bool = False
    # body cylinder for collision counting (runtime.drone_radius_m; default 450 mm class)
    guidance_start_s: float = 0.0   # runtime.guidance_start_s (firmware pre-start hover)
    drone_radius_m: float = 0.25
    drone_half_height_m: float = 0.10
    collision_min_distance_m: float = 0.6
    collision_safety_distance_m: float = 1.2
    collision_gain: float = 0.15
    collision_uncertainty_sigmas: float = 2.0
    collision_max_uncertainty_margin_m: float = 0.0
    collision_emergency_distance_m: float = 0.6
    collision_max_acceleration: float = 3.0
    collision_damping: float = 3.0
    collision_freeze_integral: bool = True
    collision_profile: str = "barrier"
    collision_emergency_acceleration: float = 3.0
    collision_tangential: float = 1.5
    collision_share_among_neighbours: bool = True
    # Zero-collision measures (step 3, 2026-10-18; defaults off = campaign v5):
    # braking condition, lost-link behaviour, silent radio stops IMU sharing.
    collision_braking_deceleration: float = 0.0
    collision_braking_latency_s: float = 0.0
    collision_braking_gain: float = 4.0
    collision_braking_max_acceleration: float = 3.0
    collision_braking_priority: bool = False
    formation_max_acceleration: float = 0.0
    formation_error_saturation_m: float = 0.0
    lost_link_timeout_s: float = 0.0
    member_timeout_s: float = 0.0
    silent_radio_blocks_imu_sharing: bool = False
    # False: recompute the command every control period from the copy's
    # estimate (see runtime.guidance_requires_fresh_pairs).
    guidance_requires_fresh_pairs: bool = True
    rejoin_state_transfer_after_s: float = 0.0
    isolated_hold_course: bool = False
    # Range realism overrides (None/"none"/0 keep the rung's values): noise std
    # of the residual after calibration (also the filter's sigma_r), the
    # distance-dependent DW1000 bias profile left uncorrected, and a per-node
    # antenna-delay residual std.
    range_noise_std: float | None = None
    range_bias_profile: str = "none"
    node_bias_std: float = 0.0
    # Physical link model (sensors.ranging_link_model, uwb_link.py): received
    # power -> frame loss, noise, APS011 bias, outliers. ranging_frame_loss
    # then models the distance-independent implementation loss. The values
    # below are the nominal ones of the literature review (2026-10-18).
    # Ranged pairs: "all" or "rigid" nearest-neighbour subset (sensors.ranging_pairs).
    ranging_pairs: str = "all"
    ranging_min_neighbours: int = 2
    ranging_turnaround_s: float = 0.0008
    link_model: bool = False
    radio: str = "6m8_p128"
    tx_power_dbm: float = -14.3
    path_loss_1m_db: float = 50.5
    path_loss_exponent: float = 1.8
    shadowing_std_db: float = 2.0
    fading_std_db: float = 1.0
    deep_fade_probability: float = 0.0
    noise_floor_m: float = 0.025
    rsl_bias: str = "aps011"
    outlier_probability: float = 0.005
    # Sensor realism: manoeuvre tilt coupling, barometer offset per drone.
    attitude_accel_coupling: float = 0.0
    attitude_accel_time_constant_s: float = 2.0
    # Crazyflie complementary estimator (Mahony, slow gain): drift leak [s]
    true_tilt_leak_tau_s: float = 0.0
    barometer_offset_std: float = 0.0
    barometer_offset_random_walk: float = 0.0
    # Vehicle effects (simulator/core/vehicle_effects.py; defaults off).
    # Truth of the attitude (tilt) error, separate from the filter tuning
    # tilt_deg / tilt_time_constant_s (None = same as the tuning).
    true_tilt_deg: float | None = None
    true_tilt_time_constant_s: float | None = None
    # Tilt-error drift (residual gyro bias; CrazySim --no-pose ring hold seed 3:
    # up to 0.04 deg/s per axis): per-drone rate std [deg/s] and cap [deg].
    true_tilt_rate_std_dps: float = 0.0
    true_tilt_max_deg: float = 0.0
    true_tilt_reset_velocity_mps: float = 0.0   # attitude-filter reset bound (Crazyflie supervisor: 10)
    vehicle_glitch_on_reset: bool = True         # a reset also snaps the own height (vehicle effects)
    # Remedy (spin study step 2): the drone flags an attitude-filter reset in its
    # report and every copy adds this std [m/s^2] to its horizontal bias (0 = off).
    reset_flag_bias_std: float = 0.0
    # Remedy: widen the filter's tilt model at this time [s] (0 = never) to
    # tilt_widen_deg / tilt_widen_time_constant_s (start-up keeps tilt_deg).
    tilt_widen_at_s: float = 0.0
    tilt_widen_deg: float = 3.0
    tilt_widen_time_constant_s: float = 100.0
    vehicle_height_offset_std_m: float = 0.0
    vehicle_height_rebuild_tau_s: float = 20.0
    vehicle_glitch_rate_hz: float = 0.0
    vehicle_glitch_times: str = ""          # "drone@t;drone@t" (0-based drone)
    vehicle_glitch_natural_hz: float = 0.6
    vehicle_glitch_damping: float = 0.25
    vehicle_glitch_min_step_m: float = 0.0
    vehicle_kick_ratio: float = 0.0
    vehicle_thrust_coupling: bool = True


@dataclass
class CaseResult:
    case: Case
    n_points: int
    initial_rms_m: float
    final_rms_m: float
    max_rms_last_10s_m: float
    rms_growth_last_vs_prev_10s: float
    settling_time_s: float
    min_separation_m: float
    centroid_drift_m: float
    centroid_speed_final_mps: float
    vel_err_radial_rms_mps: float
    vel_err_tangential_rms_mps: float
    vel_err_tangential_max_mps: float
    bearing_err_rms_deg: float
    bearing_err_max_deg: float
    range_err_rms_m: float
    force_mismatch_rel_rms: float
    force_mismatch_rel_max: float
    time_to_rms_above_0p5_m_s: float
    early_rms_mean_m: float
    early_vel_err_radial_rms_mps: float
    early_vel_err_tangential_rms_mps: float
    early_bearing_err_rms_deg: float
    early_force_mismatch_rel_rms: float
    control_update_fraction: float
    # Consistency: mean NEES / dof of the pair state (r_ab, v_ab), 2d dof,
    # for every filter copy a guidance law reads.
    early_pair_nees_per_dof: float = float("nan")
    late_pair_nees_per_dof: float = float("nan")
    # Swarm only: full-state NEES / dof, inter-copy divergence, and the
    # estimated formation split into a common rotation and a shape residual.
    early_swarm_nees_per_dof: float = float("nan")
    late_swarm_nees_per_dof: float = float("nan")
    copy_divergence_max_m: float = float("nan")
    early_common_rotation_rms_deg: float = float("nan")
    late_common_rotation_rms_deg: float = float("nan")
    early_shape_residual_rms_m: float = float("nan")
    late_shape_residual_rms_m: float = float("nan")
    # WP2 step 2: rotation error of copy 0 and true spin rate at 0, 10, ..., 60 s
    # (spin = best-fit angular rate of the true formation about its centroid,
    # vertical axis), RMS spin 10-20 s / last 30 s, and the formation error
    # with the known dither removed (= raw without dither).
    rotation_deg_at: list = None
    spin_dps_at: list = None
    early_spin_rms_dps: float = float("nan")
    late_spin_rms_dps: float = float("nan")
    spin_max_dps: float = float("nan")
    early_rms_dedither_m: float = float("nan")
    final_rms_dedither_m: float = float("nan")
    # WP2 step 3: extra commanded acceleration from the dither feed-forward
    # (RMS over drones and the dithered time, horizontal norm), horizontal
    # relative-bias error of copy 0 vs the true b_k - b_0 (IMU bias + g tilt)
    # and the true value's RMS for scale (last 30 s), copy 0's own rotation std
    # at the marks, and how often the rotation cap fired (copy 0).
    dither_accel_rms_mps2: float = 0.0
    late_bias_err_rms_mps2: float = float("nan")
    late_true_bias_rms_mps2: float = float("nan")
    late_bias_nees_per_dof: float = float("nan")
    # Copy 0's NEES/dof without the finite-rotation curvature (curvature_free_nees).
    early_nees_curvature_free_per_dof: float = float("nan")
    late_nees_curvature_free_per_dof: float = float("nan")
    rotation_std_deg_at: list = None
    rotation_cap_activations: int = 0
    # WP2 step 4: steady formation offset = RMS over the last 30 s of the
    # formation error with the known dither removed.
    late_rms_dedither_m: float = float("nan")
    # WP2 step 5 (physical tilt only): horizontal disturbance left on each
    # drone, d_k = -g tilt_k + feedforward_k, split into the part common to
    # all drones (mean_k d_k: moves the centroid only) and the differential
    # part d_k - mean (drives the shape); RMS over the last 30 s, with the
    # same split of the raw -g tilt_k for scale. Centroid speed max and the
    # fraction of drone-steps at the speed clamp (runtime.max_speed).
    late_common_disturbance_rms_mps2: float = float("nan")
    late_raw_common_disturbance_rms_mps2: float = float("nan")
    late_diff_disturbance_rms_mps2: float = float("nan")
    late_raw_diff_disturbance_rms_mps2: float = float("nan")
    centroid_speed_max_mps: float = float("nan")
    speed_saturated_fraction: float = float("nan")
    verdict: str = ""
    failure: str = ""
    wall_time_s: float = 0.0


# ---------------------------------------------------------------------------
# Engine with a harness-side estimator feed (loss/latency, split ownership)
# ---------------------------------------------------------------------------


class LadderEngine(SimulationEngine):
    """SimulationEngine whose estimator feed is replaced by the harness.

    The EKF filters and the guidance law are the stock ones; only who feeds
    which filter copy with what (and when) is controlled here.
    """

    def ladder_setup(
        self,
        *,
        mode: str,
        rung: dict,
        mirror_filters: dict,
        seed: int,
        stock_estimator: bool,
    ) -> None:
        self._mode = mode
        self._rung = rung
        self._dither: FormationDither | None = None
        self._guidance_acc: dict[int, np.ndarray] = {}
        self.tilt_physical = False
        self.vehicle = None          # VehicleEffects (build_runner)
        self._vehicle_axes = 3
        self._vehicle_ratio = None
        self._vehicle_kick = None
        self._vehicle_glitch_on_reset = False
        self._resets_seen = 0
        self.reset_flag_bias_std = 0.0
        self.tilt_widen = None   # (time, std m/s^2, tau s)
        self.dither_accel_sq_sum = 0.0
        self.dither_accel_samples = 0
        self._mirror = mirror_filters  # (a, b) -> filter copy owned by b
        self._stock_estimator = stock_estimator
        self._range_rng = np.random.default_rng(20_000 + seed)
        self._link_rng = np.random.default_rng(30_000 + seed)
        self._raw: dict[int, object] = {}
        # receiver -> deque of (release_time, pair_key, kind, value)
        self._queues: dict[int, deque] = {i: deque() for i in range(len(self.points))}
        self._latency_steps = int(round(float(rung["latency_s"]) / float(self.cfg.runtime.dt)))
        self._step_index = 0
        self.control_attempts = 0
        self.control_updates = 0
        strategy = self.control_strategy
        original = strategy.compute_desired_acceleration

        def counted(point_index, point):
            self.control_attempts += 1
            out = original(point_index, point)
            if out is not None:
                self.control_updates += 1
            return out

        strategy.compute_desired_acceleration = counted

    def step(self):
        self._raw = {}
        vehicle = self.vehicle
        dt = float(self.cfg.runtime.dt)
        emulator = self.points[0].sensor_emulator
        resets = emulator.attitude_resets if emulator is not None else []
        for _, drone in resets[self._resets_seen:]:
            if vehicle is not None and self._vehicle_glitch_on_reset:
                vehicle.trigger(drone, self._step_index * dt)
            if self.reset_flag_bias_std > 0.0 and self.swarm_filters is not None:
                targets = list(self.swarm_filters)
                if getattr(self, "cycle_estimators", None) is not None:
                    targets += [c.shared for c in self.cycle_estimators]
                for f in {id(f): f for f in targets}.values():
                    f.inflate_horizontal_bias(int(drone), self.reset_flag_bias_std)
        self._resets_seen = len(resets)
        if self.tilt_widen is not None and self._step_index * dt >= self.tilt_widen[0]:
            _, std, tau = self.tilt_widen
            targets = list(self.swarm_filters or [])
            if getattr(self, "cycle_estimators", None) is not None:
                targets += [c.shared for c in self.cycle_estimators] + [c.control for c in self.cycle_estimators]
            for f in {id(f): f for f in targets}.values():
                f.retune_tilt(std, tau)
            self.tilt_widen = None
        if vehicle is not None:
            vehicle.advance(self._step_index * dt, dt)
            height, ratio, kick = vehicle.state()
            self._vehicle_ratio, self._vehicle_kick = ratio, kick
            for p in self.points:
                if p.sensor_emulator is not None:
                    p.sensor_emulator.tilt_report_scale = ratio
        out = super().step()
        if vehicle is not None and self._vehicle_axes == 2:
            # 2-D formation, 3-D world: each drone flies at its own height, so
            # the UWB ranges are slant ranges (metrics use the horizontal part).
            for i, p in enumerate(self.points):
                pos = np.asarray(p.position, dtype=float).copy()
                pos[2] = height[i]
                p.position = pos
        self._step_index += 1
        return out

    # -- dither (WP2 step 2) --------------------------------------------------
    def enable_dither(self, dither: FormationDither) -> None:
        self._dither = dither

    def _dither_time(self) -> float:
        return self._step_index * float(self.cfg.runtime.dt)

    def _dither_offset(self, pair_key):
        if self._dither is None:
            return None
        return self._dither.relative(
            pair_key[0], pair_key[1], self._dither_time(), self.cfg.spatial_dimension.axis_count
        )

    def _update_point_control(self, point_index, point):
        if self._dither is None and not self.tilt_physical and self.vehicle is None:
            return super()._update_point_control(point_index, point)
        # Guidance output is held between control updates; the feed-forward
        # dither (and the tilt disturbance) is added every step on top of it.
        held = self._guidance_acc.get(point_index)
        if held is not None:
            point.desired_acceleration = held.copy()
        super()._update_point_control(point_index, point)
        self._guidance_acc[point_index] = np.asarray(point.desired_acceleration, float).copy()
        out = self._guidance_acc[point_index].copy()
        if self._dither is not None:
            t_next = self._dither_time() + float(self.cfg.runtime.dt)
            ff = self._dither.feedforward(point_index, t_next, float(self.cfg.runtime.acceleration_lag_tau))
            out = out + ff
            stop = self._dither.stop_time_s
            if stop is None or t_next < stop:
                self.dither_accel_sq_sum += float(ff[:2] @ ff[:2])
                self.dither_accel_samples += 1
        if self.tilt_physical:
            # The attitude loop tracks the WRONG attitude: the real thrust is
            # tilted by -tilt, i.e. -g * tilt of horizontal acceleration
            # (the reported acceleration then reads roughly the command).
            tilt = self.points[0].sensor_emulator.attitude_error_of(point_index)
            if tilt is not None:
                out[:2] -= GRAVITY * tilt
        if self._vehicle_ratio is not None:
            # Thrust f != g during a height transient: the attitude loop's
            # horizontal acceleration scales with f/g; plus the coupled kick.
            out = out.copy()
            out[:2] = self._vehicle_ratio[point_index] * out[:2] + self._vehicle_kick[point_index]
        point.desired_acceleration = out

    # -- filters seen by guidance -------------------------------------------
    def _ekf_filters_for_point(self, point_index):
        if self._mode in SWARM_MODES and self._dither is not None:
            own = self.swarm_filters[point_index]
            out = {}
            for other in range(len(self.points)):
                if other != point_index:
                    key = (min(point_index, other), max(point_index, other))
                    out[key] = own.pair_view(*key, reference_offset=self._dither_offset(key))
            return out
        filters = super()._ekf_filters_for_point(point_index)
        if self._mode == "split":
            for pair_key in filters:
                if pair_key[1] == point_index:
                    filters[pair_key] = self._mirror[pair_key]
        return filters

    def filter_used_by(self, pair_key, point_index):
        if self._mode in SWARM_MODES:
            return self.swarm_filters[point_index].pair_view(
                *pair_key, reference_offset=self._dither_offset(pair_key)
            )
        if self._mode == "split" and point_index == pair_key[1]:
            return self._mirror[pair_key]
        return self.points[pair_key[0]].ekf_filters[pair_key]

    # -- swarm feed: per-copy loss and latency (rung 4) ---------------------------
    def _feed_swarm_copy(self, point_index, timestamp, *, accelerations, ranges, barometers):
        if self._rung["loss"] == 0.0 and self._latency_steps == 0:
            return super()._feed_swarm_copy(
                point_index,
                timestamp,
                accelerations=accelerations,
                ranges=ranges,
                barometers=barometers,
            )
        events = (
            [("acc", k, accelerations[k]) for k in sorted(accelerations)]
            + [("range", key, ranges[key]) for key in sorted(ranges)]
            + [("baro", k, barometers[k]) for k in sorted(barometers)]
        )
        if self._rung["loss"] > 0.0:
            keep = self._link_rng.random(len(events)) >= self._rung["loss"]
            events = [e for e, k in zip(events, keep) if k]
        queue = self._queues[point_index]
        for kind, key, value in events:
            queue.append((self._step_index + self._latency_steps, kind, key, value))
        due: dict[str, dict] = {"acc": {}, "range": {}, "baro": {}}
        while queue and queue[0][0] <= self._step_index:
            _, kind, key, value = queue.popleft()
            due[kind][key] = value
        return self.swarm_filters[point_index].apply_broadcast(
            timestamp,
            accelerations=due["acc"],
            ranges=due["range"],
            barometers=due["baro"],
        )

    # -- estimator feed -------------------------------------------------------
    def _update_point_estimator(self, point, measurements, updated_points):
        if self._stock_estimator:
            return super()._update_point_estimator(point, measurements, updated_points)
        r = int(point.index)
        self._raw[r] = measurements
        n = len(self.points)
        source = self._step_source_points
        t = float(point.sensor_emulator.time_s) - float(self.cfg.runtime.dt)

        events: list[tuple[tuple[int, int], str, float | np.ndarray]] = []
        for other in range(n):
            if other == r:
                continue
            a, b = min(r, other), max(r, other)
            if r == b and self._mode == "shared":
                continue  # stock: b runs no filter of its own
            raw_a = self._raw[a]  # broadcast values as generated at drone a
            acc = {m.measurement_id.source_index: m.value for m in raw_a.acceleration_measurements}
            if a in acc and b in acc:
                dim = self.cfg.spatial_dimension.axis_count
                events.append(((a, b), "acc", acc[b][:dim] - acc[a][:dim]))
            ranges = {
                m.measurement_id.target_index: m.value for m in raw_a.range_measurements
            }
            if b in ranges:
                if r == a:
                    events.append(((a, b), "range", float(ranges[b])))
                else:  # b's own ranging: independent noise
                    delta = np.asarray(source[b].position, float) - np.asarray(source[a].position, float)
                    dist = float(np.linalg.norm(delta))
                    noise = float(self._range_rng.normal(0.0, self._rung["range_std"]))
                    bias = dynamic_range_bias(dist, profile=self.cfg.sensors.range_bias_profile)
                    events.append(((a, b), "range", float(max(dist + bias + noise, 0.0))))
            baro = {m.measurement_id.source_index: m.value for m in raw_a.barometer_measurements}
            if a in baro and b in baro:
                events.append(((a, b), "baro", float(baro[b]) - float(baro[a])))

        # Packet loss (independent per receiver and message), then latency.
        if self._rung["loss"] > 0.0:
            keep = self._link_rng.random(len(events)) >= self._rung["loss"]
            events = [e for e, k in zip(events, keep) if k]
        queue = self._queues[r]
        for pair_key, kind, value in events:
            queue.append((self._step_index + self._latency_steps, pair_key, kind, value))
        due = []
        while queue and queue[0][0] <= self._step_index:
            due.append(queue.popleft())
        order = {"acc": 0, "range": 1, "baro": 2}
        due.sort(key=lambda e: (e[1], order[e[2]]))
        for _, pair_key, kind, value in due:
            filt = (
                self._mirror[pair_key]
                if (self._mode == "split" and r == pair_key[1])
                else point.ekf_filters[pair_key]
            )
            if kind == "acc":
                filt.predict(timestamp=t, control_relative_acceleration=value)
                readiness = "acceleration"
            elif kind == "range":
                filt.update(timestamp=t, measured_distance=value)
                readiness = "range"
            else:
                filt.update_relative_altitude(measured_relative_altitude=value, timestamp=t)
                readiness = "barometer"
            readers = pair_key if self._mode == "shared" else (r,)
            for idx in readers:
                self._mark_one(updated_points[idx], pair_key, readiness)

    def _mark_one(self, point, pair_key, kind):
        if kind == "acceleration":
            point.ekf_acceleration_ready_by_pair[pair_key] = True
        elif kind == "range":
            point.ekf_range_ready_by_pair[pair_key] = True
        else:
            point.ekf_barometer_ready_by_pair[pair_key] = True
        point.ekf_ready_by_pair[pair_key] = self._pair_measurements_ready(point, pair_key)


# ---------------------------------------------------------------------------
# Setup
# ---------------------------------------------------------------------------


def resolve_structure(name: str) -> tuple[StructureType, SpatialDimension]:
    """Harness structure name -> (structure, dimension).

    Predefined names of STRUCTURES, or "ring:N" (2-D regular polygon) and
    "layers:N" (3-D two staggered rings) for any swarm size.
    """
    if name in STRUCTURES:
        predefined, dimension = STRUCTURES[name]
        return StructureType.Predefined(predefined), dimension
    kind, _, count = name.partition(":")
    if kind == "ring" and count.isdigit():
        return StructureType.RegularPolygon(int(count)), SpatialDimension.TWO_D
    if kind == "layers" and count.isdigit():
        return StructureType.TwoLayer(int(count)), SpatialDimension.THREE_D
    raise ValueError(f"unknown structure {name!r}")


def nearest_neighbour_scale(structure: StructureType, spacing_m: float) -> float:
    """Scale factor that makes the smallest pair distance equal ``spacing_m``."""
    points = get_structure(structure, scale=1.0)
    n = points.shape[0]
    iu, ju = np.triu_indices(n, k=1)
    smallest = float(np.linalg.norm(points[ju] - points[iu], axis=1).min())
    return float(spacing_m) / smallest


def build_config(case: Case) -> SimulationConfig:
    structure, spatial_dimension = resolve_structure(case.structure)
    rung = RUNGS[case.rung]
    cfg = SimulationConfig(seed=case.seed)
    cfg.spatial_dimension = spatial_dimension
    cfg.logging.log_level = logging.WARNING
    cfg.visualization.plot = False
    cfg.structure.scale = (
        12.0 if case.spacing_m is None else nearest_neighbour_scale(structure, case.spacing_m)
    )
    cfg.runtime.dt = 0.01
    cfg.runtime.control_update_rate_hz = 10.0
    cfg.runtime.max_iterations = int(round(case.duration_s / cfg.runtime.dt))
    cfg.runtime.acceleration_lag_tau = float(case.acceleration_lag_tau_s)
    cfg.runtime.max_speed = case.max_speed_mps
    cfg.runtime.speed_limit_reference = case.speed_limit_reference
    cfg.runtime.max_acceleration = float(case.max_acceleration_mps2)
    cfg.runtime.ekf_backend = EkfBackend.PYTHON
    cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
    cfg.runtime.guidance_backend = GuidanceBackend.PYTHON
    cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.PYTHON
    cfg.runtime.guidance_state_source = GuidanceStateSource.EKF
    cfg.runtime.estimator_structure = (
        EstimatorStructure.SWARM if case.mode in SWARM_MODES else EstimatorStructure.PAIRWISE
    )
    cfg.runtime.speed_coef = case.speed_coef
    cfg.runtime.speed_coef_ref_neighbours = float(case.speed_coef_ref_neighbours)
    cfg.runtime.guidance_position_gain = case.position_gain
    cfg.runtime.guidance_velocity_gain = case.velocity_gain
    cfg.runtime.guidance_integral_gain = case.integral_gain
    cfg.runtime.guidance_integral_error_band_factor = float(case.integral_band_factor)
    cfg.runtime.guidance_tilt_feedforward = case.tilt_feedforward
    cfg.sensors.distance_noise_std = rung["range_std"]
    cfg.sensors.barometer_noise_std = rung["baro_std"]
    cfg.sensors.acceleration_sensor_noise_std = 0.0
    cfg.sensors.distance_bias_std = 0.0
    if VARIANTS[case.variant]["imu"]:
        # Realistic accelerometer on every rung (rung 1 = noise-free UWB/baro).
        cfg.sensors.acceleration_update_rate_hz = IMU_RATE_HZ
        cfg.sensors.acceleration_sensor_noise_std = IMU_NOISE_STD
        cfg.sensors.acceleration_bias_std = (
            IMU_BIAS_STD if case.true_acceleration_bias_std is None else float(case.true_acceleration_bias_std)
        )
        cfg.sensors.acceleration_bias_random_walk = IMU_BIAS_RANDOM_WALK
    cfg.sensors.attitude_error_std_deg = float(_true_tilt_deg(case))
    cfg.sensors.attitude_error_time_constant_s = float(
        case.tilt_time_constant_s if case.true_tilt_time_constant_s is None else case.true_tilt_time_constant_s
    )
    cfg.sensors.attitude_error_rate_std_deg_s = float(case.true_tilt_rate_std_dps)
    cfg.sensors.attitude_error_max_deg = float(case.true_tilt_max_deg)
    cfg.sensors.attitude_error_reset_velocity_mps = float(case.true_tilt_reset_velocity_mps)
    cfg.sensors.ranging_protocol = case.ranging_protocol
    cfg.sensors.ranging_timing = case.ranging_timing
    cfg.sensors.ranging_holdover = bool(case.ranging_holdover)
    cfg.sensors.ranging_responder_without_beacon = bool(case.ranging_responder_without_beacon)
    for name in ("beacon", "poll", "response", "final", "report"):
        setattr(cfg.sensors, f"ranging_loss_{name}", float(case.ranging_frame_loss))
    if case.range_noise_std is not None:
        cfg.sensors.distance_noise_std = float(case.range_noise_std)
    cfg.sensors.range_bias_profile = RangeBiasProfile(case.range_bias_profile)
    cfg.sensors.distance_bias_std = float(case.node_bias_std)
    cfg.sensors.ranging_max_range_m = float(case.ranging_max_range_m)
    cfg.sensors.ranging_range_soft_fraction = float(case.ranging_range_soft_fraction)
    cfg.sensors.ranging_link_model = bool(case.link_model)
    cfg.sensors.ranging_pairs = str(case.ranging_pairs)
    cfg.sensors.ranging_min_neighbours = int(case.ranging_min_neighbours)
    cfg.sensors.ranging_turnaround_s = float(case.ranging_turnaround_s)
    cfg.sensors.ranging_radio = str(case.radio)
    cfg.sensors.ranging_tx_power_dbm = float(case.tx_power_dbm)
    cfg.sensors.ranging_path_loss_1m_db = float(case.path_loss_1m_db)
    cfg.sensors.ranging_path_loss_exponent = float(case.path_loss_exponent)
    cfg.sensors.ranging_shadowing_std_db = float(case.shadowing_std_db)
    cfg.sensors.ranging_fading_std_db = float(case.fading_std_db)
    cfg.sensors.ranging_deep_fade_probability = float(case.deep_fade_probability)
    cfg.sensors.ranging_noise_floor_m = float(case.noise_floor_m)
    cfg.sensors.ranging_rsl_bias = str(case.rsl_bias)
    cfg.sensors.ranging_outlier_probability = float(case.outlier_probability)
    cfg.sensors.attitude_accel_coupling = float(case.attitude_accel_coupling)
    cfg.sensors.attitude_accel_time_constant_s = float(case.attitude_accel_time_constant_s)
    cfg.sensors.attitude_error_leak_time_constant_s = float(case.true_tilt_leak_tau_s)
    cfg.sensors.barometer_offset_std = float(case.barometer_offset_std)
    cfg.sensors.barometer_offset_random_walk = float(case.barometer_offset_random_walk)
    cfg.runtime.swarm_update_mode = case.swarm_update_mode
    cfg.runtime.swarm_imu_sharing = case.imu_sharing
    cfg.runtime.collision_avoidance = bool(case.collision_avoidance)
    cfg.runtime.drone_radius_m = float(case.drone_radius_m)
    cfg.runtime.guidance_start_s = float(case.guidance_start_s)
    cfg.runtime.drone_half_height_m = float(case.drone_half_height_m)
    cfg.runtime.collision_min_distance_m = float(case.collision_min_distance_m)
    cfg.runtime.collision_safety_distance_m = float(case.collision_safety_distance_m)
    cfg.runtime.collision_gain = float(case.collision_gain)
    cfg.runtime.collision_uncertainty_sigmas = float(case.collision_uncertainty_sigmas)
    cfg.runtime.collision_max_uncertainty_margin_m = float(case.collision_max_uncertainty_margin_m)
    cfg.runtime.collision_emergency_distance_m = float(case.collision_emergency_distance_m)
    cfg.runtime.collision_max_acceleration = float(case.collision_max_acceleration)
    cfg.runtime.collision_damping = float(case.collision_damping)
    cfg.runtime.collision_freeze_integral = bool(case.collision_freeze_integral)
    cfg.runtime.collision_profile = str(case.collision_profile)
    cfg.runtime.collision_emergency_acceleration = float(case.collision_emergency_acceleration)
    cfg.runtime.collision_tangential = float(case.collision_tangential)
    cfg.runtime.collision_share_among_neighbours = bool(case.collision_share_among_neighbours)
    cfg.runtime.collision_braking_deceleration = float(case.collision_braking_deceleration)
    cfg.runtime.collision_braking_latency_s = float(case.collision_braking_latency_s)
    cfg.runtime.collision_braking_gain = float(case.collision_braking_gain)
    cfg.runtime.collision_braking_max_acceleration = float(case.collision_braking_max_acceleration)
    cfg.runtime.collision_braking_priority = bool(case.collision_braking_priority)
    cfg.runtime.guidance_formation_max_acceleration = float(case.formation_max_acceleration)
    cfg.runtime.guidance_formation_error_saturation_m = float(case.formation_error_saturation_m)
    cfg.runtime.lost_link_timeout_s = float(case.lost_link_timeout_s)
    cfg.runtime.member_timeout_s = float(case.member_timeout_s)
    cfg.runtime.silent_radio_blocks_imu_sharing = bool(case.silent_radio_blocks_imu_sharing)
    cfg.runtime.guidance_requires_fresh_pairs = bool(case.guidance_requires_fresh_pairs)
    cfg.runtime.rejoin_state_transfer_after_s = float(case.rejoin_state_transfer_after_s)
    cfg.runtime.isolated_hold_course = bool(case.isolated_hold_course)
    return cfg


def _new_filter(cfg: SimulationConfig, rel_p: np.ndarray, rel_v: np.ndarray) -> RelativeRangeEKF:
    axes = cfg.spatial_dimension.axis_count
    return RelativeRangeEKF(
        initial_relative_position=rel_p[:axes].copy(),
        initial_relative_velocity=rel_v[:axes].copy(),
        spatial_dimension=axes,
        cfg=EKF_CFG,
        backend=EkfBackend.PYTHON,
        collect_diagnostics=False,
    )


def _with_range_std(swarm_cfg: SwarmEKFConfig, range_noise_std: float | None) -> SwarmEKFConfig:
    """Filter sigma_r = the simulated residual noise (floor 1 cm for quantization)."""
    if range_noise_std is None:
        return swarm_cfg
    return replace(swarm_cfg, measurement_range_std=max(float(range_noise_std), 0.01))


def build_runner(case: Case) -> tuple[SimulationRunner, LadderEngine]:
    cfg = build_config(case)
    structure, _ = resolve_structure(case.structure)
    scenario = Scenario(
        name=f"ekf_ladder_{case.structure.replace(':', '_')}",
        structure=structure,
        initialization=InitialStateSpec(mode="desired"),
        defaults=PointPlan(initial_mode="algorithm"),
    )
    inputs = prepare_simulation_inputs_for_scenario(
        SimulationRunConfiguration(cfg=cfg, scenario=scenario)
    )
    runner = SimulationRunner(inputs, compute_point_error=False, collect_ekf_diagnostics=False)
    engine = runner.engine
    # Same perturbation as the oracle diagnostic.
    axes = cfg.spatial_dimension.axis_count
    rng = np.random.default_rng(10_000 + case.seed)
    n = len(engine.points)
    dp = np.zeros((n, 3))
    dv = np.zeros((n, 3))
    dp[:, :axes] = rng.normal(0.0, case.position_perturbation_m, size=(n, axes))
    dv[:, :axes] = rng.normal(0.0, case.velocity_perturbation_mps, size=(n, axes))
    dp -= dp.mean(axis=0)
    dv -= dv.mean(axis=0)
    for point, dpi, dvi in zip(engine.points, dp, dv, strict=True):
        point.position = np.asarray(point.position, dtype=float) + dpi
        point.velocity = np.asarray(point.velocity, dtype=float) + dvi
    # Re-initialize every filter at the TRUE perturbed relative state with
    # the fixed EKF tuning (the stock builder would use the unperturbed one).
    mirror: dict[tuple[int, int], RelativeRangeEKF] = {}
    pts = engine.points
    for a in range(n):
        for b in range(a + 1, n):
            rel_p = np.asarray(pts[b].position, float) - np.asarray(pts[a].position, float)
            rel_v = np.asarray(pts[b].velocity, float) - np.asarray(pts[a].velocity, float)
            pts[a].ekf_filters[(a, b)] = _new_filter(cfg, rel_p, rel_v)
            mirror[(a, b)] = _new_filter(cfg, rel_p, rel_v)
    if case.mode in SWARM_MODES:
        # Fixed tuning on every rung (the runner's copies follow the true noise).
        if case.mode == "swarm":
            init_p = np.asarray(runner.simulation_inputs.targets.desired_points, float)
            init_v = None
        else:
            init_p = np.asarray([p.position for p in pts], float)
            init_v = np.asarray([p.velocity for p in pts], float)
        engine.swarm_filters = build_replicated_swarm_ekfs(
            n,
            initial_positions=init_p,
            initial_velocities=init_v,
            spatial_dimension=axes,
            cfg=_with_range_std(
                swarm_cfg_for(
                    case.variant,
                    case.velocity_perturbation_mps,
                    tilt=(case.tilt_deg, case.tilt_time_constant_s) if case.tilt_tuned else None,
                    rotation_cap_deg=case.rotation_cap_deg,
                    tilt_gauss_markov=case.tilt_gauss_markov,
                ),
                case.range_noise_std,
            ),
        )
        if case.imu_sharing == "report":
            # R2 report samples are held from the window start (firmware app).
            for f in engine.swarm_filters:
                f.cfg = replace(f.cfg, acceleration_sample_covers_elapsed_interval=False)
    engine.__class__ = LadderEngine
    engine.ladder_setup(
        mode=case.mode,
        rung=RUNGS[case.rung],
        mirror_filters=mirror,
        seed=case.seed,
        stock_estimator=case.stock_estimator,
    )
    if VARIANTS[case.variant]["dither"]:
        engine.enable_dither(
            FormationDither.spread(
                n,
                amplitude_m=case.dither_amplitude_m,
                base_frequency_hz=case.dither_base_hz,
                frequency_step_hz=case.dither_step_hz,
                stop_time_s=case.dither_stop_s,
            )
        )
    engine.tilt_physical = case.tilt_physical and (_true_tilt_deg(case) > 0.0 or case.true_tilt_rate_std_dps > 0.0)
    engine.reset_flag_bias_std = float(case.reset_flag_bias_std)
    if case.tilt_widen_at_s > 0.0:
        engine.tilt_widen = (float(case.tilt_widen_at_s), GRAVITY * np.radians(float(case.tilt_widen_deg)),
                             float(case.tilt_widen_time_constant_s))
    vehicle_cfg = vehicle_effects_config(case)
    if vehicle_cfg.enabled:
        engine.vehicle = VehicleEffects(vehicle_cfg, n, int(case.seed))
        engine._vehicle_axes = axes
        engine._vehicle_glitch_on_reset = bool(case.vehicle_glitch_on_reset)
    return runner, engine


def _true_tilt_deg(case: Case) -> float:
    return float(case.tilt_deg if case.true_tilt_deg is None else case.true_tilt_deg)


def vehicle_effects_config(case: Case) -> VehicleEffectsConfig:
    times = []
    for item in str(case.vehicle_glitch_times or "").replace(",", ";").split(";"):
        if item.strip():
            drone, t = item.split("@")
            times.append((int(drone), float(t)))
    return VehicleEffectsConfig(
        height_offset_std_m=float(case.vehicle_height_offset_std_m),
        height_rebuild_tau_s=float(case.vehicle_height_rebuild_tau_s),
        glitch_rate_hz=float(case.vehicle_glitch_rate_hz),
        glitch_times_s=tuple(times),
        glitch_natural_hz=float(case.vehicle_glitch_natural_hz),
        glitch_damping=float(case.vehicle_glitch_damping),
        glitch_min_step_m=float(case.vehicle_glitch_min_step_m),
        kick_ratio=float(case.vehicle_kick_ratio),
        thrust_coupling=bool(case.vehicle_thrust_coupling),
    )


def _spin_rate_dps(positions: np.ndarray, velocities: np.ndarray) -> float:
    """Best-fit angular rate of the formation about its centroid (vertical axis) [deg/s]."""
    r = positions[:, :2] - positions[:, :2].mean(axis=0)
    v = velocities[:, :2] - velocities[:, :2].mean(axis=0)
    cross = r[:, 0] * v[:, 1] - r[:, 1] * v[:, 0]
    return float(np.degrees(np.sum(cross) / max(float(np.sum(r * r)), 1e-12)))


def _pair_force(engine: LadderEngine, point_index: int, pair_key, rel_p, rel_v, targets) -> np.ndarray:
    """Force the stock guidance law puts on ``point_index`` from one pair."""
    cfg = engine.cfg
    n = len(engine.points)
    mask = np.zeros(n, dtype=bool)
    mask[list(pair_key)] = True
    gi = LocalPairGuidanceInput(
        point_index=point_index,
        dimension=3,
        spatial_dimension=cfg.spatial_dimension.axis_count,
        speed_coef=effective_speed_coef(cfg.runtime, n),
        current_velocity=np.zeros(3),
        dt=float(cfg.runtime.dt),
        desired_distances=targets[0][point_index],
        desired_relative_altitudes=targets[1][point_index],
        relative_altitude_weight=float(cfg.runtime.relative_altitude_weight),
        position_gain=float(cfg.runtime.guidance_position_gain),
        velocity_gain=float(cfg.runtime.guidance_velocity_gain),
        ekf_filters={},
        ekf_ready_by_pair={},
        communication_enabled=mask,
        oracle_relative_states={pair_key: (rel_p, rel_v)},
    )
    return calculate_relative_pair_acceleration(gi)


def _pair_covariance(filt) -> np.ndarray:
    """Covariance of (r_ab, v_ab) from a per-pair filter or a swarm pair view."""
    if hasattr(filt, "covariance"):
        return np.asarray(filt.covariance, float)
    return np.asarray(filt._implementation._ekf.P, float)


def _bias_error(engine: LadderEngine, filt, axes: int) -> tuple[float, float, float]:
    """Relative-bias error of one copy vs the true b_k - b_0 (IMU bias + g tilt).

    Returns (mean squared horizontal error, mean squared horizontal true value,
    NEES/dof of the full bias block).
    """
    emulator = engine.points[0].sensor_emulator  # samples every drone
    n = filt.n_points
    true = np.zeros((n, axes))
    for j in range(n):
        b = emulator.acceleration_bias_of(j)
        if b is not None:
            true[j] = np.asarray(b, float)[:axes]
        tilt = emulator.attitude_error_of(j)
        if tilt is not None:
            true[j, :2] += GRAVITY * tilt
    rel = (true[1:] - true[0]).ravel()
    err = filt.total_bias() - rel
    horizontal = np.tile(np.arange(axes) < 2, n - 1)
    nees = float(err @ np.linalg.solve(filt.total_bias_covariance(), err)) / err.size
    return float(np.mean(err[horizontal] ** 2)), float(np.mean(rel[horizontal] ** 2)), nees


def z_rotation_fit(est: np.ndarray, true: np.ndarray) -> float:
    """Angle theta [rad] of the rotation about z that best maps est (x, y) onto true."""
    cross = np.sum(est[:, 0] * true[:, 1] - est[:, 1] * true[:, 0])
    return float(np.arctan2(cross, np.sum(est[:, :2] * true[:, :2])))


def rotate_z(block: np.ndarray, theta: float, m: int, d: int) -> np.ndarray:
    """Rotate the (m, d) stacked vectors of ``block`` by ``theta`` about z."""
    v = block.reshape(m, d).copy()
    c, s = np.cos(theta), np.sin(theta)
    v[:, 0], v[:, 1] = c * v[:, 0] - s * v[:, 1], s * v[:, 0] + c * v[:, 1]
    return v.ravel()


def curvature_free_nees(filt, positions: np.ndarray, velocities: np.ndarray) -> float:
    """Position/velocity NEES/dof without the curvature of a finite common rotation.

    The plain NEES uses x_hat - x. For a common rotation error theta of the
    formation (about z) that difference also contains the radial term
    (cos theta - 1) r, which lies along the range directions the filter knows
    to centimetres, so the plain NEES explodes for rotation errors of ~10 deg
    even when the filter is consistent. Here the truth is rotated by -theta
    onto the estimate, and only the LINEAR rotation along the filter's own
    loose direction, theta n(x_hat), is put back.
    """
    h, m, d = filt._half, filt._m, filt.spatial_dimension
    truth = filt.true_state_vector(positions, velocities)
    theta = z_rotation_fit(filt.x[:h].reshape(m, d), truth[:h].reshape(m, d))
    truth_in_est = np.concatenate([rotate_z(truth[:h], -theta, m, d), rotate_z(truth[h:], -theta, m, d)])
    e = filt.x[: 2 * h] - truth_in_est - theta * filt.rotation_generator()[: 2 * h]
    return float(e @ np.linalg.solve(filt.P[: 2 * h, : 2 * h], e)) / (2 * h)


def _rotation_and_shape(est: np.ndarray, true: np.ndarray) -> tuple[float, float]:
    """Best-fit proper rotation (Kabsch, about drone 1) of the estimated
    relative positions onto the true ones: (angle [deg], RMS residual [m])."""
    h = est.T @ true
    u, _, vt = np.linalg.svd(h)
    sign = np.ones(h.shape[0])
    sign[-1] = np.sign(np.linalg.det(vt.T @ u.T))
    rot = vt.T @ np.diag(sign) @ u.T  # true ~= est @ rot.T
    if rot.shape[0] == 2:
        angle = np.arctan2(rot[1, 0], rot[0, 0])
    else:
        angle = np.arccos(np.clip(0.5 * (np.trace(rot) - 1.0), -1.0, 1.0))
    residual = true - est @ rot.T
    return float(np.degrees(abs(angle))), float(np.sqrt(np.mean(residual**2)))


# ---------------------------------------------------------------------------
# Run one case
# ---------------------------------------------------------------------------


def run_case(case: Case) -> CaseResult:
    started = time.perf_counter()
    runner, engine = build_runner(case)
    cfg = engine.cfg
    targets_obj = runner.simulation_inputs.targets
    desired_distances = np.asarray(targets_obj.desired_distances, dtype=float)
    desired_alt = np.asarray(targets_obj.desired_relative_altitudes, dtype=float)
    targets = (desired_distances, desired_alt)
    three_d = cfg.spatial_dimension is SpatialDimension.THREE_D
    axes = cfg.spatial_dimension.axis_count
    n = len(engine.points)
    pairs = [(a, b) for a in range(n) for b in range(a + 1, n)]
    dt = float(cfg.runtime.dt)
    sample_every = int(round(1.0 / (dt * float(cfg.runtime.control_update_rate_hz))))

    positions = [np.asarray([p.position for p in engine.points], dtype=float)]
    final_velocities = np.asarray([p.velocity for p in engine.points], dtype=float)
    samples = []  # (t, v_rad, v_tan, bearing_deg, range_err, pair NEES/dof) per filter copy
    swarm_samples = []  # (t, NEES/dof, copy divergence, rotation deg, shape residual m)
    # Sample steps for the time series (the last one is the last sampled step).
    last_sample = (int(cfg.runtime.max_iterations) - 1) // sample_every * sample_every
    marks = {
        min(int(round(m / dt)), last_sample): m for m in np.arange(0.0, case.duration_s + 1e-9, 10.0)
    }
    rotation_at: dict[float, float] = {}
    rotation_std_at: dict[float, float] = {}
    bias_samples = []  # (t, horizontal bias error^2 mean, true^2 mean, bias NEES/dof)
    curvature_free = []  # (t, curvature-free NEES/dof of copy 0)
    spin_at: dict[float, float] = {}
    spin_samples = []  # (t, spin deg/s)
    dither = engine._dither
    dedither = [np.zeros_like(positions[0])] if dither is not None else None
    swarm = case.mode in SWARM_MODES
    mismatch = []  # (t, relative force mismatch) per pair
    disturbance_samples = []  # (t, common^2, raw common^2, diff^2 mean, raw diff^2 mean)
    centroid_speed_max = 0.0
    saturated_steps = 0
    max_speed = float(cfg.runtime.max_speed)
    failure = ""
    diverged = False
    for k in range(int(cfg.runtime.max_iterations)):
        try:
            points = engine.step()
        except Exception as exc:  # guidance refuses unusable estimates
            failure = f"{type(exc).__name__} @ {k * dt:.2f}s: {exc}"[:160]
            diverged = True
            break
        pos = np.asarray([p.position for p in points], dtype=float)
        positions.append(pos)
        final_velocities = np.asarray([p.velocity for p in points], dtype=float)
        centroid_speed_max = max(centroid_speed_max, float(np.linalg.norm(final_velocities.mean(axis=0))))
        limited = (
            final_velocities - final_velocities.mean(axis=0)
            if case.speed_limit_reference == "formation"
            else final_velocities
        )
        saturated_steps += int(np.sum(np.linalg.norm(limited, axis=1) >= max_speed - 1e-9))
        if dither is not None:
            t_now = (k + 1) * dt
            dedither.append(np.asarray([dither.derivatives(i, t_now)[0] for i in range(n)]))
        if k in marks:  # true state at the same instant as the estimate sample
            src_now = engine._step_source_points
            spin_at[marks[k]] = _spin_rate_dps(
                np.asarray([p.position for p in src_now], float),
                np.asarray([p.velocity for p in src_now], float),
            )
        if not np.all(np.isfinite(pos)) or np.max(np.abs(pos)) > 1e4:
            diverged = True
            break
        if k % sample_every != 0 or k == 0:
            continue
        try:
            src = engine._step_source_points  # states at the measurement time
            t = k * dt
            spin_samples.append(
                (
                    t,
                    _spin_rate_dps(
                        np.asarray([p.position for p in src], float),
                        np.asarray([p.velocity for p in src], float),
                    ),
                )
            )
            for a, b in pairs:
                r_true = (np.asarray(src[b].position, float) - np.asarray(src[a].position, float))[:axes]
                v_true = (np.asarray(src[b].velocity, float) - np.asarray(src[a].velocity, float))[:axes]
                dist = float(np.linalg.norm(r_true))
                u = r_true / dist
                copies = [a] if case.mode == "shared" else [a, b]
                est = {}
                for owner in copies:
                    filt = engine.filter_used_by((a, b), owner)
                    e = filt.estimate
                    r_hat = np.asarray(e.relative_position, float)
                    v_hat = np.asarray(e.relative_velocity, float)
                    est[owner] = (r_hat, v_hat)
                    v_err = v_hat - v_true
                    v_rad = float(v_err @ u)
                    v_tan = float(np.linalg.norm(v_err - v_rad * u))
                    cosang = float(np.clip(r_hat @ u / max(np.linalg.norm(r_hat), 1e-12), -1.0, 1.0))
                    err = np.concatenate([r_hat - r_true, v_err])
                    nees = float(err @ np.linalg.solve(_pair_covariance(filt), err)) / err.size
                    samples.append(
                        (t, v_rad, v_tan, np.degrees(np.arccos(cosang)), float(np.linalg.norm(r_hat)) - dist, nees)
                    )
                ra, va = est[a]
                rb, vb = est[b] if case.mode != "shared" else est[a]
                f_a = _pair_force(engine, a, (a, b), ra, va, targets)
                f_b = _pair_force(engine, b, (a, b), rb, vb, targets)
                scale = 0.5 * (np.linalg.norm(f_a) + np.linalg.norm(f_b))
                mismatch.append((t, float(np.linalg.norm(f_a + f_b)) / max(scale, 1e-9)))
            if engine.tilt_physical:
                emulator = engine.points[0].sensor_emulator
                raw = np.zeros((n, 2))
                for j in range(n):
                    tilt_j = emulator.attitude_error_of(j)
                    if tilt_j is not None:
                        raw[j] = -GRAVITY * np.asarray(tilt_j, float)
                left = raw + engine.tilt_feedforward_applied
                disturbance_samples.append(
                    (
                        t,
                        float(left.mean(axis=0) @ left.mean(axis=0)),
                        float(raw.mean(axis=0) @ raw.mean(axis=0)),
                        float(np.mean(np.sum((left - left.mean(axis=0)) ** 2, axis=1))),
                        float(np.mean(np.sum((raw - raw.mean(axis=0)) ** 2, axis=1))),
                    )
                )
            if swarm:
                true_p = np.asarray([p.position for p in src], float)
                true_v = np.asarray([p.velocity for p in src], float)
                ref = engine.swarm_filters[0]
                true_rel = (true_p[1:] - true_p[0])[:, :axes]
                if k in marks:
                    rotation_std_at[marks[k]] = ref.rotation_std_deg()
                if ref.estimates_bias:
                    bias_samples.append((t, *_bias_error(engine, ref, axes)))
                curvature_free.append((t, curvature_free_nees(ref, true_p, true_v)))
                for copy_index, filt in enumerate(engine.swarm_filters):
                    est_rel = filt.x[: ref._half].reshape(n - 1, axes)
                    angle, shape = _rotation_and_shape(est_rel, true_rel)
                    if copy_index == 0 and k in marks:
                        rotation_at[marks[k]] = angle
                    swarm_samples.append(
                        (
                            t,
                            filt.nees(true_p, true_v) / (2 * ref._half),
                            float(np.max(np.abs(filt.x[: ref._half] - ref.x[: ref._half]))),
                            angle,
                            shape,
                        )
                    )
        except (np.linalg.LinAlgError, FloatingPointError, ValueError, RuntimeError) as exc:
            # A filter covariance or state that went singular/non-finite (the
            # guidance rejects unusable states with RuntimeError): the run diverged.
            failure = f"{type(exc).__name__} in diagnostics @ {k * dt:.2f}s: {exc}"[:160]
            diverged = True
            break

    positions_arr = np.asarray(positions)
    rms, min_sep = _formation_errors(positions_arr, desired_distances, desired_alt, three_d)
    rms_dd = (
        _formation_errors(positions_arr - np.asarray(dedither), desired_distances, desired_alt, three_d)[0]
        if dither is not None
        else rms
    )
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

    s = np.asarray(samples) if samples else np.zeros((0, 6))
    t_end = len(positions) * dt
    steady = s[s[:, 0] >= t_end - STEADY_WINDOW_S] if s.size else s

    def _rms(x):
        return float(np.sqrt(np.mean(x**2))) if x.size else float("nan")

    m = np.asarray(mismatch) if mismatch else np.zeros((0, 2))
    m_steady = m[m[:, 0] >= t_end - STEADY_WINDOW_S] if m.size else m
    lo, hi = EARLY_WINDOW_S
    early = s[(s[:, 0] >= lo) & (s[:, 0] < hi)] if s.size else s
    m_early = m[(m[:, 0] >= lo) & (m[:, 0] < hi)] if m.size else m
    w = np.asarray(swarm_samples) if swarm_samples else np.zeros((0, 5))
    w_early = w[(w[:, 0] >= lo) & (w[:, 0] < hi)] if w.size else w
    w_late = w[w[:, 0] >= t_end - STEADY_WINDOW_S] if w.size else w
    bs = np.asarray(bias_samples) if bias_samples else np.zeros((0, 4))
    bs_late = bs[bs[:, 0] >= t_end - STEADY_WINDOW_S] if bs.size else bs
    ds = np.asarray(disturbance_samples) if disturbance_samples else np.zeros((0, 5))
    ds_late = ds[ds[:, 0] >= t_end - STEADY_WINDOW_S] if ds.size else ds

    def _root_mean(column: int) -> float:
        return float(np.sqrt(np.mean(ds_late[:, column]))) if ds_late.size else float("nan")

    cf = np.asarray(curvature_free) if curvature_free else np.zeros((0, 2))
    cf_early = cf[(cf[:, 0] >= EARLY_WINDOW_S[0]) & (cf[:, 0] < EARLY_WINDOW_S[1])] if cf.size else cf
    cf_late = cf[cf[:, 0] >= t_end - STEADY_WINDOW_S] if cf.size else cf

    def _mean(x):
        return float(np.mean(x)) if x.size else float("nan")

    rms_t = np.arange(rms.size) * dt
    early_rms = rms[(rms_t >= lo) & (rms_t < hi)]
    # First re-crossing of DIVERGENCE_RMS_M after the initial transient.
    below = np.flatnonzero(rms <= DIVERGENCE_RMS_M)
    above_div = (
        np.flatnonzero(rms[below[0]:] > DIVERGENCE_RMS_M) + below[0]
        if below.size
        else np.zeros(0, dtype=int)
    )
    t_div = float(above_div[0] * dt) if above_div.size else float("inf")

    final_rms = float(rms[-1])
    # Verdict on the formation the controller regulates (dither removed).
    final_dd = float(rms_dd[-1])
    steady_dd = rms_dd[-int(round(STEADY_WINDOW_S / dt)) :]
    late_dd = float(np.sqrt(np.mean(steady_dd**2)))
    last_dd = rms_dd[-window:]
    prev_dd = rms_dd[-2 * window : -window] if rms_dd.size >= 2 * window else rms_dd[:window]
    growth_dd = float(np.sqrt(np.mean(last_dd**2)) / max(np.sqrt(np.mean(prev_dd**2)), 1e-12))
    sp = np.asarray(spin_samples) if spin_samples else np.zeros((0, 2))
    sp_early = sp[(sp[:, 0] >= lo) & (sp[:, 0] < hi)] if sp.size else sp
    sp_late = sp[sp[:, 0] >= t_end - STEADY_WINDOW_S] if sp.size else sp
    if diverged or not np.isfinite(final_dd) or final_dd > 2.0 * rms_dd[0] or min_sep.min() < 0.3:
        verdict = "UNSTABLE"
    elif final_dd <= threshold and growth_dd < 1.0:
        verdict = "converged"
    elif growth_dd >= 0.98:
        verdict = "oscillating"
    else:
        verdict = "slow"
    return CaseResult(
        case=case,
        n_points=n,
        initial_rms_m=float(rms[0]),
        final_rms_m=final_rms,
        max_rms_last_10s_m=float(np.max(last)),
        rms_growth_last_vs_prev_10s=growth,
        settling_time_s=settling,
        min_separation_m=float(min_sep.min()),
        centroid_drift_m=centroid_drift,
        centroid_speed_final_mps=float(np.linalg.norm(final_velocities.mean(axis=0))),
        vel_err_radial_rms_mps=_rms(steady[:, 1]) if steady.size else float("nan"),
        vel_err_tangential_rms_mps=_rms(steady[:, 2]) if steady.size else float("nan"),
        vel_err_tangential_max_mps=float(np.max(s[:, 2])) if s.size else float("nan"),
        bearing_err_rms_deg=_rms(steady[:, 3]) if steady.size else float("nan"),
        bearing_err_max_deg=float(np.max(s[:, 3])) if s.size else float("nan"),
        range_err_rms_m=_rms(steady[:, 4]) if steady.size else float("nan"),
        force_mismatch_rel_rms=_rms(m_steady[:, 1]) if m_steady.size else float("nan"),
        force_mismatch_rel_max=float(np.max(m[:, 1])) if m.size else float("nan"),
        time_to_rms_above_0p5_m_s=t_div,
        early_rms_mean_m=float(np.mean(early_rms)) if early_rms.size else float("nan"),
        early_vel_err_radial_rms_mps=_rms(early[:, 1]) if early.size else float("nan"),
        early_vel_err_tangential_rms_mps=_rms(early[:, 2]) if early.size else float("nan"),
        early_bearing_err_rms_deg=_rms(early[:, 3]) if early.size else float("nan"),
        early_force_mismatch_rel_rms=_rms(m_early[:, 1]) if m_early.size else float("nan"),
        control_update_fraction=engine.control_updates / max(engine.control_attempts, 1),
        early_pair_nees_per_dof=_mean(early[:, 5]) if early.size else float("nan"),
        late_pair_nees_per_dof=_mean(steady[:, 5]) if steady.size else float("nan"),
        early_swarm_nees_per_dof=_mean(w_early[:, 1]) if w_early.size else float("nan"),
        late_swarm_nees_per_dof=_mean(w_late[:, 1]) if w_late.size else float("nan"),
        copy_divergence_max_m=float(np.max(w[:, 2])) if w.size else float("nan"),
        early_common_rotation_rms_deg=_rms(w_early[:, 3]) if w_early.size else float("nan"),
        late_common_rotation_rms_deg=_rms(w_late[:, 3]) if w_late.size else float("nan"),
        early_shape_residual_rms_m=_rms(w_early[:, 4]) if w_early.size else float("nan"),
        late_shape_residual_rms_m=_rms(w_late[:, 4]) if w_late.size else float("nan"),
        rotation_deg_at=[rotation_at.get(m, float("nan")) for m in sorted(marks.values())],
        spin_dps_at=[spin_at.get(m, 0.0 if m == 0.0 else float("nan")) for m in sorted(marks.values())],
        early_spin_rms_dps=_rms(sp_early[:, 1]) if sp_early.size else float("nan"),
        late_spin_rms_dps=_rms(sp_late[:, 1]) if sp_late.size else float("nan"),
        spin_max_dps=float(np.max(np.abs(sp[:, 1]))) if sp.size else float("nan"),
        early_rms_dedither_m=float(np.mean(rms_dd[(rms_t >= lo) & (rms_t < hi)])),
        final_rms_dedither_m=final_dd,
        dither_accel_rms_mps2=float(
            np.sqrt(engine.dither_accel_sq_sum / max(engine.dither_accel_samples, 1))
        ),
        late_bias_err_rms_mps2=float(np.sqrt(np.mean(bs_late[:, 1]))) if bs_late.size else float("nan"),
        late_true_bias_rms_mps2=float(np.sqrt(np.mean(bs_late[:, 2]))) if bs_late.size else float("nan"),
        late_bias_nees_per_dof=_mean(bs_late[:, 3]) if bs_late.size else float("nan"),
        early_nees_curvature_free_per_dof=_mean(cf_early[:, 1]) if cf_early.size else float("nan"),
        late_nees_curvature_free_per_dof=_mean(cf_late[:, 1]) if cf_late.size else float("nan"),
        rotation_std_deg_at=[rotation_std_at.get(m, float("nan")) for m in sorted(marks.values())],
        rotation_cap_activations=(
            int(engine.swarm_filters[0].rotation_cap_activations) if swarm else 0
        ),
        late_rms_dedither_m=late_dd,
        late_common_disturbance_rms_mps2=_root_mean(1),
        late_raw_common_disturbance_rms_mps2=_root_mean(2),
        late_diff_disturbance_rms_mps2=_root_mean(3),
        late_raw_diff_disturbance_rms_mps2=_root_mean(4),
        centroid_speed_max_mps=centroid_speed_max,
        speed_saturated_fraction=saturated_steps / max(n * (len(positions) - 1), 1),
        verdict=verdict,
        failure=failure,
        wall_time_s=time.perf_counter() - started,
    )


# ---------------------------------------------------------------------------
# Self-check: harness feed in shared mode == stock engine estimator
# ---------------------------------------------------------------------------


def self_check() -> None:
    for structure, rung in (("hexagon_2d", 2), ("pyramid_3d", 3)):
        traj = []
        for stock in (True, False):
            case = Case(structure, rung, "shared", duration_s=5.0, stock_estimator=stock)
            runner, engine = build_runner(case)
            out = []
            for _ in range(int(cfg_steps(case))):
                pts = engine.step()
                out.append(np.asarray([p.position for p in pts]))
            traj.append(np.asarray(out))
        diff = float(np.max(np.abs(traj[0] - traj[1])))
        print(f"self-check {structure} rung {rung}: max |stock - harness| = {diff:.3e}")
        if diff > 1e-9:
            raise SystemExit("harness estimator feed does not reproduce the stock engine")
    # Guidance per-pair force decomposition sums to the stock per-drone command.
    case = Case("hexagram_2d", 1, "shared", duration_s=1.0)
    runner, engine = build_runner(case)
    for _ in range(10):
        engine.step()
    targets = (
        np.asarray(runner.simulation_inputs.targets.desired_distances, float),
        np.asarray(runner.simulation_inputs.targets.desired_relative_altitudes, float),
    )
    i = 3
    total = np.zeros(3)
    states = {}
    for j in range(len(engine.points)):
        if j == i:
            continue
        key = (min(i, j), max(i, j))
        e = engine.filter_used_by(key, i).estimate
        rp, rv = np.asarray(e.relative_position, float), np.asarray(e.relative_velocity, float)
        states[key] = (rp, rv)
        total += _pair_force(engine, i, key, rp, rv, targets)
    gi = LocalPairGuidanceInput(
        point_index=i, dimension=3, spatial_dimension=2, speed_coef=0.25,
        current_velocity=np.zeros(3), dt=0.01, desired_distances=targets[0][i],
        desired_relative_altitudes=targets[1][i], ekf_filters={}, ekf_ready_by_pair={},
        oracle_relative_states=states,
    )
    full = calculate_relative_pair_acceleration(gi)
    print(f"self-check pair-force decomposition: max diff = {np.max(np.abs(full - total)):.3e}")


# ---------------------------------------------------------------------------
# Attribution: which part of the EKF estimate breaks the loop (rung 2, shared)
# ---------------------------------------------------------------------------

ATTRIBUTION_VARIANTS = (
    "ekf position + ekf velocity",
    "ekf position + TRUE velocity",
    "ekf bearing + TRUE range + TRUE velocity",
    "TRUE position + ekf velocity",
)


def run_attribution(job: tuple[str, int, str]) -> tuple[str, int, str, float, float]:
    """Run rung 2 (shared) with guidance fed a mix of EKF and true states.

    The EKF filters run exactly as in the ladder; only what the guidance law
    reads is replaced. Returns (structure, seed, variant, mean RMS 10-20 s,
    RMS at 60 s).
    """
    structure, seed, variant = job
    runner, engine = build_runner(Case(structure, 2, "shared", seed=seed))
    axes = engine.cfg.spatial_dimension.axis_count
    stock = engine._ekf_filters_for_point

    def mixed(point_index):
        src = engine._step_source_points
        out = {}
        for (a, b), filt in stock(point_index).items():
            e = filt.estimate
            r = np.asarray(e.relative_position, float)
            v = np.asarray(e.relative_velocity, float)
            r_true = (np.asarray(src[b].position, float) - np.asarray(src[a].position, float))[:axes]
            v_true = (np.asarray(src[b].velocity, float) - np.asarray(src[a].velocity, float))[:axes]
            if variant == ATTRIBUTION_VARIANTS[1]:
                v = v_true
            elif variant == ATTRIBUTION_VARIANTS[2]:
                r = r / np.linalg.norm(r) * np.linalg.norm(r_true)
                v = v_true
            elif variant == ATTRIBUTION_VARIANTS[3]:
                r = r_true
            out[(a, b)] = SimpleNamespace(
                cfg=filt.cfg,
                estimate=SimpleNamespace(
                    relative_position=r,
                    relative_velocity=v,
                    estimated_distance=float(np.linalg.norm(r)),
                ),
            )
        return out

    engine._ekf_filters_for_point = mixed
    targets = runner.simulation_inputs.targets
    positions = [np.asarray([p.position for p in engine.points], dtype=float)]
    for _ in range(int(engine.cfg.runtime.max_iterations)):
        positions.append(np.asarray([p.position for p in engine.step()], dtype=float))
    rms, _ = _formation_errors(
        np.asarray(positions),
        np.asarray(targets.desired_distances, float),
        np.asarray(targets.desired_relative_altitudes, float),
        axes == 3,
    )
    dt = float(engine.cfg.runtime.dt)
    lo, hi = (int(round(x / dt)) for x in EARLY_WINDOW_S)
    return structure, seed, variant, float(np.mean(rms[lo:hi])), float(rms[-1])


def format_attribution(rows: list[tuple[str, int, str, float, float]]) -> str:
    out = [
        "Attribution (rung 2 range noise, shared, 60 s): guidance fed a mix of EKF and true states",
        "",
        "| structure | seed | guidance input | mean RMS 10-20 s [m] | RMS_end [m] |",
        "|---|---|---|---|---|",
    ]
    for structure, seed, variant, early, end in rows:
        out.append(f"| {structure} | {seed} | {variant} | {early:.3g} | {end:.3g} |")
    return "\n".join(out)


def cfg_steps(case: Case) -> int:
    return int(round(case.duration_s / 0.01))


# ---------------------------------------------------------------------------
# Sweep and report
# ---------------------------------------------------------------------------


def sweep_cases(
    quick: bool,
    modes: tuple[str, ...] = ("shared", "split"),
    variants: tuple[str, ...] = ("step1",),
    rungs: tuple[int, ...] = tuple(RUNGS),
    velocity_perturbation_mps: float = 0.5,
) -> list[Case]:
    seeds = [1] if quick else [1, 2]
    duration = 20.0 if quick else 60.0
    cases = []
    for variant in variants:
        for structure in ("hexagon_2d", "hexagram_2d", "pyramid_3d"):
            for rung in rungs:
                for mode in modes:
                    for seed in seeds:
                        cases.append(
                            Case(
                                structure,
                                rung,
                                mode,
                                seed=seed,
                                duration_s=duration,
                                velocity_perturbation_mps=velocity_perturbation_mps,
                                variant=variant,
                            )
                        )
    return cases


def format_rotation_table(results: list[CaseResult]) -> str:
    """WP2 step 2 summary: rotation error and spin over time, NEES, force mismatch."""
    marks = "/".join(f"{m:g}" for m in range(10, 61, 10))
    out = [
        "",
        "Rotation observability (WP2 step 2). Formation RMS with the known dither removed "
        "(= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate "
        f"vs truth at {marks} s; spin = best-fit angular rate of the TRUE formation about its "
        "centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; "
        "mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:",
        "",
        "| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | "
        f"rotation [deg] @{marks} s | spin [deg/s] @{marks} s | spin RMS early / late [deg/s] | "
        "NEES/dof early / late | mismatch early / late |",
        "|" + "---|" * 13,
    ]
    for r in results:
        c = r.case
        rot = "/".join(_fmt(x, ".1f") for x in (r.rotation_deg_at or [])[1:])
        spin = "/".join(_fmt(x, ".2f") for x in (r.spin_dps_at or [])[1:])
        out.append(
            f"| {c.variant} | {c.velocity_perturbation_mps:g} | {c.structure} | {c.rung} {RUNGS[c.rung]['label']} | "
            f"{c.seed} | {r.verdict} | {_fmt(r.early_rms_dedither_m)} | {_fmt(r.final_rms_dedither_m)} | "
            f"{rot} | {spin} | {_fmt(r.early_spin_rms_dps)} / {_fmt(r.late_spin_rms_dps)} | "
            f"{_fmt(r.early_swarm_nees_per_dof)} / {_fmt(r.late_swarm_nees_per_dof)} | "
            f"{_fmt(r.early_force_mismatch_rel_rms)} / {_fmt(r.force_mismatch_rel_rms)} |"
        )
    return "\n".join(out)


def _fmt(value: float, spec: str = ".3g") -> str:
    if value == float("inf"):
        return "inf"
    if value != value:
        return "-"
    return format(value, spec)


def format_table(results: list[CaseResult]) -> str:
    def case_cols(r: CaseResult) -> str:
        c = r.case
        return f"| {c.structure} | {r.n_points} | {c.rung} {RUNGS[c.rung]['label']} | {c.mode} | {c.seed} | "

    head = "| structure | N | rung | mode | seed | "
    formation = [
        "Formation (true states):",
        "",
        head + "RMS0 [m] | mean RMS 10-20 s [m] | t(RMS back > 0.5 m) [s] | RMS_end [m] | growth | "
        "T_settle(<5 cm) [s] | min sep [m] | centroid drift [m] | centroid speed end [m/s] | "
        "ctrl updates | verdict |",
        "|" + "---|" * 16,
    ]
    for r in results:
        formation.append(
            case_cols(r)
            + f"{r.initial_rms_m:.3f} | {_fmt(r.early_rms_mean_m)} | {_fmt(r.time_to_rms_above_0p5_m_s)} | "
            f"{_fmt(r.final_rms_m)} | {_fmt(r.rms_growth_last_vs_prev_10s)} | {_fmt(r.settling_time_s)} | "
            f"{r.min_separation_m:.2f} | {_fmt(r.centroid_drift_m)} | {_fmt(r.centroid_speed_final_mps)} | "
            f"{r.control_update_fraction:.2f} | {r.verdict}{' (' + r.failure + ')' if r.failure else ''} |"
        )
    lo, hi = EARLY_WINDOW_S
    ekf = [
        "",
        f"EKF errors and pair-force cancellation, early window {lo:g}-{hi:g} s / last {STEADY_WINDOW_S:g} s "
        "(errors of every filter copy a guidance law reads; |F_a+F_b|/|F| = norm of the two "
        "endpoint forces' sum over their mean magnitude, 0 = exactly opposite):",
        "",
        head + "v_err radial RMS [m/s] early / late | v_err tang. RMS [m/s] early / late | "
        "bearing RMS [deg] early / late | bearing max [deg] | range err RMS late [m] | "
        "|F_a+F_b|/|F| RMS early / late | |F_a+F_b|/|F| max |",
        "|" + "---|" * 12,
    ]
    for r in results:
        ekf.append(
            case_cols(r)
            + f"{_fmt(r.early_vel_err_radial_rms_mps)} / {_fmt(r.vel_err_radial_rms_mps)} | "
            f"{_fmt(r.early_vel_err_tangential_rms_mps)} / {_fmt(r.vel_err_tangential_rms_mps)} | "
            f"{_fmt(r.early_bearing_err_rms_deg)} / {_fmt(r.bearing_err_rms_deg)} | "
            f"{_fmt(r.bearing_err_max_deg)} | {_fmt(r.range_err_rms_m)} | "
            f"{_fmt(r.early_force_mismatch_rel_rms)} / {_fmt(r.force_mismatch_rel_rms)} | "
            f"{_fmt(r.force_mismatch_rel_max)} |"
        )
    consistency = [
        "",
        f"Filter consistency, early window {lo:g}-{hi:g} s / last {STEADY_WINDOW_S:g} s. "
        "Pair NEES/dof: (r_ab, v_ab) error against the filter's own (marginal) covariance, "
        "2d dof, every copy a guidance law reads (1 = consistent, >1 = overconfident). "
        "Swarm only: full-state NEES/dof, common rotation of the estimated formation "
        "(best-fit rotation about drone 1) and the shape residual after removing it, "
        "max inter-copy position divergence:",
        "",
        head + "pair NEES/dof early / late | swarm NEES/dof early / late | "
        "common rotation RMS [deg] early / late | shape residual RMS [m] early / late | "
        "copy divergence max [m] |",
        "|" + "---|" * 10,
    ]
    for r in results:
        consistency.append(
            case_cols(r)
            + f"{_fmt(r.early_pair_nees_per_dof)} / {_fmt(r.late_pair_nees_per_dof)} | "
            f"{_fmt(r.early_swarm_nees_per_dof)} / {_fmt(r.late_swarm_nees_per_dof)} | "
            f"{_fmt(r.early_common_rotation_rms_deg)} / {_fmt(r.late_common_rotation_rms_deg)} | "
            f"{_fmt(r.early_shape_residual_rms_m)} / {_fmt(r.late_shape_residual_rms_m)} | "
            f"{_fmt(r.copy_divergence_max_m)} |"
        )
    return "\n".join(formation + ekf + consistency)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--quick", action="store_true")
    parser.add_argument("--check", action="store_true", help="run the self-check only")
    parser.add_argument(
        "--attribution", action="store_true", help="EKF-vs-true attribution runs (rung 2)"
    )
    parser.add_argument("--modes", nargs="+", choices=MODES, default=["shared", "split"])
    parser.add_argument("--variants", nargs="+", choices=tuple(VARIANTS), default=["step1"])
    parser.add_argument("--rungs", nargs="+", type=int, choices=tuple(RUNGS), default=list(RUNGS))
    parser.add_argument(
        "--velocity-perturbation", type=float, default=0.5, help="initial velocity offset std [m/s]"
    )
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    if args.check:
        self_check()
        return
    if args.attribution:
        jobs = [
            (structure, seed, variant)
            for structure in ("hexagon_2d", "hexagram_2d", "pyramid_3d")
            for seed in (1, 2)
            for variant in ATTRIBUTION_VARIANTS
        ]
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            table = format_attribution(list(pool.map(run_attribution, jobs)))
        print(table)
        if args.out is not None:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.with_suffix(".md").write_text(table + "\n", encoding="utf-8")
        return
    cases = sweep_cases(
        args.quick,
        tuple(args.modes),
        tuple(args.variants),
        tuple(args.rungs),
        args.velocity_perturbation,
    )
    # Longest cases first so the pool stays busy.
    order = sorted(range(len(cases)), key=lambda i: cases[i].structure != "hexagram_2d")
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        done = dict(zip(order, pool.map(run_case, [cases[i] for i in order])))
    results = [done[i] for i in range(len(cases))]
    table = format_table(results)
    if any(r.case.mode in SWARM_MODES for r in results):
        table += "\n" + format_rotation_table(results)
    print(table)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.with_suffix(".md").write_text(table + "\n", encoding="utf-8")
        args.out.with_suffix(".json").write_text(
            json.dumps(
                [{**asdict(r), "case": asdict(r.case)} for r in results],
                indent=2,
                default=lambda x: None if x == float("inf") else x,
            ),
            encoding="utf-8",
        )


if __name__ == "__main__":
    main()
