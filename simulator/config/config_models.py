"""Configuration models and defaults for simulator.

This module defines dataclass-based configuration objects, grouped by
responsibility (runtime, probing, noise, visualization, etc.).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Optional, Tuple

import logging

# -------------------------
# Sub-config (data only)
# -------------------------


class EkfInitializationMode(Enum):
    """Initialization strategy for pairwise relative-state EKF filters."""

    TRUE_STATE = "true_state"
    RANDOM = "random"
    RANDOM_POSITION_ZERO_VELOCITY = "random_position_zero_velocity"
    MDS = "mds"


class EkfBackend(str, Enum):
    """Implementation used for pairwise relative-state EKF filters."""

    PYTHON = "python"
    C = "c"


class EstimatorStructure(str, Enum):
    """Relative-state estimator structure.

    ``PAIRWISE`` runs one range EKF per pair (stock). ``SWARM`` gives every
    drone its own copy of one swarm-level EKF (state relative to drone 1,
    initialized from the commanded formation; review decision R1).
    """

    PAIRWISE = "pairwise"
    SWARM = "swarm"


class GuidanceBackend(str, Enum):
    """Implementation used for relative-pair guidance calculations."""

    PYTHON = "python"
    C = "c"


class GuidanceRuntimeBackend(str, Enum):
    """Implementation used for guidance peer-readiness orchestration."""

    PYTHON = "python"
    C = "c"


class GuidanceStateSource(str, Enum):
    """Relative states fed to the guidance law.

    ``EKF`` uses the pairwise estimator outputs. ``ORACLE`` feeds the true
    relative positions/velocities (diagnostic only; no estimator in the loop).
    """

    EKF = "ekf"
    ORACLE = "oracle"


class RangeBiasProfile(str, Enum):
    """Distance-based approximation used for dynamic DW1000 range bias."""

    NONE = "none"
    APS011_CH2_PRF64 = "aps011_ch2_prf64"
    BP400_EMPIRICAL = "bp400_empirical"

    @classmethod
    def _missing_(cls, value: object) -> "RangeBiasProfile | None":
        # Name used before the Oct 2026 project rename (Bravo -> Murmur);
        # still found in the stored results under experiments/results/.
        if value == "bravo_empirical":
            return cls.BP400_EMPIRICAL
        return None


class ControlAlgorithm(str, Enum):
    """Control/guidance strategy used by the runtime control stage."""

    LOCAL_PAIR_RELATIVE_EKF = "local_pair_relative_ekf"
    PAIR_DISTANCE_SETPOINT = "pair_distance_setpoint"


class EvaluationMetric(str, Enum):
    """True-state formation metric selected for evaluation and display."""

    MAE = "mae"
    RMSE = "rmse"


class SpatialDimension(str, Enum):
    """Number of active spatial axes used by estimation and control."""

    TWO_D = "2d"
    THREE_D = "3d"

    @property
    def axis_count(self) -> int:
        return 2 if self is SpatialDimension.TWO_D else 3

@dataclass(slots=True)
class LoggingConfig:
    """Logging settings for the demo and engine."""
    log_level: int = logging.INFO


@dataclass(slots=True)
class StructureLayoutConfig:
    """Structure transform settings used during target assembly."""

    scale: float = 12.0
    translation: Tuple[float, float] = (0.0, 0.0)
    rotation_deg: float = 0.0
    translation_xyz: Tuple[float, float, float] | None = None
    rotation_rpy_deg: Tuple[float, float, float] | None = None

    def resolved_translation_xyz(self) -> Tuple[float, float, float]:
        if self.translation_xyz is not None:
            return tuple(float(value) for value in self.translation_xyz)
        return (float(self.translation[0]), float(self.translation[1]), 0.0)

    def resolved_rotation_rpy_deg(self) -> Tuple[float, float, float]:
        if self.rotation_rpy_deg is not None:
            return tuple(float(value) for value in self.rotation_rpy_deg)
        return (0.0, 0.0, float(self.rotation_deg))


@dataclass(slots=True)
class SensorConfig:
    """Sampling and noise settings for point-mounted sensor emulators."""

    distance_noise_std: float = 0.04 # [m]
    distance_bias_std: float = 0.0 # [m], per point
    range_bias_profile: RangeBiasProfile = RangeBiasProfile.NONE
    acceleration_sensor_noise_std: float = 0.02 # [m/s^2]
    # Accelerometer bias per drone and axis: turn-on value N(0, std^2) plus a
    # random walk. 0 disables it (and leaves every random stream unchanged).
    acceleration_bias_std: float = 0.0 # [m/s^2]
    acceleration_bias_random_walk: float = 0.0 # [m/s^2/sqrt(s)]
    # Attitude-estimate (tilt) error per drone, roll and pitch: first-order
    # Gauss-Markov with this stationary std and time constant. It shows up in
    # the reported acceleration as a false horizontal g * tilt. 0 disables it.
    attitude_error_std_deg: float = 0.0 # [deg]
    attitude_error_time_constant_s: float = 20.0 # [s]
    # Per-drone constant drift rate of the tilt error (residual gyro bias
    # integrated by an attitude filter without position aiding): std per axis
    # [deg/s], and a cap on the drifting part [deg] (0 = none).
    attitude_error_rate_std_deg_s: float = 0.0
    attitude_error_max_deg: float = 0.0
    # Leak of the drifting part [s] (0 = none): an attitude filter referenced
    # to gravity (Crazyflie complementary/Mahony with gain 1/tau) bounds the
    # gyro-bias drift at rate * tau: drift' = rate - drift / tau.
    attitude_error_leak_time_constant_s: float = 0.0
    # Reset of the attitude filter (Crazyflie Kalman supervisor): the tilt
    # error is integrated into a velocity error g * integral(tilt); when one
    # axis exceeds this bound [m/s] the filter restarts level, so the new tilt
    # error is -a/g of the vehicle's current horizontal acceleration
    # (0 = never).
    attitude_error_reset_velocity_mps: float = 0.0
    # Manoeuvre-induced tilt error: without GNSS the attitude filter takes part
    # of the horizontal acceleration for gravity. Tilt error = -coupling x
    # low-pass(a_horizontal) / g with this time constant (the accelerometer
    # correction time of the attitude filter). 0 disables it.
    attitude_accel_coupling: float = 0.0 # [-], 0..1
    attitude_accel_time_constant_s: float = 2.0 # [s]
    ekf_process_acceleration_std: float = 0.35 # [m/s^2]
    barometer_noise_std: float = 0.08 # [m]
    # Barometer offset per drone after a common ground zeroing (N(0, std^2) at
    # turn-on) plus a random walk (temperature drift, downwash). 0 disables.
    barometer_offset_std: float = 0.0 # [m]
    barometer_offset_random_walk: float = 0.0 # [m/sqrt(s)]

    distance_update_rate_hz: float = 10.0 # [Hz]
    acceleration_update_rate_hz: float = 40.0 # [Hz]
    barometer_update_rate_hz: float = 25.0 # [Hz]
    
    distance_measurement_period: float = 0.1 # [s]

    # Ranging protocol model (simulator/core/uwb_protocol.py).
    # "ideal": every pair sampled at one instant at distance_update_rate_hz and
    # delivered to every estimator copy (legacy behaviour, default).
    # "interleaved": frame-level emulation of the paper's protocol: balanced
    # schedule, ranges taken at the RESPONSE instant, per-receiver frame loss
    # (Table V), ranges delivered through each responder's REPORT. Requires
    # runtime.estimator_structure='swarm'; distance_update_rate_hz is ignored.
    ranging_protocol: str = "ideal"
    ranging_timing: str = "firmware"   # "firmware" (node_tdma.h) | "anchored" (Table I target)
    ranging_holdover: bool = False     # extrapolate the schedule after a missed beacon (R9)
    # firmware semantics (murmur_uwb): a responder answers a POLL also without
    # that cycle's beacon; False = Table V / legacy model (silent for the cycle)
    ranging_responder_without_beacon: bool = False
    ranging_loss_beacon: float = 0.0   # per drone and cycle
    ranging_loss_poll: float = 0.0     # per responder
    ranging_loss_response: float = 0.0 # per RESPONSE at the initiator
    ranging_loss_final: float = 0.0    # per responder
    ranging_late_final: float = 0.0    # per block (whole block lost)
    ranging_loss_report: float = 0.0   # per (REPORT, receiver)
    ranging_quantization: str = "truncate_cm"  # firmware encoding | "round_cm" | "none"
    # UWB communication range: every frame on a link longer than this is lost;
    # with soft_fraction < 1 the loss probability ramps up linearly from
    # soft_fraction * max_range to certain loss at max_range. 0 = unlimited.
    ranging_max_range_m: float = 0.0
    ranging_range_soft_fraction: float = 1.0
    # Physical link model (simulator/core/uwb_link.py; interleaved protocol
    # only). Received power from the link budget sets a frame loss on top of
    # the ranging_loss_* values (which then model distance-independent MAC /
    # implementation loss) and replaces distance_noise_std and
    # range_bias_profile by noise, APS011 bias and outliers versus received
    # power. ranging_radio picks the PHY setting (sensitivity, airtime); the
    # timing preset "radio" derives the cycle from its airtime.
    # Which pairs are ranged: "all" (Algorithm 1) or "rigid" (each drone's
    # nearest neighbours in the target formation, the smallest k >=
    # ranging_min_neighbours whose pair set is rigid in the plane -- redundantly
    # rigid if ranging_redundant_rigidity; core/ranging_graph.py). Fewer
    # responders per block -> shorter cycle; the swarm EKF still estimates
    # every pair.
    ranging_pairs: str = "all"
    ranging_min_neighbours: int = 2
    ranging_redundant_rigidity: bool = True
    ranging_link_model: bool = False
    ranging_radio: str = "6m8_p128"   # 6m8_p128 | 6m8_p256 | 6m8_p512 | 850k_p1024 | 110k_p1024 | 110k_p2048
    ranging_turnaround_s: float = 0.0008
    ranging_tx_power_dbm: float = -14.3
    ranging_path_loss_1m_db: float = 50.5
    ranging_path_loss_exponent: float = 1.8
    ranging_shadowing_std_db: float = 2.0
    ranging_shadowing_time_constant_s: float = 2.0
    ranging_fading_std_db: float = 1.0
    ranging_deep_fade_probability: float = 0.0
    ranging_deep_fade_db: float = 12.0
    ranging_per_slope_decades_per_db: float = 1.0
    ranging_noise_floor_m: float = 0.025
    ranging_noise_at_sensitivity_m: float = 0.15
    ranging_rsl_bias: str = "aps011"  # none | aps011 | aps011_corrected
    ranging_rsl_estimate_std_db: float = 1.0
    ranging_outlier_probability: float = 0.005
    ranging_outlier_min_m: float = 0.10
    ranging_outlier_max_m: float = 0.50

    @property
    def acceleration_noise_std(self) -> float:
        """Backward-compatible alias for acceleration sensor measurement noise."""
        return float(self.acceleration_sensor_noise_std)

    @acceleration_noise_std.setter
    def acceleration_noise_std(self, value: float) -> None:
        self.acceleration_sensor_noise_std = float(value)


@dataclass(slots=True)
class VisualizationConfig:
    """Visualization defaults for interactive plotting callbacks."""
    plot: bool = True
    trail_length: int = 30
    width_px: int = 1000
    height_px: int = 1000
    dpi: Optional[int] = None

    pos_x: int = 380
    pos_y: int = 0
    fps: float = 30.0
    frame_stride: int = 50 # Draw every Nth frame

    # axes limits
    xlim: Tuple[float, float] = (-10.0, 10.0)
    ylim: Tuple[float, float] = (-10.0, 10.0)
    zlim: Tuple[float, float] = (-10.0, 10.0)


@dataclass(slots=True)
class RuntimeConfig:
    """Runtime parameters for initialization, iteration, and motion."""
    uniform_half_range: float = 12.0
    ekf_initialization: EkfInitializationMode = EkfInitializationMode.MDS
    ekf_backend: EkfBackend = EkfBackend.C
    estimator_structure: EstimatorStructure = EstimatorStructure.PAIRWISE
    # Since Phase D (Oct 2026) the C guidance backend evaluates the same
    # relative-state law (firmware/murmur_swarm/ms_guidance.c behind the legacy
    # ABI) with unit gains and without integral action, collision avoidance,
    # formation limits or lost-link handling; those need the Python backend
    # (enforced by validate_config).
    guidance_backend: GuidanceBackend = GuidanceBackend.C
    guidance_runtime_backend: GuidanceRuntimeBackend = (
        GuidanceRuntimeBackend.C
    )
    guidance_state_source: GuidanceStateSource = GuidanceStateSource.EKF
    evaluation_metric: EvaluationMetric = EvaluationMetric.MAE

    # simulation loop
    max_iterations: int = 30000
    loss_threshold: float = 0.25

    # integration
    dt: float = 0.01 # [s]
    control_update_rate_hz: float = 10.0 # [Hz]
    # Swarm EKF only: True (legacy, campaigns v1-v5) recomputes a drone's
    # command only once EVERY one of its pairs has a newly fused range since
    # the last command, and otherwise holds the old command. With frame loss
    # (or a silent drone) one missing pair then freezes the drone's command for
    # several cycles. False recomputes at control_update_rate_hz from the
    # copy's current (predicted) estimate of the whole formation.
    guidance_requires_fresh_pairs: bool = True

    # guidance law (Python backend):
    # a_i = sum_j w_ij * s * (k_p e_ij r_ij/|r_ij| + k_p lambda e_h,ij e_z + k_v v_ij)
    # with s = speed_coef, lambda = relative_altitude_weight.
    speed_coef: float = 0.25
    # Scale speed_coef by ref / (N - 1) (the firmware app default is 5, i.e.
    # unchanged at N = 6); 0 = no scaling (legacy).
    speed_coef_ref_neighbours: float = 0.0
    relative_altitude_weight: float = 1.0
    guidance_position_gain: float = 1.0  # k_p [1/s^2 per unit s]
    guidance_velocity_gain: float = 1.0  # k_v [1/s per unit s]
    # Integral action on each pair's range (and, in 3-D, height) error:
    # + w_ij s k_i I_ij (canonical frame, equal and opposite like the other
    # terms). Anti-windup: integrate only while |e| <= the band, clamp
    # k_i |I| <= the limit. k_i = 0 = off (Python guidance only).
    guidance_integral_gain: float = 0.0  # k_i [1/s^3 per unit s]
    guidance_integral_error_band: float = 1.0  # [m]
    # Scale the band with the formation: band = max(band, factor * largest
    # target distance of the drone). 0 = fixed band (legacy). With a fixed
    # 1-m band, the integrators of a 3-m formation stay frozen during large
    # formation changes (small-swarm study, Dec 13 2026).
    guidance_integral_error_band_factor: float = 0.0
    guidance_integral_limit: float = 1.0  # max k_i |I| [m/s^2 per unit s]
    # Tilt feedforward (swarm EKF with Gauss-Markov tilt states; a no-op
    # otherwise): each drone adds its own copy's estimated relative tilt
    # acceleration to every new guidance command. "mean" (default since WP2
    # step 6: minus the mean estimate; common-mode residual -mean gamma) |
    # "drone1" (gamma_k - gamma_0; residual -gamma_0) | "off".
    guidance_tilt_feedforward: str = "mean"

    # motion / speed
    max_speed: float = 4.0 # [m/s]
    # What max_speed limits: "absolute" = each drone's own velocity;
    # "formation" = each drone's velocity relative to the mean velocity of all
    # drones at the start of the step, so common motion of the whole swarm is
    # never limited (WP2 step 6 evaluation setting: only the shape is evaluated).
    speed_limit_reference: str = "absolute"
    min_speed: float = 0.0 # [m/s]
    guidance_velocity_noise_std: float = 0.5 # [m/s]

    acceleration_lag_tau: float = 0.2  # [s]
    max_acceleration: float = 25.0  # [m/s^2]

    # Drone body for the safety evaluation (simulator/core/safety.py): a
    # vertical cylinder; default = 450 mm-class quadrotor with 10-inch props.
    drone_radius_m: float = 0.25
    drone_half_height_m: float = 0.10

    # Collision avoidance (paper Sec. "Collision Avoidance", review item R16).
    # Pair potential, zero beyond d_s, unbounded at d_min; force magnitude
    #   f(d) = k (d_s - d)(d_s + d - 2 d_min) / (d - d_min)^2,  d_min < d < d_s,
    # applied along the pair direction with equal and opposite signs, capped
    # at collision_max_acceleration per pair. The estimated distance is first
    # reduced by collision_uncertainty_sigmas * sigma_d (pair covariance). The
    # emergency fallback applies the cap whenever the latest RAW range of the
    # pair is below collision_emergency_distance_m. The near-miss distance of
    # the safety monitor is d_min; "time below safety" uses d_s.
    collision_avoidance: bool = False
    collision_min_distance_m: float = 0.6     # d_min (>= 2 * drone_radius_m)
    collision_safety_distance_m: float = 1.2  # d_s
    collision_gain: float = 0.15              # k [m/s^2]
    collision_uncertainty_sigmas: float = 2.0
    collision_max_uncertainty_margin_m: float = 0.0  # cap on the margin above; 0 = none
    collision_emergency_distance_m: float = 0.6
    collision_max_acceleration: float = 3.0   # [m/s^2] per pair
    # Radial damping inside d_s [1/s] and integrator hold inside d_s (see
    # CollisionAvoidanceParams). Tuned 2026-10-15: the first setting (k = 1,
    # cap 10 m/s^2, no damping, integrators running) limit-cycled with the
    # 10 Hz control update and the 0.2 s acceleration lag whenever targets lay
    # inside d_s (campaign E4: hundreds of collisions); k = 0.15, cap 3, c = 3,
    # frozen integrators gave 0 collisions in the same cases. Retuned
    # 2026-10-16 (v3): in a ring each drone has two neighbours inside d_s, which
    # doubles the effective stiffness, and k = 0.15 / cap 3 still limit-cycled
    # when 10 drones were squeezed to 0.9 m. Final (v4, campaign "tune",
    # 6 candidates x 5 hardest conflicts x 6 seeds): k = 0.15, cap 3, shared
    # among close neighbours + sideways passing push 1.5 m/s^2 + emergency
    # push 10 m/s^2 -> 5 collisions in 30 runs (v2: 281, softer v3: 46).
    collision_damping: float = 3.0
    collision_freeze_integral: bool = True
    collision_profile: str = "barrier"        # "barrier" | "linear"
    # Push applied when a fresh raw range is below collision_emergency_distance_m
    # (see CollisionAvoidanceParams). Equal to the barrier cap: 10 m/s^2 (v4)
    # destabilised a 1 m formation with uncalibrated DW1000 ranges (-19 cm at
    # 1 m, so the emergency fired at 0.79 m true distance) -- 7/10 runs collapsed.
    collision_emergency_acceleration: float = 3.0
    # Sideways push for head-on encounters (see CollisionAvoidanceParams); 0 = off.
    collision_tangential: float = 1.5
    # Divide each pair's avoidance by the larger number of close neighbours of
    # its two drones (see CollisionAvoidanceParams.share_among_neighbours).
    collision_share_among_neighbours: bool = True
    # Braking condition (approach-speed limit, see CollisionAvoidanceParams):
    # relative deceleration the closing speed must allow before d_min [m/s^2]
    # (0 = off), latency (0 = automatic: ranging cycle + control period), gain
    # [1/s] and cap per drone [m/s^2].
    collision_braking_deceleration: float = 0.0
    collision_braking_latency_s: float = 0.0
    collision_braking_gain: float = 4.0
    collision_braking_max_acceleration: float = 3.0
    # Remove the formation command's component towards a drone in a braking
    # conflict (see CollisionAvoidanceParams.braking_priority).
    collision_braking_priority: bool = False
    # Bound on the formation part of each command [m/s^2] (0 = none); see
    # LocalPairGuidanceInput.formation_max_acceleration.
    guidance_formation_max_acceleration: float = 0.0
    # Saturation of the pair range/height errors in the formation law [m]
    # (0 = none); see LocalPairGuidanceInput.formation_error_saturation_m.
    guidance_formation_error_saturation_m: float = 0.0
    # Lost-link behaviour: a pair without a fresh range at a drone for this
    # long (at least 4 ranging cycles) keeps only its velocity-alignment term
    # (see LocalPairGuidanceInput.stale_pairs). 0 = off.
    lost_link_timeout_s: float = 0.0
    # Membership (cycle-synchronous swarm estimator only): a copy that has not
    # received a REPORT (or, without report sharing, a range) from a drone for
    # this long declares it absent: its relative acceleration is held at zero,
    # it leaves the common-rotation generator, and its pairs leave this
    # drone's guidance. Drone 1 (the state origin) is never declared absent.
    # 0 = off (fixed membership, as in the paper's main experiments).
    member_timeout_s: float = 0.0
    # A drone whose radio is silenced (experiment E5 dropout) also stops
    # sharing its accelerometer and barometer data, and hears nobody else's:
    # the other copies then predict it with zero acceleration (no manoeuvre
    # assumed). False reproduces campaigns v1-v5 (IMU data kept flowing).
    silent_radio_blocks_imu_sharing: bool = False
    # Rejoin by state transfer: a drone whose copy received no range for this
    # long (at least 4 cycles) takes over a neighbour's filter when ranges
    # return, instead of fusing them into its dead-reckoned copy (which can
    # diverge after a few seconds blind, S3b). 0 = off.
    rejoin_state_transfer_after_s: float = 0.0
    # A drone that received no range for the isolation timeout (its radio is
    # out or it is out of range) stops steering on its dead-reckoned picture
    # of the swarm and holds the velocity it had, from its own IMU (gain
    # [1/s]); the others predict it at constant velocity anyway (no data).
    isolated_hold_course: bool = False
    isolated_hold_gain: float = 2.0

    # Swarm-EKF update schedule. "immediate": every copy fuses whatever reached
    # it at each step, at that step's time (WP1-WP2). "cycle" (review item R4;
    # needs sensors.ranging_protocol='interleaved'): a shared filter per copy
    # runs once per closed protocol cycle, one cycle behind, fusing each range
    # at its RESPONSE instant; the copy used by guidance is the shared filter
    # propagated to the present with the held accelerations.
    swarm_update_mode: str = "immediate"
    # How the swarm EKF copies get the other drones' inertial/baro data:
    # "ideal" = every sample of every drone at once (WP2-WP3); "report" = R2:
    # each drone's REPORT carries the mean of its own samples since its
    # previous REPORT, applied by every copy that receives it as held from the
    # window start (needs swarm_update_mode='cycle' and a swarm EKF with
    # acceleration_sample_covers_elapsed_interval=False); guidance then reads
    # the control copy predicted to the current time, as the firmware app does.
    swarm_imu_sharing: str = "ideal"

    # Guidance takes over at this time [s]; before it the estimators run and
    # the drones get no horizontal command (the firmware's pre-start hover,
    # firmware/murmur_app start_s). 0 = guidance from the start (legacy).
    guidance_start_s: float = 0.0

    # reconnect recovery
    reconnect_filter_warmup_s: float = 2.5  # [s]
    reconnect_ramp_initial_weight: float = 0.1
    reconnect_ramp_duration_s: float = 1.0  # [s]

# -------------------------
# Root config
# -------------------------

@dataclass(slots=True)
class SimulationConfig:
    """Top-level data-only configuration bundle for simulation runs."""
    seed: Optional[int] = None
    spatial_dimension: SpatialDimension = SpatialDimension.TWO_D
    control_algorithm: ControlAlgorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF

    logging: LoggingConfig = field(default_factory=LoggingConfig)
    structure: StructureLayoutConfig = field(default_factory=StructureLayoutConfig)
    runtime: RuntimeConfig = field(default_factory=RuntimeConfig)
    sensors: SensorConfig = field(default_factory=SensorConfig)
    visualization: VisualizationConfig = field(default_factory=VisualizationConfig)
