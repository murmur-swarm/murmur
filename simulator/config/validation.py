"""Configuration validation helpers."""

from __future__ import annotations

import logging
import numpy as np
from typing import TYPE_CHECKING

from .config_models import (
    ControlAlgorithm,
    EkfBackend,
    EkfInitializationMode,
    EstimatorStructure,
    EvaluationMetric,
    GuidanceBackend,
    GuidanceRuntimeBackend,
    GuidanceStateSource,
    RangeBiasProfile,
    SimulationConfig,
    SpatialDimension,
)

if TYPE_CHECKING:
    from simulator.core.runner import SimulationRunConfiguration


def _ensure_finite_scalar(value: object, name: str) -> float:
    """Return a scalar as float after asserting it is finite."""
    scalar = float(value)
    if not np.isfinite(scalar):
        raise ValueError(f"{name} must be finite")
    return scalar


def _validate_simulation_config(cfg: SimulationConfig) -> None:
    """Validate raw simulation configuration values.

    Parameters
    ----------
    cfg : SimulationConfig
        Configuration values to validate.

    Raises
    ------
    ValueError
        If any configuration value is invalid.
    """

    # =========================
    # top-level / logging
    # =========================

    if cfg.seed is not None:
        if isinstance(cfg.seed, bool) or int(cfg.seed) != cfg.seed or int(cfg.seed) < 0:
            raise ValueError("seed must be a non-negative integer or None")

    if not isinstance(cfg.spatial_dimension, SpatialDimension):
        raise ValueError("spatial_dimension must be a SpatialDimension")

    if not isinstance(cfg.control_algorithm, ControlAlgorithm):
        raise ValueError("control_algorithm must be a ControlAlgorithm")

    if isinstance(cfg.logging.log_level, bool) or int(cfg.logging.log_level) != cfg.logging.log_level:
        raise ValueError("logging.log_level must be an integer")

    if int(cfg.logging.log_level) not in logging.getLevelNamesMapping().values():
        raise ValueError("logging.log_level must be a standard logging level")

    # =========================
    # runtime
    # =========================

    if cfg.runtime.max_iterations <= 0:
        raise ValueError("runtime.max_iterations must be > 0")

    if not isinstance(cfg.runtime.ekf_initialization, EkfInitializationMode):
        raise ValueError("runtime.ekf_initialization must be an EkfInitializationMode")

    if not isinstance(cfg.runtime.ekf_backend, EkfBackend):
        raise ValueError("runtime.ekf_backend must be an EkfBackend")

    if not isinstance(cfg.runtime.guidance_backend, GuidanceBackend):
        raise ValueError("runtime.guidance_backend must be a GuidanceBackend")

    if not isinstance(
        cfg.runtime.guidance_runtime_backend,
        GuidanceRuntimeBackend,
    ):
        raise ValueError(
            "runtime.guidance_runtime_backend must be a "
            "GuidanceRuntimeBackend"
        )
    if (
        cfg.runtime.guidance_runtime_backend is GuidanceRuntimeBackend.C
        and cfg.runtime.guidance_backend is not GuidanceBackend.C
    ):
        raise ValueError(
            "runtime.guidance_runtime_backend='c' requires "
            "runtime.guidance_backend='c'"
        )

    if not isinstance(cfg.runtime.guidance_state_source, GuidanceStateSource):
        raise ValueError(
            "runtime.guidance_state_source must be a GuidanceStateSource"
        )
    if (
        cfg.runtime.guidance_state_source is GuidanceStateSource.ORACLE
        and cfg.runtime.guidance_backend is not GuidanceBackend.PYTHON
    ):
        raise ValueError(
            "runtime.guidance_state_source='oracle' requires "
            "runtime.guidance_backend='python'"
        )

    if not isinstance(cfg.runtime.estimator_structure, EstimatorStructure):
        raise ValueError(
            "runtime.estimator_structure must be an EstimatorStructure"
        )
    if (
        cfg.runtime.estimator_structure is EstimatorStructure.SWARM
        and cfg.runtime.guidance_runtime_backend is not GuidanceRuntimeBackend.PYTHON
    ):
        raise ValueError(
            "runtime.estimator_structure='swarm' requires "
            "runtime.guidance_runtime_backend='python'"
        )

    if cfg.runtime.guidance_tilt_feedforward not in ("off", "drone1", "mean"):
        raise ValueError(
            "runtime.guidance_tilt_feedforward must be 'off', 'drone1' or 'mean'"
        )
    if cfg.runtime.speed_limit_reference not in ("absolute", "formation"):
        raise ValueError(
            "runtime.speed_limit_reference must be 'absolute' or 'formation'"
        )

    if not isinstance(cfg.runtime.evaluation_metric, EvaluationMetric):
        raise ValueError(
            "runtime.evaluation_metric must be an EvaluationMetric"
        )

    if _ensure_finite_scalar(cfg.runtime.uniform_half_range, "runtime.uniform_half_range") <= 0:
        raise ValueError("runtime.uniform_half_range must be > 0")

    if _ensure_finite_scalar(cfg.runtime.dt, "runtime.dt") <= 0:
        raise ValueError("runtime.dt must be > 0")

    if _ensure_finite_scalar(cfg.runtime.control_update_rate_hz, "runtime.control_update_rate_hz") <= 0:
        raise ValueError("runtime.control_update_rate_hz must be > 0")

    if cfg.runtime.dt > 1 / cfg.runtime.control_update_rate_hz:
        raise ValueError(
            f"runtime.control_update_rate_hz ({cfg.runtime.control_update_rate_hz}) is too large: "
            f"the time between control updates (1/{cfg.runtime.control_update_rate_hz} = "
            f"{1 / cfg.runtime.control_update_rate_hz:.3g}) must be larger than or equal to "
            f"the simulation time step (runtime.dt = {cfg.runtime.dt})."
        )

    if cfg.sensors.distance_update_rate_hz <= 0:
        raise ValueError("sensors.distance_update_rate_hz must be > 0")

    # distance update must not be slower than simulation timestep
    if cfg.runtime.dt > 1 / cfg.sensors.distance_update_rate_hz:
        raise ValueError(
            f"sensors.distance_update_rate_hz ({cfg.sensors.distance_update_rate_hz}) is too large: "
            f"the time between distance updates (1/{cfg.sensors.distance_update_rate_hz} = "
            f"{1 / cfg.sensors.distance_update_rate_hz:.3g}) must be larger than the simulation time step "
            f"(runtime.dt = {cfg.runtime.dt})."
        )

    # speed constraints
    if _ensure_finite_scalar(cfg.runtime.speed_coef, "runtime.speed_coef") <= 0:
        raise ValueError("runtime.speed_coef must be > 0")

    if _ensure_finite_scalar(
        cfg.runtime.relative_altitude_weight,
        "runtime.relative_altitude_weight",
    ) < 0:
        raise ValueError("runtime.relative_altitude_weight must be >= 0")

    if _ensure_finite_scalar(
        cfg.runtime.guidance_position_gain,
        "runtime.guidance_position_gain",
    ) < 0:
        raise ValueError("runtime.guidance_position_gain must be >= 0")

    if _ensure_finite_scalar(
        cfg.runtime.guidance_velocity_gain,
        "runtime.guidance_velocity_gain",
    ) < 0:
        raise ValueError("runtime.guidance_velocity_gain must be >= 0")

    if _ensure_finite_scalar(
        cfg.runtime.guidance_integral_gain,
        "runtime.guidance_integral_gain",
    ) < 0:
        raise ValueError("runtime.guidance_integral_gain must be >= 0")

    if _ensure_finite_scalar(
        cfg.runtime.guidance_integral_error_band,
        "runtime.guidance_integral_error_band",
    ) <= 0:
        raise ValueError("runtime.guidance_integral_error_band must be > 0")

    if _ensure_finite_scalar(
        cfg.runtime.guidance_integral_limit,
        "runtime.guidance_integral_limit",
    ) < 0:
        raise ValueError("runtime.guidance_integral_limit must be >= 0")

    if (
        cfg.runtime.guidance_integral_gain > 0
        and cfg.runtime.guidance_backend is not GuidanceBackend.PYTHON
    ):
        raise ValueError(
            "runtime.guidance_integral_gain > 0 requires the Python guidance backend"
        )

    if cfg.runtime.guidance_backend is GuidanceBackend.C:
        # The legacy native guidance ABI carries no gains or safety terms.
        unsupported = []
        if float(cfg.runtime.guidance_position_gain) != 1.0:
            unsupported.append("guidance_position_gain != 1")
        if float(cfg.runtime.guidance_velocity_gain) != 1.0:
            unsupported.append("guidance_velocity_gain != 1")
        if bool(cfg.runtime.collision_avoidance):
            unsupported.append("collision_avoidance")
        if float(cfg.runtime.guidance_formation_max_acceleration) > 0.0:
            unsupported.append("guidance_formation_max_acceleration > 0")
        if float(cfg.runtime.guidance_formation_error_saturation_m) > 0.0:
            unsupported.append("guidance_formation_error_saturation_m > 0")
        if float(cfg.runtime.lost_link_timeout_s) > 0.0:
            unsupported.append("lost_link_timeout_s > 0")
        if unsupported:
            raise ValueError(
                "runtime.guidance_backend='c' supports the base law only; "
                + ", ".join(unsupported) + " requires the Python guidance backend"
            )

    if _ensure_finite_scalar(cfg.runtime.max_speed, "runtime.max_speed") < 0:
        raise ValueError("runtime.max_speed must be >= 0")

    if _ensure_finite_scalar(cfg.runtime.min_speed, "runtime.min_speed") < 0:
        raise ValueError("runtime.min_speed must be >= 0")

    if cfg.runtime.min_speed > cfg.runtime.max_speed:
        raise ValueError("runtime.min_speed must be <= runtime.max_speed")

    if _ensure_finite_scalar(cfg.runtime.loss_threshold, "runtime.loss_threshold") < 0:
        raise ValueError("runtime.loss_threshold must be >= 0")

    if _ensure_finite_scalar(cfg.runtime.acceleration_lag_tau, "runtime.acceleration_lag_tau") < 0:
        raise ValueError("runtime.acceleration_lag_tau must be >= 0")

    if _ensure_finite_scalar(cfg.runtime.max_acceleration, "runtime.max_acceleration") <= 0:
        raise ValueError("runtime.max_acceleration must be > 0")

    if _ensure_finite_scalar(
        cfg.runtime.reconnect_filter_warmup_s,
        "runtime.reconnect_filter_warmup_s",
    ) < 0:
        raise ValueError("runtime.reconnect_filter_warmup_s must be >= 0")
    if _ensure_finite_scalar(
        cfg.runtime.guidance_start_s,
        "runtime.guidance_start_s",
    ) < 0:
        raise ValueError("runtime.guidance_start_s must be >= 0")

    reconnect_initial_weight = _ensure_finite_scalar(
        cfg.runtime.reconnect_ramp_initial_weight,
        "runtime.reconnect_ramp_initial_weight",
    )
    if reconnect_initial_weight <= 0 or reconnect_initial_weight > 1:
        raise ValueError(
            "runtime.reconnect_ramp_initial_weight must be in (0, 1]"
        )

    if _ensure_finite_scalar(
        cfg.runtime.reconnect_ramp_duration_s,
        "runtime.reconnect_ramp_duration_s",
    ) <= 0:
        raise ValueError("runtime.reconnect_ramp_duration_s must be > 0")

    # =========================
    # noise
    # =========================

    if _ensure_finite_scalar(cfg.sensors.distance_noise_std, "sensors.distance_noise_std") < 0:
        raise ValueError("sensors.distance_noise_std must be >= 0")

    if _ensure_finite_scalar(cfg.sensors.distance_bias_std, "sensors.distance_bias_std") < 0:
        raise ValueError("sensors.distance_bias_std must be >= 0")

    if not isinstance(cfg.sensors.range_bias_profile, RangeBiasProfile):
        raise ValueError("sensors.range_bias_profile must be a RangeBiasProfile")

    if _ensure_finite_scalar(cfg.sensors.barometer_noise_std, "sensors.barometer_noise_std") < 0:
        raise ValueError("sensors.barometer_noise_std must be >= 0")

    if _ensure_finite_scalar(
        cfg.sensors.acceleration_sensor_noise_std,
        "sensors.acceleration_sensor_noise_std",
    ) < 0:
        raise ValueError("sensors.acceleration_sensor_noise_std must be >= 0")

    for name in ("acceleration_bias_std", "acceleration_bias_random_walk"):
        if _ensure_finite_scalar(getattr(cfg.sensors, name), f"sensors.{name}") < 0:
            raise ValueError(f"sensors.{name} must be >= 0")
    if _ensure_finite_scalar(cfg.sensors.attitude_error_std_deg, "sensors.attitude_error_std_deg") < 0:
        raise ValueError("sensors.attitude_error_std_deg must be >= 0")
    if _ensure_finite_scalar(
        cfg.sensors.attitude_error_time_constant_s, "sensors.attitude_error_time_constant_s"
    ) <= 0:
        raise ValueError("sensors.attitude_error_time_constant_s must be > 0")

    if _ensure_finite_scalar(
        cfg.sensors.ekf_process_acceleration_std,
        "sensors.ekf_process_acceleration_std",
    ) < 0:
        raise ValueError("sensors.ekf_process_acceleration_std must be >= 0")

    if _ensure_finite_scalar(cfg.sensors.distance_update_rate_hz, "sensors.distance_update_rate_hz") <= 0:
        raise ValueError("sensors.distance_update_rate_hz must be > 0")

    if _ensure_finite_scalar(cfg.runtime.drone_radius_m, "runtime.drone_radius_m") <= 0:
        raise ValueError("runtime.drone_radius_m must be > 0")
    if _ensure_finite_scalar(cfg.runtime.drone_half_height_m, "runtime.drone_half_height_m") <= 0:
        raise ValueError("runtime.drone_half_height_m must be > 0")
    d_min = _ensure_finite_scalar(cfg.runtime.collision_min_distance_m, "runtime.collision_min_distance_m")
    d_s = _ensure_finite_scalar(cfg.runtime.collision_safety_distance_m, "runtime.collision_safety_distance_m")
    if d_min < 2.0 * float(cfg.runtime.drone_radius_m):
        raise ValueError("runtime.collision_min_distance_m must be >= 2 * runtime.drone_radius_m")
    if d_s <= d_min:
        raise ValueError("runtime.collision_safety_distance_m must be > runtime.collision_min_distance_m")
    for name in (
        "collision_gain",
        "collision_uncertainty_sigmas",
        "collision_emergency_distance_m",
        "collision_max_acceleration",
        "collision_damping",
        "collision_emergency_acceleration",
        "collision_tangential",
        "collision_braking_deceleration",
        "collision_braking_latency_s",
        "collision_braking_gain",
        "collision_braking_max_acceleration",
        "lost_link_timeout_s",
        "rejoin_state_transfer_after_s",
    ):
        if _ensure_finite_scalar(getattr(cfg.runtime, name), f"runtime.{name}") < 0:
            raise ValueError(f"runtime.{name} must be >= 0")
    if cfg.runtime.collision_profile not in ("barrier", "linear"):
        raise ValueError("runtime.collision_profile must be 'barrier' or 'linear'")
    if cfg.runtime.swarm_update_mode not in ("immediate", "cycle"):
        raise ValueError("runtime.swarm_update_mode must be 'immediate' or 'cycle'")
    if cfg.runtime.swarm_update_mode == "cycle" and cfg.sensors.ranging_protocol != "interleaved":
        raise ValueError("runtime.swarm_update_mode='cycle' requires sensors.ranging_protocol='interleaved'")
    if cfg.runtime.swarm_imu_sharing not in ("ideal", "report"):
        raise ValueError("runtime.swarm_imu_sharing must be 'ideal' or 'report'")
    if cfg.runtime.swarm_imu_sharing == "report" and cfg.runtime.swarm_update_mode != "cycle":
        raise ValueError("runtime.swarm_imu_sharing='report' requires runtime.swarm_update_mode='cycle'")

    if cfg.sensors.ranging_protocol not in ("ideal", "interleaved"):
        raise ValueError("sensors.ranging_protocol must be 'ideal' or 'interleaved'")
    if _ensure_finite_scalar(cfg.sensors.ranging_max_range_m, "sensors.ranging_max_range_m") < 0:
        raise ValueError("sensors.ranging_max_range_m must be >= 0 (0 = unlimited)")
    soft = _ensure_finite_scalar(cfg.sensors.ranging_range_soft_fraction, "sensors.ranging_range_soft_fraction")
    if not 0.0 < soft <= 1.0:
        raise ValueError("sensors.ranging_range_soft_fraction must be in (0, 1]")
    if cfg.sensors.ranging_timing not in ("firmware", "anchored", "radio"):
        raise ValueError("sensors.ranging_timing must be 'firmware', 'anchored' or 'radio'")
    from simulator.core.uwb_link import RADIO_SETTINGS, RSL_BIAS_MODES

    if cfg.sensors.ranging_pairs not in ("all", "rigid"):
        raise ValueError("sensors.ranging_pairs must be 'all' or 'rigid'")
    if int(cfg.sensors.ranging_min_neighbours) < 1:
        raise ValueError("sensors.ranging_min_neighbours must be >= 1")
    if cfg.sensors.ranging_radio not in RADIO_SETTINGS:
        raise ValueError(f"sensors.ranging_radio must be one of {tuple(RADIO_SETTINGS)}")
    if _ensure_finite_scalar(cfg.sensors.ranging_turnaround_s, "sensors.ranging_turnaround_s") <= 0:
        raise ValueError("sensors.ranging_turnaround_s must be > 0")
    if cfg.sensors.ranging_rsl_bias not in RSL_BIAS_MODES:
        raise ValueError(f"sensors.ranging_rsl_bias must be one of {RSL_BIAS_MODES}")
    for name in (
        "ranging_tx_power_dbm",
        "ranging_path_loss_1m_db",
    ):
        _ensure_finite_scalar(getattr(cfg.sensors, name), f"sensors.{name}")
    for name in (
        "ranging_path_loss_exponent",
        "ranging_shadowing_time_constant_s",
    ):
        if _ensure_finite_scalar(getattr(cfg.sensors, name), f"sensors.{name}") <= 0:
            raise ValueError(f"sensors.{name} must be > 0")
    for name in (
        "ranging_shadowing_std_db",
        "ranging_fading_std_db",
        "ranging_deep_fade_db",
        "ranging_per_slope_decades_per_db",
        "ranging_noise_floor_m",
        "ranging_noise_at_sensitivity_m",
        "ranging_rsl_estimate_std_db",
        "ranging_outlier_min_m",
        "ranging_outlier_max_m",
        "attitude_accel_coupling",
        "barometer_offset_std",
        "barometer_offset_random_walk",
    ):
        if _ensure_finite_scalar(getattr(cfg.sensors, name), f"sensors.{name}") < 0:
            raise ValueError(f"sensors.{name} must be >= 0")
    if _ensure_finite_scalar(cfg.sensors.attitude_accel_time_constant_s, "sensors.attitude_accel_time_constant_s") <= 0:
        raise ValueError("sensors.attitude_accel_time_constant_s must be > 0")
    for name in ("ranging_deep_fade_probability", "ranging_outlier_probability"):
        if not 0.0 <= _ensure_finite_scalar(getattr(cfg.sensors, name), f"sensors.{name}") <= 1.0:
            raise ValueError(f"sensors.{name} must be in [0, 1]")
    if cfg.sensors.ranging_outlier_max_m < cfg.sensors.ranging_outlier_min_m:
        raise ValueError("sensors.ranging_outlier_max_m must be >= sensors.ranging_outlier_min_m")
    if cfg.sensors.ranging_link_model:
        if cfg.sensors.ranging_protocol != "interleaved":
            raise ValueError("sensors.ranging_link_model requires sensors.ranging_protocol='interleaved'")
        if cfg.sensors.range_bias_profile.value != "none":
            raise ValueError(
                "sensors.ranging_link_model replaces sensors.range_bias_profile (bias versus "
                "received power); set range_bias_profile='none'"
            )
    if cfg.sensors.ranging_quantization not in ("truncate_cm", "round_cm", "none"):
        raise ValueError("sensors.ranging_quantization must be 'truncate_cm', 'round_cm' or 'none'")
    for name in (
        "ranging_loss_beacon",
        "ranging_loss_poll",
        "ranging_loss_response",
        "ranging_loss_final",
        "ranging_late_final",
        "ranging_loss_report",
    ):
        probability = _ensure_finite_scalar(getattr(cfg.sensors, name), f"sensors.{name}")
        if not 0.0 <= probability <= 1.0:
            raise ValueError(f"sensors.{name} must be in [0, 1]")
    if (
        cfg.sensors.ranging_protocol == "interleaved"
        and cfg.runtime.estimator_structure is not EstimatorStructure.SWARM
        and cfg.runtime.guidance_state_source is not GuidanceStateSource.ORACLE
    ):
        raise ValueError(
            "sensors.ranging_protocol='interleaved' requires runtime.estimator_structure='swarm'"
        )

    if _ensure_finite_scalar(cfg.sensors.acceleration_update_rate_hz, "sensors.acceleration_update_rate_hz") <= 0:
        raise ValueError("sensors.acceleration_update_rate_hz must be > 0")

    if _ensure_finite_scalar(cfg.sensors.barometer_update_rate_hz, "sensors.barometer_update_rate_hz") <= 0:
        raise ValueError("sensors.barometer_update_rate_hz must be > 0")

    if _ensure_finite_scalar(cfg.sensors.distance_measurement_period, "sensors.distance_measurement_period") <= 0:
        raise ValueError("sensors.distance_measurement_period must be > 0")

    min_sensor_interval = min(
        1.0 / float(cfg.sensors.distance_update_rate_hz),
        1.0 / float(cfg.sensors.acceleration_update_rate_hz),
        1.0 / float(cfg.sensors.barometer_update_rate_hz),
        float(cfg.sensors.distance_measurement_period),
    )
    if cfg.runtime.dt > min_sensor_interval:
        raise ValueError(
            "runtime.dt must be <= the smallest configured sensor sampling interval"
        )

    # =========================
    # structure layout
    # =========================

    if _ensure_finite_scalar(cfg.structure.scale, "structure.scale") <= 0:
        raise ValueError("structure.scale must be > 0")

    if len(cfg.structure.translation) != 2:
        raise ValueError("structure.translation must contain exactly 2 values")
    _ensure_finite_scalar(cfg.structure.translation[0], "structure.translation[0]")
    _ensure_finite_scalar(cfg.structure.translation[1], "structure.translation[1]")
    _ensure_finite_scalar(cfg.structure.rotation_deg, "structure.rotation_deg")
    if cfg.structure.translation_xyz is not None:
        if len(cfg.structure.translation_xyz) != 3:
            raise ValueError("structure.translation_xyz must contain exactly 3 values")
        for axis, value in zip("xyz", cfg.structure.translation_xyz, strict=True):
            _ensure_finite_scalar(value, f"structure.translation_xyz.{axis}")
        if tuple(cfg.structure.translation) != (0.0, 0.0):
            raise ValueError(
                "structure.translation and structure.translation_xyz cannot both be configured"
            )
    if cfg.structure.rotation_rpy_deg is not None:
        if len(cfg.structure.rotation_rpy_deg) != 3:
            raise ValueError("structure.rotation_rpy_deg must contain exactly 3 values")
        for axis, value in zip(("roll", "pitch", "yaw"), cfg.structure.rotation_rpy_deg, strict=True):
            _ensure_finite_scalar(value, f"structure.rotation_rpy_deg.{axis}")
        if float(cfg.structure.rotation_deg) != 0.0:
            raise ValueError(
                "structure.rotation_deg and structure.rotation_rpy_deg cannot both be configured"
            )
    roll_deg, pitch_deg, _ = cfg.structure.resolved_rotation_rpy_deg()
    _, _, translation_z = cfg.structure.resolved_translation_xyz()
    if cfg.spatial_dimension is SpatialDimension.TWO_D and (
        roll_deg != 0.0 or pitch_deg != 0.0 or translation_z != 0.0
    ):
        raise ValueError(
            "2d simulations require zero structure roll, pitch, and z translation"
        )


    # =========================
    # visualization
    # =========================

    if not isinstance(cfg.visualization.plot, bool):
        raise ValueError("visualization.plot must be a boolean")

    if isinstance(cfg.visualization.trail_length, bool) or int(cfg.visualization.trail_length) != cfg.visualization.trail_length:
        raise ValueError("visualization.trail_length must be an integer")

    if isinstance(cfg.visualization.width_px, bool) or int(cfg.visualization.width_px) != cfg.visualization.width_px:
        raise ValueError("visualization.width_px must be an integer")

    if isinstance(cfg.visualization.height_px, bool) or int(cfg.visualization.height_px) != cfg.visualization.height_px:
        raise ValueError("visualization.height_px must be an integer")

    if cfg.visualization.width_px <= 0 or cfg.visualization.height_px <= 0:
        raise ValueError("visualization width/height must be > 0")

    if cfg.visualization.dpi is not None and _ensure_finite_scalar(cfg.visualization.dpi, "visualization.dpi") <= 0:
        raise ValueError("visualization.dpi must be > 0 when provided")

    if isinstance(cfg.visualization.pos_x, bool) or int(cfg.visualization.pos_x) != cfg.visualization.pos_x:
        raise ValueError("visualization.pos_x must be an integer")

    if isinstance(cfg.visualization.pos_y, bool) or int(cfg.visualization.pos_y) != cfg.visualization.pos_y:
        raise ValueError("visualization.pos_y must be an integer")

    if _ensure_finite_scalar(cfg.visualization.fps, "visualization.fps") <= 0:
        raise ValueError("visualization.fps must be > 0")

    if cfg.visualization.trail_length < 0:
        raise ValueError("visualization.trail_length must be >= 0")

    if isinstance(cfg.visualization.frame_stride, bool) or int(cfg.visualization.frame_stride) != cfg.visualization.frame_stride:
        raise ValueError("visualization.frame_stride must be an integer")

    if cfg.visualization.frame_stride <= 0:
        raise ValueError("visualization.frame_stride must be > 0")

    # axis limits
    if len(cfg.visualization.xlim) != 2:
        raise ValueError("visualization.xlim must contain exactly 2 values")
    if len(cfg.visualization.ylim) != 2:
        raise ValueError("visualization.ylim must contain exactly 2 values")
    if len(cfg.visualization.zlim) != 2:
        raise ValueError("visualization.zlim must contain exactly 2 values")

    _ensure_finite_scalar(cfg.visualization.xlim[0], "visualization.xlim[0]")
    _ensure_finite_scalar(cfg.visualization.xlim[1], "visualization.xlim[1]")
    _ensure_finite_scalar(cfg.visualization.ylim[0], "visualization.ylim[0]")
    _ensure_finite_scalar(cfg.visualization.ylim[1], "visualization.ylim[1]")
    _ensure_finite_scalar(cfg.visualization.zlim[0], "visualization.zlim[0]")
    _ensure_finite_scalar(cfg.visualization.zlim[1], "visualization.zlim[1]")

    if cfg.visualization.xlim[0] >= cfg.visualization.xlim[1]:
        raise ValueError("visualization.xlim must be (min, max) with min < max")

    if cfg.visualization.ylim[0] >= cfg.visualization.ylim[1]:
        raise ValueError("visualization.ylim must be (min, max) with min < max")

    if cfg.visualization.zlim[0] >= cfg.visualization.zlim[1]:
        raise ValueError("visualization.zlim must be (min, max) with min < max")


def validate_config(run_config: SimulationRunConfiguration) -> None:
    """Validate the configuration carried by a simulation run configuration.

    Parameters
    ----------
    run_config : SimulationRunConfiguration
        Run-level configuration bundle containing the simulation config to validate.

    Raises
    ------
    ValueError
        If any configuration value is invalid.
    """
    _validate_simulation_config(run_config.cfg)

    # Keep dimensional incompatibilities synchronous for every entry point.
    # Import here because core setup imports configuration models.
    from simulator.core.setup import StructureSpec, build_structure_targets

    cfg = run_config.cfg
    scenario = run_config.scenario
    targets = build_structure_targets(
        StructureSpec(
            structure=scenario.structure,
            scale=float(cfg.structure.scale),
            translation=tuple(cfg.structure.translation),
            rotation_deg=float(cfg.structure.rotation_deg),
            translation_xyz=cfg.structure.translation_xyz,
            rotation_rpy_deg=cfg.structure.rotation_rpy_deg,
            spatial_dimension=cfg.spatial_dimension,
        )
    )
    if (
        cfg.spatial_dimension is SpatialDimension.THREE_D
        and cfg.runtime.ekf_initialization is EkfInitializationMode.MDS
        and targets.desired_points.shape[0] < 4
    ):
        raise ValueError("3d MDS initialization requires at least 4 points")
