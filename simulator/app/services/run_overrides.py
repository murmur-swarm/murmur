"""Shared conversion of validated web requests into simulator overrides."""

from simulator.config import (
    ControlAlgorithm,
    EkfBackend,
    EkfInitializationMode,
    EvaluationMetric,
    GuidanceBackend,
    GuidanceRuntimeBackend,
    RangeBiasProfile,
    SpatialDimension,
)
from simulator.app.run_configuration import SimulationRunOverrides


OVERRIDE_FIELDS = {
    "structure_scale", "structure_translation_xyz", "structure_rotation_rpy_deg",
    "dt", "control_update_rate_hz", "max_iterations",
    "uniform_half_range", "loss_threshold", "speed_coef",
    "relative_altitude_weight", "max_speed",
    "max_acceleration", "acceleration_lag_tau", "guidance_velocity_noise_std",
    "reconnect_filter_warmup_s", "reconnect_ramp_initial_weight",
    "reconnect_ramp_duration_s",
    "distance_noise_std", "distance_bias_std", "acceleration_noise_std", "process_acceleration_std",
    "barometer_noise_std", "distance_update_rate_hz", "acceleration_update_rate_hz",
    "barometer_update_rate_hz",
}


def build_simulation_run_overrides(payload) -> SimulationRunOverrides:
    """Convert either web run request model into shared core overrides."""
    return SimulationRunOverrides(
        scenario_name=payload.scenario_name,
        spatial_dimension=(
            None
            if payload.spatial_dimension is None
            else SpatialDimension(payload.spatial_dimension)
        ),
        control_algorithm=None if payload.control_algorithm is None else ControlAlgorithm(payload.control_algorithm),
        ekf_initialization=None if payload.ekf_initialization is None else EkfInitializationMode(payload.ekf_initialization),
        ekf_backend=None if payload.ekf_backend is None else EkfBackend(payload.ekf_backend),
        guidance_backend=None if payload.guidance_backend is None else GuidanceBackend(payload.guidance_backend),
        guidance_runtime_backend=None if payload.guidance_runtime_backend is None else GuidanceRuntimeBackend(payload.guidance_runtime_backend),
        evaluation_metric=(
            None
            if payload.evaluation_metric is None
            else EvaluationMetric(payload.evaluation_metric)
        ),
        range_bias_profile=(
            None
            if payload.range_bias_profile is None
            else RangeBiasProfile(payload.range_bias_profile)
        ),
        **payload.model_dump(include=OVERRIDE_FIELDS),
    )
