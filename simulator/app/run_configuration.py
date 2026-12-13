"""Shared scenario lookup and simulation run configuration construction."""

from __future__ import annotations

from dataclasses import dataclass, replace
from pathlib import Path
from typing import Callable

from simulator.config import (
    ControlAlgorithm,
    EkfBackend,
    EkfInitializationMode,
    EvaluationMetric,
    GuidanceBackend,
    GuidanceRuntimeBackend,
    RangeBiasProfile,
    SimulationConfig,
    SpatialDimension,
)
from simulator.config.validation import validate_config
from simulator.scenarios import (
    ScenarioRepository,
    algorithm_only_flat_scenario,
    algorithm_only_scenario,
    custom_scenario1,
    custom_scenario2,
    defaults_with_overrides_scenario,
    mixed_control_scenario,
    multiple_point_assignment_scenario,
)
from simulator.scenarios.models import Scenario
from simulator.core.runner import SimulationRunConfiguration


ScenarioFactory = Callable[[], Scenario]


def builtin_scenario_builders() -> dict[str, ScenarioFactory]:
    """Return the simulator's built-in scenario factories."""
    return {
        "algorithm_only": algorithm_only_scenario,
        "algorithm_only_flat": algorithm_only_flat_scenario,
        "mixed_control_demo": mixed_control_scenario,
        "defaults_with_overrides": defaults_with_overrides_scenario,
        "multiple_point_assignment": multiple_point_assignment_scenario,
        "custom_scenario1": custom_scenario1,
        "custom_scenario2": custom_scenario2,
    }


def build_scenario_catalog(
    *,
    project_scenario_dir: Path | None = None,
    local_scenario_dir: Path | None = None,
) -> tuple[ScenarioRepository, dict[str, ScenarioFactory]]:
    """Build a repository and factory mapping for built-in and saved scenarios."""
    builders = builtin_scenario_builders()
    scenarios_dir = Path(__file__).resolve().parent / "scenarios"
    repository = ScenarioRepository(
        builders,
        project_dir=project_scenario_dir or scenarios_dir / "saved",
        local_dir=local_scenario_dir or scenarios_dir / "local",
    )
    for name in repository.names():
        if name not in builders:
            builders[name] = lambda scenario_name=name: repository.get(scenario_name)
    return repository, builders


@dataclass(frozen=True, slots=True)
class SimulationRunOverrides:
    """Optional settings applied to a selected scenario's default configuration."""

    scenario_name: str = "algorithm_only_flat"
    spatial_dimension: SpatialDimension | None = None
    control_algorithm: ControlAlgorithm | None = None
    ekf_initialization: EkfInitializationMode | None = None
    ekf_backend: EkfBackend | None = None
    guidance_backend: GuidanceBackend | None = None
    guidance_runtime_backend: GuidanceRuntimeBackend | None = None
    evaluation_metric: EvaluationMetric | None = None
    structure_scale: float | None = None
    structure_translation_xyz: tuple[float, float, float] | None = None
    structure_rotation_rpy_deg: tuple[float, float, float] | None = None
    dt: float | None = None
    control_update_rate_hz: float | None = None
    max_iterations: int | None = None
    uniform_half_range: float | None = None
    loss_threshold: float | None = None
    speed_coef: float | None = None
    relative_altitude_weight: float | None = None
    max_speed: float | None = None
    max_acceleration: float | None = None
    acceleration_lag_tau: float | None = None
    guidance_velocity_noise_std: float | None = None
    reconnect_filter_warmup_s: float | None = None
    reconnect_ramp_initial_weight: float | None = None
    reconnect_ramp_duration_s: float | None = None
    distance_noise_std: float | None = None
    distance_bias_std: float | None = None
    range_bias_profile: RangeBiasProfile | None = None
    acceleration_noise_std: float | None = None
    process_acceleration_std: float | None = None
    barometer_noise_std: float | None = None
    distance_update_rate_hz: float | None = None
    acceleration_update_rate_hz: float | None = None
    barometer_update_rate_hz: float | None = None


def build_simulation_run_configuration(
    overrides: SimulationRunOverrides,
    *,
    seed: int | None,
    scenario_builders: dict[str, ScenarioFactory],
) -> SimulationRunConfiguration:
    """Build and validate one run from a scenario and optional overrides."""
    if overrides.scenario_name not in scenario_builders:
        raise ValueError(f"Unknown scenario preset '{overrides.scenario_name}'")

    cfg = SimulationConfig(seed=seed)
    if overrides.spatial_dimension is not None:
        cfg.spatial_dimension = overrides.spatial_dimension
    if overrides.control_algorithm is not None:
        cfg.control_algorithm = overrides.control_algorithm
    if overrides.structure_scale is not None:
        cfg.structure.scale = float(overrides.structure_scale)
    if overrides.structure_translation_xyz is not None:
        cfg.structure.translation_xyz = tuple(overrides.structure_translation_xyz)
    if overrides.structure_rotation_rpy_deg is not None:
        cfg.structure.rotation_rpy_deg = tuple(overrides.structure_rotation_rpy_deg)

    runtime_values = (
        ("ekf_initialization", overrides.ekf_initialization),
        ("ekf_backend", overrides.ekf_backend),
        ("guidance_backend", overrides.guidance_backend),
        ("guidance_runtime_backend", overrides.guidance_runtime_backend),
        ("evaluation_metric", overrides.evaluation_metric),
        ("dt", overrides.dt),
        ("control_update_rate_hz", overrides.control_update_rate_hz),
        ("max_iterations", overrides.max_iterations),
        ("uniform_half_range", overrides.uniform_half_range),
        ("loss_threshold", overrides.loss_threshold),
        ("speed_coef", overrides.speed_coef),
        ("relative_altitude_weight", overrides.relative_altitude_weight),
        ("max_speed", overrides.max_speed),
        ("max_acceleration", overrides.max_acceleration),
        ("acceleration_lag_tau", overrides.acceleration_lag_tau),
        ("guidance_velocity_noise_std", overrides.guidance_velocity_noise_std),
        ("reconnect_filter_warmup_s", overrides.reconnect_filter_warmup_s),
        (
            "reconnect_ramp_initial_weight",
            overrides.reconnect_ramp_initial_weight,
        ),
        ("reconnect_ramp_duration_s", overrides.reconnect_ramp_duration_s),
    )
    for name, value in runtime_values:
        if value is not None:
            setattr(cfg.runtime, name, value)

    sensor_values = (
        ("distance_noise_std", overrides.distance_noise_std),
        ("distance_bias_std", overrides.distance_bias_std),
        ("range_bias_profile", overrides.range_bias_profile),
        ("acceleration_sensor_noise_std", overrides.acceleration_noise_std),
        ("ekf_process_acceleration_std", overrides.process_acceleration_std),
        ("barometer_noise_std", overrides.barometer_noise_std),
        ("distance_update_rate_hz", overrides.distance_update_rate_hz),
        ("acceleration_update_rate_hz", overrides.acceleration_update_rate_hz),
        ("barometer_update_rate_hz", overrides.barometer_update_rate_hz),
    )
    for name, value in sensor_values:
        if value is not None:
            setattr(cfg.sensors, name, value)

    scenario = scenario_builders[overrides.scenario_name]()
    if (
        overrides.uniform_half_range is not None
        and scenario.initialization.mode in {"random_uniform", "random_uniform_flat"}
    ):
        scenario = replace(
            scenario,
            initialization=replace(
                scenario.initialization,
                half_range=float(overrides.uniform_half_range),
            ),
        )

    run_configuration = SimulationRunConfiguration(cfg=cfg, scenario=scenario)
    validate_config(run_configuration)
    return run_configuration
