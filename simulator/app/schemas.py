"""Request and response schemas for the simulator web application."""

from __future__ import annotations

from typing import Any, Literal

from pydantic import BaseModel, Field, model_validator


RunStatus = Literal["pending", "running", "paused", "completed", "failed", "cancelled"]
PlaybackMode = Literal["realtime", "chunked", "postrun"]
EvaluationMetricName = Literal["mae", "rmse"]
ScenarioStorageScope = Literal["local", "project"]


class RunRequest(BaseModel):
    """Validated input for a web-triggered simulator run."""

    scenario_name: str = Field(..., min_length=1)
    spatial_dimension: Literal["2d", "3d"] | None = None
    seed: int | None = Field(default=None, ge=0)
    compute_point_error: bool = False
    control_algorithm: str | None = None
    ekf_initialization: str | None = None
    ekf_backend: str | None = None
    guidance_backend: str | None = None
    guidance_runtime_backend: str | None = None
    evaluation_metric: EvaluationMetricName | None = None
    structure_scale: float | None = Field(default=None, gt=0.0)
    structure_translation_xyz: tuple[float, float, float] | None = None
    structure_rotation_rpy_deg: tuple[float, float, float] | None = None
    dt: float | None = Field(default=None, gt=0.0)
    control_update_rate_hz: float | None = Field(default=None, gt=0.0)
    max_iterations: int | None = Field(default=None, gt=0)
    uniform_half_range: float | None = Field(default=None, gt=0.0)
    loss_threshold: float | None = Field(default=None, ge=0.0)
    speed_coef: float | None = Field(default=None, ge=0.0)
    relative_altitude_weight: float | None = Field(default=None, ge=0.0)
    max_speed: float | None = Field(default=None, gt=0.0)
    max_acceleration: float | None = Field(default=None, gt=0.0)
    acceleration_lag_tau: float | None = Field(default=None, ge=0.0)
    guidance_velocity_noise_std: float | None = Field(default=None, ge=0.0)
    reconnect_filter_warmup_s: float | None = Field(default=None, ge=0.0)
    reconnect_ramp_initial_weight: float | None = Field(
        default=None, gt=0.0, le=1.0
    )
    reconnect_ramp_duration_s: float | None = Field(default=None, gt=0.0)
    distance_noise_std: float | None = Field(default=None, ge=0.0)
    distance_bias_std: float | None = Field(default=None, ge=0.0)
    range_bias_profile: Literal[
        "none", "aps011_ch2_prf64", "bp400_empirical"
    ] | None = None
    acceleration_noise_std: float | None = Field(default=None, ge=0.0)
    process_acceleration_std: float | None = Field(default=None, ge=0.0)
    barometer_noise_std: float | None = Field(default=None, ge=0.0)
    distance_update_rate_hz: float | None = Field(default=None, gt=0.0)
    acceleration_update_rate_hz: float | None = Field(default=None, gt=0.0)
    barometer_update_rate_hz: float | None = Field(default=None, gt=0.0)
    playback_mode: PlaybackMode = "realtime"
    chunk_simulation_seconds: float | None = Field(default=None, gt=0.0)
    chunk_iterations: int | None = Field(default=None, gt=0)

    @model_validator(mode="before")
    @classmethod
    def reject_removed_loss_type(cls, data: Any) -> Any:
        if isinstance(data, dict) and "loss_type" in data:
            raise ValueError("loss_type was removed; use evaluation_metric with 'mae' or 'rmse'")
        return data


class JobError(BaseModel):
    """Structured error returned for failed runs."""

    type: str
    message: str


class RunCreatedResponse(BaseModel):
    """Response returned when a background run is accepted."""

    job_id: str
    status: RunStatus


class PerformanceMetrics(BaseModel):
    """Active worker throughput for one simulator run."""

    iterations_per_second: float | None = Field(default=None, ge=0.0)
    realtime_factor: float | None = Field(default=None, ge=0.0)
    active_wall_seconds: float = Field(ge=0.0)
    ekf_microseconds_per_event: float | None = Field(default=None, ge=0.0)
    ekf_event_count: int = Field(default=0, ge=0)
    ekf_share_percent: float | None = Field(default=None, ge=0.0)
    guidance_microseconds_per_update: float | None = Field(default=None, ge=0.0)
    guidance_update_count: int = Field(default=0, ge=0)
    guidance_share_percent: float | None = Field(default=None, ge=0.0)


class RunStatusResponse(BaseModel):
    """Status payload for a submitted run."""

    job_id: str
    status: RunStatus
    progress: float = Field(ge=0.0, le=1.0)
    iteration_count: int = Field(ge=0)
    max_iterations: int = Field(ge=0)
    metadata: dict
    playback_phase: str | None = None
    error: JobError | None = None
    has_result: bool = False
    performance: PerformanceMetrics | None = None


class RunCancelResponse(BaseModel):
    """Response returned when a cancellation request is processed."""

    job_id: str
    status: RunStatus
    playback_phase: str | None = None
    cancellation_requested: bool


class RunControlResponse(BaseModel):
    """Response returned when pause or resume is requested."""

    job_id: str
    status: RunStatus
    playback_phase: str | None = None
    action_applied: bool


class RunResultResponse(BaseModel):
    """Completed run payload."""

    job_id: str
    status: RunStatus
    progress: float = Field(ge=0.0, le=1.0)
    iteration_count: int = Field(ge=0)
    max_iterations: int = Field(ge=0)
    metadata: dict
    playback_phase: str | None = None
    final_positions: list
    position_history: list
    communication_history: list[list[bool]]
    evaluation_histories: dict[str, list[float]]
    point_error_histories: dict[str, list[list[float]]]
    point_error_stddev_history: list[list[float | None]] = Field(default_factory=list)
    summary: dict
    performance: PerformanceMetrics | None = None


class MonteCarloRunRequest(BaseModel):
    """Validated input for a headless Monte Carlo batch."""

    scenario_name: str = Field(..., min_length=1)
    spatial_dimension: Literal["2d", "3d"] | None = None
    run_count: int = Field(..., gt=0, le=10_000)
    base_seed: int | None = Field(default=None, ge=0)
    execution_mode: Literal["parallel", "sequential"] = "parallel"
    worker_count: int | None = Field(default=None, gt=0, le=10_000)
    control_algorithm: str | None = None
    ekf_initialization: str | None = None
    ekf_backend: str | None = None
    guidance_backend: str | None = None
    guidance_runtime_backend: str | None = None
    evaluation_metric: EvaluationMetricName | None = None
    structure_scale: float | None = Field(default=None, gt=0.0)
    structure_translation_xyz: tuple[float, float, float] | None = None
    structure_rotation_rpy_deg: tuple[float, float, float] | None = None
    dt: float | None = Field(default=None, gt=0.0)
    control_update_rate_hz: float | None = Field(default=None, gt=0.0)
    max_iterations: int | None = Field(default=None, gt=0, le=1_000_000)
    uniform_half_range: float | None = Field(default=None, gt=0.0)
    loss_threshold: float | None = Field(default=None, ge=0.0)
    speed_coef: float | None = Field(default=None, gt=0.0)
    relative_altitude_weight: float | None = Field(default=None, ge=0.0)
    max_speed: float | None = Field(default=None, ge=0.0)
    max_acceleration: float | None = Field(default=None, gt=0.0)
    acceleration_lag_tau: float | None = Field(default=None, ge=0.0)
    guidance_velocity_noise_std: float | None = Field(default=None, ge=0.0)
    reconnect_filter_warmup_s: float | None = Field(default=None, ge=0.0)
    reconnect_ramp_initial_weight: float | None = Field(
        default=None, gt=0.0, le=1.0
    )
    reconnect_ramp_duration_s: float | None = Field(default=None, gt=0.0)
    distance_noise_std: float | None = Field(default=None, ge=0.0)
    distance_bias_std: float | None = Field(default=None, ge=0.0)
    range_bias_profile: Literal[
        "none", "aps011_ch2_prf64", "bp400_empirical"
    ] | None = None
    acceleration_noise_std: float | None = Field(default=None, ge=0.0)
    process_acceleration_std: float | None = Field(default=None, ge=0.0)
    barometer_noise_std: float | None = Field(default=None, ge=0.0)
    distance_update_rate_hz: float | None = Field(default=None, gt=0.0)
    acceleration_update_rate_hz: float | None = Field(default=None, gt=0.0)
    barometer_update_rate_hz: float | None = Field(default=None, gt=0.0)

    @model_validator(mode="before")
    @classmethod
    def reject_removed_loss_type(cls, data: Any) -> Any:
        if isinstance(data, dict) and "loss_type" in data:
            raise ValueError(
                "loss_type was removed; use evaluation_metric with 'mae' or 'rmse'"
            )
        return data

    @model_validator(mode="after")
    def reject_multiple_sequential_workers(self):
        if self.execution_mode == "sequential" and self.worker_count not in {
            None,
            1,
        }:
            raise ValueError("worker_count cannot exceed 1 in sequential mode")
        return self


class MonteCarloCreatedResponse(BaseModel):
    batch_id: str
    status: str
    base_seed: int
    execution_mode: Literal["parallel", "sequential"]
    worker_count: int


class MonteCarloCancelResponse(BaseModel):
    batch_id: str
    status: str
    cancellation_requested: bool


class MonteCarloStatusResponse(BaseModel):
    batch_id: str
    status: str
    progress: dict
    run_results: list[dict]
    has_result: bool
    error: dict | None = None


class MonteCarloResultResponse(BaseModel):
    batch_id: str
    status: str
    result: dict


class ScenarioSaveRequest(BaseModel):
    """Canonical scenario document plus its persistence destination."""

    storage_scope: ScenarioStorageScope
    scenario: dict[str, Any]
    overwrite: bool = False


class ScenarioSaveResponse(BaseModel):
    """Metadata returned after a new scenario is persisted."""

    name: str
    source: ScenarioStorageScope
    path: str
    scenario: dict[str, Any]
    overwritten: bool


class ScenarioDeleteResponse(BaseModel):
    """Metadata returned after a user-created scenario is deleted."""

    name: str
    source: ScenarioStorageScope
    path: str
