"""Background simulator execution service for the web layer."""

from __future__ import annotations

import logging
from pathlib import Path
import queue
import secrets
import time
from threading import Thread
from typing import Callable

import numpy as np

from ..schemas import PlaybackMode, RunRequest
from .job_store import JobRecord, JobStore
from .run_overrides import build_simulation_run_overrides
from simulator.config import (
    ControlAlgorithm,
    EkfBackend,
    EkfInitializationMode,
    EvaluationMetric,
    GuidanceBackend,
    GuidanceRuntimeBackend,
    RangeBiasProfile,
    SpatialDimension,
    SimulationConfig,
)
from simulator.core.structures import (
    MAX_STRUCTURE_POINTS,
    StructureKind,
    StructureType,
    get_structure,
)
from simulator.scenarios import (
    algorithm_only_flat_scenario,
    algorithm_only_scenario,
    custom_scenario1,
    custom_scenario2,
    defaults_with_overrides_scenario,
    mixed_control_scenario,
    multiple_point_assignment_scenario,
    prepare_simulation_inputs_for_scenario,
    ScenarioRepository,
)
from simulator.scenarios.models import Scenario
from simulator.app.run_configuration import (
    SimulationRunOverrides,
    build_simulation_run_configuration,
)
from simulator.core.runner import SimulationRunConfiguration
from simulator.core.geometry import relative_altitude_rmse
from simulator.core.engine import PointRuntimeState
from simulator.core.simulation_runner import SimulationRunner


logger = logging.getLogger(__name__)


ScenarioFactory = Callable[[], Scenario]


class SimulatorRunManager:
    """Coordinate background simulator execution for the web app."""

    def __init__(
        self,
        *,
        clock: Callable[[], float] = time.perf_counter,
        display_fps: float = 60.0,
        project_scenario_dir: Path | None = None,
        local_scenario_dir: Path | None = None,
    ) -> None:
        self.job_store = JobStore()
        self._clock = clock
        self._display_interval_s = 1.0 / max(float(display_fps), 1.0)
        builtin_builders: dict[str, ScenarioFactory] = {
            "algorithm_only": algorithm_only_scenario,
            "algorithm_only_flat": algorithm_only_flat_scenario,
            "mixed_control_demo": mixed_control_scenario,
            "defaults_with_overrides": defaults_with_overrides_scenario,
            "multiple_point_assignment": multiple_point_assignment_scenario,
            "custom_scenario1": custom_scenario1,
            "custom_scenario2": custom_scenario2,
        }
        scenarios_dir = Path(__file__).resolve().parents[2] / "scenarios"
        self.scenario_repository = ScenarioRepository(
            builtin_builders,
            project_dir=project_scenario_dir or scenarios_dir / "saved",
            local_dir=local_scenario_dir or scenarios_dir / "local",
        )
        self.scenario_builders: dict[str, ScenarioFactory] = dict(builtin_builders)
        self._sync_repository_scenarios()

    def _sync_repository_scenarios(self) -> None:
        """Expose persisted scenarios through the legacy factory registry."""
        for name in self.scenario_repository.names():
            if name not in self.scenario_builders:
                self.scenario_builders[name] = (
                    lambda scenario_name=name: self.scenario_repository.get(scenario_name)
                )

    def list_scenarios(self) -> dict:
        """Return editor metadata and all loadable scenarios."""
        entries = [
            {
                "name": entry.name,
                "source": entry.source,
                "path": entry.path,
            }
            for entry in self.scenario_repository.entries()
        ]
        # Preserve factories injected by tests or embedding applications.
        known = {entry["name"] for entry in entries}
        entries.extend(
            {"name": name, "source": "builtin", "path": None}
            for name in self.scenario_builders
            if name not in known
        )
        return {
            "scenarios": entries,
            "predefined_structures": [
                {
                    "name": structure.name,
                    "n_points": int(get_structure(structure).shape[0]),
                }
                for structure in StructureType.predefined_options()
            ],
            "structure_kinds": [kind.value for kind in StructureKind],
            "max_parameterized_points": MAX_STRUCTURE_POINTS,
        }

    def get_scenario_document(self, name: str) -> dict:
        """Return one scenario in the canonical editor JSON format."""
        return self.scenario_repository.document(name)

    def save_scenario(
        self,
        document: dict,
        *,
        storage_scope: str,
        overwrite: bool = False,
    ):
        """Persist and register a new or explicitly overwritten scenario."""
        entry, overwritten = self.scenario_repository.save(
            document,
            storage_scope=storage_scope,
            overwrite=overwrite,
        )
        self._sync_repository_scenarios()
        return entry, overwritten

    def delete_scenario(self, name: str):
        """Delete a persisted scenario and remove its runtime factory."""
        entry = self.scenario_repository.delete(name)
        self.scenario_builders.pop(name, None)
        return entry

    def get_options(self) -> dict:
        """Return selectable presets and configurable field metadata."""
        cfg = SimulationConfig()
        return {
            "scenario_names": list(self.scenario_builders.keys()),
            "scenario_defaults": self._build_scenario_defaults(),
            "spatial_dimensions": [dimension.value for dimension in SpatialDimension],
            "control_algorithms": [algorithm.value for algorithm in ControlAlgorithm],
            "ekf_initialization_modes": [mode.value for mode in EkfInitializationMode],
            "ekf_backends": [backend.value for backend in EkfBackend],
            "guidance_backends": [backend.value for backend in GuidanceBackend],
            "guidance_runtime_backends": [
                backend.value for backend in GuidanceRuntimeBackend
            ],
            "range_bias_profiles": [profile.value for profile in RangeBiasProfile],
            "evaluation_metrics": [metric.value for metric in EvaluationMetric],
            "playback_modes": ["realtime", "chunked", "postrun"],
            "configurable_fields": [
                {"name": "seed", "type": "integer", "default": cfg.seed},
                {"name": "spatial_dimension", "type": "enum", "default": cfg.spatial_dimension.value},
                {"name": "compute_point_error", "type": "boolean", "default": False},
                {"name": "control_algorithm", "type": "enum", "default": cfg.control_algorithm.value},
                {"name": "ekf_initialization", "type": "enum", "default": cfg.runtime.ekf_initialization.value},
                {"name": "ekf_backend", "type": "enum", "default": cfg.runtime.ekf_backend.value},
                {
                    "name": "guidance_backend",
                    "type": "enum",
                    "default": cfg.runtime.guidance_backend.value,
                },
                {
                    "name": "guidance_runtime_backend",
                    "type": "enum",
                    "default": cfg.runtime.guidance_runtime_backend.value,
                },
                {
                    "name": "evaluation_metric",
                    "type": "enum",
                    "default": cfg.runtime.evaluation_metric.value,
                },
                {"name": "structure_scale", "type": "float", "default": cfg.structure.scale},
                {"name": "dt", "type": "float", "default": cfg.runtime.dt},
                {"name": "control_update_rate_hz", "type": "float", "default": cfg.runtime.control_update_rate_hz},
                {"name": "max_iterations", "type": "integer", "default": cfg.runtime.max_iterations},
                {"name": "uniform_half_range", "type": "float", "default": cfg.runtime.uniform_half_range},
                {
                    "name": "loss_threshold",
                    "type": "float",
                    "default": cfg.runtime.loss_threshold,
                    "description": "Loss-chart reference line only; does not stop the simulation.",
                },
                {"name": "speed_coef", "type": "float", "default": cfg.runtime.speed_coef},
                {
                    "name": "relative_altitude_weight",
                    "type": "float",
                    "default": cfg.runtime.relative_altitude_weight,
                },
                {"name": "max_speed", "type": "float", "default": cfg.runtime.max_speed},
                {"name": "max_acceleration", "type": "float", "default": cfg.runtime.max_acceleration},
                {"name": "acceleration_lag_tau", "type": "float", "default": cfg.runtime.acceleration_lag_tau},
                {
                    "name": "guidance_velocity_noise_std",
                    "type": "float",
                    "default": cfg.runtime.guidance_velocity_noise_std,
                },
                {
                    "name": "reconnect_filter_warmup_s",
                    "type": "float",
                    "default": cfg.runtime.reconnect_filter_warmup_s,
                },
                {
                    "name": "reconnect_ramp_initial_weight",
                    "type": "float",
                    "default": cfg.runtime.reconnect_ramp_initial_weight,
                },
                {
                    "name": "reconnect_ramp_duration_s",
                    "type": "float",
                    "default": cfg.runtime.reconnect_ramp_duration_s,
                },
                {"name": "distance_noise_std", "type": "float", "default": cfg.sensors.distance_noise_std},
                {"name": "distance_bias_std", "type": "float", "default": cfg.sensors.distance_bias_std},
                {
                    "name": "range_bias_profile",
                    "type": "enum",
                    "default": cfg.sensors.range_bias_profile.value,
                },
                {
                    "name": "acceleration_noise_std",
                    "type": "float",
                    "default": cfg.sensors.acceleration_sensor_noise_std,
                },
                {
                    "name": "process_acceleration_std",
                    "type": "float",
                    "default": cfg.sensors.ekf_process_acceleration_std,
                },
                {"name": "barometer_noise_std", "type": "float", "default": cfg.sensors.barometer_noise_std},
                {"name": "distance_update_rate_hz", "type": "float", "default": cfg.sensors.distance_update_rate_hz},
                {
                    "name": "acceleration_update_rate_hz",
                    "type": "float",
                    "default": cfg.sensors.acceleration_update_rate_hz,
                },
                {"name": "barometer_update_rate_hz", "type": "float", "default": cfg.sensors.barometer_update_rate_hz},
                {"name": "playback_mode", "type": "enum", "default": "realtime"},
                {"name": "chunk_simulation_seconds", "type": "float", "default": 2.0},
                {"name": "chunk_iterations", "type": "integer", "default": 200},
            ],
        }

    def _build_scenario_defaults(self) -> dict:
        """Expose per-scenario initialization metadata for the dashboard.

        Lets the UI show each scenario's own half-range and disable the field
        for scenarios with non-random (explicit/desired) initial positions.
        """
        defaults: dict[str, dict] = {}
        for name, factory in self.scenario_builders.items():
            try:
                initialization = factory().initialization
                half_range = initialization.half_range
                defaults[name] = {
                    "initialization_mode": initialization.mode,
                    "uniform_half_range": None if half_range is None else float(half_range),
                }
            except Exception:  # pragma: no cover - defensive for broken presets
                defaults[name] = {"initialization_mode": None, "uniform_half_range": None}
        return defaults

    def start_run(self, payload: RunRequest) -> JobRecord:
        """Create a new background run."""
        if payload.seed is None:
            payload = payload.model_copy(update={"seed": secrets.randbits(32)})
        provisional_cfg = SimulationConfig(seed=payload.seed)
        if payload.dt is not None:
            provisional_cfg.runtime.dt = float(payload.dt)
        if payload.control_update_rate_hz is not None:
            provisional_cfg.runtime.control_update_rate_hz = float(payload.control_update_rate_hz)
        metadata = self._build_job_metadata(
            payload,
            playback_settings=self._resolve_playback_settings(payload, provisional_cfg),
        )
        max_iterations = payload.max_iterations or SimulationConfig().runtime.max_iterations
        job = self.job_store.create_job(metadata=metadata, max_iterations=max_iterations)
        worker = Thread(target=self._run_job, args=(job.job_id, payload), daemon=True)
        worker.start()
        return job

    def get_job(self, job_id: str) -> JobRecord | None:
        """Fetch one job snapshot by id."""
        return self.job_store.get_job(job_id)

    def cancel_job(self, job_id: str) -> JobRecord | None:
        """Request cancellation for one active job."""
        job = self.job_store.get_job(job_id)
        if job is None:
            return None
        self.job_store.request_cancellation(job_id)
        return self.job_store.get_job(job_id)

    def acknowledge_playback(self, job_id: str) -> tuple[JobRecord, bool] | None:
        """Allow one chunked run to continue after client playback finishes."""
        job = self.job_store.get_job(job_id)
        if job is None:
            return None
        action_applied = self.job_store.acknowledge_playback(job_id)
        updated_job = self.job_store.get_job(job_id)
        assert updated_job is not None
        if action_applied and updated_job.status == "running":
            self.job_store.publish_event(
                job_id,
                event="status",
                data=self._build_status_event_payload(updated_job, include_points=False),
            )
        return updated_job, action_applied

    def pause_job(self, job_id: str) -> tuple[JobRecord, bool] | None:
        """Request pause for one active job."""
        job = self.job_store.get_job(job_id)
        if job is None:
            return None
        action_applied = self.job_store.request_pause(job_id)
        updated_job = self.job_store.get_job(job_id)
        assert updated_job is not None
        if action_applied:
            self.job_store.publish_event(
                job_id,
                event="paused",
                data=self._build_status_event_payload(updated_job, include_points=True),
            )
        return updated_job, action_applied

    def resume_job(self, job_id: str) -> tuple[JobRecord, bool] | None:
        """Resume one paused job."""
        job = self.job_store.get_job(job_id)
        if job is None:
            return None
        action_applied = self.job_store.request_resume(job_id)
        updated_job = self.job_store.get_job(job_id)
        assert updated_job is not None
        if action_applied:
            self.job_store.publish_event(
                job_id,
                event="status",
                data=self._build_status_event_payload(updated_job, include_points=False),
            )
        return updated_job, action_applied

    def get_run_history(self, job_id: str) -> dict | None:
        """Return the frames computed so far for one run (point-major).

        Serves mid-run history for the dashboard timeline when a run is paused
        or stopped before reaching max_iterations. Conversion to JSON-friendly
        lists happens only on demand.
        """
        snapshot = self.job_store.get_history_snapshot(job_id)
        if snapshot is None:
            return None
        frames = snapshot["frames"]
        payload = {
            "job_id": job_id,
            "dt": snapshot["metadata"].get("dt"),
            "frame_count": len(frames),
            "position_history": [],
            "evaluation_histories": snapshot["evaluation_histories"],
            "point_error_histories": snapshot["point_error_histories"],
            "point_error_stddev_history": snapshot["point_error_stddev_history"],
            "communication_history": snapshot["communication_history"],
        }
        if frames:
            payload["position_history"] = self._history_by_point_from_frames(frames).tolist()
        return payload

    def stream_events(self, job_id: str):
        """Yield realtime run events for one job."""
        event_queue = self.job_store.subscribe(job_id)
        try:
            metadata_event = self.job_store.build_metadata_event(job_id)
            while metadata_event is None:
                terminal = self.job_store.build_stream_snapshot(job_id)
                if terminal is not None and terminal["event"] in {"completed", "failed", "cancelled"}:
                    yield terminal
                    return
                try:
                    message = event_queue.get(timeout=15.0)
                except queue.Empty:
                    metadata_event = self.job_store.build_metadata_event(job_id)
                    terminal = self.job_store.build_stream_snapshot(job_id)
                    if metadata_event is None and terminal is not None and terminal["event"] in {
                        "completed",
                        "failed",
                        "cancelled",
                    }:
                        yield terminal
                        return
                    continue
                if message["event"] == "metadata":
                    metadata_event = message
                    break
                if message["event"] in {"completed", "failed", "cancelled"}:
                    yield message
                    return

            yield metadata_event
            snapshot = self.job_store.build_stream_snapshot(job_id)
            if snapshot is None:
                return
            yield snapshot
            if snapshot["event"] in {"completed", "failed", "cancelled"}:
                return

            while True:
                try:
                    message = event_queue.get(timeout=15.0)
                except queue.Empty:
                    heartbeat = self.job_store.build_stream_snapshot(job_id)
                    if heartbeat is None:
                        return
                    yield heartbeat
                    if heartbeat["event"] in {"completed", "failed", "cancelled"}:
                        return
                    continue

                if message["event"] == "metadata":
                    continue
                yield message
                if message["event"] in {"completed", "failed", "cancelled"}:
                    return
        finally:
            self.job_store.unsubscribe(job_id, event_queue)

    def _run_job(self, job_id: str, payload: RunRequest) -> None:
        """Execute the simulator in a worker thread."""
        try:
            initial_status = self.job_store.mark_running(job_id)
            run_config = self._build_run_configuration(payload)
            simulation_inputs = prepare_simulation_inputs_for_scenario(run_config)
            playback_settings = self._resolve_playback_settings(payload, run_config.cfg)

            chunk_history: list[np.ndarray] = []
            chunk_evaluation_histories: dict[str, list[float]] = {
                "mae": [],
                "rmse": [],
            }
            chunk_point_error_histories: dict[str, list[list[float]]] = {
                "mae": [],
                "rmse": [],
            }
            chunk_point_error_stddev_history: list[list[float | None]] = []
            chunk_communication_history: list[list[bool]] = []
            iteration_count = 0
            max_iterations = int(run_config.cfg.runtime.max_iterations)
            metadata = self._build_job_metadata(
                payload,
                resolved_cfg=run_config.cfg,
                playback_settings=playback_settings,
            )
            metadata["point_roles"] = self._resolve_point_roles(simulation_inputs)
            # Persist the resolved metadata (effective dt etc.) so REST reads
            # such as the history endpoint see final values, not raw payload.
            self.job_store.update_metadata(job_id, metadata)
            self.job_store.publish_event(
                job_id,
                event="metadata",
                data={"job_id": job_id, "metadata": metadata},
            )
            playback_mode = playback_settings["playback_mode"]
            chunk_iterations = playback_settings["resolved_chunk_iterations"]
            compute_point_error = bool(payload.compute_point_error)

            self.job_store.set_playback_phase(job_id, "computing")

            self.job_store.publish_event(
                job_id,
                event="paused" if initial_status == "paused" else "status",
                data=self._build_status_event_payload(
                    self.job_store.get_job(job_id),
                    include_points=initial_status == "paused",
                ),
            )

            runner: SimulationRunner | None = None
            last_display_event_at: float | None = None
            performance_started_at: float | None = None
            excluded_wait_seconds = 0.0

            def sample_performance(now: float | None = None) -> dict[str, float | int | None]:
                sample_time = self._clock() if now is None else float(now)
                if performance_started_at is None:
                    active_wall_seconds = 0.0
                else:
                    active_wall_seconds = max(
                        sample_time - performance_started_at - excluded_wait_seconds,
                        0.0,
                    )
                iterations_per_second = (
                    None
                    if iteration_count < 2 or active_wall_seconds <= 0.0
                    else float(iteration_count) / active_wall_seconds
                )
                performance = {
                    "iterations_per_second": iterations_per_second,
                    "realtime_factor": None
                    if iterations_per_second is None
                    else iterations_per_second * float(run_config.cfg.runtime.dt),
                    "active_wall_seconds": active_wall_seconds,
                }
                engine = None if runner is None else getattr(runner, "engine", None)
                timing_snapshot = (
                    None
                    if engine is None
                    else engine.backend_performance_snapshot()
                )
                ekf_elapsed_seconds = float(
                    0.0 if timing_snapshot is None else timing_snapshot["ekf_elapsed_seconds"]
                )
                ekf_event_count = int(
                    0 if timing_snapshot is None else timing_snapshot["ekf_event_count"]
                )
                guidance_elapsed_seconds = float(
                    0.0 if timing_snapshot is None else timing_snapshot["guidance_elapsed_seconds"]
                )
                guidance_update_count = int(
                    0 if timing_snapshot is None else timing_snapshot["guidance_update_count"]
                )
                performance.update(
                    {
                        "ekf_microseconds_per_event": None
                        if ekf_event_count == 0
                        else ekf_elapsed_seconds * 1_000_000.0 / ekf_event_count,
                        "ekf_event_count": ekf_event_count,
                        "ekf_share_percent": None
                        if active_wall_seconds <= 0.0
                        else ekf_elapsed_seconds * 100.0 / active_wall_seconds,
                        "guidance_microseconds_per_update": None
                        if guidance_update_count == 0
                        else guidance_elapsed_seconds * 1_000_000.0 / guidance_update_count,
                        "guidance_update_count": guidance_update_count,
                        "guidance_share_percent": None
                        if active_wall_seconds <= 0.0
                        else guidance_elapsed_seconds * 100.0 / active_wall_seconds,
                    }
                )
                self.job_store.update_performance(job_id, performance)
                return performance

            def wait_if_paused() -> None:
                nonlocal excluded_wait_seconds
                excluded_wait_seconds += self.job_store.wait_until_running(
                    job_id,
                    clock=self._clock,
                )

            def state_callback(state: PointRuntimeState, frame_loss: float) -> None:
                nonlocal iteration_count, last_display_event_at, excluded_wait_seconds
                if self.job_store.is_cancellation_requested(job_id):
                    return
                iteration_count += 1
                points_array = np.asarray(state.positions, dtype=float).copy()
                communication_enabled = np.asarray(
                    state.communication_enabled,
                    dtype=bool,
                ).tolist()
                if runner is None:
                    raise RuntimeError("Simulation runner is unavailable during callback")
                evaluation_metrics = {
                    name: float(value)
                    for name, value in runner.latest_evaluation_metrics.items()
                }
                point_errors_by_metric = {
                    name: np.asarray(values, dtype=float).tolist()
                    for name, values in runner.latest_point_errors_by_metric.items()
                }
                point_error_stddevs = (
                    None
                    if runner.latest_point_error_stddevs is None
                    else self._json_optional_float_list(runner.latest_point_error_stddevs)
                )
                if playback_mode == "chunked":
                    chunk_history.append(points_array)
                    for name, value in evaluation_metrics.items():
                        chunk_evaluation_histories[name].append(float(value))
                    if compute_point_error:
                        for name, values in point_errors_by_metric.items():
                            chunk_point_error_histories[name].append(list(values))
                        if point_error_stddevs is not None:
                            chunk_point_error_stddev_history.append(list(point_error_stddevs))
                    chunk_communication_history.append(communication_enabled)
                points_payload = points_array.tolist()
                self.job_store.update_progress(
                    job_id,
                    iteration_count=iteration_count,
                    max_iterations=max_iterations,
                    latest_points=points_payload,
                    history_frame=points_array,
                    evaluation_metrics=evaluation_metrics,
                    point_errors_by_metric=point_errors_by_metric
                    if compute_point_error
                    else None,
                    point_error_stddevs=point_error_stddevs
                    if compute_point_error
                    else None,
                    communication_enabled=communication_enabled,
                )
                if playback_mode == "realtime":
                    now = self._clock()
                    if (
                        iteration_count != 1
                        and last_display_event_at is not None
                        and now - last_display_event_at < self._display_interval_s
                    ):
                        return
                    last_display_event_at = now
                    performance = sample_performance(now)
                    self.job_store.publish_event(
                        job_id,
                        event="iteration",
                        data={
                            "job_id": job_id,
                            "status": "running",
                            "playback_phase": "computing",
                            "iteration_count": int(iteration_count),
                            "max_iterations": max_iterations,
                            "progress": min(float(iteration_count) / float(max_iterations), 1.0),
                            "points": points_payload,
                            "communication_enabled": communication_enabled,
                            "evaluation_metrics": evaluation_metrics,
                            "point_errors_by_metric": point_errors_by_metric,
                            "point_error_stddevs": point_error_stddevs or [],
                            "performance": performance,
                        },
                    )
                    return

                if playback_mode == "postrun":
                    if iteration_count == 1 or iteration_count == max_iterations or iteration_count % 100 == 0:
                        performance = sample_performance()
                        self.job_store.publish_event(
                            job_id,
                            event="status",
                            data={
                                "job_id": job_id,
                                "status": "running",
                                "playback_phase": "computing",
                                "iteration_count": int(iteration_count),
                                "max_iterations": max_iterations,
                                "progress": min(float(iteration_count) / float(max_iterations), 1.0),
                                "performance": performance,
                            },
                        )
                    return

                if chunk_iterations is None:
                    return
                if len(chunk_history) < chunk_iterations and iteration_count < max_iterations:
                    return

                chunk_history_by_point = self._history_by_point_from_frames(chunk_history)
                performance = sample_performance()
                self.job_store.stage_playback_chunk(
                    job_id,
                    chunk_history=chunk_history_by_point.tolist(),
                    chunk_evaluation_histories={
                        name: list(history)
                        for name, history in chunk_evaluation_histories.items()
                    },
                    chunk_point_error_histories={
                        name: [list(frame) for frame in history]
                        for name, history in chunk_point_error_histories.items()
                    },
                    chunk_point_error_stddev_history=[
                        list(frame) for frame in chunk_point_error_stddev_history
                    ],
                    chunk_communication_history=list(chunk_communication_history),
                    chunk_index=self._resolve_chunk_index(iteration_count, chunk_iterations),
                )
                self.job_store.publish_event(
                    job_id,
                    event="chunk",
                    data={
                        "job_id": job_id,
                        "status": "running",
                        "playback_phase": "playing",
                        "iteration_count": int(iteration_count),
                        "max_iterations": max_iterations,
                        "progress": min(float(iteration_count) / float(max_iterations), 1.0),
                        "position_history": chunk_history_by_point.tolist(),
                        "evaluation_histories": {
                            name: list(history)
                            for name, history in chunk_evaluation_histories.items()
                        },
                        "point_error_histories": {
                            name: [list(frame) for frame in history]
                            for name, history in chunk_point_error_histories.items()
                        },
                        "point_error_stddev_history": [
                            list(frame) for frame in chunk_point_error_stddev_history
                        ],
                        "communication_history": list(chunk_communication_history),
                        "chunk_index": self._resolve_chunk_index(iteration_count, chunk_iterations),
                        "final_chunk": iteration_count >= max_iterations,
                        "performance": performance,
                    },
                )
                playback_wait_started_at = self._clock()
                self.job_store.wait_for_playback_ack(job_id)
                excluded_wait_seconds += max(
                    self._clock() - playback_wait_started_at,
                    0.0,
                )
                if self.job_store.is_cancellation_requested(job_id):
                    return
                chunk_history.clear()
                for history in chunk_evaluation_histories.values():
                    history.clear()
                for history in chunk_point_error_histories.values():
                    history.clear()
                chunk_point_error_stddev_history.clear()
                chunk_communication_history.clear()
                self.job_store.set_playback_phase(job_id, "computing")
                sample_performance()
                self.job_store.publish_event(
                    job_id,
                    event="status",
                    data=self._build_status_event_payload(self.job_store.get_job(job_id), include_points=False),
                )

            runner = SimulationRunner(
                simulation_inputs,
                state_callback=state_callback,
                should_stop=lambda: self.job_store.is_cancellation_requested(job_id),
                wait_if_paused=wait_if_paused,
                compute_point_error=compute_point_error,
                profile_backends=True,
                retain_metric_histories=False,
            )
            performance_started_at = self._clock()
            simulation_result = runner.run()
            final_positions = np.asarray(simulation_result.positions_history[:, -1, :], dtype=float)
            if self.job_store.is_cancellation_requested(job_id):
                performance = sample_performance()
                latest_points = final_positions.tolist()
                latest_communication_enabled = (
                    None
                    if not runner.communication_history
                    else np.asarray(
                        runner.communication_history[-1],
                        dtype=bool,
                    ).tolist()
                )
                cancelled_payload = {
                    "job_id": job_id,
                    "status": "cancelled",
                    "playback_phase": "cancelled",
                    "progress": 1.0 if max_iterations <= 0 else min(float(iteration_count) / float(max_iterations), 1.0),
                    "iteration_count": int(iteration_count),
                    "max_iterations": max_iterations,
                    "points": latest_points,
                    "communication_enabled": latest_communication_enabled,
                    "performance": performance,
                }
                self.job_store.mark_cancelled(
                    job_id,
                    iteration_count=iteration_count,
                    max_iterations=max_iterations,
                    metadata=metadata,
                    latest_points=latest_points,
                    latest_communication_enabled=latest_communication_enabled,
                )
                self.job_store.publish_event(job_id, event="cancelled", data=cancelled_payload)
                return

            history = self.job_store.get_history_frames(job_id) or []
            history_snapshot = self.job_store.get_history_snapshot(job_id) or {}
            communication_history = history_snapshot.get("communication_history", [])
            evaluation_histories = history_snapshot.get("evaluation_histories", {})
            point_error_histories = history_snapshot.get("point_error_histories", {})
            point_error_stddev_history = history_snapshot.get("point_error_stddev_history", [])
            if not compute_point_error:
                point_error_histories = {}
                point_error_stddev_history = []
            if not history:
                history_by_point = np.asarray(simulation_result.positions_history, dtype=float)
            else:
                history_by_point = self._history_by_point_from_frames(history)
            expected_metric_names = {metric.value for metric in EvaluationMetric}
            if set(evaluation_histories) != expected_metric_names or any(
                len(evaluation_histories[name]) != iteration_count
                for name in expected_metric_names
            ):
                raise RuntimeError("Evaluation histories are incomplete")
            if compute_point_error and (
                set(point_error_histories) != expected_metric_names
                or any(
                    len(point_error_histories[name]) != iteration_count
                    for name in expected_metric_names
                )
            ):
                raise RuntimeError("Point-error histories are incomplete")
            if (
                compute_point_error
                and run_config.cfg.runtime.evaluation_metric is EvaluationMetric.MAE
                and len(point_error_stddev_history) != iteration_count
            ):
                raise RuntimeError("Point-error deviation histories are incomplete")
            if not communication_history:
                communication_history = np.asarray(
                    simulation_result.communication_history,
                    dtype=bool,
                ).tolist()

            performance = sample_performance()

            result = {
                "job_id": job_id,
                "status": "completed",
                "playback_phase": "completed",
                "progress": 1.0,
                "iteration_count": int(iteration_count),
                "max_iterations": max_iterations,
                "metadata": metadata,
                "final_positions": final_positions.tolist(),
                "position_history": history_by_point.tolist(),
                "evaluation_histories": {
                    name: list(history)
                    for name, history in evaluation_histories.items()
                },
                "point_error_histories": {
                    name: [list(frame) for frame in history]
                    for name, history in point_error_histories.items()
                },
                "point_error_stddev_history": [
                    list(frame) for frame in point_error_stddev_history
                ],
                "communication_history": [
                    [bool(value) for value in frame]
                    for frame in communication_history
                ],
                "summary": self._build_summary(
                    history_by_point,
                    final_positions,
                    simulation_inputs.targets.desired_relative_altitudes,
                ),
                "performance": performance,
            }
            self.job_store.mark_completed(job_id, result=result)
            self.job_store.publish_event(
                job_id,
                event="completed",
                data=self._build_completed_event_payload(result),
            )
        except Exception as exc:  # pragma: no cover - exercised via API tests
            logger.exception("Simulator web run failed")
            self.job_store.mark_failed(job_id, error_type=type(exc).__name__, message=str(exc))
            self.job_store.publish_event(
                job_id,
                event="failed",
                data={
                    "job_id": job_id,
                    "status": "failed",
                    "playback_phase": "failed",
                    "error": {
                        "type": type(exc).__name__,
                        "message": str(exc),
                    },
                },
            )

    def _build_run_configuration(self, payload: RunRequest) -> SimulationRunConfiguration:
        """Create a fresh simulator run configuration from validated web input."""
        return self.build_run_configuration(
            build_simulation_run_overrides(payload),
            seed=payload.seed,
        )

    def build_run_configuration(
        self,
        overrides: SimulationRunOverrides,
        *,
        seed: int | None,
    ) -> SimulationRunConfiguration:
        """Build one run using the live web scenario catalog."""
        run_configuration = build_simulation_run_configuration(
            overrides,
            seed=seed,
            scenario_builders=self.scenario_builders,
        )
        run_configuration.cfg.visualization.plot = False
        return run_configuration

    def _build_job_metadata(
        self,
        payload: RunRequest,
        resolved_cfg: SimulationConfig | None = None,
        playback_settings: dict | None = None,
    ) -> dict:
        """Return a stable metadata payload for status and result APIs."""
        cfg = resolved_cfg
        metadata = {
            "scenario_name": payload.scenario_name,
            "spatial_dimension": (
                payload.spatial_dimension
                if cfg is None
                else cfg.spatial_dimension.value
            ),
            "seed": payload.seed if cfg is None else cfg.seed,
            "compute_point_error": bool(payload.compute_point_error),
            "control_algorithm": payload.control_algorithm if cfg is None else cfg.control_algorithm.value,
            "ekf_initialization": payload.ekf_initialization
            if cfg is None
            else cfg.runtime.ekf_initialization.value,
            "ekf_backend": payload.ekf_backend if cfg is None else cfg.runtime.ekf_backend.value,
            "guidance_backend": payload.guidance_backend
            if cfg is None
            else cfg.runtime.guidance_backend.value,
            "guidance_runtime_backend": payload.guidance_runtime_backend
            if cfg is None
            else cfg.runtime.guidance_runtime_backend.value,
            "evaluation_metric": (
                payload.evaluation_metric
                if cfg is None
                else cfg.runtime.evaluation_metric.value
            ),
            "structure_scale": payload.structure_scale if cfg is None else cfg.structure.scale,
            "structure_translation_xyz": (
                payload.structure_translation_xyz
                if cfg is None
                else cfg.structure.resolved_translation_xyz()
            ),
            "structure_rotation_rpy_deg": (
                payload.structure_rotation_rpy_deg
                if cfg is None
                else cfg.structure.resolved_rotation_rpy_deg()
            ),
            "structure": self._resolve_structure_metadata(payload),
            "dt": payload.dt if cfg is None else cfg.runtime.dt,
            "control_update_rate_hz": payload.control_update_rate_hz
            if cfg is None
            else cfg.runtime.control_update_rate_hz,
            "max_iterations": payload.max_iterations if cfg is None else cfg.runtime.max_iterations,
            "uniform_half_range": payload.uniform_half_range if cfg is None else cfg.runtime.uniform_half_range,
            "loss_threshold": payload.loss_threshold if cfg is None else cfg.runtime.loss_threshold,
            "speed_coef": payload.speed_coef if cfg is None else cfg.runtime.speed_coef,
            "relative_altitude_weight": (
                payload.relative_altitude_weight
                if cfg is None
                else cfg.runtime.relative_altitude_weight
            ),
            "max_speed": payload.max_speed if cfg is None else cfg.runtime.max_speed,
            "max_acceleration": payload.max_acceleration if cfg is None else cfg.runtime.max_acceleration,
            "acceleration_lag_tau": payload.acceleration_lag_tau if cfg is None else cfg.runtime.acceleration_lag_tau,
            "guidance_velocity_noise_std": payload.guidance_velocity_noise_std
            if cfg is None
            else cfg.runtime.guidance_velocity_noise_std,
            "reconnect_filter_warmup_s": payload.reconnect_filter_warmup_s
            if cfg is None
            else cfg.runtime.reconnect_filter_warmup_s,
            "reconnect_ramp_initial_weight": payload.reconnect_ramp_initial_weight
            if cfg is None
            else cfg.runtime.reconnect_ramp_initial_weight,
            "reconnect_ramp_duration_s": payload.reconnect_ramp_duration_s
            if cfg is None
            else cfg.runtime.reconnect_ramp_duration_s,
            "distance_noise_std": payload.distance_noise_std if cfg is None else cfg.sensors.distance_noise_std,
            "distance_bias_std": payload.distance_bias_std if cfg is None else cfg.sensors.distance_bias_std,
            "range_bias_profile": (
                payload.range_bias_profile
                if cfg is None
                else cfg.sensors.range_bias_profile.value
            ),
            "acceleration_noise_std": payload.acceleration_noise_std
            if cfg is None
            else cfg.sensors.acceleration_sensor_noise_std,
            "process_acceleration_std": payload.process_acceleration_std
            if cfg is None
            else cfg.sensors.ekf_process_acceleration_std,
            "barometer_noise_std": payload.barometer_noise_std if cfg is None else cfg.sensors.barometer_noise_std,
            "distance_update_rate_hz": payload.distance_update_rate_hz
            if cfg is None
            else cfg.sensors.distance_update_rate_hz,
            "acceleration_update_rate_hz": payload.acceleration_update_rate_hz
            if cfg is None
            else cfg.sensors.acceleration_update_rate_hz,
            "barometer_update_rate_hz": payload.barometer_update_rate_hz
            if cfg is None
            else cfg.sensors.barometer_update_rate_hz,
        }
        if playback_settings is not None:
            metadata.update(playback_settings)
        return metadata

    def _resolve_structure_metadata(self, payload: RunRequest) -> dict:
        """Return a compact, serializable structure descriptor for the UI."""
        scenario_factory = self.scenario_builders.get(payload.scenario_name)
        if scenario_factory is None:
            structure = StructureType.Predefined("line")
        else:
            try:
                structure = scenario_factory().structure
            except Exception:
                # Scenario construction errors are reported by the worker after
                # the job exists, preserving the API's structured failure flow.
                return {"kind": "unavailable"}
        return self._serialize_structure_descriptor(structure)

    def _serialize_structure_descriptor(self, structure: StructureType) -> dict:
        descriptor = {"kind": structure.kind.value}
        if structure.kind == StructureKind.PREDEFINED:
            descriptor["name"] = structure.name
        elif structure.kind in {StructureKind.REGULAR_POLYGON, StructureKind.LINE}:
            descriptor["n_points"] = structure.n_points
        return descriptor

    def _resolve_playback_settings(self, payload: RunRequest, cfg: SimulationConfig) -> dict:
        """Resolve the effective web playback mode and chunk size."""
        playback_mode: PlaybackMode = payload.playback_mode
        chunk_simulation_seconds = payload.chunk_simulation_seconds
        chunk_iterations = payload.chunk_iterations
        resolved_chunk_iterations: int | None = None

        if playback_mode == "chunked":
            if chunk_iterations is not None:
                resolved_chunk_iterations = int(chunk_iterations)
            else:
                chunk_seconds = float(chunk_simulation_seconds or 2.0)
                resolved_chunk_iterations = max(int(round(chunk_seconds / float(cfg.runtime.dt))), 1)
            chunk_iterations = int(resolved_chunk_iterations)
            chunk_simulation_seconds = float(chunk_iterations) * float(cfg.runtime.dt)
        else:
            chunk_simulation_seconds = None
            chunk_iterations = None

        return {
            "playback_mode": playback_mode,
            "chunk_simulation_seconds": chunk_simulation_seconds,
            "chunk_iterations": chunk_iterations,
            "resolved_chunk_iterations": resolved_chunk_iterations,
        }

    def _resolve_point_roles(self, simulation_inputs) -> list[str]:
        """Return the initial control mode per point index (stable ordering).

        Read-only: derives roles from the scenario adapter so the frontend can
        colour/label points (e.g. frozen anchors vs algorithm-controlled). Any
        failure degrades gracefully to an empty list rather than failing a run.
        """
        try:
            adapter = simulation_inputs.scenario_adapter
            return [str(adapter.mode_for_point(index)) for index in range(int(adapter.num_points))]
        except Exception:  # pragma: no cover - defensive, roles are optional
            logger.warning("Could not resolve point roles for the run", exc_info=True)
            return []

    def _build_summary(
        self,
        history_by_point: np.ndarray,
        final_positions: np.ndarray,
        desired_relative_altitudes: np.ndarray,
    ) -> dict:
        """Compute lightweight result metrics for the browser UI."""
        mins = np.min(final_positions, axis=0)
        maxs = np.max(final_positions, axis=0)
        return {
            "point_count": int(final_positions.shape[0]),
            "frame_count": int(history_by_point.shape[1]),
            "dimensions": int(final_positions.shape[1]),
            "relative_altitude_rmse_m": relative_altitude_rmse(
                final_positions,
                desired_relative_altitudes,
            ),
            "final_bounding_box": {
                "min": mins.tolist(),
                "max": maxs.tolist(),
            },
        }

    def _build_status_event_payload(self, job: JobRecord | None, *, include_points: bool) -> dict:
        """Serialize one job snapshot for non-terminal stream events."""
        if job is None:
            raise ValueError("Job snapshot is required to build a status payload")
        payload = {
            "job_id": job.job_id,
            "status": job.status,
            "playback_phase": job.playback_phase,
            "iteration_count": int(job.iteration_count),
            "max_iterations": int(job.max_iterations),
            "progress": float(job.progress),
            "performance": None if job.performance is None else dict(job.performance),
        }
        if include_points:
            payload["points"] = None if job.latest_points is None else [list(point) for point in job.latest_points]
            payload["communication_enabled"] = (
                None
                if job.latest_communication_enabled is None
                else list(job.latest_communication_enabled)
            )
            payload["evaluation_metrics"] = (
                {} if job.latest_evaluation_metrics is None else dict(job.latest_evaluation_metrics)
            )
            payload["point_errors_by_metric"] = (
                {}
                if job.latest_point_errors_by_metric is None
                else {
                    name: list(values)
                    for name, values in job.latest_point_errors_by_metric.items()
                }
            )
            payload["point_error_stddevs"] = (
                []
                if job.latest_point_error_stddevs is None
                else list(job.latest_point_error_stddevs)
            )
        return payload

    @staticmethod
    def _build_completed_event_payload(result: dict) -> dict:
        communication_history = result.get("communication_history") or []
        return {
            "job_id": result["job_id"],
            "status": "completed",
            "playback_phase": "completed",
            "progress": 1.0,
            "iteration_count": int(result["iteration_count"]),
            "max_iterations": int(result["max_iterations"]),
            "points": result.get("final_positions"),
            "communication_enabled": (
                None if not communication_history else list(communication_history[-1])
            ),
            "evaluation_metrics": {
                name: float(history[-1])
                for name, history in (result.get("evaluation_histories") or {}).items()
                if history
            },
            "point_errors_by_metric": {
                name: list(history[-1])
                for name, history in (result.get("point_error_histories") or {}).items()
                if history
            },
            "point_error_stddevs": []
            if not result.get("point_error_stddev_history")
            else list(result["point_error_stddev_history"][-1]),
            "summary": result.get("summary"),
            "performance": result.get("performance"),
        }

    def _history_by_point_from_frames(self, history: list[np.ndarray]) -> np.ndarray:
        """Convert time-major history into the point-major shape used by the API."""
        positions_tnp = np.stack(history, axis=0)
        return np.transpose(positions_tnp, (1, 0, 2))

    @staticmethod
    def _json_optional_float_list(values: np.ndarray | None) -> list[float | None]:
        """Convert internal NaN deviation sentinels to JSON null values."""
        if values is None:
            return []
        return [
            float(value) if np.isfinite(value) else None
            for value in np.asarray(values, dtype=float)
        ]

    def _resolve_chunk_index(self, iteration_count: int, chunk_iterations: int) -> int:
        """Return the zero-based chunk index for one accumulated iteration count."""
        return max((int(iteration_count) - 1) // int(chunk_iterations), 0)
