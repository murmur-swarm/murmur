"""Thread-safe in-memory job storage for simulator web runs."""

from __future__ import annotations

from dataclasses import dataclass, field
import queue
import threading
import time
from typing import Any
from uuid import uuid4


@dataclass
class JobRecord:
    """Mutable state for a background simulator run."""

    job_id: str
    status: str
    progress: float
    iteration_count: int
    max_iterations: int
    metadata: dict[str, Any]
    metadata_ready: bool = False
    playback_phase: str | None = None
    error: dict[str, str] | None = None
    result: dict[str, Any] | None = None
    latest_points: list[list[float]] | None = None
    latest_communication_enabled: list[bool] | None = None
    latest_evaluation_metrics: dict[str, float] | None = None
    latest_point_errors_by_metric: dict[str, list[float]] | None = None
    latest_point_error_stddevs: list[float | None] | None = None
    latest_chunk_history: list[list[list[float]]] | None = None
    latest_chunk_evaluation_histories: dict[str, list[float]] | None = None
    latest_chunk_point_error_histories: dict[str, list[list[float]]] | None = None
    latest_chunk_point_error_stddev_history: list[list[float | None]] | None = None
    latest_chunk_communication_history: list[list[bool]] | None = None
    latest_chunk_index: int | None = None
    awaiting_playback_ack: bool = False
    cancellation_requested: bool = False
    performance: dict[str, float | int | None] | None = None

    def to_status_payload(self) -> dict[str, Any]:
        """Serialize one job record for the status API."""
        return {
            "job_id": self.job_id,
            "status": self.status,
            "progress": float(self.progress),
            "iteration_count": int(self.iteration_count),
            "max_iterations": int(self.max_iterations),
            "metadata": dict(self.metadata),
            "playback_phase": self.playback_phase,
            "error": None if self.error is None else dict(self.error),
            "has_result": self.result is not None,
            "performance": None if self.performance is None else dict(self.performance),
        }


@dataclass
class JobStore:
    """In-memory storage for background jobs."""

    _jobs: dict[str, JobRecord] = field(default_factory=dict)
    _history_frames: dict[str, list[Any]] = field(default_factory=dict)
    _evaluation_histories: dict[str, dict[str, list[float]]] = field(default_factory=dict)
    _point_error_histories: dict[str, dict[str, list[list[float]]]] = field(default_factory=dict)
    _point_error_stddev_histories: dict[str, list[list[float | None]]] = field(default_factory=dict)
    _communication_history: dict[str, list[list[bool]]] = field(default_factory=dict)
    _subscribers: dict[str, list[queue.Queue[dict[str, Any]]]] = field(default_factory=dict)
    _cancellation_events: dict[str, threading.Event] = field(default_factory=dict)
    _run_permission_events: dict[str, threading.Event] = field(default_factory=dict)
    _playback_ack_events: dict[str, threading.Event] = field(default_factory=dict)
    _lock: threading.Lock = field(default_factory=threading.Lock)

    def create_job(self, *, metadata: dict[str, Any], max_iterations: int) -> JobRecord:
        """Create a new pending job entry."""
        job = JobRecord(
            job_id=uuid4().hex,
            status="pending",
            progress=0.0,
            iteration_count=0,
            max_iterations=int(max_iterations),
            metadata=dict(metadata),
            playback_phase="idle",
        )
        with self._lock:
            self._jobs[job.job_id] = job
            self._history_frames[job.job_id] = []
            self._evaluation_histories[job.job_id] = {"mae": [], "rmse": []}
            self._point_error_histories[job.job_id] = {"mae": [], "rmse": []}
            self._point_error_stddev_histories[job.job_id] = []
            self._communication_history[job.job_id] = []
            self._subscribers[job.job_id] = []
            self._cancellation_events[job.job_id] = threading.Event()
            run_permission = threading.Event()
            run_permission.set()
            self._run_permission_events[job.job_id] = run_permission
            playback_ack = threading.Event()
            playback_ack.set()
            self._playback_ack_events[job.job_id] = playback_ack
        return self._copy_job(job.job_id)

    def get_job(self, job_id: str) -> JobRecord | None:
        """Return a snapshot of one job, if present."""
        with self._lock:
            if job_id not in self._jobs:
                return None
            return self._copy_job_locked(job_id)

    def mark_running(self, job_id: str) -> str:
        """Mark a job as actively executing unless it was pre-paused."""
        with self._lock:
            job = self._jobs[job_id]
            if job.status == "pending":
                job.status = "running"
                job.playback_phase = "computing"
                self._run_permission_events[job_id].set()
            return job.status

    def request_cancellation(self, job_id: str) -> bool:
        """Request cooperative cancellation for one active job."""
        with self._lock:
            job = self._jobs[job_id]
            if job.status in {"completed", "failed", "cancelled"}:
                return False
            job.cancellation_requested = True
            self._cancellation_events[job_id].set()
            self._run_permission_events[job_id].set()
            self._playback_ack_events[job_id].set()
            return True

    def request_pause(self, job_id: str) -> bool:
        """Request cooperative pause for one active job."""
        with self._lock:
            job = self._jobs[job_id]
            if job.cancellation_requested:
                return False
            if job.status not in {"pending", "running"}:
                return False
            job.status = "paused"
            job.playback_phase = "paused"
            self._run_permission_events[job_id].clear()
            return True

    def request_resume(self, job_id: str) -> bool:
        """Resume one paused job."""
        with self._lock:
            job = self._jobs[job_id]
            if job.cancellation_requested:
                return False
            if job.status != "paused":
                return False
            job.status = "running"
            if job.awaiting_playback_ack:
                job.playback_phase = "playing"
            else:
                job.playback_phase = "computing"
            self._run_permission_events[job_id].set()
            return True

    def is_cancellation_requested(self, job_id: str) -> bool:
        """Return whether cancellation was requested for one job."""
        with self._lock:
            event = self._cancellation_events.get(job_id)
            return False if event is None else event.is_set()

    def wait_until_running(
        self,
        job_id: str,
        poll_interval_s: float = 0.1,
        *,
        clock=time.monotonic,
    ) -> float:
        """Block while paused and return wall time spent actually waiting."""
        wait_started_at: float | None = None
        while True:
            with self._lock:
                run_permission = self._run_permission_events.get(job_id)
                cancellation_event = self._cancellation_events.get(job_id)
                if run_permission is None or cancellation_event is None:
                    break
                if run_permission.is_set() or cancellation_event.is_set():
                    break
                if wait_started_at is None:
                    wait_started_at = clock()
            run_permission.wait(timeout=poll_interval_s)
        if wait_started_at is None:
            return 0.0
        return max(float(clock()) - float(wait_started_at), 0.0)

    def set_playback_phase(self, job_id: str, playback_phase: str | None) -> None:
        """Update the non-terminal playback phase for one job."""
        with self._lock:
            job = self._jobs[job_id]
            job.playback_phase = playback_phase

    def stage_playback_chunk(
        self,
        job_id: str,
        *,
        chunk_history: list[list[list[float]]],
        chunk_evaluation_histories: dict[str, list[float]] | None = None,
        chunk_point_error_histories: dict[str, list[list[float]]] | None = None,
        chunk_point_error_stddev_history: list[list[float | None]] | None = None,
        chunk_communication_history: list[list[bool]],
        chunk_index: int,
    ) -> None:
        """Store one ready-to-play chunk and block background compute until acked."""
        with self._lock:
            job = self._jobs[job_id]
            job.latest_chunk_history = chunk_history
            job.latest_chunk_evaluation_histories = {
                str(name): list(history)
                for name, history in (chunk_evaluation_histories or {}).items()
            }
            job.latest_chunk_point_error_histories = {
                str(name): [list(frame) for frame in history]
                for name, history in (chunk_point_error_histories or {}).items()
            }
            job.latest_chunk_point_error_stddev_history = [
                list(frame) for frame in (chunk_point_error_stddev_history or [])
            ]
            job.latest_chunk_communication_history = [
                [bool(value) for value in frame]
                for frame in chunk_communication_history
            ]
            job.latest_chunk_index = int(chunk_index)
            job.awaiting_playback_ack = True
            job.playback_phase = "playing"
            self._playback_ack_events[job_id].clear()

    def acknowledge_playback(self, job_id: str) -> bool:
        """Allow background computation to continue after chunk playback finishes."""
        with self._lock:
            job = self._jobs[job_id]
            if not job.awaiting_playback_ack:
                return False
            job.awaiting_playback_ack = False
            job.latest_chunk_history = None
            job.latest_chunk_evaluation_histories = None
            job.latest_chunk_point_error_histories = None
            job.latest_chunk_point_error_stddev_history = None
            job.latest_chunk_communication_history = None
            job.latest_chunk_index = None
            if not job.cancellation_requested and job.status == "running":
                job.playback_phase = "computing"
            self._playback_ack_events[job_id].set()
            return True

    def wait_for_playback_ack(self, job_id: str, poll_interval_s: float = 0.1) -> None:
        """Block background compute until playback acknowledgement or cancellation."""
        while True:
            with self._lock:
                ack_event = self._playback_ack_events.get(job_id)
                cancellation_event = self._cancellation_events.get(job_id)
                if ack_event is None or cancellation_event is None:
                    return
                if ack_event.is_set() or cancellation_event.is_set():
                    return
            ack_event.wait(timeout=poll_interval_s)

    def update_metadata(self, job_id: str, metadata: dict[str, Any]) -> None:
        """Replace the job metadata with resolved values (e.g. effective dt)."""
        with self._lock:
            job = self._jobs[job_id]
            job.metadata = dict(metadata)
            job.metadata_ready = True

    def get_history_frames(self, job_id: str) -> list[Any] | None:
        """Return a snapshot of the frames accumulated so far (None if job unknown)."""
        with self._lock:
            frames = self._history_frames.get(job_id)
            return None if frames is None else list(frames)

    def get_history_snapshot(self, job_id: str) -> dict[str, Any] | None:
        """Return aligned run metadata and histories under one lock."""
        with self._lock:
            job = self._jobs.get(job_id)
            if job is None:
                return None
            frames = self._history_frames.get(job_id) or []
            evaluation_histories = self._evaluation_histories.get(job_id) or {}
            point_error_histories = self._point_error_histories.get(job_id) or {}
            point_error_stddev_history = self._point_error_stddev_histories.get(job_id) or []
            communication_history = self._communication_history.get(job_id) or []
            return {
                "metadata": dict(job.metadata),
                "frames": list(frames),
                "evaluation_histories": {
                    name: list(history)
                    for name, history in evaluation_histories.items()
                },
                "point_error_histories": {
                    name: [list(frame) for frame in history]
                    for name, history in point_error_histories.items()
                },
                "point_error_stddev_history": [list(frame) for frame in point_error_stddev_history],
                "communication_history": [list(frame) for frame in communication_history],
            }

    def update_progress(
        self,
        job_id: str,
        *,
        iteration_count: int,
        max_iterations: int,
        latest_points: list[list[float]] | None = None,
        history_frame: Any | None = None,
        evaluation_metrics: dict[str, float] | None = None,
        point_errors_by_metric: dict[str, list[float]] | None = None,
        point_error_stddevs: list[float | None] | None = None,
        communication_enabled: list[bool] | None = None,
    ) -> None:
        """Update progress counters (and optionally record one history frame).

        The frame is appended under the same lock as the counter update so the
        mid-run history stays consistent with iteration_count. Frames live per
        job, outside JobRecord, so job snapshots stay cheap.
        """
        with self._lock:
            job = self._jobs[job_id]
            job.iteration_count = int(iteration_count)
            job.max_iterations = int(max_iterations)
            if latest_points is not None:
                job.latest_points = latest_points
            if communication_enabled is not None:
                job.latest_communication_enabled = [
                    bool(value) for value in communication_enabled
                ]
            if evaluation_metrics is not None:
                job.latest_evaluation_metrics = {
                    str(name): float(value)
                    for name, value in evaluation_metrics.items()
                }
            if point_errors_by_metric is not None:
                job.latest_point_errors_by_metric = {
                    str(name): list(values)
                    for name, values in point_errors_by_metric.items()
                }
            if point_error_stddevs is not None:
                job.latest_point_error_stddevs = list(point_error_stddevs)
            if history_frame is not None:
                frames = self._history_frames.get(job_id)
                if frames is not None:
                    frames.append(history_frame)
            if evaluation_metrics is not None:
                histories = self._evaluation_histories.get(job_id)
                if histories is not None:
                    for name, value in evaluation_metrics.items():
                        histories.setdefault(str(name), []).append(float(value))
            if point_errors_by_metric is not None:
                histories = self._point_error_histories.get(job_id)
                if histories is not None:
                    for name, values in point_errors_by_metric.items():
                        histories.setdefault(str(name), []).append(list(values))
            if point_error_stddevs is not None:
                histories = self._point_error_stddev_histories.get(job_id)
                if histories is not None:
                    histories.append(list(point_error_stddevs))
            if communication_enabled is not None:
                communication_history = self._communication_history.get(job_id)
                if communication_history is not None:
                    communication_history.append(
                        [bool(value) for value in communication_enabled]
                    )
            if max_iterations <= 0:
                job.progress = 1.0
            else:
                job.progress = min(float(iteration_count) / float(max_iterations), 1.0)

    def update_performance(
        self,
        job_id: str,
        performance: dict[str, float | int | None],
    ) -> None:
        """Store the latest lightweight performance snapshot for one run."""
        with self._lock:
            self._jobs[job_id].performance = dict(performance)

    def mark_completed(self, job_id: str, *, result: dict[str, Any]) -> None:
        """Store the final job result."""
        with self._lock:
            job = self._jobs[job_id]
            job.status = "completed"
            job.playback_phase = "completed"
            job.progress = 1.0
            job.iteration_count = int(result["iteration_count"])
            job.max_iterations = int(result["max_iterations"])
            job.result = dict(result)
            job.performance = (
                None
                if result.get("performance") is None
                else dict(result["performance"])
            )
            job.latest_points = result.get("final_positions")
            communication_history = result.get("communication_history") or []
            job.latest_communication_enabled = (
                None
                if not communication_history
                else [bool(value) for value in communication_history[-1]]
            )
            job.latest_evaluation_metrics = None
            job.latest_point_errors_by_metric = None
            job.latest_point_error_stddevs = None
            job.awaiting_playback_ack = False
            job.latest_chunk_history = None
            job.latest_chunk_evaluation_histories = None
            job.latest_chunk_point_error_histories = None
            job.latest_chunk_point_error_stddev_history = None
            job.latest_chunk_communication_history = None
            job.latest_chunk_index = None
            self._run_permission_events[job_id].set()
            self._playback_ack_events[job_id].set()

    def mark_failed(self, job_id: str, *, error_type: str, message: str) -> None:
        """Record a terminal job failure."""
        with self._lock:
            job = self._jobs[job_id]
            job.status = "failed"
            job.playback_phase = "failed"
            job.error = {"type": error_type, "message": message}
            job.latest_chunk_history = None
            job.latest_chunk_evaluation_histories = None
            job.latest_chunk_point_error_histories = None
            job.latest_chunk_point_error_stddev_history = None
            job.latest_chunk_communication_history = None
            job.latest_chunk_index = None
            self._run_permission_events[job_id].set()
            self._playback_ack_events[job_id].set()

    def mark_cancelled(
        self,
        job_id: str,
        *,
        iteration_count: int,
        max_iterations: int,
        metadata: dict[str, Any],
        latest_points: list[list[float]] | None = None,
        latest_communication_enabled: list[bool] | None = None,
    ) -> None:
        """Record a terminal cancellation state for one job."""
        with self._lock:
            job = self._jobs[job_id]
            job.status = "cancelled"
            job.cancellation_requested = True
            job.playback_phase = "cancelled"
            job.iteration_count = int(iteration_count)
            job.max_iterations = int(max_iterations)
            job.metadata = dict(metadata)
            job.metadata_ready = True
            job.latest_points = latest_points
            job.latest_communication_enabled = (
                None
                if latest_communication_enabled is None
                else [bool(value) for value in latest_communication_enabled]
            )
            job.latest_evaluation_metrics = None
            job.latest_point_errors_by_metric = None
            job.latest_point_error_stddevs = None
            job.awaiting_playback_ack = False
            job.latest_chunk_history = None
            job.latest_chunk_evaluation_histories = None
            job.latest_chunk_point_error_histories = None
            job.latest_chunk_point_error_stddev_history = None
            job.latest_chunk_communication_history = None
            job.latest_chunk_index = None
            if max_iterations <= 0:
                job.progress = 1.0
            else:
                job.progress = min(float(iteration_count) / float(max_iterations), 1.0)
            self._run_permission_events[job_id].set()
            self._playback_ack_events[job_id].set()

    def publish_event(self, job_id: str, *, event: str, data: dict[str, Any]) -> None:
        """Publish one stream event to all active subscribers."""
        with self._lock:
            subscribers = list(self._subscribers.get(job_id, ()))
        message = {"event": event, "data": data}
        for subscriber in subscribers:
            subscriber.put(message)

    def subscribe(self, job_id: str) -> queue.Queue[dict[str, Any]]:
        """Register a new event subscriber for one job."""
        event_queue: queue.Queue[dict[str, Any]] = queue.Queue()
        with self._lock:
            if job_id not in self._jobs:
                raise KeyError(job_id)
            self._subscribers.setdefault(job_id, []).append(event_queue)
        return event_queue

    def unsubscribe(self, job_id: str, event_queue: queue.Queue[dict[str, Any]]) -> None:
        """Remove one subscriber from a job event stream."""
        with self._lock:
            subscribers = self._subscribers.get(job_id)
            if not subscribers:
                return
            if event_queue in subscribers:
                subscribers.remove(event_queue)

    def build_stream_snapshot(self, job_id: str) -> dict[str, Any] | None:
        """Return the best immediate event for a new subscriber."""
        with self._lock:
            if job_id not in self._jobs:
                return None
            job = self._jobs[job_id]
            if job.status == "completed" and job.result is not None:
                return {
                    "event": "completed",
                    "data": self._build_completed_event_data(job),
                }
            if job.status == "failed":
                return {
                    "event": "failed",
                    "data": {
                        "job_id": job.job_id,
                        "status": job.status,
                        "playback_phase": job.playback_phase,
                        "error": None if job.error is None else dict(job.error),
                    },
                }
            if job.awaiting_playback_ack and job.latest_chunk_history is not None:
                return {
                    "event": "chunk",
                    "data": {
                        "job_id": job.job_id,
                        "status": job.status,
                        "playback_phase": job.playback_phase,
                        "iteration_count": int(job.iteration_count),
                        "max_iterations": int(job.max_iterations),
                        "progress": float(job.progress),
                        "performance": None if job.performance is None else dict(job.performance),
                        "position_history": [list(point_history) for point_history in job.latest_chunk_history],
                        "evaluation_histories": {}
                        if job.latest_chunk_evaluation_histories is None
                        else {
                            name: list(history)
                            for name, history in job.latest_chunk_evaluation_histories.items()
                        },
                        "point_error_histories": {}
                        if job.latest_chunk_point_error_histories is None
                        else {
                            name: [list(frame) for frame in history]
                            for name, history in job.latest_chunk_point_error_histories.items()
                        },
                        "point_error_stddev_history": []
                        if job.latest_chunk_point_error_stddev_history is None
                        else [list(frame) for frame in job.latest_chunk_point_error_stddev_history],
                        "communication_history": []
                        if job.latest_chunk_communication_history is None
                        else [list(frame) for frame in job.latest_chunk_communication_history],
                        "chunk_index": job.latest_chunk_index,
                    },
                }
            if job.status == "paused":
                return {
                    "event": "paused",
                    "data": {
                        "job_id": job.job_id,
                        "status": job.status,
                        "playback_phase": job.playback_phase,
                        "iteration_count": int(job.iteration_count),
                        "max_iterations": int(job.max_iterations),
                        "progress": float(job.progress),
                        "points": None if job.latest_points is None else [list(point) for point in job.latest_points],
                        "communication_enabled": None
                        if job.latest_communication_enabled is None
                        else list(job.latest_communication_enabled),
                        "evaluation_metrics": None
                        if job.latest_evaluation_metrics is None
                        else dict(job.latest_evaluation_metrics),
                        "point_errors_by_metric": {}
                        if job.latest_point_errors_by_metric is None
                        else {
                            name: list(values)
                            for name, values in job.latest_point_errors_by_metric.items()
                        },
                        "point_error_stddevs": []
                        if job.latest_point_error_stddevs is None
                        else list(job.latest_point_error_stddevs),
                        "performance": None if job.performance is None else dict(job.performance),
                    },
                }
            if job.status == "cancelled":
                return {
                    "event": "cancelled",
                    "data": {
                        "job_id": job.job_id,
                        "status": job.status,
                        "playback_phase": job.playback_phase,
                        "iteration_count": int(job.iteration_count),
                        "max_iterations": int(job.max_iterations),
                        "progress": float(job.progress),
                        "points": None if job.latest_points is None else [list(point) for point in job.latest_points],
                        "communication_enabled": None
                        if job.latest_communication_enabled is None
                        else list(job.latest_communication_enabled),
                        "evaluation_metrics": None
                        if job.latest_evaluation_metrics is None
                        else dict(job.latest_evaluation_metrics),
                        "point_errors_by_metric": {}
                        if job.latest_point_errors_by_metric is None
                        else {
                            name: list(values)
                            for name, values in job.latest_point_errors_by_metric.items()
                        },
                        "point_error_stddevs": []
                        if job.latest_point_error_stddevs is None
                        else list(job.latest_point_error_stddevs),
                        "performance": None if job.performance is None else dict(job.performance),
                    },
                }
            if job.latest_points is not None:
                return {
                    "event": "iteration",
                    "data": {
                        "job_id": job.job_id,
                        "status": job.status,
                        "playback_phase": job.playback_phase,
                        "iteration_count": int(job.iteration_count),
                        "max_iterations": int(job.max_iterations),
                        "progress": float(job.progress),
                        "points": job.latest_points,
                        "communication_enabled": None
                        if job.latest_communication_enabled is None
                        else list(job.latest_communication_enabled),
                        "evaluation_metrics": None
                        if job.latest_evaluation_metrics is None
                        else dict(job.latest_evaluation_metrics),
                        "point_errors_by_metric": {}
                        if job.latest_point_errors_by_metric is None
                        else {
                            name: list(values)
                            for name, values in job.latest_point_errors_by_metric.items()
                        },
                        "point_error_stddevs": []
                        if job.latest_point_error_stddevs is None
                        else list(job.latest_point_error_stddevs),
                        "performance": None if job.performance is None else dict(job.performance),
                    },
                }
            return {
                "event": "status",
                "data": {
                    "job_id": job.job_id,
                    "status": job.status,
                    "playback_phase": job.playback_phase,
                    "iteration_count": int(job.iteration_count),
                    "max_iterations": int(job.max_iterations),
                    "progress": float(job.progress),
                    "performance": None if job.performance is None else dict(job.performance),
                },
            }

    def build_metadata_event(self, job_id: str) -> dict[str, Any] | None:
        """Return resolved metadata for the bootstrap event of one SSE connection."""
        with self._lock:
            job = self._jobs.get(job_id)
            if job is None or not job.metadata_ready:
                return None
            return {
                "event": "metadata",
                "data": {
                    "job_id": job.job_id,
                    "metadata": dict(job.metadata),
                },
            }

    @staticmethod
    def _build_completed_event_data(job: JobRecord) -> dict[str, Any]:
        result = job.result or {}
        communication_history = result.get("communication_history") or []
        return {
            "job_id": job.job_id,
            "status": "completed",
            "playback_phase": "completed",
            "progress": 1.0,
            "iteration_count": int(job.iteration_count),
            "max_iterations": int(job.max_iterations),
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
            "performance": None if job.performance is None else dict(job.performance),
        }

    def _copy_job(self, job_id: str) -> JobRecord:
        with self._lock:
            return self._copy_job_locked(job_id)

    def _copy_job_locked(self, job_id: str) -> JobRecord:
        source = self._jobs[job_id]
        return JobRecord(
            job_id=source.job_id,
            status=source.status,
            progress=source.progress,
            iteration_count=source.iteration_count,
            max_iterations=source.max_iterations,
            metadata=dict(source.metadata),
            metadata_ready=source.metadata_ready,
            playback_phase=source.playback_phase,
            error=None if source.error is None else dict(source.error),
            result=None if source.result is None else dict(source.result),
            latest_points=None if source.latest_points is None else [list(point) for point in source.latest_points],
            latest_communication_enabled=None
            if source.latest_communication_enabled is None
            else list(source.latest_communication_enabled),
            latest_evaluation_metrics=None
            if source.latest_evaluation_metrics is None
            else dict(source.latest_evaluation_metrics),
            latest_point_errors_by_metric=None
            if source.latest_point_errors_by_metric is None
            else {
                name: list(values)
                for name, values in source.latest_point_errors_by_metric.items()
            },
            latest_point_error_stddevs=None
            if source.latest_point_error_stddevs is None
            else list(source.latest_point_error_stddevs),
            latest_chunk_history=None
            if source.latest_chunk_history is None
            else [[list(frame) for frame in point_history] for point_history in source.latest_chunk_history],
            latest_chunk_evaluation_histories=None
            if source.latest_chunk_evaluation_histories is None
            else {
                name: list(history)
                for name, history in source.latest_chunk_evaluation_histories.items()
            },
            latest_chunk_point_error_histories=None
            if source.latest_chunk_point_error_histories is None
            else {
                name: [list(frame) for frame in history]
                for name, history in source.latest_chunk_point_error_histories.items()
            },
            latest_chunk_point_error_stddev_history=None
            if source.latest_chunk_point_error_stddev_history is None
            else [list(frame) for frame in source.latest_chunk_point_error_stddev_history],
            latest_chunk_communication_history=None
            if source.latest_chunk_communication_history is None
            else [list(frame) for frame in source.latest_chunk_communication_history],
            latest_chunk_index=source.latest_chunk_index,
            awaiting_playback_ack=source.awaiting_playback_ack,
            cancellation_requested=source.cancellation_requested,
            performance=None if source.performance is None else dict(source.performance),
        )
