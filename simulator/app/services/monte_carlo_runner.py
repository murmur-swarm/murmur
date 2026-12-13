"""Background job management for web-triggered Monte Carlo batches."""

from __future__ import annotations

import csv
import io
import logging
import queue
import secrets
import threading
import time
from dataclasses import dataclass, field
from uuid import uuid4

from simulator.app.monte_carlo import (
    CSV_FIELDNAMES,
    MonteCarloConfiguration,
    MonteCarloProgress,
    MonteCarloRunResult,
    resolve_worker_count,
    run_monte_carlo,
)
from simulator.app.run_configuration import SimulationRunOverrides

from ..schemas import MonteCarloRunRequest
from .run_overrides import build_simulation_run_overrides


TERMINAL_STATUSES = {"completed", "completed_with_failures", "cancelled", "failed"}
MAX_TOTAL_ITERATIONS = 100_000_000
MAX_TERMINAL_BATCHES = 20


logger = logging.getLogger(__name__)


class MonteCarloBatchConflictError(RuntimeError):
    """Raised when a second batch is requested while one is running."""


@dataclass
class MonteCarloBatchRecord:
    batch_id: str
    base_seed: int
    status: str
    progress: dict
    execution_mode: str = "parallel"
    worker_count: int = 1
    run_results: list[dict] = field(default_factory=list)
    result: dict | None = None
    error: dict | None = None
    cancellation_requested: bool = False

    def to_status_payload(self, *, include_run_results: bool = True) -> dict:
        payload = {
            "batch_id": self.batch_id,
            "status": self.status,
            "execution_mode": self.execution_mode,
            "worker_count": self.worker_count,
            "progress": dict(self.progress),
            "has_result": self.result is not None,
            "error": None if self.error is None else dict(self.error),
        }
        if include_run_results:
            payload["run_results"] = [dict(item) for item in self.run_results]
        return payload


class MonteCarloRunManager:
    """Execute and expose compact Monte Carlo batches."""

    def __init__(self, simulator_run_manager, *, clock=time.perf_counter) -> None:
        self.simulator_run_manager = simulator_run_manager
        self._clock = clock
        self._records: dict[str, MonteCarloBatchRecord] = {}
        self._cancel_events: dict[str, threading.Event] = {}
        self._subscribers: dict[str, list[queue.Queue[dict]]] = {}
        self._last_published_at: dict[str, float] = {}
        self._active_batch_ids: set[str] = set()
        self._workers: dict[str, threading.Thread] = {}
        self._shutting_down = False
        self._lock = threading.Lock()

    def start_batch(self, payload: MonteCarloRunRequest) -> MonteCarloBatchRecord:
        batch_id = uuid4().hex
        with self._lock:
            if self._shutting_down:
                raise MonteCarloBatchConflictError(
                    "The Monte Carlo manager is shutting down"
                )
            if self._active_batch_ids:
                raise MonteCarloBatchConflictError(
                    "A Monte Carlo batch is already running"
                )
            self._active_batch_ids.add(batch_id)
            self._cancel_events[batch_id] = threading.Event()
        base_seed = (
            secrets.randbits(32)
            if payload.base_seed is None
            else int(payload.base_seed)
        )
        try:
            overrides = self._build_overrides(payload)
            base_configuration = self.simulator_run_manager.build_run_configuration(
                overrides,
                seed=base_seed,
            )
            max_iterations = int(base_configuration.cfg.runtime.max_iterations)
            if payload.run_count * max_iterations > MAX_TOTAL_ITERATIONS:
                raise ValueError(
                    "run_count * max_iterations must not exceed "
                    f"{MAX_TOTAL_ITERATIONS:,}"
                )
            monte_carlo_configuration = MonteCarloConfiguration(
                run_configuration=base_configuration,
                run_count=payload.run_count,
                base_seed=base_seed,
                worker_count=payload.worker_count,
                execution_mode=payload.execution_mode,
            )
            worker_count = resolve_worker_count(monte_carlo_configuration)
        except Exception:
            with self._lock:
                self._discard_starting_batch_locked(batch_id)
            raise
        progress = {
            "run_number": 1,
            "run_count": int(payload.run_count),
            "seed": base_seed,
            "iteration": 0,
            "max_iterations": max_iterations,
            "run_progress": 0.0,
            "completed_count": 0,
            "failed_count": 0,
            "batch_progress": 0.0,
            "elapsed_seconds": 0.0,
            "worker_count": worker_count,
            "active_count": 0,
        }
        record = MonteCarloBatchRecord(
            batch_id=batch_id,
            base_seed=base_seed,
            status="pending",
            progress=progress,
            execution_mode=payload.execution_mode,
            worker_count=worker_count,
        )
        worker = threading.Thread(
            target=self._run_batch,
            args=(batch_id, monte_carlo_configuration),
            daemon=True,
        )
        with self._lock:
            if self._shutting_down:
                self._discard_starting_batch_locked(batch_id)
                raise MonteCarloBatchConflictError(
                    "The Monte Carlo manager is shutting down"
                )
            self._records[batch_id] = record
            self._subscribers[batch_id] = []
            self._last_published_at[batch_id] = float("-inf")
            self._workers[batch_id] = worker
            try:
                worker.start()
            except Exception:
                self._discard_starting_batch_locked(batch_id)
                raise
        return self.get_batch(batch_id)

    def get_batch(self, batch_id: str) -> MonteCarloBatchRecord | None:
        with self._lock:
            record = self._records.get(batch_id)
            return None if record is None else self._copy_record(record)

    def cancel_batch(self, batch_id: str) -> MonteCarloBatchRecord | None:
        with self._lock:
            record = self._records.get(batch_id)
            if record is None:
                return None
            if record.status not in TERMINAL_STATUSES:
                record.cancellation_requested = True
                self._cancel_events[batch_id].set()
            return self._copy_record(record)

    def shutdown(self, timeout: float = 5.0) -> bool:
        """Cancel active batches and wait briefly for their worker threads."""
        if timeout < 0:
            raise ValueError("timeout must be non-negative")
        with self._lock:
            self._shutting_down = True
            for batch_id in self._active_batch_ids:
                event = self._cancel_events.get(batch_id)
                if event is not None:
                    event.set()
            workers = list(self._workers.values())
        deadline = time.monotonic() + timeout
        for worker in workers:
            worker.join(timeout=max(deadline - time.monotonic(), 0.0))
        stopped = all(not worker.is_alive() for worker in workers)
        if not stopped:
            logger.warning("Monte Carlo workers did not stop before shutdown timeout")
        return stopped

    def _discard_starting_batch_locked(self, batch_id: str) -> None:
        """Remove all manager state for a batch that never started."""
        self._active_batch_ids.discard(batch_id)
        self._cancel_events.pop(batch_id, None)
        self._records.pop(batch_id, None)
        self._subscribers.pop(batch_id, None)
        self._last_published_at.pop(batch_id, None)
        self._workers.pop(batch_id, None)

    def stream_events(self, batch_id: str):
        event_queue: queue.Queue[dict] = queue.Queue()
        with self._lock:
            record = self._records.get(batch_id)
            if record is None:
                return
            self._subscribers[batch_id].append(event_queue)
            snapshot = {
                "event": "snapshot",
                "data": record.to_status_payload(),
            }
        try:
            yield snapshot
            if snapshot["data"]["status"] in TERMINAL_STATUSES:
                return
            while True:
                try:
                    message = event_queue.get(timeout=15.0)
                except queue.Empty:
                    current = self.get_batch(batch_id)
                    if current is None:
                        return
                    message = {
                        "event": "snapshot",
                        "data": current.to_status_payload(),
                    }
                yield message
                if message["data"].get("status") in TERMINAL_STATUSES:
                    return
        finally:
            with self._lock:
                subscribers = self._subscribers.get(batch_id, [])
                if event_queue in subscribers:
                    subscribers.remove(event_queue)

    def csv_text(self, batch_id: str) -> str | None:
        record = self.get_batch(batch_id)
        if record is None or record.result is None:
            return None
        output = io.StringIO(newline="")
        writer = csv.DictWriter(output, fieldnames=CSV_FIELDNAMES)
        writer.writeheader()
        for run in record.result["runs"]:
            writer.writerow({name: run.get(name) for name in CSV_FIELDNAMES})
        return output.getvalue()

    def _run_batch(
        self,
        batch_id: str,
        configuration: MonteCarloConfiguration,
    ) -> None:
        try:
            self._set_status(batch_id, "running")
            cancel_event = self._cancel_events[batch_id]

            def on_progress(progress: MonteCarloProgress) -> None:
                self._update_progress(batch_id, progress)

            def on_run_result(result: MonteCarloRunResult) -> None:
                with self._lock:
                    record = self._records[batch_id]
                    record.run_results.append(result.to_dict())
                self._publish(batch_id, "run_result", force=True)

            result = run_monte_carlo(
                configuration,
                progress_callback=on_progress,
                run_result_callback=on_run_result,
                should_cancel=cancel_event.is_set,
            )
            with self._lock:
                record = self._records[batch_id]
                record.status = result.status
                record.result = result.to_dict()
            self._publish(batch_id, "completed", force=True)
        except Exception as exc:
            with self._lock:
                record = self._records[batch_id]
                record.status = "failed"
                record.error = {
                    "type": type(exc).__name__,
                    "message": str(exc),
                }
            self._publish(batch_id, "failed", force=True)
        finally:
            with self._lock:
                self._active_batch_ids.discard(batch_id)
                self._workers.pop(batch_id, None)
                self._evict_terminal_batches_locked()

    def _evict_terminal_batches_locked(self) -> None:
        terminal_batch_ids = [
            batch_id
            for batch_id, record in self._records.items()
            if record.status in TERMINAL_STATUSES
        ]
        for batch_id in terminal_batch_ids[:-MAX_TERMINAL_BATCHES]:
            self._records.pop(batch_id, None)
            self._cancel_events.pop(batch_id, None)
            self._subscribers.pop(batch_id, None)
            self._last_published_at.pop(batch_id, None)

    def _set_status(self, batch_id: str, status: str) -> None:
        with self._lock:
            self._records[batch_id].status = status
        self._publish(batch_id, "status", force=True)

    def _update_progress(
        self,
        batch_id: str,
        progress: MonteCarloProgress,
    ) -> None:
        with self._lock:
            self._records[batch_id].progress = progress.to_dict()
        self._publish(batch_id, "progress", force=False)

    def _publish(self, batch_id: str, event: str, *, force: bool) -> None:
        now = self._clock()
        with self._lock:
            record = self._records[batch_id]
            if not force and now - self._last_published_at[batch_id] < 0.1:
                return
            self._last_published_at[batch_id] = now
            message_data = record.to_status_payload(include_run_results=False)
            if event == "run_result":
                message_data["run_result"] = dict(record.run_results[-1])
            message = {"event": event, "data": message_data}
            subscribers = list(self._subscribers[batch_id])
        for subscriber in subscribers:
            subscriber.put(message)

    @staticmethod
    def _build_overrides(payload: MonteCarloRunRequest) -> SimulationRunOverrides:
        return build_simulation_run_overrides(payload)

    @staticmethod
    def _copy_record(record: MonteCarloBatchRecord) -> MonteCarloBatchRecord:
        return MonteCarloBatchRecord(
            batch_id=record.batch_id,
            base_seed=record.base_seed,
            status=record.status,
            progress=dict(record.progress),
            execution_mode=record.execution_mode,
            worker_count=record.worker_count,
            run_results=[dict(item) for item in record.run_results],
            result=None if record.result is None else dict(record.result),
            error=None if record.error is None else dict(record.error),
            cancellation_requested=record.cancellation_requested,
        )
