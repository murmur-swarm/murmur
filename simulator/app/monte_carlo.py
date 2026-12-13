"""Headless Monte Carlo simulation execution."""

from __future__ import annotations

import csv
import os
import queue
import secrets
import time
from concurrent.futures import FIRST_COMPLETED, ProcessPoolExecutor, wait
from copy import deepcopy
from dataclasses import asdict, dataclass, field
from multiprocessing import get_context
from pathlib import Path
from typing import Callable, Literal

import numpy as np
from threadpoolctl import ThreadpoolController

from simulator.scenarios import prepare_simulation_inputs_for_scenario
from simulator.core.runner import SimulationRunConfiguration
from simulator.core.simulation_runner import SimulationRunner


RunStatus = Literal["completed", "failed", "cancelled"]
ProgressCallback = Callable[["MonteCarloProgress"], None]
RunResultCallback = Callable[["MonteCarloRunResult"], None]
CancelPredicate = Callable[[], bool]


@dataclass(frozen=True, slots=True)
class MonteCarloConfiguration:
    """Configuration for repeated runs that differ only by seed."""

    run_configuration: SimulationRunConfiguration
    run_count: int
    base_seed: int | None = None
    worker_count: int | None = None
    execution_mode: Literal["parallel", "sequential"] = "parallel"

    def __post_init__(self) -> None:
        if (
            isinstance(self.run_count, bool)
            or not isinstance(self.run_count, int)
            or self.run_count <= 0
        ):
            raise ValueError("run_count must be a positive integer")
        if self.base_seed is not None and (
            isinstance(self.base_seed, bool)
            or int(self.base_seed) != self.base_seed
            or self.base_seed < 0
        ):
            raise ValueError("base_seed must be a non-negative integer or None")
        if self.worker_count is not None and (
            isinstance(self.worker_count, bool)
            or not isinstance(self.worker_count, int)
            or self.worker_count <= 0
        ):
            raise ValueError("worker_count must be a positive integer or None")
        if self.execution_mode not in {"parallel", "sequential"}:
            raise ValueError("execution_mode must be 'parallel' or 'sequential'")
        if self.execution_mode == "sequential" and self.worker_count not in {
            None,
            1,
        }:
            raise ValueError("worker_count cannot exceed 1 in sequential mode")


@dataclass(frozen=True, slots=True)
class MonteCarloProgress:
    """One progress snapshot emitted while a batch is running.

    In parallel mode, ``run_number``, ``seed``, ``iteration``, and
    ``run_progress`` describe the lowest-numbered active seed. ``batch_progress``
    remains the aggregate fraction across all requested seeds.
    """

    run_number: int
    run_count: int
    seed: int
    iteration: int
    max_iterations: int
    run_progress: float
    completed_count: int
    failed_count: int
    batch_progress: float
    elapsed_seconds: float
    worker_count: int = 1
    active_count: int = 1

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass(frozen=True, slots=True)
class MonteCarloRunResult:
    """Compact result for one seed."""

    run_number: int
    seed: int
    status: RunStatus
    evaluation_metric: str
    final_evaluation_value: float | None
    minimum_evaluation_value: float | None
    mean_evaluation_value: float | None
    iteration_count: int
    duration_seconds: float
    relative_altitude_rmse_m: float | None = None
    error_type: str | None = None
    error_message: str | None = None

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass(frozen=True, slots=True)
class MetricStatistics:
    """Descriptive statistics for one numeric result metric."""

    count: int
    minimum: float | None
    maximum: float | None
    mean: float | None
    median: float | None
    std: float | None
    p5: float | None
    p95: float | None

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass(frozen=True, slots=True)
class MonteCarloSummary:
    """Batch-level counts and successful-run metric distributions."""

    successful_count: int
    failed_count: int
    cancelled_count: int
    final_evaluation_value: MetricStatistics
    minimum_evaluation_value: MetricStatistics
    mean_evaluation_value: MetricStatistics
    duration_seconds: MetricStatistics
    relative_altitude_rmse_m: MetricStatistics = field(
        default_factory=lambda: MetricStatistics(
            0, None, None, None, None, None, None, None
        )
    )

    def to_dict(self) -> dict:
        return {
            "successful_count": self.successful_count,
            "failed_count": self.failed_count,
            "cancelled_count": self.cancelled_count,
            "final_evaluation_value": self.final_evaluation_value.to_dict(),
            "minimum_evaluation_value": self.minimum_evaluation_value.to_dict(),
            "mean_evaluation_value": self.mean_evaluation_value.to_dict(),
            "duration_seconds": self.duration_seconds.to_dict(),
            "relative_altitude_rmse_m": self.relative_altitude_rmse_m.to_dict(),
        }


@dataclass(frozen=True, slots=True)
class MonteCarloResult:
    """Complete compact result for a Monte Carlo batch."""

    base_seed: int
    evaluation_metric: str
    requested_run_count: int
    status: Literal["completed", "completed_with_failures", "cancelled"]
    elapsed_seconds: float
    runs: tuple[MonteCarloRunResult, ...]
    summary: MonteCarloSummary
    worker_count: int = 1

    def to_dict(self) -> dict:
        return {
            "base_seed": self.base_seed,
            "evaluation_metric": self.evaluation_metric,
            "requested_run_count": self.requested_run_count,
            "status": self.status,
            "elapsed_seconds": self.elapsed_seconds,
            "runs": [run.to_dict() for run in self.runs],
            "summary": self.summary.to_dict(),
            "worker_count": self.worker_count,
        }


def _statistics(values: list[float]) -> MetricStatistics:
    if not values:
        return MetricStatistics(0, None, None, None, None, None, None, None)
    array = np.asarray(values, dtype=float)
    return MetricStatistics(
        count=int(array.size),
        minimum=float(np.min(array)),
        maximum=float(np.max(array)),
        mean=float(np.mean(array)),
        median=float(np.median(array)),
        std=float(np.std(array, ddof=0)),
        p5=float(np.percentile(array, 5)),
        p95=float(np.percentile(array, 95)),
    )


def _build_summary(runs: list[MonteCarloRunResult]) -> MonteCarloSummary:
    successful = [run for run in runs if run.status == "completed"]
    return MonteCarloSummary(
        successful_count=len(successful),
        failed_count=sum(run.status == "failed" for run in runs),
        cancelled_count=sum(run.status == "cancelled" for run in runs),
        final_evaluation_value=_statistics(
            [
                run.final_evaluation_value
                for run in successful
                if run.final_evaluation_value is not None
            ]
        ),
        minimum_evaluation_value=_statistics(
            [
                run.minimum_evaluation_value
                for run in successful
                if run.minimum_evaluation_value is not None
            ]
        ),
        mean_evaluation_value=_statistics(
            [
                run.mean_evaluation_value
                for run in successful
                if run.mean_evaluation_value is not None
            ]
        ),
        duration_seconds=_statistics([run.duration_seconds for run in successful]),
        relative_altitude_rmse_m=_statistics(
            [
                run.relative_altitude_rmse_m
                for run in successful
                if run.relative_altitude_rmse_m is not None
            ]
        ),
    )


def resolve_worker_count(configuration: MonteCarloConfiguration) -> int:
    """Resolve and cap the requested process count for one batch."""
    if configuration.execution_mode == "sequential":
        return 1
    process_cpu_count = getattr(os, "process_cpu_count", os.cpu_count)
    available_cpus = process_cpu_count() or os.cpu_count() or 1
    requested = configuration.worker_count or available_cpus
    return max(1, min(int(requested), configuration.run_count, available_cpus))


@dataclass(frozen=True, slots=True)
class _SeedTask:
    run_configuration: SimulationRunConfiguration
    run_number: int
    seed: int


_PROCESS_CANCEL_EVENT = None
_PROCESS_PROGRESS_QUEUE = None
_PROCESS_THREADPOOL_CONTROLLER = None
_PROCESS_THREADPOOL_LIMITER = None


def _initialize_worker(cancel_event, progress_queue) -> None:
    global _PROCESS_CANCEL_EVENT, _PROCESS_PROGRESS_QUEUE
    global _PROCESS_THREADPOOL_CONTROLLER, _PROCESS_THREADPOOL_LIMITER
    _PROCESS_CANCEL_EVENT = cancel_event
    _PROCESS_PROGRESS_QUEUE = progress_queue
    _PROCESS_THREADPOOL_CONTROLLER = ThreadpoolController()
    _PROCESS_THREADPOOL_LIMITER = _PROCESS_THREADPOOL_CONTROLLER.limit(limits=1)


def _execute_seed(
    task: _SeedTask,
    *,
    should_cancel: CancelPredicate,
    iteration_callback: Callable[[int], None],
    clock: Callable[[], float] = time.perf_counter,
) -> MonteCarloRunResult:
    """Execute one isolated seed and convert simulation errors into run results."""
    run_configuration = deepcopy(task.run_configuration)
    run_configuration.cfg.seed = task.seed
    run_configuration.cfg.visualization.plot = False
    max_iterations = int(run_configuration.cfg.runtime.max_iterations)
    evaluation_metric = run_configuration.cfg.runtime.evaluation_metric.value
    iteration_count = 0
    run_started_at = clock()
    try:
        simulation_inputs = prepare_simulation_inputs_for_scenario(run_configuration)

        def on_iteration(completed_iterations: int) -> None:
            nonlocal iteration_count
            iteration_count = int(completed_iterations)
            iteration_callback(iteration_count)

        runner = SimulationRunner(
            simulation_inputs,
            should_stop=should_cancel,
            compute_point_error=False,
            collect_ekf_diagnostics=False,
        )
        simulation_result = runner.run_summary(iteration_callback=on_iteration)
        iteration_count = simulation_result.iteration_count
        cancelled = should_cancel() and iteration_count < max_iterations
        return MonteCarloRunResult(
            run_number=task.run_number,
            seed=task.seed,
            status="cancelled" if cancelled else "completed",
            evaluation_metric=evaluation_metric,
            final_evaluation_value=simulation_result.final_evaluation_value,
            minimum_evaluation_value=simulation_result.minimum_evaluation_value,
            mean_evaluation_value=simulation_result.mean_evaluation_value,
            iteration_count=iteration_count,
            duration_seconds=max(clock() - run_started_at, 0.0),
            relative_altitude_rmse_m=(
                simulation_result.relative_altitude_rmse_m
            ),
        )
    except Exception as exc:
        return MonteCarloRunResult(
            run_number=task.run_number,
            seed=task.seed,
            status="failed",
            evaluation_metric=evaluation_metric,
            final_evaluation_value=None,
            minimum_evaluation_value=None,
            mean_evaluation_value=None,
            iteration_count=iteration_count,
            duration_seconds=max(clock() - run_started_at, 0.0),
            error_type=type(exc).__name__,
            error_message=str(exc),
        )


def _process_seed(task: _SeedTask) -> MonteCarloRunResult:
    def report_iteration(iteration: int) -> None:
        try:
            _PROCESS_PROGRESS_QUEUE.put_nowait((task.run_number, iteration))
        except queue.Full:
            pass

    return _execute_seed(
        task,
        should_cancel=_PROCESS_CANCEL_EVENT.is_set,
        iteration_callback=report_iteration,
    )


class _ProgressTracker:
    def __init__(
        self,
        configuration: MonteCarloConfiguration,
        *,
        base_seed: int,
        worker_count: int,
        callback: ProgressCallback | None,
        batch_started_at: float,
        clock: Callable[[], float],
    ) -> None:
        self.configuration = configuration
        self.base_seed = base_seed
        self.worker_count = worker_count
        self.callback = callback
        self.batch_started_at = batch_started_at
        self.clock = clock
        self.max_iterations = int(
            configuration.run_configuration.cfg.runtime.max_iterations
        )
        self.iterations: dict[int, int] = {}
        self.fractions: dict[int, float] = {}
        self.completed_count = 0
        self.failed_count = 0
        self._last_run_number = 1

    def start(self, run_number: int) -> None:
        self.iterations[run_number] = 0
        self.fractions[run_number] = 0.0
        self._last_run_number = run_number
        self.emit()

    def advance(self, run_number: int, iteration: int) -> None:
        if run_number not in self.iterations:
            return
        self.iterations[run_number] = max(self.iterations[run_number], int(iteration))
        self.fractions[run_number] = min(
            self.iterations[run_number] / self.max_iterations,
            1.0,
        )
        self.emit()

    def finish(self, result: MonteCarloRunResult) -> None:
        self.iterations.pop(result.run_number, None)
        if result.status == "completed":
            self.completed_count += 1
            self.fractions[result.run_number] = 1.0
        elif result.status == "failed":
            self.failed_count += 1
            self.fractions[result.run_number] = 1.0
        else:
            self.fractions[result.run_number] = min(
                result.iteration_count / self.max_iterations,
                1.0,
            )
        self._last_run_number = result.run_number
        self.emit(result=result)

    def discard(self, run_number: int) -> None:
        """Forget a seed that was cancelled before it produced any work."""
        self.iterations.pop(run_number, None)
        self.fractions.pop(run_number, None)
        self._last_run_number = run_number

    def emit(self, *, result: MonteCarloRunResult | None = None) -> None:
        if self.callback is None:
            return
        if self.iterations:
            run_number = min(self.iterations)
            iteration = self.iterations[run_number]
        else:
            run_number = (
                result.run_number if result is not None else self._last_run_number
            )
            iteration = result.iteration_count if result is not None else 0
        run_fraction = min(iteration / self.max_iterations, 1.0)
        self.callback(
            MonteCarloProgress(
                run_number=run_number,
                run_count=self.configuration.run_count,
                seed=self.base_seed + run_number - 1,
                iteration=iteration,
                max_iterations=self.max_iterations,
                run_progress=run_fraction,
                completed_count=self.completed_count,
                failed_count=self.failed_count,
                batch_progress=min(
                    sum(self.fractions.values()) / self.configuration.run_count,
                    1.0,
                ),
                elapsed_seconds=max(self.clock() - self.batch_started_at, 0.0),
                worker_count=self.worker_count,
                active_count=len(self.iterations),
            )
        )


def _infrastructure_failure(task: _SeedTask, exc: Exception) -> MonteCarloRunResult:
    return MonteCarloRunResult(
        run_number=task.run_number,
        seed=task.seed,
        status="failed",
        evaluation_metric=task.run_configuration.cfg.runtime.evaluation_metric.value,
        final_evaluation_value=None,
        minimum_evaluation_value=None,
        mean_evaluation_value=None,
        iteration_count=0,
        duration_seconds=0.0,
        error_type=type(exc).__name__,
        error_message=str(exc),
    )


def _drain_progress_updates(progress_queue, tracker: _ProgressTracker) -> None:
    """Apply only the newest queued iteration for each active seed."""
    latest_iterations: dict[int, int] = {}
    while True:
        try:
            run_number, iteration = progress_queue.get_nowait()
        except queue.Empty:
            break
        latest_iterations[run_number] = max(
            latest_iterations.get(run_number, 0), int(iteration)
        )
    for run_number in sorted(latest_iterations):
        tracker.advance(run_number, latest_iterations[run_number])


def run_monte_carlo(
    configuration: MonteCarloConfiguration,
    *,
    progress_callback: ProgressCallback | None = None,
    run_result_callback: RunResultCallback | None = None,
    should_cancel: CancelPredicate | None = None,
    clock: Callable[[], float] = time.perf_counter,
) -> MonteCarloResult:
    """Run a headless Monte Carlo batch, using worker processes when useful.

    Cancelled seeds that complete no iterations are omitted from the result;
    completed, failed, and partially cancelled seeds are retained.
    """
    cancel_requested = should_cancel or (lambda: False)
    base_seed = (
        secrets.randbits(32)
        if configuration.base_seed is None
        else int(configuration.base_seed)
    )
    worker_count = resolve_worker_count(configuration)
    batch_started_at = clock()
    tracker = _ProgressTracker(
        configuration,
        base_seed=base_seed,
        worker_count=worker_count,
        callback=progress_callback,
        batch_started_at=batch_started_at,
        clock=clock,
    )
    results: dict[int, MonteCarloRunResult] = {}
    discarded_run_numbers: set[int] = set()
    next_callback = 1
    batch_cancelled = False

    def task_for(run_number: int) -> _SeedTask:
        return _SeedTask(
            configuration.run_configuration,
            run_number,
            base_seed + run_number - 1,
        )

    def release_callbacks() -> None:
        nonlocal next_callback
        while next_callback in results or next_callback in discarded_run_numbers:
            if next_callback in results and run_result_callback is not None:
                run_result_callback(results[next_callback])
            next_callback += 1

    def discard(run_number: int) -> None:
        discarded_run_numbers.add(run_number)
        tracker.discard(run_number)
        release_callbacks()

    def record(result: MonteCarloRunResult) -> None:
        if result.status == "cancelled" and result.iteration_count == 0:
            discard(result.run_number)
            tracker.emit(result=result)
            return
        results[result.run_number] = result
        tracker.finish(result)
        release_callbacks()

    if worker_count == 1:
        for run_number in range(1, configuration.run_count + 1):
            if cancel_requested():
                batch_cancelled = True
                break
            task = task_for(run_number)
            tracker.start(run_number)
            result = _execute_seed(
                task,
                should_cancel=cancel_requested,
                iteration_callback=lambda iteration, number=run_number: tracker.advance(
                    number, iteration
                ),
                clock=clock,
            )
            record(result)
            if result.status == "cancelled":
                batch_cancelled = True
                break
    else:
        context = get_context("spawn")
        process_cancel_event = context.Event()
        progress_queue = context.Queue(maxsize=max(8, worker_count * 4))
        next_run_number = 1
        futures = {}

        def submit(executor: ProcessPoolExecutor, run_number: int) -> None:
            task = task_for(run_number)
            tracker.start(run_number)
            try:
                futures[executor.submit(_process_seed, task)] = task
            except Exception as exc:
                record(_infrastructure_failure(task, exc))

        with ProcessPoolExecutor(
            max_workers=worker_count,
            mp_context=context,
            initializer=_initialize_worker,
            initargs=(process_cancel_event, progress_queue),
        ) as executor:
            while (
                next_run_number <= configuration.run_count
                and len(futures) < worker_count
            ):
                submit(executor, next_run_number)
                next_run_number += 1
            while futures:
                if cancel_requested() and not batch_cancelled:
                    batch_cancelled = True
                    process_cancel_event.set()
                    discarded_pending = False
                    for future, task in list(futures.items()):
                        if future.cancel():
                            futures.pop(future)
                            discard(task.run_number)
                            discarded_pending = True
                    if discarded_pending:
                        tracker.emit()
                _drain_progress_updates(progress_queue, tracker)
                done, _ = wait(futures, timeout=0.02, return_when=FIRST_COMPLETED)
                for future in sorted(done, key=lambda item: futures[item].run_number):
                    task = futures.pop(future)
                    try:
                        result = future.result()
                    except Exception as exc:
                        result = _infrastructure_failure(task, exc)
                    record(result)
                while (
                    not batch_cancelled
                    and next_run_number <= configuration.run_count
                    and len(futures) < worker_count
                ):
                    submit(executor, next_run_number)
                    next_run_number += 1
            _drain_progress_updates(progress_queue, tracker)
        progress_queue.close()
        progress_queue.join_thread()

    runs = [results[number] for number in sorted(results)]
    summary = _build_summary(runs)
    if batch_cancelled:
        status = "cancelled"
    elif summary.failed_count:
        status = "completed_with_failures"
    else:
        status = "completed"
    return MonteCarloResult(
        base_seed=base_seed,
        evaluation_metric=(
            configuration.run_configuration.cfg.runtime.evaluation_metric.value
        ),
        requested_run_count=configuration.run_count,
        status=status,
        elapsed_seconds=max(clock() - batch_started_at, 0.0),
        runs=tuple(runs),
        summary=summary,
        worker_count=worker_count,
    )


CSV_FIELDNAMES = (
    "run_number",
    "seed",
    "status",
    "evaluation_metric",
    "final_evaluation_value",
    "minimum_evaluation_value",
    "mean_evaluation_value",
    "iteration_count",
    "duration_seconds",
    "relative_altitude_rmse_m",
    "error_type",
    "error_message",
)


def write_monte_carlo_csv(result: MonteCarloResult, path: str | Path) -> Path:
    """Write compact per-run results to CSV and return the resolved path."""
    output_path = Path(path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=CSV_FIELDNAMES)
        writer.writeheader()
        for run in result.runs:
            writer.writerow(run.to_dict())
    return output_path.resolve()
