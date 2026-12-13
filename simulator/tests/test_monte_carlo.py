from __future__ import annotations

from dataclasses import replace
from concurrent.futures.process import BrokenProcessPool
import queue
import threading

import numpy as np
import pytest

import simulator.app.monte_carlo as monte_carlo_module
from simulator.config import SimulationConfig
from simulator.app.monte_carlo import (
    MonteCarloConfiguration,
    MonteCarloRunResult,
    _build_summary,
    resolve_worker_count,
    run_monte_carlo,
    write_monte_carlo_csv,
)
from simulator.scenarios import algorithm_only_flat_scenario
from simulator.core.runner import SimulationRunConfiguration
from simulator.core.simulation_runner import SimulationSummaryResult


def _configuration(
    *, run_count: int = 3, base_seed: int = 40, worker_count: int | None = 1
):
    cfg = SimulationConfig(seed=999)
    cfg.runtime.max_iterations = 4
    cfg.visualization.plot = True
    return MonteCarloConfiguration(
        run_configuration=SimulationRunConfiguration(
            cfg=cfg,
            scenario=algorithm_only_flat_scenario(),
        ),
        run_count=run_count,
        base_seed=base_seed,
        worker_count=worker_count,
    )


class _FakeRunner:
    seen_seeds: list[int] = []
    seen_plot_values: list[bool] = []
    seen_collect_diagnostics: list[bool] = []

    def __init__(self, simulation_inputs, *, should_stop, **_kwargs):
        self.configuration = simulation_inputs
        self.should_stop = should_stop
        self.seen_seeds.append(simulation_inputs.cfg.seed)
        self.seen_plot_values.append(simulation_inputs.cfg.visualization.plot)
        self.seen_collect_diagnostics.append(
            bool(_kwargs.get("collect_ekf_diagnostics", True))
        )

    def run_summary(self, *, iteration_callback=None):
        losses = []
        for iteration in range(self.configuration.cfg.runtime.max_iterations):
            if self.should_stop():
                break
            loss = float(self.configuration.cfg.seed + iteration)
            losses.append(loss)
            if iteration_callback is not None:
                iteration_callback(len(losses))
        return SimulationSummaryResult(
            final_evaluation_value=None if not losses else losses[-1],
            minimum_evaluation_value=None if not losses else min(losses),
            mean_evaluation_value=None if not losses else float(np.mean(losses)),
            iteration_count=len(losses),
            relative_altitude_rmse_m=(
                float(self.configuration.cfg.seed) / 100.0
            ),
        )


def test_run_monte_carlo_uses_sequential_seeds_and_reports_progress(monkeypatch):
    _FakeRunner.seen_seeds = []
    _FakeRunner.seen_plot_values = []
    _FakeRunner.seen_collect_diagnostics = []
    monkeypatch.setattr(
        "simulator.app.monte_carlo.prepare_simulation_inputs_for_scenario",
        lambda configuration: configuration,
    )
    monkeypatch.setattr("simulator.app.monte_carlo.SimulationRunner", _FakeRunner)
    progress = []
    completed = []

    result = run_monte_carlo(
        _configuration(),
        progress_callback=progress.append,
        run_result_callback=completed.append,
    )

    assert result.status == "completed"
    assert result.base_seed == 40
    assert [run.seed for run in result.runs] == [40, 41, 42]
    assert _FakeRunner.seen_seeds == [40, 41, 42]
    assert _FakeRunner.seen_plot_values == [False, False, False]
    assert _FakeRunner.seen_collect_diagnostics == [False, False, False]
    assert result.evaluation_metric == "mae"
    assert result.runs[0].evaluation_metric == "mae"
    assert result.runs[0].final_evaluation_value == 43.0
    assert result.runs[0].minimum_evaluation_value == 40.0
    assert result.runs[0].mean_evaluation_value == 41.5
    assert result.runs[0].relative_altitude_rmse_m == 0.4
    assert result.summary.relative_altitude_rmse_m.mean == 0.41
    assert len(completed) == 3
    assert progress[0].iteration == 0
    assert progress[-1].batch_progress == 1.0
    assert all(
        earlier.batch_progress <= later.batch_progress
        for earlier, later in zip(progress, progress[1:])
    )
    # The caller-owned base configuration is not mutated.
    assert result.runs[0].seed != _configuration().run_configuration.cfg.seed


def test_run_monte_carlo_continues_after_one_seed_fails(monkeypatch):
    _FakeRunner.seen_seeds = []

    def prepare(configuration):
        if configuration.cfg.seed == 41:
            raise RuntimeError("bad seed")
        return configuration

    monkeypatch.setattr(
        "simulator.app.monte_carlo.prepare_simulation_inputs_for_scenario", prepare
    )
    monkeypatch.setattr("simulator.app.monte_carlo.SimulationRunner", _FakeRunner)

    result = run_monte_carlo(_configuration())

    assert result.status == "completed_with_failures"
    assert [run.status for run in result.runs] == [
        "completed",
        "failed",
        "completed",
    ]
    assert result.runs[1].error_type == "RuntimeError"
    assert result.summary.successful_count == 2
    assert result.summary.failed_count == 1
    assert result.summary.final_evaluation_value.count == 2


def test_run_monte_carlo_cancels_the_active_run(monkeypatch):
    monkeypatch.setattr(
        "simulator.app.monte_carlo.prepare_simulation_inputs_for_scenario",
        lambda configuration: configuration,
    )
    monkeypatch.setattr("simulator.app.monte_carlo.SimulationRunner", _FakeRunner)
    cancel = False

    def on_progress(progress):
        nonlocal cancel
        if progress.iteration == 2:
            cancel = True

    result = run_monte_carlo(
        _configuration(run_count=5),
        progress_callback=on_progress,
        should_cancel=lambda: cancel,
    )

    assert result.status == "cancelled"
    assert len(result.runs) == 1
    assert result.runs[0].status == "cancelled"
    assert result.runs[0].iteration_count == 2
    assert result.summary.cancelled_count == 1


def test_summary_uses_population_statistics_and_ignores_failures():
    successful = MonteCarloRunResult(
        run_number=1,
        seed=1,
        status="completed",
        evaluation_metric="mae",
        final_evaluation_value=2.0,
        minimum_evaluation_value=1.0,
        mean_evaluation_value=1.5,
        iteration_count=10,
        duration_seconds=3.0,
        relative_altitude_rmse_m=0.2,
    )
    second = replace(
        successful,
        run_number=2,
        seed=2,
        final_evaluation_value=4.0,
        minimum_evaluation_value=2.0,
        mean_evaluation_value=3.0,
        duration_seconds=5.0,
        relative_altitude_rmse_m=0.4,
    )
    failed = replace(
        successful,
        run_number=3,
        seed=3,
        status="failed",
        final_evaluation_value=None,
        minimum_evaluation_value=None,
        mean_evaluation_value=None,
        error_type="ValueError",
        error_message="nope",
    )

    summary = _build_summary([successful, second, failed])

    assert summary.successful_count == 2
    assert summary.failed_count == 1
    assert summary.final_evaluation_value.mean == 3.0
    assert summary.final_evaluation_value.median == 3.0
    assert summary.final_evaluation_value.std == 1.0
    assert summary.relative_altitude_rmse_m.mean == pytest.approx(0.3)


def test_write_monte_carlo_csv_includes_errors(tmp_path, monkeypatch):
    monkeypatch.setattr(
        "simulator.app.monte_carlo.prepare_simulation_inputs_for_scenario",
        lambda _configuration: (_ for _ in ()).throw(ValueError("bad, seed")),
    )
    result = run_monte_carlo(_configuration(run_count=1))

    output = write_monte_carlo_csv(result, tmp_path / "batch.csv")
    text = output.read_text(encoding="utf-8")

    assert text.startswith(
        "run_number,seed,status,evaluation_metric,final_evaluation_value"
    )
    assert "relative_altitude_rmse_m" in text.splitlines()[0]
    assert 'ValueError,"bad, seed"' in text


def test_configuration_rejects_invalid_counts_and_seeds():
    base = _configuration().run_configuration
    for run_count in (0, -1, True, 1.0, 1.5):
        with pytest.raises(ValueError):
            MonteCarloConfiguration(base, run_count)

    with pytest.raises(ValueError):
        MonteCarloConfiguration(base, 1, base_seed=-1)

    for worker_count in (0, -1, True, 1.0):
        with pytest.raises(ValueError):
            MonteCarloConfiguration(base, 1, worker_count=worker_count)

    with pytest.raises(ValueError, match="cannot exceed 1"):
        MonteCarloConfiguration(
            base,
            1,
            worker_count=2,
            execution_mode="sequential",
        )


def test_worker_count_is_automatically_capped(monkeypatch):
    monkeypatch.setattr(
        monte_carlo_module.os,
        "process_cpu_count",
        lambda: 4,
        raising=False,
    )

    assert resolve_worker_count(_configuration(run_count=10, worker_count=None)) == 4
    assert resolve_worker_count(_configuration(run_count=2, worker_count=8)) == 2
    assert resolve_worker_count(_configuration(run_count=10, worker_count=2)) == 2

    sequential = _configuration(run_count=10, worker_count=1)
    sequential = replace(sequential, execution_mode="sequential")
    assert resolve_worker_count(sequential) == 1


def test_process_workers_preserve_seed_metrics_and_result_order():
    sequential = run_monte_carlo(_configuration(run_count=3, worker_count=1))
    parallel_callbacks = []

    parallel = run_monte_carlo(
        _configuration(run_count=3, worker_count=2),
        run_result_callback=parallel_callbacks.append,
    )

    assert parallel.status == "completed"
    assert parallel.worker_count == 2
    assert [run.run_number for run in parallel.runs] == [1, 2, 3]
    assert [run.run_number for run in parallel_callbacks] == [1, 2, 3]
    assert [run.seed for run in parallel.runs] == [40, 41, 42]
    for expected, actual in zip(sequential.runs, parallel.runs):
        assert actual.final_evaluation_value == pytest.approx(
            expected.final_evaluation_value
        )
        assert actual.minimum_evaluation_value == pytest.approx(
            expected.minimum_evaluation_value
        )
        assert actual.mean_evaluation_value == pytest.approx(
            expected.mean_evaluation_value
        )


def test_process_workers_cancel_active_runs_without_starting_more():
    configuration = _configuration(run_count=5, worker_count=2)
    configuration.run_configuration.cfg.runtime.max_iterations = 10_000
    cancel = False

    def on_progress(progress):
        nonlocal cancel
        if progress.batch_progress > 0:
            cancel = True

    result = run_monte_carlo(
        configuration,
        progress_callback=on_progress,
        should_cancel=lambda: cancel,
    )

    assert result.status == "cancelled"
    assert 1 <= len(result.runs) <= 2
    assert [run.run_number for run in result.runs] == list(
        range(1, len(result.runs) + 1)
    )
    assert any(run.status == "cancelled" for run in result.runs)


def test_parallel_cancellation_discards_pending_seeds(monkeypatch):
    class CloseableQueue(queue.Queue):
        def close(self) -> None:
            pass

        def join_thread(self) -> None:
            pass

    class FakeContext:
        @staticmethod
        def Event():
            return threading.Event()

        @staticmethod
        def Queue(*, maxsize):
            return CloseableQueue(maxsize=maxsize)

    class CancelledFuture:
        cancel_calls = 0

        def __init__(self, *, can_cancel: bool, task) -> None:
            self.can_cancel = can_cancel
            self.task = task

        def cancel(self) -> bool:
            type(self).cancel_calls += 1
            return self.can_cancel

        def result(self):
            return MonteCarloRunResult(
                run_number=self.task.run_number,
                seed=self.task.seed,
                status="cancelled",
                evaluation_metric="mae",
                final_evaluation_value=None,
                minimum_evaluation_value=None,
                mean_evaluation_value=None,
                iteration_count=0,
                duration_seconds=0.0,
            )

    class FakeExecutor:
        submitted: list[CancelledFuture] = []

        def __init__(self, **_kwargs) -> None:
            pass

        def __enter__(self):
            return self

        def __exit__(self, *_args) -> None:
            pass

        def submit(self, _function, task):
            future = CancelledFuture(
                can_cancel=not self.submitted,
                task=task,
            )
            self.submitted.append(future)
            return future

    monkeypatch.setattr(monte_carlo_module, "get_context", lambda _name: FakeContext())
    monkeypatch.setattr(monte_carlo_module, "ProcessPoolExecutor", FakeExecutor)
    monkeypatch.setattr(
        monte_carlo_module,
        "wait",
        lambda futures, **_kwargs: (set(futures), set()),
    )
    progress = []

    result = run_monte_carlo(
        _configuration(run_count=3, worker_count=2),
        should_cancel=lambda: True,
        progress_callback=progress.append,
    )

    assert result.status == "cancelled"
    assert result.runs == ()
    assert CancelledFuture.cancel_calls == 2
    assert progress[-1].active_count == 0


def test_parallel_infrastructure_failures_become_failed_run_records(monkeypatch):
    class CloseableQueue(queue.Queue):
        def close(self) -> None:
            pass

        def join_thread(self) -> None:
            pass

    class FakeContext:
        @staticmethod
        def Event():
            return threading.Event()

        @staticmethod
        def Queue(*, maxsize):
            return CloseableQueue(maxsize=maxsize)

    class BrokenFuture:
        def cancel(self) -> bool:
            return False

        def result(self):
            raise BrokenProcessPool("worker exited")

    class FakeExecutor:
        def __init__(self, **_kwargs) -> None:
            pass

        def __enter__(self):
            return self

        def __exit__(self, *_args) -> None:
            pass

        @staticmethod
        def submit(*_args):
            return BrokenFuture()

    monkeypatch.setattr(monte_carlo_module, "get_context", lambda _name: FakeContext())
    monkeypatch.setattr(monte_carlo_module, "ProcessPoolExecutor", FakeExecutor)
    monkeypatch.setattr(
        monte_carlo_module,
        "wait",
        lambda futures, **_kwargs: (set(futures), set()),
    )

    result = run_monte_carlo(_configuration(run_count=3, worker_count=2))

    assert result.status == "completed_with_failures"
    assert [run.run_number for run in result.runs] == [1, 2, 3]
    assert [run.error_type for run in result.runs] == [
        "BrokenProcessPool",
        "BrokenProcessPool",
        "BrokenProcessPool",
    ]


def test_process_workers_capture_seed_failures():
    configuration = _configuration(run_count=2, worker_count=2)
    configuration = replace(
        configuration,
        run_configuration=replace(configuration.run_configuration, scenario=None),
    )

    result = run_monte_carlo(configuration)

    assert result.status == "completed_with_failures"
    assert [run.status for run in result.runs] == ["failed", "failed"]
    assert all(run.error_type == "AttributeError" for run in result.runs)


def test_progress_queue_coalesces_updates_by_seed():
    class Tracker:
        advances: list[tuple[int, int]] = []

        def advance(self, run_number: int, iteration: int) -> None:
            self.advances.append((run_number, iteration))

    progress_queue = queue.Queue()
    progress_queue.put((2, 1))
    progress_queue.put((1, 3))
    progress_queue.put((2, 4))
    progress_queue.put((1, 2))

    tracker = Tracker()
    monte_carlo_module._drain_progress_updates(progress_queue, tracker)

    assert tracker.advances == [(1, 3), (2, 4)]


def test_worker_initializer_limits_native_thread_pools(monkeypatch):
    calls = []
    limiter = object()

    class Controller:
        def limit(self, *, limits):
            calls.append(limits)
            return limiter

    monkeypatch.setattr(monte_carlo_module, "ThreadpoolController", Controller)
    monkeypatch.setattr(monte_carlo_module, "_PROCESS_CANCEL_EVENT", None)
    monkeypatch.setattr(monte_carlo_module, "_PROCESS_PROGRESS_QUEUE", None)
    monkeypatch.setattr(monte_carlo_module, "_PROCESS_THREADPOOL_CONTROLLER", None)
    monkeypatch.setattr(monte_carlo_module, "_PROCESS_THREADPOOL_LIMITER", None)
    cancel_event = threading.Event()
    progress_queue = queue.Queue()

    monte_carlo_module._initialize_worker(cancel_event, progress_queue)

    assert calls == [1]
    assert monte_carlo_module._PROCESS_CANCEL_EVENT is cancel_event
    assert monte_carlo_module._PROCESS_PROGRESS_QUEUE is progress_queue
    assert monte_carlo_module._PROCESS_THREADPOOL_LIMITER is limiter


def test_sequential_execution_does_not_initialize_native_thread_limiter(monkeypatch):
    monkeypatch.setattr(
        monte_carlo_module,
        "_initialize_worker",
        lambda *_args: pytest.fail("sequential execution initialized a worker"),
    )
    monkeypatch.setattr(
        "simulator.app.monte_carlo.prepare_simulation_inputs_for_scenario",
        lambda configuration: configuration,
    )
    monkeypatch.setattr("simulator.app.monte_carlo.SimulationRunner", _FakeRunner)

    result = run_monte_carlo(_configuration(worker_count=1))

    assert result.status == "completed"
