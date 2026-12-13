from __future__ import annotations

from types import SimpleNamespace

import pytest

from scripts.benchmark_monte_carlo import (
    build_benchmark_configuration,
    measure_batch_throughput,
    measure_runs,
)
from simulator.config import EkfBackend, GuidanceBackend, GuidanceRuntimeBackend


def test_benchmark_configuration_forces_all_native_backends() -> None:
    configuration = build_benchmark_configuration(seed=17, iterations=23)

    assert configuration.cfg.seed == 17
    assert configuration.cfg.runtime.max_iterations == 23
    assert configuration.cfg.runtime.ekf_backend is EkfBackend.C
    assert configuration.cfg.runtime.guidance_backend is GuidanceBackend.C
    assert (
        configuration.cfg.runtime.guidance_runtime_backend is GuidanceRuntimeBackend.C
    )


def test_measure_runs_excludes_warmups_from_reported_samples() -> None:
    configuration = build_benchmark_configuration(seed=19, iterations=1)
    observed: list[int] = []

    def fake_run_once(_configuration, seed: int) -> float:
        observed.append(seed)
        return float(len(observed))

    report = measure_runs(
        configuration,
        seed=19,
        warmups=2,
        repetitions=3,
        run_once=fake_run_once,
    )

    assert observed == [19, 19, 19, 19, 19]
    assert report["samples_seconds"] == [3.0, 4.0, 5.0]
    assert report["median_seconds"] == 4.0
    assert report["minimum_seconds"] == 3.0
    assert report["maximum_seconds"] == 5.0


@pytest.mark.parametrize(
    ("warmups", "repetitions", "message"),
    [(-1, 1, "warmups"), (0, 0, "repetitions")],
)
def test_measure_runs_rejects_invalid_counts(
    warmups: int,
    repetitions: int,
    message: str,
) -> None:
    configuration = build_benchmark_configuration(iterations=1)

    with pytest.raises(ValueError, match=message):
        measure_runs(
            configuration,
            seed=233,
            warmups=warmups,
            repetitions=repetitions,
            run_once=lambda _configuration, _seed: 0.0,
        )


def test_batch_benchmark_compares_same_seeded_runs_and_reports_speedup() -> None:
    configuration = build_benchmark_configuration(seed=23, iterations=2)
    observed_modes = []

    def fake_run_batch(_configuration, seed, run_count, execution_mode, worker_count):
        observed_modes.append(execution_mode)
        runs = tuple(
            SimpleNamespace(
                run_number=run_number,
                seed=seed + run_number - 1,
                status="completed",
                evaluation_metric="mae",
                iteration_count=2,
                error_type=None,
                error_message=None,
                final_evaluation_value=float(run_number),
                minimum_evaluation_value=float(run_number) / 2,
                mean_evaluation_value=float(run_number) * 0.75,
            )
            for run_number in range(1, run_count + 1)
        )
        result = SimpleNamespace(
            runs=runs,
            worker_count=1 if execution_mode == "sequential" else worker_count,
        )
        return (2.0 if execution_mode == "sequential" else 1.0), result

    report = measure_batch_throughput(
        configuration,
        seed=23,
        run_count=2,
        worker_count=2,
        warmups=0,
        repetitions=1,
        run_batch=fake_run_batch,
    )

    assert observed_modes == ["sequential", "parallel"]
    assert report["resolved_worker_count"] == 2
    assert report["parity_checked_runs"] == 2
    assert len(report["sequential"]["samples_seconds"]) == 1
    assert len(report["parallel"]["samples_seconds"]) == 1
    assert report["sequential"]["median_runs_per_second"] > 0
    assert report["parallel"]["median_runs_per_second"] > 0
    assert report["median_speedup"] == 2.0


@pytest.mark.parametrize(
    ("overrides", "message"),
    [
        ({"run_count": 0}, "run_count"),
        ({"worker_count": 0}, "worker_count"),
    ],
)
def test_batch_benchmark_rejects_invalid_counts(overrides, message) -> None:
    configuration = build_benchmark_configuration(iterations=1)
    arguments = {
        "seed": 233,
        "run_count": 2,
        "worker_count": 1,
        "warmups": 0,
        "repetitions": 1,
    }
    arguments.update(overrides)

    with pytest.raises(ValueError, match=message):
        measure_batch_throughput(configuration, **arguments)
