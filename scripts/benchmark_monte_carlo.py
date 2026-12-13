"""Reproducible sequential and parallel Monte Carlo characterization."""

from __future__ import annotations

import argparse
import json
import math
import os
import platform
import statistics
import sys
from pathlib import Path
from time import perf_counter
from typing import Any, Callable


REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from simulator.config import (  # noqa: E402
    EkfBackend,
    GuidanceBackend,
    GuidanceRuntimeBackend,
)
from simulator.app.monte_carlo import (  # noqa: E402
    MonteCarloConfiguration,
    MonteCarloResult,
    run_monte_carlo,
)
from simulator.app.run_configuration import (  # noqa: E402
    SimulationRunOverrides,
    build_scenario_catalog,
    build_simulation_run_configuration,
)
from simulator.scenarios import prepare_simulation_inputs_for_scenario  # noqa: E402
from simulator.core.runner import SimulationRunConfiguration  # noqa: E402
from simulator.core.simulation_runner import SimulationRunner  # noqa: E402


DEFAULT_SCENARIO = "algorithm_only_flat"
DEFAULT_SEED = 233
DEFAULT_ITERATIONS = 1_000
DEFAULT_RUNS = 8


def build_benchmark_configuration(
    *,
    scenario_name: str = DEFAULT_SCENARIO,
    seed: int = DEFAULT_SEED,
    iterations: int = DEFAULT_ITERATIONS,
) -> SimulationRunConfiguration:
    """Build the fixed all-native configuration used for comparisons."""
    _, scenario_builders = build_scenario_catalog()
    return build_simulation_run_configuration(
        SimulationRunOverrides(
            scenario_name=scenario_name,
            ekf_backend=EkfBackend.C,
            guidance_backend=GuidanceBackend.C,
            guidance_runtime_backend=GuidanceRuntimeBackend.C,
            max_iterations=int(iterations),
        ),
        seed=int(seed),
        scenario_builders=scenario_builders,
    )


def _run_once(configuration: SimulationRunConfiguration, seed: int) -> float:
    started_at = perf_counter()
    result = run_monte_carlo(
        MonteCarloConfiguration(
            run_configuration=configuration,
            run_count=1,
            base_seed=seed,
        )
    )
    elapsed_seconds = perf_counter() - started_at
    if result.status != "completed" or result.summary.successful_count != 1:
        raise RuntimeError(
            f"Benchmark run did not complete successfully: {result.status}"
        )
    return elapsed_seconds


def measure_runs(
    configuration: SimulationRunConfiguration,
    *,
    seed: int,
    warmups: int,
    repetitions: int,
    run_once: Callable[[SimulationRunConfiguration, int], float] = _run_once,
) -> dict[str, Any]:
    """Measure warmed executions while keeping warm-ups out of statistics."""
    if warmups < 0:
        raise ValueError("warmups must be >= 0")
    if repetitions <= 0:
        raise ValueError("repetitions must be > 0")
    for _ in range(warmups):
        run_once(configuration, seed)
    samples = [run_once(configuration, seed) for _ in range(repetitions)]
    return {
        "warmups": warmups,
        "repetitions": repetitions,
        "samples_seconds": samples,
        "median_seconds": statistics.median(samples),
        "minimum_seconds": min(samples),
        "maximum_seconds": max(samples),
    }


def _run_batch(
    configuration: SimulationRunConfiguration,
    seed: int,
    run_count: int,
    execution_mode: str,
    worker_count: int | None,
) -> tuple[float, MonteCarloResult]:
    started_at = perf_counter()
    result = run_monte_carlo(
        MonteCarloConfiguration(
            run_configuration=configuration,
            run_count=run_count,
            base_seed=seed,
            worker_count=worker_count,
            execution_mode=execution_mode,
        )
    )
    elapsed_seconds = perf_counter() - started_at
    if result.status != "completed" or result.summary.successful_count != run_count:
        raise RuntimeError(
            f"Benchmark batch did not complete successfully: {result.status}"
        )
    return elapsed_seconds, result


def _assert_result_parity(
    sequential: MonteCarloResult,
    parallel: MonteCarloResult,
) -> None:
    if len(sequential.runs) != len(parallel.runs):
        raise RuntimeError("Sequential and parallel result counts differ")
    metric_fields = (
        "final_evaluation_value",
        "minimum_evaluation_value",
        "mean_evaluation_value",
    )
    for expected, actual in zip(sequential.runs, parallel.runs):
        identity = (
            expected.run_number,
            expected.seed,
            expected.status,
            expected.evaluation_metric,
            expected.iteration_count,
            expected.error_type,
            expected.error_message,
        )
        actual_identity = (
            actual.run_number,
            actual.seed,
            actual.status,
            actual.evaluation_metric,
            actual.iteration_count,
            actual.error_type,
            actual.error_message,
        )
        if identity != actual_identity:
            raise RuntimeError(
                f"Sequential and parallel run {expected.run_number} metadata differ"
            )
        for field_name in metric_fields:
            expected_value = getattr(expected, field_name)
            actual_value = getattr(actual, field_name)
            if expected_value is None or actual_value is None:
                if expected_value is not actual_value:
                    raise RuntimeError(
                        f"Run {expected.run_number} field {field_name} differs"
                    )
            elif not math.isclose(
                expected_value,
                actual_value,
                rel_tol=1e-12,
                abs_tol=1e-12,
            ):
                raise RuntimeError(
                    f"Run {expected.run_number} field {field_name} differs"
                )


def _timing_summary(samples: list[float], *, run_count: int) -> dict[str, Any]:
    median_seconds = statistics.median(samples)
    return {
        "samples_seconds": samples,
        "median_seconds": median_seconds,
        "minimum_seconds": min(samples),
        "maximum_seconds": max(samples),
        "median_runs_per_second": run_count / median_seconds,
    }


def measure_batch_throughput(
    configuration: SimulationRunConfiguration,
    *,
    seed: int,
    run_count: int,
    worker_count: int | None,
    warmups: int,
    repetitions: int,
    run_batch: Callable[
        [SimulationRunConfiguration, int, int, str, int | None],
        tuple[float, MonteCarloResult],
    ] = _run_batch,
) -> dict[str, Any]:
    """Compare warmed sequential and process-pool batches with parity checks."""
    if run_count <= 0:
        raise ValueError("run_count must be > 0")
    if worker_count is not None and worker_count <= 0:
        raise ValueError("worker_count must be > 0 or None")
    if warmups < 0:
        raise ValueError("warmups must be >= 0")
    if repetitions <= 0:
        raise ValueError("repetitions must be > 0")

    resolved_worker_count = 1
    for _ in range(warmups):
        _, sequential = run_batch(configuration, seed, run_count, "sequential", 1)
        _, parallel = run_batch(
            configuration, seed, run_count, "parallel", worker_count
        )
        _assert_result_parity(sequential, parallel)
        resolved_worker_count = parallel.worker_count

    sequential_samples = []
    parallel_samples = []
    for _ in range(repetitions):
        sequential_seconds, sequential = run_batch(
            configuration, seed, run_count, "sequential", 1
        )
        parallel_seconds, parallel = run_batch(
            configuration, seed, run_count, "parallel", worker_count
        )
        _assert_result_parity(sequential, parallel)
        sequential_samples.append(sequential_seconds)
        parallel_samples.append(parallel_seconds)
        resolved_worker_count = parallel.worker_count

    sequential_timing = _timing_summary(sequential_samples, run_count=run_count)
    parallel_timing = _timing_summary(parallel_samples, run_count=run_count)
    return {
        "warmups": warmups,
        "repetitions": repetitions,
        "requested_worker_count": worker_count,
        "resolved_worker_count": resolved_worker_count,
        "parity_checked_runs": run_count * (warmups + repetitions),
        "sequential": sequential_timing,
        "parallel": parallel_timing,
        "median_speedup": (
            sequential_timing["median_seconds"] / parallel_timing["median_seconds"]
        ),
    }


def characterize_work(
    configuration: SimulationRunConfiguration,
) -> dict[str, int | float | bool]:
    """Collect deterministic work counts in a separate profiled execution."""
    simulation_inputs = prepare_simulation_inputs_for_scenario(configuration)
    runner = SimulationRunner(
        simulation_inputs,
        should_stop=lambda: False,
        compute_point_error=False,
        profile_backends=True,
        collect_ekf_diagnostics=False,
    )
    runner.run_summary(iteration_callback=lambda _iteration: None)
    return runner.performance_snapshot()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Compare sequential and parallel all-C Monte Carlo batches."
    )
    parser.add_argument("--scenario", default=DEFAULT_SCENARIO)
    parser.add_argument("--seed", type=int, default=DEFAULT_SEED)
    parser.add_argument("--iterations", type=int, default=DEFAULT_ITERATIONS)
    parser.add_argument("--runs", type=int, default=DEFAULT_RUNS)
    parser.add_argument(
        "--workers",
        type=int,
        default=None,
        help="Requested parallel workers; default uses available CPUs.",
    )
    parser.add_argument("--warmups", type=int, default=1)
    parser.add_argument("--repetitions", type=int, default=5)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.seed < 0:
        raise SystemExit("--seed must be >= 0")
    if args.iterations <= 0:
        raise SystemExit("--iterations must be > 0")
    if args.runs <= 0:
        raise SystemExit("--runs must be > 0")
    if args.workers is not None and args.workers <= 0:
        raise SystemExit("--workers must be > 0")
    configuration = build_benchmark_configuration(
        scenario_name=args.scenario,
        seed=args.seed,
        iterations=args.iterations,
    )
    timing = measure_batch_throughput(
        configuration,
        seed=args.seed,
        run_count=args.runs,
        worker_count=args.workers,
        warmups=args.warmups,
        repetitions=args.repetitions,
    )
    report = {
        "benchmark": {
            "scenario": args.scenario,
            "seed": args.seed,
            "iterations": args.iterations,
            "runs": args.runs,
            "ekf_backend": configuration.cfg.runtime.ekf_backend.value,
            "guidance_backend": configuration.cfg.runtime.guidance_backend.value,
            "guidance_runtime_backend": (
                configuration.cfg.runtime.guidance_runtime_backend.value
            ),
        },
        "environment": {
            "python": platform.python_version(),
            "platform": platform.platform(),
            "available_cpus": (
                getattr(os, "process_cpu_count", os.cpu_count)() or os.cpu_count() or 1
            ),
        },
        "timing": timing,
        "work": characterize_work(configuration),
    }
    print(json.dumps(report, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
