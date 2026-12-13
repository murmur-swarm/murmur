from __future__ import annotations

import io

import pytest

from simulator.app.monte_carlo import MonteCarloProgress
from simulator.app.monte_carlo_cli import ConsoleProgressReporter, build_parser, main


class _NonTtyBuffer(io.StringIO):
    def isatty(self):
        return False


class _TtyBuffer(io.StringIO):
    def __init__(self) -> None:
        super().__init__()
        self.flush_count = 0

    def isatty(self):
        return True

    def flush(self) -> None:
        self.flush_count += 1


def _progress(**overrides):
    values = {
        "run_number": 3,
        "run_count": 100,
        "seed": 235,
        "iteration": 1800,
        "max_iterations": 5000,
        "run_progress": 0.36,
        "completed_count": 2,
        "failed_count": 0,
        "batch_progress": 0.0236,
        "elapsed_seconds": 2.0,
    }
    values.update(overrides)
    return MonteCarloProgress(**values)


def test_progress_format_contains_run_and_batch_progress():
    assert ConsoleProgressReporter.format_progress(_progress()) == (
        "Run 3/100 | seed 235 | iteration 1800/5000 | run 36.0% | batch 2.36%"
    )


def test_parallel_progress_format_contains_workers_and_aggregate_progress():
    assert ConsoleProgressReporter.format_progress(
        _progress(worker_count=4, active_count=3)
    ) == ("Runs 2/100 | active 3/4 | lead run 3 (seed 235) | batch 2.36%")


def test_non_tty_progress_is_rate_limited():
    stream = _NonTtyBuffer()
    times = iter([0.0, 1.0, 6.0])
    reporter = ConsoleProgressReporter(stream=stream, clock=lambda: next(times))

    reporter.progress(_progress(iteration=0, run_progress=0.0))
    reporter.progress(_progress(iteration=10, run_progress=0.002))
    reporter.progress(_progress(iteration=20, run_progress=0.004))

    assert stream.getvalue().count("iteration") == 2
    assert "Starting run 3/100 (seed 235)" in stream.getvalue()


def test_tty_progress_is_rate_limited_but_keeps_terminal_snapshot():
    stream = _TtyBuffer()
    times = iter([0.0, 0.01, 0.03, 0.06, 0.07])
    reporter = ConsoleProgressReporter(stream=stream, clock=lambda: next(times))

    reporter.progress(_progress(iteration=0, run_progress=0.0))
    reporter.progress(_progress(iteration=1, run_progress=0.0002))
    reporter.progress(_progress(iteration=2, run_progress=0.0004))
    reporter.progress(_progress(iteration=3, run_progress=0.0006))
    reporter.progress(_progress(iteration=5000, run_progress=1.0))

    assert stream.getvalue().count("\rRun") == 3
    assert stream.flush_count == 3
    assert "Starting run 3/100 (seed 235)" in stream.getvalue()


def test_parser_accepts_primary_and_override_flags():
    args = build_parser().parse_args(
        [
            "--runs",
            "8",
            "--scenario",
            "algorithm_only",
            "--base-seed",
            "12",
            "--execution-mode",
            "parallel",
            "--workers",
            "3",
            "--max-iterations",
            "50",
            "--ekf-backend",
            "python",
            "--distance-noise-std",
            "0.1",
            "--distance-bias-std",
            "0.12",
            "--range-bias-profile",
            "bp400_empirical",
            "--evaluation-metric",
            "rmse",
            "--spatial-dimension",
            "3d",
            "--relative-altitude-weight",
            "1.75",
        ]
    )

    assert args.runs == 8
    assert args.scenario == "algorithm_only"
    assert args.base_seed == 12
    assert args.execution_mode == "parallel"
    assert args.workers == 3
    assert args.max_iterations == 50
    assert args.ekf_backend == "python"
    assert args.distance_noise_std == 0.1
    assert args.distance_bias_std == 0.12
    assert args.range_bias_profile == "bp400_empirical"
    assert args.evaluation_metric == "rmse"
    assert args.spatial_dimension == "3d"
    assert args.relative_altitude_weight == 1.75


def test_parser_rejects_removed_loss_type_flag():
    with pytest.raises(SystemExit):
        build_parser().parse_args(["--runs", "1", "--loss-type", "mae"])


def test_cli_rejects_multiple_workers_in_sequential_mode():
    with pytest.raises(SystemExit):
        main(
            [
                "--runs",
                "2",
                "--execution-mode",
                "sequential",
                "--workers",
                "2",
            ]
        )
