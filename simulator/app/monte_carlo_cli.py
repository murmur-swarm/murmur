"""Command-line interface for headless Monte Carlo simulator batches."""

from __future__ import annotations

import argparse
import signal
import sys
import threading
import time
from pathlib import Path

from simulator.config import (
    ControlAlgorithm,
    EkfBackend,
    EkfInitializationMode,
    EvaluationMetric,
    GuidanceBackend,
    GuidanceRuntimeBackend,
    RangeBiasProfile,
    SpatialDimension,
)
from simulator.app.monte_carlo import (
    MonteCarloConfiguration,
    MonteCarloProgress,
    MonteCarloRunResult,
    run_monte_carlo,
    write_monte_carlo_csv,
)
from simulator.app.run_configuration import (
    SimulationRunOverrides,
    build_scenario_catalog,
    build_simulation_run_configuration,
)


def _positive_int(value: str) -> int:
    parsed = int(value)
    if parsed <= 0:
        raise argparse.ArgumentTypeError("must be a positive integer")
    return parsed


def build_parser() -> argparse.ArgumentParser:
    """Build the Monte Carlo CLI argument parser."""
    parser = argparse.ArgumentParser(
        description="Run a headless simulator Monte Carlo batch."
    )
    parser.add_argument("--runs", type=_positive_int, required=True)
    parser.add_argument("--scenario", default="algorithm_only_flat")
    parser.add_argument("--base-seed", type=int, default=None)
    parser.add_argument(
        "--execution-mode",
        choices=("parallel", "sequential"),
        default="parallel",
        help="Run seeds in parallel processes (default) or sequentially.",
    )
    parser.add_argument(
        "--workers",
        type=_positive_int,
        default=None,
        help="Maximum parallel workers; capped by run count and available CPUs.",
    )
    parser.add_argument("--output", type=Path, default=Path("monte_carlo_results.csv"))

    parser.add_argument(
        "--control-algorithm",
        choices=[value.value for value in ControlAlgorithm],
    )
    parser.add_argument(
        "--ekf-initialization",
        choices=[value.value for value in EkfInitializationMode],
    )
    parser.add_argument("--ekf-backend", choices=[value.value for value in EkfBackend])
    parser.add_argument(
        "--guidance-backend",
        choices=[value.value for value in GuidanceBackend],
    )
    parser.add_argument(
        "--guidance-runtime-backend",
        choices=[value.value for value in GuidanceRuntimeBackend],
    )
    parser.add_argument(
        "--evaluation-metric",
        choices=[value.value for value in EvaluationMetric],
    )
    parser.add_argument(
        "--spatial-dimension",
        choices=[value.value for value in SpatialDimension],
    )

    parser.add_argument("--structure-scale", type=float)
    parser.add_argument("--dt", type=float)
    parser.add_argument("--control-update-rate-hz", type=float)
    parser.add_argument("--max-iterations", type=_positive_int)
    parser.add_argument("--uniform-half-range", type=float)
    parser.add_argument("--loss-threshold", type=float)
    parser.add_argument("--speed-coef", type=float)
    parser.add_argument("--relative-altitude-weight", type=float)
    parser.add_argument("--max-speed", type=float)
    parser.add_argument("--max-acceleration", type=float)
    parser.add_argument("--acceleration-lag-tau", type=float)
    parser.add_argument("--guidance-velocity-noise-std", type=float)
    parser.add_argument("--reconnect-filter-warmup-s", type=float)
    parser.add_argument("--reconnect-ramp-initial-weight", type=float)
    parser.add_argument("--reconnect-ramp-duration-s", type=float)
    parser.add_argument("--distance-noise-std", type=float)
    parser.add_argument("--distance-bias-std", type=float)
    parser.add_argument(
        "--range-bias-profile",
        choices=[value.value for value in RangeBiasProfile],
    )
    parser.add_argument("--acceleration-noise-std", type=float)
    parser.add_argument("--process-acceleration-std", type=float)
    parser.add_argument("--barometer-noise-std", type=float)
    parser.add_argument("--distance-update-rate-hz", type=float)
    parser.add_argument("--acceleration-update-rate-hz", type=float)
    parser.add_argument("--barometer-update-rate-hz", type=float)
    return parser


def _enum_or_none(enum_type, value):
    return None if value is None else enum_type(value)


def _build_overrides(args: argparse.Namespace) -> SimulationRunOverrides:
    return SimulationRunOverrides(
        scenario_name=args.scenario,
        spatial_dimension=_enum_or_none(
            SpatialDimension,
            args.spatial_dimension,
        ),
        control_algorithm=_enum_or_none(ControlAlgorithm, args.control_algorithm),
        ekf_initialization=_enum_or_none(
            EkfInitializationMode, args.ekf_initialization
        ),
        ekf_backend=_enum_or_none(EkfBackend, args.ekf_backend),
        guidance_backend=_enum_or_none(GuidanceBackend, args.guidance_backend),
        guidance_runtime_backend=_enum_or_none(
            GuidanceRuntimeBackend, args.guidance_runtime_backend
        ),
        evaluation_metric=_enum_or_none(
            EvaluationMetric,
            args.evaluation_metric,
        ),
        structure_scale=args.structure_scale,
        dt=args.dt,
        control_update_rate_hz=args.control_update_rate_hz,
        max_iterations=args.max_iterations,
        uniform_half_range=args.uniform_half_range,
        loss_threshold=args.loss_threshold,
        speed_coef=args.speed_coef,
        relative_altitude_weight=args.relative_altitude_weight,
        max_speed=args.max_speed,
        max_acceleration=args.max_acceleration,
        acceleration_lag_tau=args.acceleration_lag_tau,
        guidance_velocity_noise_std=args.guidance_velocity_noise_std,
        reconnect_filter_warmup_s=args.reconnect_filter_warmup_s,
        reconnect_ramp_initial_weight=args.reconnect_ramp_initial_weight,
        reconnect_ramp_duration_s=args.reconnect_ramp_duration_s,
        distance_noise_std=args.distance_noise_std,
        distance_bias_std=args.distance_bias_std,
        range_bias_profile=_enum_or_none(
            RangeBiasProfile,
            args.range_bias_profile,
        ),
        acceleration_noise_std=args.acceleration_noise_std,
        process_acceleration_std=args.process_acceleration_std,
        barometer_noise_std=args.barometer_noise_std,
        distance_update_rate_hz=args.distance_update_rate_hz,
        acceleration_update_rate_hz=args.acceleration_update_rate_hz,
        barometer_update_rate_hz=args.barometer_update_rate_hz,
    )


class ConsoleProgressReporter:
    """Render compact interactive progress and rate-limited redirected logs."""

    def __init__(self, *, stream=None, clock=time.monotonic) -> None:
        self.stream = stream or sys.stdout
        self.clock = clock
        self.is_tty = bool(getattr(self.stream, "isatty", lambda: False)())
        self._last_log_at: float | None = None
        self._last_tty_write_at: float | None = None
        self._last_run_number: int | None = None
        self._last_line: str | None = None

    @staticmethod
    def format_progress(progress: MonteCarloProgress) -> str:
        if progress.worker_count > 1:
            finished_count = progress.completed_count + progress.failed_count
            return (
                f"Runs {finished_count}/{progress.run_count} | "
                f"active {progress.active_count}/{progress.worker_count} | "
                f"lead run {progress.run_number} (seed {progress.seed}) | "
                f"batch {progress.batch_progress * 100:.2f}%"
            )
        return (
            f"Run {progress.run_number}/{progress.run_count} | seed {progress.seed} | "
            f"iteration {progress.iteration}/{progress.max_iterations} | "
            f"run {progress.run_progress * 100:.1f}% | "
            f"batch {progress.batch_progress * 100:.2f}%"
        )

    def progress(self, progress: MonteCarloProgress) -> None:
        now = self.clock()
        new_run = progress.run_number != self._last_run_number
        if progress.worker_count > 1:
            new_run = self._last_run_number is None
            self._last_run_number = progress.run_number
        elif new_run:
            if self.is_tty and self._last_run_number is not None:
                self.stream.write("\n")
            self.stream.write(
                f"Starting run {progress.run_number}/{progress.run_count} "
                f"(seed {progress.seed})\n"
            )
            self._last_run_number = progress.run_number
            self._last_log_at = None
            self._last_tty_write_at = None

        line = self.format_progress(progress)
        if line == self._last_line:
            return
        self._last_line = line
        terminal_snapshot = (
            progress.active_count == 0 or progress.iteration == progress.max_iterations
        )
        if self.is_tty:
            if (
                not new_run
                and not terminal_snapshot
                and self._last_tty_write_at is not None
                and now - self._last_tty_write_at < 0.05
            ):
                return
            self.stream.write(f"\r{line}")
            self.stream.flush()
            self._last_tty_write_at = now
            return

        if (
            self._last_log_at is None
            or terminal_snapshot
            or now - self._last_log_at >= 5.0
        ):
            self.stream.write(f"{line}\n")
            self.stream.flush()
            self._last_log_at = now

    def run_result(self, result: MonteCarloRunResult) -> None:
        if self.is_tty:
            self.stream.write("\n")
        metrics = (
            ""
            if result.final_evaluation_value is None
            else (
                f" | final {result.evaluation_metric} "
                f"{result.final_evaluation_value:.6g}"
                f" | minimum {result.evaluation_metric} "
                f"{result.minimum_evaluation_value:.6g}"
            )
        )
        altitude_metric = (
            ""
            if result.relative_altitude_rmse_m is None
            else (
                " | relative-altitude RMSE "
                f"{result.relative_altitude_rmse_m:.6g} m"
            )
        )
        error = (
            ""
            if result.error_message is None
            else f" | {result.error_type}: {result.error_message}"
        )
        self.stream.write(
            f"Finished run {result.run_number} (seed {result.seed}): "
            f"{result.status} in {result.duration_seconds:.3f}s"
            f"{metrics}{altitude_metric}{error}\n"
        )
        self.stream.flush()


def _print_summary(result, *, output_path: Path) -> None:
    summary = result.summary
    print(
        f"Batch {result.status}: {summary.successful_count} completed, "
        f"{summary.failed_count} failed, {summary.cancelled_count} cancelled "
        f"in {result.elapsed_seconds:.3f}s."
    )
    if summary.final_evaluation_value.mean is not None:
        print(
            f"Final {result.evaluation_metric}: "
            f"mean={summary.final_evaluation_value.mean:.6g}, "
            f"median={summary.final_evaluation_value.median:.6g}, "
            f"std={summary.final_evaluation_value.std:.6g}, "
            f"p5={summary.final_evaluation_value.p5:.6g}, "
            f"p95={summary.final_evaluation_value.p95:.6g}"
        )
    if summary.relative_altitude_rmse_m.mean is not None:
        print(
            "Relative-altitude RMSE: "
            f"mean={summary.relative_altitude_rmse_m.mean:.6g} m, "
            f"median={summary.relative_altitude_rmse_m.median:.6g} m, "
            f"p95={summary.relative_altitude_rmse_m.p95:.6g} m"
        )
    print(f"CSV: {output_path}")


def main(argv: list[str] | None = None) -> int:
    """Run the CLI and return a process exit code."""
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.base_seed is not None and args.base_seed < 0:
        parser.error("--base-seed must be a non-negative integer")
    if args.execution_mode == "sequential" and args.workers not in {None, 1}:
        parser.error("--workers cannot exceed 1 in sequential mode")

    try:
        _, scenario_builders = build_scenario_catalog()
        base_configuration = build_simulation_run_configuration(
            _build_overrides(args),
            seed=args.base_seed,
            scenario_builders=scenario_builders,
        )
    except (TypeError, ValueError) as exc:
        parser.error(str(exc))

    cancellation = threading.Event()
    reporter = ConsoleProgressReporter()
    previous_sigint_handler = signal.getsignal(signal.SIGINT)

    def request_cancellation(_signum, _frame) -> None:
        if cancellation.is_set():
            raise KeyboardInterrupt
        cancellation.set()
        print("\nCancellation requested; stopping the active simulation...")

    signal.signal(signal.SIGINT, request_cancellation)
    try:
        result = run_monte_carlo(
            MonteCarloConfiguration(
                run_configuration=base_configuration,
                run_count=args.runs,
                base_seed=args.base_seed,
                worker_count=args.workers,
                execution_mode=args.execution_mode,
            ),
            progress_callback=reporter.progress,
            run_result_callback=reporter.run_result,
            should_cancel=cancellation.is_set,
        )
    finally:
        signal.signal(signal.SIGINT, previous_sigint_handler)

    output_path = write_monte_carlo_csv(result, args.output)
    _print_summary(result, output_path=output_path)
    if result.status == "cancelled":
        return 130
    if result.summary.failed_count:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
