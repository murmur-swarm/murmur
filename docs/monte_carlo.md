# Monte Carlo simulator batches

The simulator can run otherwise identical simulations sequentially or across
worker processes. Only the random seed changes. Batches are always headless
and retain compact metrics rather than position or frame histories.

## CLI

Run a batch with a deterministic seed sequence:

```bash
python -m simulator.app.monte_carlo_cli \
  --runs 100 \
  --scenario algorithm_only_flat \
  --base-seed 233 \
  --execution-mode parallel \
  --workers 4 \
  --evaluation-metric rmse \
  --spatial-dimension 3d \
  --relative-altitude-weight 1.0 \
  --max-iterations 5000 \
  --output monte_carlo_results.csv
```

Run `python -m simulator.app.monte_carlo_cli --help` for all supported simulation
overrides. They include spatial dimension, algorithm and backend selection,
initialization, MAE/RMSE evaluation, relative-altitude guidance weight,
runtime/dynamics settings, and sensor rates/noise.

Parallel execution is the default. Omit `--workers` to use up to the available
CPU count, capped by the number of runs. Use `--execution-mode sequential` to
leave more CPU capacity for other work; sequential mode always uses one worker.

If `--base-seed` is omitted, the command generates and reports one. Run `i`
uses `base_seed + i`, where `i` starts at zero, so the full batch can be
reproduced from the reported base seed.

An interactive terminal updates one progress line in place:

```text
Runs 12/100 | active 4/4 | lead run 13 (seed 245) | batch 14.36%
```

Redirected output is rate-limited to keep logs readable. Every run also emits
fixed finish lines. Press `Ctrl+C` once to request cancellation; active workers
stop cooperatively. The CSV contains completed results plus partial cancelled
runs that had started; runs that had not started are omitted.

Exit codes are:

- `0`: every requested run completed.
- `1`: the batch completed but at least one seed failed.
- `130`: the user cancelled the batch.
- `2`: command-line or configuration validation failed.

## Results and metrics

Each CSV row contains:

- run number, seed, and status;
- the selected `evaluation_metric` and its final, minimum, and mean values;
- final `relative_altitude_rmse_m`, computed over all canonical pair height
  errors against the transformed target formation;
- completed iteration count and wall-clock duration;
- exception type and message for a failed run.

The CLI and JSON result also report `count`, `min`, `max`, `mean`, `median`,
population standard deviation, `p5`, and `p95` for successful-run evaluation
values, relative-altitude RMSE, and durations. Failed and cancelled runs are
counted but excluded from these numeric distributions. The altitude diagnostic
is invariant to a common Z translation and does not participate in stopping.

A failure in one seed does not stop later seeds. A cancelled batch returns
partial results. Position, communication, and frame histories are intentionally
not retained in Monte Carlo results.

Internally, Monte Carlo uses the simulator's compact summary execution path.
It retains only the scalar evaluation buffer needed to preserve NumPy-identical
`final`, `min`, and `mean` reductions. Position and communication frames are
not accumulated, state callbacks do not copy frame arrays, and range-update
diagnostics are disabled for the per-seed EKFs. These choices do not alter EKF
state, covariance, guidance, or the reported evaluation values. Ordinary simulator
runs keep full histories and EKF diagnostics by default.

## Performance benchmark

Run the reproducible all-C throughput comparison from the repository root:

```powershell
.\.venv\Scripts\python.exe scripts\benchmark_monte_carlo.py `
  --iterations 1000 `
  --runs 8 `
  --workers 8 `
  --seed 233 `
  --warmups 1 `
  --repetitions 5
```

The benchmark forces `ekf_backend=c`, `guidance_backend=c`, and
`guidance_runtime_backend=c` on `algorithm_only_flat`. Every repetition runs
the same seed range first with one sequential worker and then with the requested
process pool. It verifies per-seed status, ordering, iteration count, and metric
parity within `1e-12` before reporting median seconds, runs per second, resolved
worker count, and speedup. Warm-ups are excluded from timing statistics.

On the reference machine (Windows 11, Python 3.14.4, 8 available CPUs), the
8-run command validated parity for all 48 measured/warm-up seed runs and
produced these warmed medians:

| Batch size | Mode | Median batch time | Throughput | Speedup |
| ---: | --- | ---: | ---: | ---: |
| 8 | Sequential | 10.083 s | 0.793 runs/s | 1.00x |
| 8 | 8 worker processes | 6.048 s | 1.323 runs/s | 1.67x |
| 32 | Sequential | 44.048 s | 0.726 runs/s | 1.00x |
| 32 | 8 worker processes | 22.978 s | 1.393 runs/s | 1.92x |

The 32-run command uses the same arguments with `--runs 32` and validated
parity for all 192 measured/warm-up seed runs. Its stronger 1.92x result shows
that a larger batch amortizes Windows process-spawn and import cost more
effectively.

Parallel workers defensively limit BLAS and OpenMP native thread pools to one
thread with `threadpoolctl`; sequential execution keeps the library defaults.
The reference workload is all-C and does not materially exercise BLAS, so these
measurements do not attribute a speedup to that limit. The 8-run difference
from the earlier measurement is within normal machine variance.

Elapsed runtime depends on hardware and current system load. Compare revisions
on the same machine and environment; speedup is reported for characterization
and is not a strict CI threshold. Deterministic backend work counters are still
reported from a separate profiled run.

## Python API

```python
from simulator import MonteCarloConfiguration, run_monte_carlo
from simulator.main import build_simulation_run_configuration

result = run_monte_carlo(
    MonteCarloConfiguration(
        run_configuration=build_simulation_run_configuration(),
        run_count=100,
        base_seed=233,
        execution_mode="parallel",
        worker_count=4,
    ),
    progress_callback=lambda progress: print(progress.batch_progress),
)
```

`run_monte_carlo` deep-copies the supplied run configuration for every seed and
forces `cfg.visualization.plot = False` on each copy.
`execution_mode="sequential"` forces one in-process worker. In parallel mode,
`worker_count=None` selects the available CPU count and explicit values are
capped by the run count and available CPUs.
Supplying `worker_count > 1` with sequential execution is invalid and raises
`ValueError`.

## Web application

Start the existing dashboard and open the **Monte Carlo** tab:

```bash
python -m simulator.app.run_web_app
```

The tab exposes the same scenario catalog and simulation defaults as the
regular Simulator tab. Users can choose automatic parallel execution or a
background-friendly sequential run, and may cap parallel workers. The tab
displays the lead active run, active/resolved workers, completed/failed counts,
 total batch progress, elapsed time, and final altitude RMSE. The tab also
 exposes `spatial_dimension` and `relative_altitude_weight`. Results may be downloaded as CSV or
 JSON. Cancelling stops active simulations and retains completed, failed, and
 partially completed runs; seeds cancelled before their first iteration are not
 included in the result. During application shutdown, the web service requests
 cancellation and waits up to five seconds for the active Monte Carlo worker.

Progress uses Server-Sent Events (SSE). Reconnecting receives a current
snapshot before subsequent events. In parallel mode, `run_number`, `seed`,
`iteration`, and `run_progress` describe the lowest-numbered active run, while
`batch_progress` remains the aggregate across the batch.

### HTTP API

| Method | Path | Purpose |
| --- | --- | --- |
| `POST` | `/api/monte-carlo/runs` | Start a batch |
| `GET` | `/api/monte-carlo/runs/{batch_id}` | Read the latest status snapshot |
| `GET` | `/api/monte-carlo/runs/{batch_id}/events` | Stream progress with SSE |
| `POST` | `/api/monte-carlo/runs/{batch_id}/cancel` | Request cancellation |
| `GET` | `/api/monte-carlo/runs/{batch_id}/result` | Read compact JSON results |
| `GET` | `/api/monte-carlo/runs/{batch_id}/csv` | Download per-run CSV results |

The create request requires `scenario_name` and positive `run_count`. It accepts
an optional non-negative `base_seed`, `execution_mode` (`parallel` or
`sequential`), positive `worker_count`, and the headless simulation overrides
shown in the web form. `worker_count > 1` with `execution_mode="sequential"`
is rejected with HTTP `422`. Result and CSV endpoints return HTTP `409` until a
result—complete, partially failed, or cancelled—is available.

The web API accepts at most 10,000 runs, 1,000,000 iterations per run, and
100,000,000 requested iterations in total. It runs one batch at a time and
keeps the 20 most recent terminal batches available for status and downloads.
