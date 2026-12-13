# murmur_swarm — swarm EKF, cycle estimator, dither and guidance in C

C99 port of the Python reference (Phase D, Oct 2026). No dynamic memory, no
platform dependencies; `ms_real` is `double` by default (SITL, golden replay)
or `float` with `-DMS_REAL_FLOAT` (STM32F405 candidate). `MS_MAX_DRONES`
(default 6) bounds all static arrays.

| File | Python reference |
|---|---|
| `ms_ekf.[ch]` | `simulator/estimation/swarm_ekf.py` (`SwarmEKF`: bias + Gauss-Markov tilt states, OC projection + rank-1 transition, rotation-variance cap, whitened barometers, tilt feedforward) |
| `ms_cycle.[ch]` | `simulator/estimation/cycle_swarm_estimator.py` (shared copy one cycle behind, ranges at response instants grouped within 4 ms, control copy) |
| `ms_dither.[ch]` | `simulator/control/dither.py` |
| `ms_guidance.[ch]` | `calculate_relative_pair_acceleration` + `CollisionAvoidanceParams` in `simulator/control/relative_pair_guidance.py` |
| `ms_swarm.[ch]` | glue: pair estimates of one copy minus the known dither (`SwarmPairView` with `reference_offset`) |

The covariance prediction never forms F: `P <- F* P F*^T + Q` uses the block
structure of F plus the OC rank-1 change, and Q is evaluated per entry
(O(size^2) per prediction; N = 6, 3-D: 55 states).

Engine-level behaviour (lost-link stale pairs, rejoin by state transfer =
copying an `ms_cycle_est`, isolated hold course, close counts via
`ms_ekf_close_counts`, braking latency) is the caller's job, as in
`simulator/core/engine.py`.

The legacy BP-TWR-400 guidance ABI (`RelativePairGuidance_Compute`) is now a
thin adapter over `ms_guidance_compute` (unit gains, no avoidance), so the
simulator's native backend runs the same law.

## Tests (golden replay against Python)

```
bash test/build_bridge.sh              # libmurmur_swarm.so (double, N <= 12) + float compile check
python3 test/golden_replay.py          # 34 random checks: EKF variants, cycle estimator (incl. R2), dither, guidance
python3 test/closed_loop_replay.py ring:6 --scenario swap --seconds 25
python3 test/closed_loop_replay.py layers:6 --scenario hold --sharing report   # R2 per-cycle reports
```

`golden_replay.py` drives the Python classes and the C library with identical
inputs and compares x, P and every output after every operation; the
`cycle-r2` cases push R2-style samples (per-drone means stamped with their
window start, so out of order; all barometers of a cycle at one stamp, so
merged) and also compare the sample buffer (count, order, times) after every
push. `ms_cycle_push` appends in-order samples, inserts out-of-order ones at
their sorted position and merges a sample into a buffered one of the same
time (its entries win); `ms_cycle_push_ranges` adds ranges without a sample.
`closed_loop_replay.py` runs a nominal campaign case (STEP6 + NOMINAL) and
mirrors every estimator call of every drone's copy (push / close / sync /
rejoin) and every guidance call into C, using the real inputs of that run
(`--sharing report`: R2, guidance on the control copy predicted to now).
Pass: relative error <= 1e-9. Results: `sim/crazysim/results/phase_d_golden.jsonl`.
`vm_stubs.py` stubs filterpy/threadpoolctl/scipy only where they are missing
(they are not on the swarm code path).
