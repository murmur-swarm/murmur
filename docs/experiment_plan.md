# Simulation campaign E1-E7

Python simulation campaign for the evaluation section of the paper. All runs
use `simulator/experiments/campaign.py`; nothing runs unless an experiment is
named on the command line.

## Common setup

| item | nominal value |
|---|---|
| Formation | 2-D ring of N = 6 (`ring:N`, regular polygon); 3-D: `layers:N` (two staggered rings, lower ring ceil(N/2) drones) |
| Nearest-neighbour spacing | 3 m (formation scaled so the smallest pair distance equals the spacing) |
| Ranging | frame-level interleaved DS-TWR (`sensors.ranging_protocol = "interleaved"`), radio-anchored timing (50.5 ms cycle at N = 6), no frame loss, unlimited radio range, ranges truncated to cm |
| Filter | swarm EKF, one copy per drone, cycle-synchronous (`runtime.swarm_update_mode = "cycle"`, review item R4): each range fused at its RESPONSE instant when its cycle closes; control copy predicted to the present |
| Control | WP2 step-6 configuration: k_p/k_v/k_i = 4/4/2, dither 2 cm at 0.25 + 0.02k Hz, OC updates, 5 deg rotation cap, Gauss-Markov tilt states, mean tilt feedforward, speed limit relative to the formation |
| Sensors | physical tilt 0.5 deg (Gauss-Markov, 20 s), range noise of the harness, IMU noise and bias |
| Collision avoidance | on (review item R16): d_min = 0.6 m, d_s = 1.2 m, gain 0.15, cap 3 m/s^2, radial damping 3 1/s inside d_s, integrators held inside d_s, shared among close neighbours, sideways passing push 1.5 m/s^2 while closing, margin 2 sigma of the estimated distance, emergency push 3 m/s^2 when a fresh raw range < 0.6 m (v5 settings, 2026-10-17, chosen by experiment `tune` and the v4 campaign; v1 used gain 1, cap 10 m/s^2, no damping and limit-cycled when targets lay inside d_s) |
| Start | true positions perturbed by N(0, min(0.5 m, 0.1 x spacing)) per axis, velocities by N(0, 0.2 m/s) |
| Duration / seeds | 60 s, seeds 1-20 (paired: the same seeds in every configuration) |

### Drone body (collision definition)

A 450 mm-class quadrotor with 10-inch propellers: tip-to-tip span about 0.5 m,
body height (frame, propellers, UWB mast) about 0.2 m. Each drone is a vertical
cylinder of radius r = 0.25 m and half-height h = 0.10 m
(`runtime.drone_radius_m`, `runtime.drone_half_height_m`). Two drones collide
when the horizontal centre distance is below 2r = 0.5 m and the vertical one
below 2h = 0.2 m. A near miss is a centre distance below d_min = 0.6 m
(10 cm clearance). Events are counted on entry (a pair that stays in contact
counts once). The simulator has no contact model, so a run continues after a
collision and later events are still counted.

### Metrics (per run)

* converged: median formation RMS over the last 20% of the run <= 5 cm
  (pair-distance error, plus relative-height error in 3-D, dither removed,
  measured against the targets in force); diverged: > 5 m or a filter failure;
* settle time after the start or after the target change;
* collisions, near misses, minimum centre separation and clearance, pair-seconds
  below d_s, time of the first collision;
* inter-copy divergence (largest difference of an estimated pair distance
  between two copies), maximum and RMS;
* protocol: ranging ratio, update rate, link losses, lost REPORTs, abandoned
  blocks; wall time.

### Statistics

Proportions (converged, collision-free) with 95% Wilson intervals; continuous
metrics as median [IQR]. Seeds are paired across configurations, so
differences can be tested with McNemar (binary) or Wilcoxon signed-rank
(continuous) tests.

## Experiments

| id | question | factors | runs (20 seeds) |
|---|---|---|---|
| E1 | Scalability in N | N in {3,4,5,6,8,10,12,16} x ring/layers x {ideal 10 Hz, firmware, anchored} x frame loss {0, 5%} | 1500 |
| E2 | Inter-drone spacing and radio range | spacing {1,1.5,2,3,5,8} m x N {6,10} x DW1000 bias {none, uncalibrated}; radio range {1.5,1,0.75,0.5} x formation diameter (linear loss from 80% of the range) | 640 |
| E3 | Safety distance | spacing {1.5,3} m x d_s {0.8,1,1.5,2} m x margin {0,2,3} sigma, plus avoidance off | 520 |
| E4 | Conflict scenarios | N {6,10} x {shrink x0.5, swap drones 1 and 2, squeeze to 0.9 m nearest spacing (switch at 20 s), hold at 1 m spacing} x avoidance on/off | 320 |
| E5 | Packet loss and dropout | frame loss {0,2,5,10,20%}, 5% + schedule holdover, drone 2 radio silent 20-25 s, 5% with the immediate (non-cycle) filter; N {6,10} | 320 |
| E6 | Sensor realism | tilt {0,0.5,1,1.5} deg, range noise {2,4,7,10} cm, uncalibrated DW1000 bias, 5 cm node delay residual | 200 |
| E7 | Ablation | plain swarm EKF -> + dither -> + OC -> + rotation cap -> + tilt feedforward -> + integral action (full); full with the immediate filter; N {6,10} | 280 |
| pilot | Sanity pass before the campaign | N {4,6,10} x {anchored, firmware}, layers:6, swap with avoidance, shrink without | 180 |

Expected shape of the results (hypotheses to confirm or reject):

* E1: the update rate falls as 1/N (cycle time grows linearly), so the
  formation error grows with N; the firmware timing fails earlier than the
  radio-anchored timing; 3-D formations are no harder per drone.
* E2: the relative error is spacing-independent for small spacing, but the
  absolute clearance shrinks, so collisions appear at 1-1.5 m spacing without
  avoidance; with a radio range below the formation diameter the far drone
  loses the beacon, pairs are missing and rigidity can fail.
* E3: larger d_s or margin removes collisions at the cost of formation error
  when d_s approaches the spacing (avoidance fights the formation law).
* E4: without avoidance the swap and squeeze scenarios collide; with
  avoidance they should be collision-free.
* E5: the cycle-synchronous filter should tolerate several percent loss; a
  silent drone should recover after its radio returns.

## Running

```
python -m simulator.experiments.campaign --experiment pilot --dry-run
python -m simulator.experiments.campaign --experiment E1 --seeds 20 --workers 2
python -m simulator.experiments.campaign --experiment all --workers 8   # pilot, E6, E3, E4, E5, E7, E2, E1
python -m simulator.experiments.campaign --experiment E4 --filter "N=6"
```

Runs are appended to `simulator/experiments/results/campaign_v6/<experiment>.jsonl` (v5 results stay in `campaign_v5`)
as they finish (an interrupted campaign resumes; finished runs are skipped) and
summarised in `<experiment>.md`. Runs execute in parallel, one per worker
(`--workers`, about one per physical core); each worker is limited to one
math-library thread automatically, so no environment variables are needed. `--dry-run` prints the number of runs and a
wall-time estimate (about 0.013 N^2 s per simulated second, x1.6 in 3-D).
Default 10 seeds per configuration (95% Wilson half-width up to about +-0.3
for a proportion; use --seeds 20 for final figures if time allows). Measured on
a 10-core laptop with 8 workers, 20 seeds: pilot to E2 about 8 h, E1 about
6-8 h more. `--reuse-from <old results folder>` copies runs that the
collision-avoidance changes cannot have affected (avoidance off, or no pair ever
closer than 1.5 m); this skipped about 60% of the v2 runs. With
`--reuse-change emergency` (only the raw-range emergency push changed) the
threshold is 0.95 m (the emergency fires below 0.6 m raw range, i.e. at most
~0.91 m true distance with the -19 cm DW1000 bias and 3-sigma noise).

## Zero collisions in intact formations (step 3, 2026-10-18)

Failure is the loss of the structure; collisions that follow it are counted
but are not the main metric. Each run reports `structure_lost_s`, the first
time any drone's copy has a pair-distance RMS error above 0.5 m (or the run
diverged), and `collisions_intact`, the collisions before that time. The
target is zero `collisions_intact`.

In v5, runs with avoidance on that converged still had collisions in two
situations: N = 10 swaps (4 collisions in 3 runs, 9.6 Hz updates; the pair
closed too fast for the barrier) and a silent drone (9 collisions in 5 runs,
all during the 5-s silence, while copies flew on dead reckoning). Measures
(see simulator/README.md): braking condition, lost-link behaviour, silent
radio stops IMU sharing.

S3 result (2026-10-19, 300 runs): braking cut the collisions with an intact
structure from 4 to 1 (N = 10 swap) and from 1 to 0 in both squeezes, but the
lost-link behaviour had no effect at all. Cause: the legacy readiness gate
(simulator/README.md) froze every drone's command while one of its pairs had
no new range, so during the silence no guidance ran, and under 5 % loss
most commands were stale (N = 10: 0/10 converged, ~70 cm). This gate, not
the estimator, explains most of the frame-loss weakness reported in v5
(E1/E5 and the paper's "Frame loss" paragraph must be re-run). S3b repeats
S3 without the gate, adds 2 % and 10 % loss and a variant with d_min 0.7 m
(N = 10 swaps: minimum centre separation 0.51 m with d_min 0.6, 0.56 m with
0.7, 0 collisions in 10 seeds either way, local check).

S3b result (2026-10-19, 700 runs): with the gate off and braking on, all
140 runs of 14 scenarios were collision-free (minimum centre separation
0.51 m, N = 10 swap). Frame loss now degrades accuracy instead of breaking
the formation: N = 10 converged 10/10 at 2 % loss (v5: 0/10, 27 cm), median
5.0 cm at 5 % (v5: 71 cm, 10 collisions) and 6.2 cm at 10 % (v5: 115 cm,
124 collisions). The lost-link rule added nothing (1 collision, N = 6 silent)
and d_min 0.7 m broke the N = 10 squeeze (74 collisions); neither is
adopted. Remaining: 1/10 silent-drone runs per N diverged on reconnect ->
rejoin by state transfer (simulator/README.md). The convergence threshold
(5 cm) now splits runs that hold the formation at 5-6 cm under loss, so the
loss results are reported as formation RMS, not as converged/failed.

S3c confirms the v6 nominal (no gate + braking + rejoin) on the same 14
scenarios (140 runs, ~20 min with 8 workers; results in `campaign_v6`).

## 12 drones at >= 10 Hz (step 4, 2026-10-19)

Two ways to shorten the cycle: a shorter turnaround per phase, and ranging a
redundantly rigid nearest-neighbour subset of the pairs (simulator/README.md).
The v5 conclusion "N >= 6 needs ~10 Hz" was measured with the readiness gate,
which made a slow cycle worse than it is (a missing pair froze the command);
a single v6 check converged at N = 12 with all pairs at 8.6 Hz. S4 therefore
compares rate against information (ranges per second):

| configuration | rate at N = 12 [Hz] | ranges/s |
|---|---|---|
| all pairs, anchored (v6 nominal) | 7.3 | 480 |
| all pairs, radio 6.8 Mbps/128, turnaround 0.8 ms | 8.6 | 567 |
| all pairs, radio, 0.5 ms | 11.6 | 767 |
| rigid k = 2 (24 pairs), radio, 0.8 ms | 12.3 | 296 |
| rigid k = 6 (36 pairs), radio, 0.8 ms | 10.8 | 388 |
| rigid k = 6, radio, 0.5 ms | 14.5 | 522 |

S4 result (2026-10-20): all pairs > rigid subsets; N = 12 needs no 10 Hz
(all pairs at 7.3 Hz: 4.2 cm); 0.5 ms turnaround best. N = 12 swaps collided
in all configurations -> formation command bounded (2 m/s^2) + braking
priority (simulator/README.md), now part of the v6 nominal. S4b checks the
final v6 nominal on N = 6, 10, 12 (ring) and 12 (two layers) in every
scenario, plus the 0.5 ms radio timing at N = 12.

S4b result: 1 collision in 270 runs (N = 12 silent drone, structure
lost), all swaps clean, but one 6-drone shrink ran away with the per-drone
bound (simulator/README.md) -> replaced by per-pair error saturation (0.5 m).
S4c repeats S4b with the final v6 nominal.

## Paper outputs of the final campaign (2026-10-21)

`python -m simulator.experiments.campaign_paper_v6 --paper <paper dir>` reads
`results/campaign_v6/F.jsonl` and the re-run rows of `results/campaign_v6_fix/F.jsonl`
(same run ids, they replace the originals) and writes the figure data
(`Figures/data/campaign_size_{ring,layers}.dat`, `campaign_rate.dat`,
`campaign_loss.dat`), the tables (`Tables/campaign_{link,sensors,safety,ablation}.tex`)
and `campaign_numbers.json` with every number quoted in the text.
Final result: 1060 runs, no collision in any nominal or conflict scenario;
the 25 collisions are in the per-pair baseline (13), the ablation without the
command-rate rule (6), one diverged run with 1 deg tilt (5) and one run with a
5 cm antenna-delay residual (1).

## Final campaign F results (2026-10-21) and the hold-course fix

1060 runs, 26 collisions: 12 in the per-pair EKF baseline, 6 in the ablation
without the readiness fix (v5 gate, 5 % loss), 5 in one 6-drone run with
1 deg tilt that diverged, 1 with a 5 cm antenna-delay residual (formation
36 cm off), 1 in a 12-drone silent-drone run, 1 in the 6-drone silent run
with 1 deg tilt (same diverged run counted above). The silent-drone collision
is removed by the hold-course rule (simulator/README.md); the rows it can
affect (F6 silent drone, F4 spacing 8 m where drones leave radio range) are
re-run in `campaign_v6_fix`:

```
python -m simulator.experiments.campaign --experiment F --filter "silent" --out-dir simulator/experiments/results/campaign_v6_fix --workers 8
python -m simulator.experiments.campaign --experiment F --filter "spacing 8 m" --out-dir simulator/experiments/results/campaign_v6_fix --workers 8
```

## Final campaign F (step 7, 2026-10-20)

S5 results: 0 collisions in 440 runs. N = 6-12 in every scenario
collision-free; swaps of 6-drone rings and two-layer 12-drone formations
stalled with the 0.5 m error saturation -> 1.0 m in v6. Small swarms: N = 4
with 5 cm dither converges at 0.5 deg tilt (8/10, 4.5 cm); N = 3 reaches
5.4-6.9 cm at 0.5 deg and 8-10 cm at 1 deg, 1.6-1.8 cm without tilt -> the
attitude error, not the swarm size, limits 3 drones. Per-pair EKF baseline:
10/10 runs fail at N = 6 and 10 within 5.5-10.6 s (formation RMS > 1 m), with
collisions; the swarm EKF holds 3.3-4.6 cm. NEES/dof median 1.4-1.9 for
N >= 10, 3-9 for N = 6 (overconfident at small N).

F (1060 runs, ~10 h with 8 workers) produces the paper's results:

| block | question | factors |
|---|---|---|
| F1 | Swarm size | ring 3, 4, 5, 6, 8, 10, 12; layers 6, 12 (5 cm dither for N <= 4) |
| F2 | TDMA timing | N 6, 10, 12 x {radio 6.8 Mbps/128 with 0.8 / 0.5 ms turnaround, firmware} |
| F3 | Frame loss | N 4, 6, 10, 12 x loss 1, 2, 5, 10, 20 % |
| F4 | Physical link | N 6, 12 x radio {6.8M/128, 6.8M/512, 850k/1024, 110k/1024} x spacing {3, 8} m, cycle from airtime, 0.5 % implementation loss |
| F5 | Sensor realism (link model on) | N 6, 10 x {nominal, APS011 bias corrected, noise floor 5 cm, antenna delay 5 cm, tilt 0 / 1 deg, manoeuvre tilt coupling 0.3, barometer offset 0.3 m} |
| F6 | Safety | N 6, 10, 12 ring + 12 layers x {swap, squeeze 0.9 m, shrink, silent drone} |
| F7 | Baseline | per-pair EKF vs swarm EKF, N 6, 10, ideal 10 Hz |
| F8 | Ablation | N 6, 10: full; swap with/without braking; 5 % loss with/without the readiness fix; without tilt states, OC, dither |

```
python -m simulator.experiments.campaign --experiment F --workers 8
```

## Final checks in one run: S5 (steps 4-6, 2026-10-20)

To save rounds, S4c (final v6 nominal on N = 6-12), the small swarms (step 5)
and the consistency/baseline checks (step 6) run together.

* Small swarms: with v6, 3-4 drones no longer fail but reach 5-10 cm with
  0.5 deg tilt (1.3-2.7 cm without tilt; local check, 3 seeds). A larger
  dither helps N = 4 (5 cm dither: 4.4-4.6 cm, converged); N = 3 stays the
  weak case (minimal rigid triangle, occasional run-away with a larger
  dither). S5 sweeps tilt {0, 0.5, 1} deg x dither {2, 5} cm for N = 3, 4.
* Consistency: every swarm run now reports the NEES per degree of freedom of
  copy 0 (once per second after 10 s; 1 = consistent). Local check: median
  4-5 (the filter is overconfident by ~2x in standard deviation).
* Baseline: per-pair range-only EKFs (with accelerometer prediction, the WP1
  estimator) against the swarm EKF with the same ideal 10 Hz ranging. Local
  check: the per-pair EKFs diverge within ~10 s at N = 6 and 10 (as in WP1:
  bearing drift of range-only pair filters), the swarm EKF converges
  (3.3-4.9 cm). Runs report `time_to_failure_s` (formation RMS > 1 m,
  meaningful for hold scenarios).

| id | question | factors | runs (10 seeds) |
|---|---|---|---|
| S5 | Final v6 checks: N = 6-12 all scenarios, N = 3-4, baseline, NEES | S4c cases (270) + {ring:3, ring:4} x tilt {0, 0.5, 1} x dither {2, 5 cm} + ring:4 swap + {per-pair EKF, swarm EKF} x {ring:6, ring:10} at ideal 10 Hz | 440 (~4-6 h with 8 workers) |
| S4c | S4b with error saturation instead of the per-drone bound (final v6) | as S4b | 270 |
| S4b | Is the final v6 nominal collision-free and converged for N = 6-12? | {ring:6, ring:10, ring:12, layers:12} x {hold, swap, squeeze 0.9 m, shrink x0.5, silent drone, 5 % loss}; + radio 0.5 ms at ring:12 {hold, swap, loss} | 270 (~3-5 h with 8 workers) |
| S4 | What lets 10-12 drones fly reliably: rate or ranges? | 6 configurations above x {ring:10, ring:12, layers:12} x {hold, swap, 5 % loss} | 540 (~2.5 h with 8 workers) |
| S3c | Is the v6 nominal collision-free with an intact structure? | N {6, 10} x {swap, squeeze 0.9 m, shrink x0.5, silent drone, loss 2/5/10 %} | 140 |
| S3b | Same as S3 with the readiness gate off | {v5, no gate, + braking, + braking + lost link, + d_min 0.7} x N {6, 10} x {swap, squeeze 0.9 m, shrink x0.5, silent drone, loss 2/5/10 %} | 700 (~1.3-1.5 h with 8 workers) |
| S3 | Do braking and lost-link behaviour remove collisions in intact formations? | {v5, + braking, + braking + lost link} x N {6, 10} x {swap, squeeze 0.9 m, shrink x0.5, drone 2 silent 20-25 s, loss 5 %}; silent radio blocks IMU sharing in all | 300 (~2.2 h with 2 workers) |

```
python -m simulator.experiments.campaign --experiment S3 --dry-run
python -m simulator.experiments.campaign --experiment S3 --workers 8
```

## Physical link model (step 2, 2026-10-18)

Packet loss and range noise become results of the link budget instead of
chosen percentages (`simulator/core/uwb_link.py`; case fields `link_model`,
`radio`, `tx_power_dbm`, `path_loss_1m_db`, `path_loss_exponent`,
`shadowing_std_db`, `fading_std_db`, `deep_fade_probability`,
`noise_floor_m`, `rsl_bias`, `outlier_probability`; timing preset
`ranging_timing="radio"`). Nominal values (literature review, 2026-10-18):

| item | nominal | sweep | source |
|---|---|---|---|
| TX power | -14.3 dBm | -20 to -14.3 | regulatory limit -41.3 dBm/MHz |
| PL0 at 1 m, ch 2 | 50.5 dB | 44.5-52 | free space + 6 dB fitted to the Murmur RSL -77 dBm at ~4-5 m |
| path-loss exponent | 1.8 | 1.6-2.0 | 802.15.4a LOS |
| shadowing | 2 dB, tau 2 s | 1-4 dB | 802.15.4a LOS |
| fading per frame | 1 dB | deep fades 12 dB | APS011 ground bounce |
| PER | 1 % at sensitivity, 1 decade/dB | | DW1000 datasheet |
| radio | 6.8 Mbps / 128 | all presets | sensitivity -90 ... -105 dBm |
| implementation loss | 0.5 % per frame (`ranging_frame_loss`) | 0-5 % | Murmur testbed 0.2-0.9 % |
| noise | 2.5 cm floor, 15 cm at sensitivity | floor 2-5 cm | Murmur, BLAS, datasheet |
| bias | APS011 vs RSL | none / aps011 / corrected | APS011 |
| outliers | 0.5 %, +10..50 cm | 0-2 % | Murmur round 3 |

Mean-channel range limits and cycles (`python -m simulator.experiments.link_budget`):

| radio | 20-B frame | 10 dB margin up to | 0 dB at | cycle N=6 / N=12 | per-pair rate N=12 |
|---|---|---|---|---|---|
| 6.8 Mbps / 128 | 0.19 ms | 7 m | 25 m | 38 / 116 ms | 8.6 Hz |
| 6.8 Mbps / 512 (current firmware) | 0.58 ms | 12 m | 42 m | 51 / 156 ms | 6.4 Hz |
| 850 kbps / 1024 | 1.3 ms | 25 m | 90 m | 78 / 258 ms | 3.9 Hz |
| 110 kbps / 2048 | 4.2 ms | 48 m | 171 m | 200 / 766 ms | 1.3 Hz |

So the swarm's diameter and its size trade against each other through the
radio setting. Even the fastest setting gives only 8.6 Hz at N = 12, because
the 0.8 ms turnaround per phase (`ranging_turnaround_s`), not the airtime,
dominates a 1 ms phase; reaching >= 10 Hz at N = 12 needs a shorter
turnaround or fewer ranged pairs (step 4). The fastest setting keeps a 10 dB
margin only up to about 7 m pair distance.

## Code added for the campaign

* `simulator/core/safety.py`: drone body, collision/near-miss events
  (`engine.safety_monitor`).
* `simulator/control/relative_pair_guidance.py`: `CollisionAvoidanceParams`
  and the pair repulsion (potential-field force, uncertainty margin,
  raw-range emergency cap); `runtime.collision_*`.
* `simulator/core/uwb_protocol.py`: `LinkRange` (radio range,
  `sensors.ranging_max_range_m`, `sensors.ranging_range_soft_fraction`) and
  `silenced` (radio-off drones).
* `simulator/estimation/cycle_swarm_estimator.py`: the cycle-synchronous
  filter copy (R4) and the inter-copy divergence.
* `simulator/core/structures.py`: `StructureType.TwoLayer(N)`.
* `simulator/experiments/ekf_ladder_diagnostic.py`: `ring:N` / `layers:N`,
  spacing, range realism and the new protocol/avoidance case fields.
* `simulator/experiments/campaign.py`: experiment definitions, scenarios,
  metrics and the runner.
* `simulator/tests/test_campaign_support.py`: tests for all of the above.
