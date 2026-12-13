# Calibration against Hou, Shan et al. (INFOCOM 2026), Fig. 13 — Nov 30, 2026

Setup: N static drones uniformly in 4 x 4 m, periods uniform 40–80 ms per drone, 30 s per run
(1 s warm-up), 5 seeds, ranging noise 5 cm, clock offsets 5 ppm (std).
Single medium parameter fitted: capture_probability = 0.7 (fitted on SRv2 reception at N = 25).
Paper values read off the Fig. 13 plot (approximate).

| N | SRv2 recv (paper) | SRv2 ranging (paper) | SRv1 recv (paper) | SRv1 ranging (paper) |
|---|---|---|---|---|
| 5  | 96.9 (~96) | 96.5 (~95) | 96.9 (~96) | 81.8 (~82) |
| 10 | 92.6 (~90) | 92.2 (~90) | 91.6 (~91) | 75.9 (~71) |
| 15 | 87.5 (~86) | 87.1 (~85) | 85.5 (~88) | 68.2 (~64) |
| 20 | 81.6 (~80) | 81.2 (~79) | 77.9 (~83) | 58.8 (~57) |
| 25 | 75.0 (~76) | 74.6 (~74) | 72.7 (~78) | 36.8 (~50) |

SRv2 = srv2big (1024-byte limit; identical to the shipped 256-byte build up to N = 20; at N = 25 the
256-byte build fits 23 of 24 neighbours and gives 70.4 % ranging). SRv1 = srv1big.

* SRv2 matches the paper within about 2.5 points at every N.
* SRv1 matches up to N = 20 and falls short at N = 25 (37 % vs ~50 %). Unresolved; possible
  causes: the paper's SRv1 build/configuration, or loss correlation in the medium.
* SRv1 produces rare gross outliers under loss (0.08 % of ranges off by > 0.3 m, up to ~9 m);
  SRv2 had none (max |error| 16 cm).
* Compensatory ranges are 15 % (N = 5) to 25 % (N = 25) of SRv2's distances.
* Per directed pair, SRv2 gives 16.8 Hz (N = 5) → 12.7 Hz (N = 25).

# Two-drone checks (Nov 30)

## Fig. 10 — period mismatch (A 100 ms, B 100 → 20 ms, static 1.5 m, 60 s, 3 seeds; counts at A)
The released SRv2 code reports every compensatory distance, but consecutive ones after the first
repeat it (stale; at A 160 ms / B 40 ms: later-minus-first 2.1 cm std while the true distance moved
6.1 cm — the paper's Fig. 12 / Lemma 1). "Effective" = regular + first compensatory of each run.

| M | SRv1 ranges (rate) | SRv2 effective ranges (rate) |
|---|---|---|
| 1.0 | 592 (1.00) | 590 (0.99) |
| 1.7 | 592 (0.60) | 983 (1.00) |
| 2.0 | 586 (0.50) | 1170 (0.99) |
| 3.0 | 593 (0.33) | 1182 (0.66) |
| 5.0 | 581 (0.20) | 1157 (0.40) |

Matches the paper qualitatively: SRv1 count flat; SRv2 count grows with B's rate up to M = 2 with
rate ≈ 1, then plateaus and the rate falls. Use effective counts in all comparisons.

## Table I — latency bias under motion (A hovers, B 1 m/s between 1.0 and 2.5 m, A 100 ms / B 50 ms, 5 x 60 s)
Ground truth − range, turnarounds (0.1 m) excluded, ranging noise 5 cm.

| | regular (paper) | compensatory (paper) |
|---|---|---|
| moving away | +5.8 ± 3.3 cm (+8.34 ± 2.57) | +8.5 ± 3.9 cm (+9.23 ± 3.15) |
| moving close | −4.5 ± 3.2 cm (−6.72 ± 3.07) | −7.0 ± 3.6 cm (−9.25 ± 3.41) |

Signs, ordering (compensatory lags more) and spreads match; our magnitudes are 2–3 cm smaller.
At 1 m/s that is ~20–30 ms of extra delay on hardware that the simulation does not model (MCU RX
queue/processing and the latency of logged ground truth). Not tuned away; report as a known gap.
