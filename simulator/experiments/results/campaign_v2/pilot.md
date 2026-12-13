# Campaign pilot

Seeds 1-20, 60 s. Converged: final formation RMS (median of the last 20%) <= 5 cm. Collision: cylinder overlap (r = 0.25 m, h = 0.1 m).

| configuration | runs | converged (95% CI) | collision-free runs (95% CI) | collisions total | near-misses total | min separation [m] median [IQR] | final formation RMS [cm] median [IQR] | inter-copy divergence max [cm] median | time below d_s [pair-s] median |
|---|---|---|---|---|---|---|---|---|---|
| N=4 anchored | 20 | 11/20 (34-74%) | 20/20 (84-100%) | 0 | 0 | 2.46 [2.25, 2.73] | 4.88 [4.45, 5.32] | 0.0 | 0.0 |
| N=4 firmware | 20 | 1/20 (1-24%) | 20/20 (84-100%) | 0 | 0 | 2.41 [2.25, 2.56] | 7.45 [5.91, 9.02] | 0.0 | 0.0 |
| N=6 anchored | 20 | 19/20 (76-99%) | 20/20 (84-100%) | 0 | 0 | 2.45 [2.27, 2.57] | 4.03 [3.66, 4.35] | 0.0 | 0.0 |
| N=6 firmware | 20 | 5/20 (11-47%) | 20/20 (84-100%) | 0 | 0 | 2.43 [2.25, 2.55] | 5.60 [5.05, 6.01] | 0.0 | 0.0 |
| N=10 anchored | 20 | 20/20 (84-100%) | 20/20 (84-100%) | 0 | 0 | 2.40 [2.24, 2.50] | 3.92 [3.80, 4.06] | 0.0 | 0.0 |
| N=10 firmware | 20 | 0/20 (0-16%) | 19/20 (76-99%) | 4 | 8 | 1.14 [1.08, 1.24] | 65.66 [61.76, 68.11] | 0.0 | 0.1 |
| layers:6 anchored | 20 | 19/20 (76-99%) | 20/20 (84-100%) | 0 | 0 | 2.73 [2.55, 2.78] | 3.57 [3.42, 3.76] | 0.0 | 0.0 |
| swap, avoidance | 20 | 19/20 (76-99%) | 20/20 (84-100%) | 0 | 0 | 0.93 [0.90, 0.95] | 4.17 [3.76, 4.52] | 0.0 | 8.9 |
| shrink, no avoidance | 20 | 19/20 (76-99%) | 20/20 (84-100%) | 0 | 0 | 1.29 [1.28, 1.30] | 4.01 [3.83, 4.31] | 0.0 | 0.0 |
