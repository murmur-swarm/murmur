# Campaign pilot

Seeds 1-10, 60 s. Converged: final formation RMS (median of the last 20%) <= 5 cm. Collision: cylinder overlap (r = 0.25 m, h = 0.1 m).

| configuration | runs | converged (95% CI) | collision-free runs (95% CI) | collisions total | near-misses total | min separation [m] median [IQR] | final formation RMS [cm] median [IQR] | inter-copy divergence max [cm] median | time below d_s [pair-s] median |
|---|---|---|---|---|---|---|---|---|---|
| N=4 anchored | 10 | 5/10 (24-76%) | 10/10 (72-100%) | 0 | 0 | 2.58 [2.42, 2.71] | 4.88 [4.34, 6.02] | 0.0 | 0.0 |
| N=4 firmware | 10 | 1/10 (2-40%) | 10/10 (72-100%) | 0 | 0 | 2.41 [2.31, 2.59] | 8.17 [5.43, 8.98] | 0.0 | 0.0 |
| N=6 anchored | 10 | 9/10 (60-98%) | 10/10 (72-100%) | 0 | 0 | 2.53 [2.44, 2.69] | 3.98 [3.65, 4.32] | 0.0 | 0.0 |
| N=6 firmware | 10 | 2/10 (6-51%) | 10/10 (72-100%) | 0 | 0 | 2.51 [2.42, 2.67] | 5.49 [5.13, 6.02] | 0.0 | 0.0 |
| N=10 anchored | 10 | 10/10 (72-100%) | 10/10 (72-100%) | 0 | 0 | 2.44 [2.40, 2.61] | 3.88 [3.83, 4.02] | 0.0 | 0.0 |
| layers:6 anchored | 10 | 9/10 (60-98%) | 10/10 (72-100%) | 0 | 0 | 2.75 [2.68, 2.78] | 3.48 [3.38, 3.59] | 0.0 | 0.0 |
| shrink, no avoidance | 10 | 10/10 (72-100%) | 10/10 (72-100%) | 0 | 0 | 1.29 [1.29, 1.30] | 3.92 [3.63, 4.12] | 0.0 | 0.0 |
| N=10 firmware | 10 | 0/10 (0-28%) | 9/10 (60-98%) | 3 | 6 | 1.11 [1.06, 1.17] | 64.33 [61.46, 70.14] | 0.0 | 0.1 |
| swap, avoidance | 10 | 10/10 (72-100%) | 10/10 (72-100%) | 0 | 0 | 0.93 [0.92, 0.96] | 3.86 [3.72, 4.41] | 0.0 | 7.3 |
