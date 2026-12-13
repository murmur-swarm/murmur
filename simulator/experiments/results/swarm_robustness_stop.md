| configuration | converging (all / rungs 2-3 / rung 4) | formation RMS @60 s, converging, dither removed [m] | same, raw [m] | max rotation error 10-60 s [deg] | filter rotation std @60 s [deg] | NEES/dof rungs 1-3, 10-20 s / last 30 s | curvature-free NEES/dof rungs 1-3, 10-20 s / last 30 s | horizontal rel. bias error RMS, last 30 s (true RMS) [m/s^2] | bias NEES/dof, last 30 s | extra dither accel RMS [m/s^2] | max cap activations |
|---|---|---|---|---|---|---|---|---|---|---|---|
| dither off @30 s, no cap | 21/24 / 12/12 / 3/6 | 0.0119-0.0387 | 0.0119-0.0387 | 3.1-36.3 | 1.7-12 | 0.44-26 / 0.59-3e+03 | 0.4-2.3 / 0.42-70 | 0.0029-0.011 (0.037-0.06) | 0.72-3.5 | 0.51-0.98 | 0 |
| dither off @30 s, cap 5 deg | 24/24 / 12/12 / 6/6 | 0.0119-0.0497 | 0.0119-0.0497 | 3.0-24.3 | 3.6-5 | 0.45-18 / 0.42-4.9e+02 | 0.4-1.7 / 0.42-2.1 | 0.003-0.006 (0.037-0.06) | 0.73-1.8 | 0.51-0.98 | 2635 |
| dither off @30 s, cap 15 deg | 21/24 / 12/12 / 3/6 | 0.0119-0.0387 | 0.0119-0.0387 | 3.1-36.3 | 1.7-12 | 0.44-26 / 0.59-3e+03 | 0.4-2.3 / 0.42-70 | 0.0029-0.011 (0.037-0.06) | 0.72-3.5 | 0.51-0.98 | 0 |
| dither on, cap 5 deg | 24/24 / 12/12 / 6/6 | 0.0119-0.0349 | 0.0256-0.0498 | 0.6-14.9 | 1.3-3.3 | 0.45-18 / 0.43-1.1e+02 | 0.4-1.7 / 0.43-2.3 | 0.0029-0.0056 (0.037-0.06) | 0.72-1.7 | 0.51-0.98 | 374 |
| dither on, cap 15 deg | 24/24 / 12/12 / 6/6 | 0.0119-0.0345 | 0.0276-0.0497 | 0.6-15.3 | 1.3-3.3 | 0.44-26 / 0.43-1.2e+02 | 0.4-2.3 / 0.42-2.4 | 0.0029-0.0057 (0.037-0.06) | 0.72-1.8 | 0.51-0.98 | 0 |

### dither off @30 s, no cap


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0168 | 0.018 | 0.3/2.6/1.9/1.1/1.4/11.2 | -0.20/0.23/0.09/-0.02/-0.32/-0.88 | 0.175 / 0.384 | 0.443 / 11.1 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0176 | 0.0325 | 0.6/0.8/0.0/4.8/13.3/23.6 | -0.60/-0.40/-0.23/-0.59/-1.15/-1.59 | 0.412 / 0.816 | 0.488 / 234 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | oscillating | 0.0226 | 0.0192 | 5.0/4.9/0.7/0.4/3.2/3.3 | -1.98/-0.94/-0.39/-0.10/0.01/-0.07 | 1.17 / 0.127 | 8.12 / 2.98 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0216 | 0.0214 | 0.8/7.1/1.5/2.3/7.9/22.5 | 0.14/1.31/0.22/-0.22/-0.52/-1.46 | 0.66 / 0.643 | 12.7 / 318 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | oscillating | 0.0226 | 0.0192 | 5.0/4.9/0.7/0.4/3.2/3.3 | -1.98/-0.94/-0.39/-0.10/0.01/-0.07 | 1.17 / 0.127 | 8.12 / 2.98 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0216 | 0.0214 | 0.8/7.1/1.5/2.3/7.9/22.5 | 0.14/1.31/0.22/-0.22/-0.52/-1.46 | 0.66 / 0.643 | 12.7 / 318 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | converged | 0.117 | 0.0387 | 2.2/0.2/5.3/5.6/12.8/5.2 | -1.38/-0.37/-0.02/0.11/0.46/-0.20 | 0.736 / 0.248 | 12.6 / 24.8 | 0.978 / 0.954 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | oscillating | 0.0343 | 0.0532 | 0.7/6.9/0.6/3.3/12.7/14.1 | 0.07/1.08/0.09/-0.38/-0.83/-0.95 | 0.57 / 0.588 | 11.9 / 123 | 0.753 / 0.982 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.0142 | 0.0119 | 1.1/0.6/1.2/0.6/1.3/4.6 | -0.14/-0.14/-0.17/-0.11/-0.02/0.20 | 0.103 / 0.113 | 0.601 / 1.48 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0184 | 0.0135 | 0.4/0.6/0.2/2.1/6.1/10.3 | -0.36/-0.20/-0.42/-0.38/-0.65/-0.81 | 0.304 / 0.549 | 0.55 / 27.6 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.0161 | 0.014 | 2.1/0.2/2.4/0.9/0.3/5.0 | 0.13/-0.11/-0.09/-0.25/-0.16/0.34 | 0.239 / 0.209 | 1.08 / 1.93 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0208 | 0.0159 | 2.6/3.6/2.5/2.2/6.0/4.7 | 0.50/0.33/-0.20/-0.46/-0.74/-0.52 | 0.343 / 0.589 | 2.02 / 13 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.0161 | 0.014 | 2.1/0.2/2.4/0.9/0.3/5.0 | 0.13/-0.11/-0.09/-0.25/-0.16/0.34 | 0.239 / 0.209 | 1.08 / 1.93 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0208 | 0.0159 | 2.6/3.6/2.5/2.2/6.0/4.7 | 0.50/0.33/-0.20/-0.46/-0.74/-0.52 | 0.343 / 0.589 | 2.02 / 13 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | oscillating | 0.0359 | 0.0249 | 0.1/0.0/3.1/0.6/0.8/0.7 | -0.48/-0.28/-0.13/-0.27/-0.13/0.05 | 0.453 / 0.178 | 17 / 2.06 | 0.546 / 0.831 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.0232 | 0.0302 | 4.2/2.8/2.0/5.5/8.9/3.8 | 0.37/0.09/-0.25/-0.58/-0.73/-0.53 | 0.265 / 0.65 | 18 / 23.5 | 0.413 / 0.894 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.043 | 0.0176 | 3.6/0.5/1.9/0.4/1.3/0.7 | 0.44/-0.03/-0.44/-0.21/0.00/-0.20 | 0.417 / 0.154 | 0.621 / 0.593 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.063 | 0.0166 | 1.0/5.5/2.1/4.6/16.6/13.5 | 0.00/0.99/-0.09/0.42/1.01/0.56 | 0.676 / 0.632 | 0.974 / 109 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | oscillating | 0.0573 | 0.0302 | 1.4/0.8/3.6/16.3/36.3/29.0 | -1.09/-0.48/-1.11/-1.49/-2.24/-2.65 | 1.43 / 2.19 | 8.67 / 3.02e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0589 | 0.0208 | 7.5/10.9/5.6/8.5/15.5/19.5 | 2.11/1.55/0.48/0.89/1.19/1.07 | 1.66 / 1 | 19.9 / 317 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | converged | 0.0572 | 0.0285 | 0.2/0.6/3.3/15.4/28.2/14.7 | -1.02/-0.48/-1.05/-1.44/-1.89/-1.33 | 1.46 / 1.56 | 8.25 / 686 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | oscillating | 0.0571 | 0.0251 | 7.3/11.6/5.9/8.9/15.3/17.0 | 2.18/1.61/0.51/0.89/1.15/1.03 | 1.74 / 1.01 | 25.5 / 311 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | slow | 0.0893 | 0.0597 | 0.6/9.9/7.1/17.5/22.4/12.5 | -1.02/-0.65/-0.80/-0.86/-1.15/-0.57 | 0.853 / 0.909 | 8.7 / 117 | 0.924 / 0.843 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | oscillating | 0.061 | 0.056 | 3.8/11.3/4.5/5.3/8.4/12.9 | 1.40/1.24/0.34/0.69/0.76/0.68 | 1.24 / 0.713 | 21 / 471 | 0.778 / 1.07 |

### dither off @30 s, cap 5 deg


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0168 | 0.0175 | 0.3/2.6/1.9/1.2/1.2/8.1 | -0.19/0.24/0.09/-0.01/-0.29/-0.67 | 0.178 / 0.313 | 0.446 / 3.49 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0176 | 0.0245 | 0.7/0.8/0.0/4.7/12.9/24.3 | -0.62/-0.40/-0.23/-0.58/-1.09/-1.60 | 0.426 / 0.896 | 0.495 / 490 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | oscillating | 0.0226 | 0.0191 | 4.9/4.7/0.8/0.4/2.7/0.6 | -1.96/-0.93/-0.38/-0.10/0.01/-0.27 | 1.15 / 0.153 | 7.53 / 1.69 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0217 | 0.0194 | 0.8/7.3/1.7/1.8/5.6/21.3 | 0.16/1.37/0.26/-0.17/-0.42/-1.51 | 0.694 / 0.634 | 13.5 / 232 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | oscillating | 0.0226 | 0.0191 | 4.9/4.7/0.8/0.4/2.7/0.6 | -1.96/-0.93/-0.38/-0.10/0.01/-0.27 | 1.15 / 0.153 | 7.53 / 1.69 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0217 | 0.0194 | 0.8/7.3/1.7/1.8/5.6/21.3 | 0.16/1.37/0.26/-0.17/-0.42/-1.51 | 0.694 / 0.634 | 13.5 / 232 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | oscillating | 0.105 | 0.0378 | 1.5/0.8/5.6/5.6/13.0/6.6 | -1.12/-0.24/0.03/0.11/0.47/-0.12 | 0.566 / 0.243 | 9.88 / 27.3 | 0.995 / 0.945 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | oscillating | 0.0349 | 0.0497 | 0.7/7.1/0.8/3.0/11.0/17.4 | 0.10/1.13/0.13/-0.34/-0.74/-1.19 | 0.597 / 0.651 | 12.3 / 212 | 0.757 / 0.976 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.0141 | 0.0119 | 1.2/0.6/1.2/0.6/1.2/4.5 | -0.09/-0.13/-0.17/-0.11/-0.02/0.18 | 0.0948 / 0.105 | 0.604 / 1.24 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0184 | 0.0135 | 0.3/0.6/0.2/2.0/6.1/10.9 | -0.37/-0.19/-0.41/-0.37/-0.65/-0.82 | 0.303 / 0.542 | 0.548 / 28.1 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.0162 | 0.0139 | 1.9/0.4/2.3/1.2/0.6/4.7 | 0.03/-0.18/-0.12/-0.28/-0.19/0.33 | 0.289 / 0.229 | 1.09 / 1.84 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0208 | 0.0159 | 2.4/3.6/2.5/2.2/6.0/4.8 | 0.46/0.32/-0.21/-0.46/-0.75/-0.53 | 0.321 / 0.592 | 1.92 / 13.2 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.0162 | 0.0139 | 1.9/0.4/2.3/1.2/0.6/4.7 | 0.03/-0.18/-0.12/-0.28/-0.19/0.33 | 0.289 / 0.229 | 1.09 / 1.84 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0208 | 0.0159 | 2.4/3.6/2.5/2.2/6.0/4.8 | 0.46/0.32/-0.21/-0.46/-0.75/-0.53 | 0.321 / 0.592 | 1.92 / 13.2 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | oscillating | 0.0359 | 0.0248 | 0.1/0.1/3.0/0.8/1.0/0.8 | -0.52/-0.31/-0.14/-0.28/-0.14/0.04 | 0.485 / 0.189 | 17 / 2.12 | 0.542 / 0.83 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.0229 | 0.0302 | 4.3/2.9/2.1/5.4/8.8/3.8 | 0.41/0.11/-0.24/-0.56/-0.72/-0.52 | 0.278 / 0.64 | 18.1 / 22.4 | 0.408 / 0.894 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0427 | 0.0178 | 3.8/0.6/1.7/0.1/0.3/2.1 | 0.46/-0.03/-0.45/-0.22/-0.10/-0.34 | 0.426 / 0.187 | 0.662 / 0.424 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0631 | 0.0165 | 1.0/5.7/2.7/3.8/10.7/16.7 | 0.01/1.02/-0.09/0.33/0.64/0.65 | 0.699 / 0.496 | 1.04 / 75.6 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | converged | 0.0539 | 0.0155 | 0.7/2.6/0.8/11.1/19.3/13.7 | -0.83/-0.05/-0.69/-1.05/-1.25/-0.93 | 0.991 / 1.07 | 3.36 / 225 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0599 | 0.0205 | 5.7/10.1/5.6/7.7/15.3/22.6 | 1.86/1.43/0.42/0.79/1.12/1.10 | 1.46 / 0.913 | 12.8 / 315 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | converged | 0.0538 | 0.0283 | 0.4/1.1/1.7/12.2/20.2/14.8 | -0.86/-0.22/-0.78/-1.14/-1.33/-0.96 | 1.11 / 1.14 | 4.58 / 287 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | oscillating | 0.058 | 0.0247 | 5.6/10.9/5.9/8.0/14.7/21.2 | 1.93/1.50/0.45/0.78/1.07/1.05 | 1.56 / 0.892 | 18.2 / 270 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | converged | 0.08 | 0.0473 | 1.1/7.9/7.5/17.6/23.5/16.8 | -0.95/-0.97/-1.14/-0.99/-1.11/-0.62 | 0.978 / 0.981 | 10 / 197 | 0.901 / 0.783 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | converged | 0.0569 | 0.0334 | 2.4/10.3/4.7/5.1/9.8/15.3 | 1.28/1.16/0.32/0.65/0.76/0.69 | 1.11 / 0.656 | 16.2 / 354 | 0.736 / 1.03 |

### dither off @30 s, cap 15 deg


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0168 | 0.018 | 0.3/2.6/1.9/1.1/1.4/11.2 | -0.20/0.23/0.09/-0.02/-0.32/-0.88 | 0.175 / 0.384 | 0.443 / 11.1 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0176 | 0.0325 | 0.6/0.8/0.0/4.8/13.3/23.6 | -0.60/-0.40/-0.23/-0.59/-1.15/-1.59 | 0.412 / 0.816 | 0.488 / 234 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | oscillating | 0.0226 | 0.0192 | 5.0/4.9/0.7/0.4/3.2/3.3 | -1.98/-0.94/-0.39/-0.10/0.01/-0.07 | 1.17 / 0.127 | 8.12 / 2.98 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0216 | 0.0214 | 0.8/7.1/1.5/2.3/7.9/22.5 | 0.14/1.31/0.22/-0.22/-0.52/-1.46 | 0.66 / 0.643 | 12.7 / 318 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | oscillating | 0.0226 | 0.0192 | 5.0/4.9/0.7/0.4/3.2/3.3 | -1.98/-0.94/-0.39/-0.10/0.01/-0.07 | 1.17 / 0.127 | 8.12 / 2.98 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0216 | 0.0214 | 0.8/7.1/1.5/2.3/7.9/22.5 | 0.14/1.31/0.22/-0.22/-0.52/-1.46 | 0.66 / 0.643 | 12.7 / 318 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | converged | 0.117 | 0.0387 | 2.2/0.2/5.3/5.6/12.8/5.2 | -1.38/-0.37/-0.02/0.11/0.46/-0.20 | 0.736 / 0.248 | 12.6 / 24.8 | 0.978 / 0.954 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | oscillating | 0.0343 | 0.0532 | 0.7/6.9/0.6/3.3/12.7/14.1 | 0.07/1.08/0.09/-0.38/-0.83/-0.95 | 0.57 / 0.588 | 11.9 / 123 | 0.753 / 0.982 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.0142 | 0.0119 | 1.1/0.6/1.2/0.6/1.3/4.6 | -0.14/-0.14/-0.17/-0.11/-0.02/0.20 | 0.103 / 0.113 | 0.601 / 1.48 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0184 | 0.0135 | 0.4/0.6/0.2/2.1/6.1/10.3 | -0.36/-0.20/-0.42/-0.38/-0.65/-0.81 | 0.304 / 0.549 | 0.55 / 27.6 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.0161 | 0.014 | 2.1/0.2/2.4/0.9/0.3/5.0 | 0.13/-0.11/-0.09/-0.25/-0.16/0.34 | 0.239 / 0.209 | 1.08 / 1.93 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0208 | 0.0159 | 2.6/3.6/2.5/2.2/6.0/4.7 | 0.50/0.33/-0.20/-0.46/-0.74/-0.52 | 0.343 / 0.589 | 2.02 / 13 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.0161 | 0.014 | 2.1/0.2/2.4/0.9/0.3/5.0 | 0.13/-0.11/-0.09/-0.25/-0.16/0.34 | 0.239 / 0.209 | 1.08 / 1.93 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0208 | 0.0159 | 2.6/3.6/2.5/2.2/6.0/4.7 | 0.50/0.33/-0.20/-0.46/-0.74/-0.52 | 0.343 / 0.589 | 2.02 / 13 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | oscillating | 0.0359 | 0.0249 | 0.1/0.0/3.1/0.6/0.8/0.7 | -0.48/-0.28/-0.13/-0.27/-0.13/0.05 | 0.453 / 0.178 | 17 / 2.06 | 0.546 / 0.831 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.0232 | 0.0302 | 4.2/2.8/2.0/5.5/8.9/3.8 | 0.37/0.09/-0.25/-0.58/-0.73/-0.53 | 0.265 / 0.65 | 18 / 23.5 | 0.413 / 0.894 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.043 | 0.0176 | 3.6/0.5/1.9/0.4/1.3/0.7 | 0.44/-0.03/-0.44/-0.21/0.00/-0.20 | 0.417 / 0.154 | 0.621 / 0.593 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.063 | 0.0166 | 1.0/5.5/2.1/4.6/16.6/13.5 | 0.00/0.99/-0.09/0.42/1.01/0.56 | 0.676 / 0.632 | 0.974 / 109 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | oscillating | 0.0573 | 0.0302 | 1.4/0.8/3.6/16.3/36.3/29.0 | -1.09/-0.48/-1.11/-1.49/-2.24/-2.65 | 1.43 / 2.19 | 8.67 / 3.02e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0589 | 0.0208 | 7.5/10.9/5.6/8.5/15.5/19.5 | 2.11/1.55/0.48/0.89/1.19/1.07 | 1.66 / 1 | 19.9 / 317 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | converged | 0.0572 | 0.0285 | 0.2/0.6/3.3/15.4/28.2/14.7 | -1.02/-0.48/-1.05/-1.44/-1.89/-1.33 | 1.46 / 1.56 | 8.25 / 686 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | oscillating | 0.0571 | 0.0251 | 7.3/11.6/5.9/8.9/15.3/17.0 | 2.18/1.61/0.51/0.89/1.15/1.03 | 1.74 / 1.01 | 25.5 / 311 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | slow | 0.0893 | 0.0597 | 0.6/9.9/7.1/17.5/22.4/12.5 | -1.02/-0.65/-0.80/-0.86/-1.15/-0.57 | 0.853 / 0.909 | 8.7 / 117 | 0.924 / 0.843 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | oscillating | 0.061 | 0.056 | 3.8/11.3/4.5/5.3/8.4/12.9 | 1.40/1.24/0.34/0.69/0.76/0.68 | 1.24 / 0.713 | 21 / 471 | 0.778 / 1.07 |

### dither on, cap 5 deg


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0168 | 0.0179 | 0.3/2.6/1.9/0.6/0.0/0.5 | -0.19/0.24/0.09/-0.14/-0.50/-0.24 | 0.178 / 0.327 | 0.446 / 0.532 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0176 | 0.0136 | 0.7/0.8/0.0/0.7/1.0/0.8 | -0.62/-0.40/-0.23/-0.46/-1.16/-0.37 | 0.426 / 0.38 | 0.495 / 0.493 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | oscillating | 0.0226 | 0.0199 | 4.9/4.7/0.8/0.6/0.9/0.8 | -1.96/-0.93/-0.38/-0.34/-0.96/-0.31 | 1.15 / 0.349 | 7.53 / 1.27 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0217 | 0.0157 | 0.8/7.3/1.7/2.2/1.2/2.3 | 0.16/1.37/0.26/0.01/-0.64/-0.31 | 0.694 / 0.345 | 13.5 / 1.72 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | oscillating | 0.0226 | 0.0199 | 4.9/4.7/0.8/0.6/0.9/0.8 | -1.96/-0.93/-0.38/-0.34/-0.96/-0.31 | 1.15 / 0.349 | 7.53 / 1.27 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0217 | 0.0157 | 0.8/7.3/1.7/2.2/1.2/2.3 | 0.16/1.37/0.26/0.01/-0.64/-0.31 | 0.694 / 0.345 | 13.5 / 1.72 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | converged | 0.105 | 0.0311 | 1.5/0.8/5.6/2.2/2.4/2.9 | -1.12/-0.24/0.03/-0.12/-0.54/-0.32 | 0.566 / 0.368 | 9.88 / 7.26 | 0.995 / 0.678 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | oscillating | 0.0349 | 0.0282 | 0.7/7.1/0.8/1.3/1.9/1.9 | 0.10/1.13/0.12/-0.08/-0.84/-0.37 | 0.597 / 0.379 | 12.3 / 6.92 | 0.757 / 0.59 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.0141 | 0.0119 | 1.2/0.6/1.2/1.1/1.3/1.3 | -0.09/-0.13/-0.17/-0.03/-0.44/-0.16 | 0.0948 / 0.321 | 0.604 / 0.571 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0184 | 0.0141 | 0.3/0.6/0.2/0.5/0.1/0.6 | -0.37/-0.19/-0.41/-0.04/-0.76/-0.22 | 0.303 / 0.363 | 0.548 / 0.534 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | converged | 0.0162 | 0.0154 | 1.9/0.4/2.3/2.2/2.7/2.1 | 0.03/-0.18/-0.12/-0.03/-0.40/-0.17 | 0.289 / 0.342 | 1.09 / 2.2 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0208 | 0.017 | 2.4/3.6/2.5/0.3/0.6/1.9 | 0.46/0.32/-0.21/-0.12/-0.83/-0.09 | 0.321 / 0.415 | 1.92 / 1.2 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | converged | 0.0162 | 0.0154 | 1.9/0.4/2.3/2.2/2.7/2.1 | 0.03/-0.18/-0.12/-0.03/-0.40/-0.17 | 0.289 / 0.342 | 1.09 / 2.2 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0208 | 0.017 | 2.4/3.6/2.5/0.3/0.6/1.9 | 0.46/0.32/-0.21/-0.12/-0.83/-0.09 | 0.321 / 0.415 | 1.92 / 1.2 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | converged | 0.0359 | 0.0188 | 0.1/0.1/3.0/1.1/2.4/2.3 | -0.52/-0.31/-0.14/-0.04/-0.41/-0.17 | 0.485 / 0.36 | 17 / 16.6 | 0.542 / 0.328 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | converged | 0.0229 | 0.0202 | 4.3/2.9/2.1/0.2/1.3/2.5 | 0.41/0.11/-0.24/-0.08/-0.86/-0.05 | 0.278 / 0.433 | 18.1 / 15.7 | 0.408 / 0.333 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0427 | 0.0173 | 3.8/0.6/1.7/0.1/0.6/0.4 | 0.46/-0.03/-0.45/-0.05/-0.22/-0.38 | 0.426 / 0.35 | 0.662 / 0.431 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0631 | 0.0163 | 1.0/5.7/2.7/2.3/4.0/1.4 | 0.01/1.02/-0.09/0.33/0.13/-0.30 | 0.699 / 0.391 | 1.04 / 0.747 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | converged | 0.0539 | 0.017 | 0.7/2.6/0.8/5.7/0.1/7.7 | -0.83/-0.05/-0.69/0.18/-0.50/-1.23 | 0.991 / 0.559 | 3.36 / 6.78 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0599 | 0.0173 | 5.7/10.1/5.6/11.1/14.9/4.6 | 1.86/1.43/0.42/1.34/1.61/0.24 | 1.46 / 0.987 | 12.8 / 109 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | converged | 0.0538 | 0.0295 | 0.4/1.1/1.7/5.2/0.5/7.7 | -0.86/-0.22/-0.78/0.12/-0.60/-1.23 | 1.11 / 0.57 | 4.58 / 5.92 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | converged | 0.058 | 0.0217 | 5.6/10.9/5.9/11.4/14.5/4.3 | 1.93/1.50/0.45/1.34/1.60/0.23 | 1.56 / 0.978 | 18.2 / 105 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | converged | 0.08 | 0.0298 | 1.1/7.9/7.5/3.2/0.4/8.0 | -0.95/-0.97/-1.14/0.21/-0.55/-1.14 | 0.978 / 0.572 | 10 / 9.83 | 0.901 / 0.638 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | converged | 0.0569 | 0.0349 | 2.4/10.3/4.7/10.2/11.1/3.9 | 1.28/1.16/0.33/1.21/1.33/0.01 | 1.11 / 0.88 | 16.2 / 111 | 0.736 / 0.763 |

### dither on, cap 15 deg


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0168 | 0.0179 | 0.3/2.6/1.9/0.6/0.0/0.5 | -0.20/0.23/0.09/-0.14/-0.51/-0.24 | 0.175 / 0.327 | 0.443 / 0.53 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0176 | 0.0136 | 0.6/0.8/0.0/0.7/1.0/0.8 | -0.60/-0.40/-0.23/-0.46/-1.16/-0.37 | 0.412 / 0.381 | 0.488 / 0.494 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | oscillating | 0.0226 | 0.0199 | 5.0/4.9/0.7/0.6/0.9/0.7 | -1.98/-0.94/-0.39/-0.34/-0.96/-0.31 | 1.17 / 0.348 | 8.12 / 1.26 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0216 | 0.0155 | 0.8/7.1/1.5/2.0/1.4/2.3 | 0.14/1.31/0.22/-0.02/-0.68/-0.32 | 0.66 / 0.345 | 12.7 / 1.71 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | oscillating | 0.0226 | 0.0199 | 5.0/4.9/0.7/0.6/0.9/0.7 | -1.98/-0.94/-0.39/-0.34/-0.96/-0.31 | 1.17 / 0.348 | 8.12 / 1.26 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0216 | 0.0155 | 0.8/7.1/1.5/2.0/1.4/2.3 | 0.14/1.31/0.22/-0.02/-0.68/-0.32 | 0.66 / 0.345 | 12.7 / 1.71 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | converged | 0.117 | 0.0313 | 2.2/0.2/5.3/2.3/2.6/2.8 | -1.38/-0.37/-0.02/-0.12/-0.58/-0.32 | 0.736 / 0.366 | 12.6 / 7.24 | 0.978 / 0.705 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | oscillating | 0.0343 | 0.0285 | 0.7/6.9/0.6/1.1/2.0/1.9 | 0.07/1.08/0.09/-0.10/-0.88/-0.37 | 0.57 / 0.383 | 11.9 / 6.89 | 0.753 / 0.595 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.0142 | 0.0119 | 1.1/0.6/1.2/1.1/1.3/1.3 | -0.14/-0.14/-0.17/-0.03/-0.44/-0.16 | 0.103 / 0.321 | 0.601 / 0.571 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0184 | 0.0141 | 0.4/0.6/0.2/0.5/0.1/0.6 | -0.36/-0.20/-0.42/-0.05/-0.77/-0.22 | 0.304 / 0.365 | 0.55 / 0.534 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | converged | 0.0161 | 0.0155 | 2.1/0.2/2.4/2.3/2.8/2.0 | 0.13/-0.11/-0.09/-0.02/-0.39/-0.18 | 0.239 / 0.344 | 1.08 / 2.28 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0208 | 0.017 | 2.6/3.6/2.5/0.3/0.6/1.9 | 0.50/0.33/-0.20/-0.12/-0.83/-0.09 | 0.343 / 0.414 | 2.02 / 1.2 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | converged | 0.0161 | 0.0155 | 2.1/0.2/2.4/2.3/2.8/2.0 | 0.13/-0.11/-0.09/-0.02/-0.39/-0.18 | 0.239 / 0.344 | 1.08 / 2.28 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0208 | 0.017 | 2.6/3.6/2.5/0.3/0.6/1.9 | 0.50/0.33/-0.20/-0.12/-0.83/-0.09 | 0.343 / 0.414 | 2.02 / 1.2 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | converged | 0.0359 | 0.0188 | 0.1/0.0/3.1/1.1/2.4/2.2 | -0.48/-0.28/-0.13/-0.03/-0.40/-0.17 | 0.453 / 0.361 | 17 / 16.7 | 0.546 / 0.327 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | converged | 0.0232 | 0.0201 | 4.2/2.8/2.0/0.3/1.3/2.5 | 0.37/0.09/-0.25/-0.08/-0.87/-0.05 | 0.265 / 0.435 | 18 / 15.7 | 0.413 / 0.331 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.043 | 0.0173 | 3.6/0.5/1.9/0.1/0.6/0.4 | 0.44/-0.03/-0.43/-0.04/-0.22/-0.37 | 0.417 / 0.35 | 0.621 / 0.431 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.063 | 0.0163 | 1.0/5.5/2.1/2.3/4.3/1.5 | 0.00/0.99/-0.09/0.38/0.18/-0.29 | 0.676 / 0.408 | 0.974 / 0.813 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | converged | 0.0573 | 0.0165 | 1.4/0.8/3.6/3.5/3.5/7.6 | -1.09/-0.48/-1.11/-0.15/-1.05/-1.20 | 1.43 / 0.645 | 8.67 / 4.18 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0589 | 0.0175 | 7.5/10.9/5.6/11.7/15.3/5.2 | 2.11/1.55/0.48/1.41/1.76/0.35 | 1.66 / 1.05 | 19.9 / 122 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | converged | 0.0572 | 0.0295 | 0.2/0.6/3.3/3.6/3.0/7.7 | -1.02/-0.48/-1.05/-0.13/-1.00/-1.22 | 1.46 / 0.639 | 8.25 / 4.49 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | converged | 0.0571 | 0.0215 | 7.3/11.6/5.9/12.0/15.0/4.9 | 2.18/1.61/0.51/1.42/1.75/0.35 | 1.74 / 1.04 | 25.5 / 119 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | converged | 0.0893 | 0.0292 | 0.6/9.9/7.1/4.6/1.5/7.4 | -1.02/-0.65/-0.80/0.36/-0.38/-1.14 | 0.853 / 0.561 | 8.7 / 13.2 | 0.924 / 0.664 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | oscillating | 0.061 | 0.0345 | 3.8/11.3/4.5/10.5/11.6/4.3 | 1.40/1.24/0.34/1.25/1.42/0.06 | 1.24 / 0.912 | 21 / 122 | 0.778 / 0.766 |
