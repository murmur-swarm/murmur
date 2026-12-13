| configuration | converging (all / rungs 2-3 / rung 4) | formation RMS @60 s, converging, dither removed [m] | same, raw [m] | max rotation error 10-60 s [deg] | filter rotation std @60 s [deg] | NEES/dof rungs 1-3, 10-20 s / last 30 s | curvature-free NEES/dof rungs 1-3, 10-20 s / last 30 s | horizontal rel. bias error RMS, last 30 s (true RMS) [m/s^2] | bias NEES/dof, last 30 s | extra dither accel RMS [m/s^2] | max cap activations |
|---|---|---|---|---|---|---|---|---|---|---|---|
| A=1 cm, low (0.25+0.02k Hz) | 10/24 / 4/12 / 2/6 | 0.0117-0.0309 | 0.0149-0.0313 | 3.0-180.0 | 0.16-7.4 | 0.89-1.2e+50 / -2e+29-2.5e+49 | 0.46-3e+54 / -5.2e+40-6e+53 | 0.0031-3.9e+77 (0.035-0.06) | -4.1e+29-2.5e+49 | 0.037-0.064 | 0 |
| A=1 cm, mid (0.5+0.04k Hz) | 15/24 / 7/12 / 3/6 | 0.0117-0.0435 | 0.0125-0.042 | 2.5-179.8 | 0.16-7.2 | 0.57-3.2e+06 / 0.58-6.9e+08 | 0.44-1.9e+05 / 0.41-6.6e+04 | 0.0029-0.47 (0.037-0.06) | 0.72-8.2e+03 | 0.17-0.33 | 0 |
| A=1 cm, high (1+0.08k Hz) | 11/24 / 4/12 / 3/6 | 0.0126-0.0368 | 0.017-0.0375 | 1.2-179.9 | 0.12-7.4 | 0.51-3.8e+06 / 0.51-6.6e+08 | 0.47-2e+05 / 0.51-1.1e+05 | 0.0037-0.47 (0.037-0.06) | 0.79-1.5e+04 | 0.99-2.1 | 0 |
| A=2 cm, low (0.25+0.02k Hz) | 19/24 / 10/12 / 3/6 | 0.0116-0.0338 | 0.0183-0.0525 | 1.6-178.6 | 0.31-4.8 | 0.51-3.5e+06 / 0.47-6.6e+08 | 0.43-1.9e+05 / 0.41-6.5e+04 | 0.0029-0.14 (0.037-0.06) | 0.72-1.3e+03 | 0.073-0.13 | 0 |
| A=2 cm, mid (0.5+0.04k Hz) | 19/24 / 8/12 / 5/6 | 0.0117-0.0459 | 0.0181-0.0577 | 0.7-179.3 | 0.15-4.6 | 0.44-4e+06 / 0.42-3.4e+08 | 0.39-2e+05 / 0.41-9.9e+04 | 0.0029-0.48 (0.037-0.06) | 0.72-1e+04 | 0.34-0.65 | 0 |
| A=2 cm, high (1+0.08k Hz) | 23/24 / 12/12 / 5/6 | 0.0135-0.0413 | 0.0182-0.049 | 1.1-14.5 | 1.6-5 | 0.52-17 / 0.53-39 | 0.41-2.3 / 0.43-1.8 | 0.0028-0.005 (0.037-0.06) | 0.71-1.5 | 2-4.1 | 0 |
| A=3 cm, low (0.25+0.02k Hz) | 21/24 / 10/12 / 5/6 | 0.0116-0.0342 | 0.0205-0.0607 | 1.0-178.0 | 0.3-3.6 | 0.45-1e+06 / 0.48-3e+08 | 0.41-1.1e+05 / 0.41-3.5e+04 | 0.003-0.24 (0.037-0.06) | 0.72-3.2e+03 | 0.11-0.19 | 0 |
| A=3 cm, mid (0.5+0.04k Hz) | 24/24 / 12/12 / 6/6 | 0.0119-0.0345 | 0.0276-0.0497 | 0.6-15.3 | 1.3-3.3 | 0.44-26 / 0.43-1.2e+02 | 0.4-2.3 / 0.42-2.4 | 0.0029-0.0057 (0.037-0.06) | 0.72-1.8 | 0.51-0.98 | 0 |
| A=3 cm, high (1+0.08k Hz) | 24/24 / 12/12 / 6/6 | 0.0144-0.0435 | 0.0187-0.0638 | 1.6-9.1 | 1.2-3.6 | 0.52-15 / 0.6-5.6 | 0.44-1.7 / 0.46-1.5 | 0.0028-0.0049 (0.037-0.06) | 0.72-1.5 | 3-6.2 | 0 |

### A=1 cm, low (0.25+0.02k Hz)


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | UNSTABLE | 0.0382 | 60.5 | 4.1/24.3/23.4/68.2/94.1/180.0 | -0.78/-3.35/-5.73/-10.10/16.08/0.12 | 2.23 / 12.2 | 471 / 1.4e+07 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | UNSTABLE | 0.17 | 164 | 6.3/55.3/127.1/136.5/175.8/178.2 | -1.25/-7.85/10.95/4.27/0.21/0.06 | 5.37 / 4.63 | 9.13e+03 / 2.38e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | UNSTABLE | 9.3 | 238 | 82.9/75.9/174.2/178.6/179.4/179.8 | -10.14/12.19/-0.44/-0.07/-0.02/-0.01 | 16.1 / 0.369 | 3.15e+06 / 7.03e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | UNSTABLE | 0.0751 | 0.867 | 11.9/-/-/-/-/- | -1.86/-/-/-/-/- | 3.12 / 1.98 | 1.24e+50 / 2.5e+49 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | UNSTABLE | 9.3 | 238 | 82.9/75.9/174.2/178.6/179.4/179.8 | -10.14/12.19/-0.44/-0.07/-0.02/-0.01 | 16.1 / 0.369 | 3.15e+06 / 7.03e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | UNSTABLE | 0.0751 | 0.867 | 11.9/-/-/-/-/- | -1.86/-/-/-/-/- | 3.12 / 1.98 | 1.24e+50 / 2.5e+49 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | UNSTABLE | 0.679 | 3.77 | 28.5/67.8/78.5/13.0/16.7/19.3 | -4.26/-6.63/-14.79/0.76/3.20/2.77 | 5.42 / 5.44 | 3.43e+04 / 7.86e+05 | 1.09 / 1.18 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | oscillating | 0.26 | 0.0869 | 10.0/7.0/9.1/3.8/7.7/9.5 | -1.98/-1.72/-1.12/-0.20/-0.11/-0.36 | 2.19 / 0.408 | 1.06e+03 / 409 | 1.05 / 0.961 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.014 | 0.0117 | 3.2/0.1/1.7/0.5/0.1/2.9 | -0.79/-0.04/0.23/0.02/0.10/0.12 | 0.458 / 0.147 | 0.892 / 0.698 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0176 | 0.0131 | 3.6/3.5/2.5/2.4/2.3/2.9 | -0.94/-0.67/-0.37/-0.35/-0.35/-0.43 | 0.624 / 0.387 | 1.12 / 0.947 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.017 | 0.0154 | 7.0/2.3/4.1/1.0/1.8/4.4 | 0.86/0.47/0.75/0.25/0.37/0.38 | 0.729 / 0.456 | 5.79 / 2.5 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0213 | 0.0164 | 5.0/5.8/5.8/5.1/8.3/10.4 | -1.12/-1.25/-0.87/-0.70/-0.93/-0.88 | 1.05 / 0.859 | 16.3 / 60.5 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.017 | 0.0154 | 7.0/2.3/4.1/1.0/1.8/4.4 | 0.86/0.47/0.75/0.25/0.37/0.38 | 0.729 / 0.456 | 5.79 / 2.5 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0213 | 0.0164 | 5.0/5.8/5.8/5.1/8.3/10.4 | -1.12/-1.25/-0.87/-0.70/-0.93/-0.88 | 1.05 / 0.859 | 16.3 / 60.5 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | converged | 0.109 | 0.0233 | 3.0/1.6/1.2/0.9/1.1/1.7 | -1.52/-0.70/0.09/-0.06/0.07/0.16 | 1.14 / 0.138 | 33.6 / 1.77 | 0.93 / 0.864 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.0333 | 0.0309 | 0.9/2.4/1.7/2.6/3.4/6.8 | -0.56/-0.53/-0.42/-0.37/-0.42/-0.65 | 0.344 / 0.474 | 2.44 / 5.74 | 0.895 / 0.899 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0414 | 0.0175 | 4.3/3.0/5.1/1.3/4.5/3.7 | 1.03/0.43/0.48/0.16/0.49/0.19 | 0.723 / 0.475 | 4.88 / 5.09 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0669 | 0.016 | 2.9/0.7/2.3/6.3/13.0/9.7 | -0.06/0.02/0.37/0.54/0.87/0.28 | 0.381 / 0.582 | 1.77 / 46 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | UNSTABLE | - | 0.402 | -/-/-/-/-/- | -/-/-/-/-/- | - / 9.06 | - / -2e+29 | - / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0657 | 0.491 | 11.1/8.1/22.6/29.5/67.0/5.6 | 2.48/1.40/2.22/2.77/2.44/-8.97 | 2.3 / 4.56 | 287 / 1.64e+04 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | UNSTABLE | - | 0.771 | -/-/-/-/-/- | -/-/-/-/-/- | - / 4.93 | - / 7.72e+29 | - / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | oscillating | 0.062 | 1.59 | 5.3/12.7/19.1/40.3/94.5/83.8 | 1.78/1.77/3.84/5.67/-27.08/15.58 | 1.83 / 14.3 | 46 / 2.12e+05 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | UNSTABLE | - | 0.514 | -/-/-/-/-/- | -/-/-/-/-/- | - / 2.5 | - / 1.24e+18 | - / 0.542 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | slow | 0.243 | 0.0946 | 17.9/13.6/17.1/19.6/21.3/19.6 | 1.38/0.27/-0.17/-0.00/0.36/-0.08 | 0.976 / 0.264 | 77.2 / 748 | 1.1 / 1.07 |

### A=1 cm, mid (0.5+0.04k Hz)


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0193 | 0.0173 | 4.9/4.1/2.7/4.5/5.8/7.6 | -0.83/-0.80/-0.50/-0.51/-0.83/-0.71 | 1.05 / 0.539 | 10.2 / 13 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | UNSTABLE | 0.0162 | 24.1 | 5.7/9.4/27.1/49.9/79.0/178.7 | -1.30/-1.18/-3.33/-5.26/3.83/0.32 | 1.29 / 11.6 | 55.7 / 1.36e+06 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | UNSTABLE | 9.05 | 237 | 71.6/86.0/177.1/178.3/179.2/179.6 | -9.47/11.74/-0.17/-0.08/-0.03/-0.01 | 16.1 / 0.367 | 3.23e+06 / 6.91e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0256 | 0.0131 | 1.8/0.2/2.6/2.4/1.0/5.4 | -0.03/0.56/0.15/0.26/-0.05/-0.27 | 0.279 / 0.252 | 13.5 / 4.58 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | UNSTABLE | 9.05 | 237 | 71.6/86.0/177.1/178.3/179.2/179.6 | -9.47/11.74/-0.17/-0.08/-0.03/-0.01 | 16.1 / 0.367 | 3.23e+06 / 6.91e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0256 | 0.0131 | 1.8/0.2/2.6/2.4/1.0/5.4 | -0.03/0.56/0.15/0.26/-0.05/-0.27 | 0.279 / 0.252 | 13.5 / 4.58 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | converged | 0.48 | 0.0435 | 11.8/0.1/0.3/0.0/1.0/4.8 | -3.81/-4.51/-3.36/-1.97/-1.39/0.32 | 4.04 / 1.92 | 3.14e+03 / 7.43e+03 | 1.13 / 1.02 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | UNSTABLE | 0.04 | 0.0363 | 3.6/-/-/-/-/- | -0.67/-/-/-/-/- | 0.64 / 0.894 | 1.05e+07 / 1.53e+06 | 1.21 / 0.843 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.014 | 0.0117 | 2.7/1.1/2.3/2.2/2.8/2.7 | -0.69/-0.17/0.15/0.11/-0.02/-0.02 | 0.408 / 0.175 | 0.75 / 1.04 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0176 | 0.0131 | 2.0/1.1/2.5/1.1/2.2/1.5 | -0.62/-0.43/-0.49/-0.28/-0.60/-0.35 | 0.51 / 0.369 | 0.567 / 0.578 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | converged | 0.0163 | 0.0153 | 6.5/0.4/4.6/3.9/5.8/5.3 | 1.02/0.32/0.29/0.18/0.22/0.17 | 0.773 / 0.311 | 6.04 / 12 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0206 | 0.016 | 4.0/6.5/1.6/1.2/4.4/0.7 | -0.61/0.32/-0.21/-0.30/-0.87/-0.33 | 0.454 / 0.522 | 3.19 / 4.94 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | converged | 0.0163 | 0.0153 | 6.5/0.4/4.6/3.9/5.8/5.3 | 1.02/0.32/0.29/0.18/0.22/0.17 | 0.773 / 0.311 | 6.04 / 12 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0206 | 0.016 | 4.0/6.5/1.6/1.2/4.4/0.7 | -0.61/0.32/-0.21/-0.30/-0.87/-0.33 | 0.454 / 0.522 | 3.19 / 4.94 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | converged | 0.0701 | 0.0165 | 6.4/5.9/3.8/3.2/0.8/2.1 | -1.47/-0.90/-0.21/-0.08/0.02/-0.04 | 1.26 / 0.167 | 29 / 5.7 | 0.909 / 0.771 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.0314 | 0.0258 | 0.6/4.5/2.6/1.4/4.3/1.0 | 0.06/0.15/-0.07/-0.19/-0.72/-0.25 | 0.15 / 0.413 | 3.88 / 4.2 | 0.774 / 0.755 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0417 | 0.0175 | 4.9/4.7/3.1/3.7/0.6/0.7 | 0.77/-0.34/-0.55/-0.28/-0.06/-0.17 | 0.509 / 0.248 | 1.13 / 0.766 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | converged | 0.0657 | 0.0158 | 2.8/6.9/9.8/17.7/27.8/25.9 | -0.28/1.12/1.32/1.70/2.39/1.82 | 0.596 / 1.84 | 2 / 1.45e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | UNSTABLE | 0.0958 | 134 | 17.0/76.1/102.0/164.4/179.8/177.1 | 2.05/7.84/14.77/-1.04/0.01/0.10 | 3.59 / 2.93 | 5.39e+03 / 2.1e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.061 | 0.871 | 8.9/14.5/28.1/39.6/107.1/18.2 | 2.03/1.76/2.62/3.92/-2.79/6.15 | 1.69 / 7.02 | 56.5 / 9.09e+04 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | UNSTABLE | 3.08 | 146 | 16.0/127.0/118.4/171.6/176.8/177.9 | 6.01/-13.00/-8.20/-0.56/-0.12/-0.06 | 12.2 / 1.79 | 6.58e+05 / 2.69e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | oscillating | 0.064 | 0.0417 | 9.6/22.9/29.5/34.7/37.5/32.9 | 2.38/2.65/2.39/2.90/4.11/3.28 | 2.48 / 2.87 | 475 / 5.31e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | UNSTABLE | 0.766 | 80 | 13.1/55.2/136.3/160.4/149.0/125.7 | 4.74/10.72/-6.46/-0.16/0.06/0.18 | 7.87 / 1.95 | 9.73e+03 / 2.63e+07 | 1.22 / 1.51 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | slow | 0.104 | 0.466 | 1.6/19.3/18.5/29.8/15.3/4.8 | 1.11/2.22/2.25/4.82/2.79/1.78 | 1.65 / 3.39 | 208 / 7.41e+03 | 1.06 / 1.07 |

### A=1 cm, high (1+0.08k Hz)


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0202 | 0.0181 | 4.7/5.6/3.7/6.1/5.2/6.8 | -0.76/-1.03/-0.62/-0.54/-1.09/-0.63 | 1.18 / 0.557 | 18.5 / 9.95 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | UNSTABLE | 0.0687 | 142 | 5.0/30.7/139.2/139.9/179.9/174.5 | -1.03/-4.52/-2.95/7.23/-0.00/0.23 | 3.37 / 10.6 | 1.51e+03 / 1.58e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | UNSTABLE | 9.24 | 232 | 63.6/114.4/171.0/175.8/177.7/178.3 | -8.87/9.43/0.95/-0.21/-0.08/-0.04 | 15.6 / 0.434 | 3.84e+06 / 6.56e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | UNSTABLE | 0.347 | 110 | 2.0/14.9/96.7/93.6/111.3/164.8 | -0.88/7.10/-20.73/-11.47/-4.59/-0.70 | 4.13 / 7.1 | 2.42e+03 / 7.47e+07 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | UNSTABLE | 9.24 | 232 | 63.6/114.4/171.0/175.8/177.7/178.3 | -8.87/9.43/0.95/-0.21/-0.08/-0.04 | 15.6 / 0.434 | 3.84e+06 / 6.56e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | UNSTABLE | 0.347 | 110 | 2.0/14.9/96.7/93.6/111.3/164.8 | -0.88/7.10/-20.73/-11.47/-4.59/-0.70 | 4.13 / 7.1 | 2.42e+03 / 7.47e+07 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | slow | 0.323 | 0.0506 | 7.9/2.4/2.9/6.8/14.4/12.2 | -2.64/-1.27/-0.70/-0.05/-0.20/0.43 | 1.91 / 0.413 | 736 / 226 | 1.16 / 0.966 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | UNSTABLE | 0.0307 | 0.07 | 4.4/-/-/-/-/- | -1.00/-/-/-/-/- | 1.06 / 0.915 | 1.22e+17 / 1.41e+16 | 1.36 / 0.775 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.014 | 0.0126 | 1.0/1.0/3.3/3.1/3.6/3.7 | -0.49/-0.03/0.18/0.03/-0.20/0.07 | 0.347 / 0.258 | 0.619 / 2.75 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0177 | 0.0143 | 0.1/1.2/0.5/0.4/0.2/0.4 | -0.39/-0.03/-0.36/-0.44/-0.73/-0.28 | 0.356 / 0.385 | 0.509 / 0.512 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.017 | 0.0154 | 5.3/2.4/7.4/4.1/3.5/7.1 | 0.37/0.14/0.41/0.19/-0.25/0.39 | 0.567 / 0.331 | 11.9 / 13.2 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0208 | 0.0174 | 4.3/3.6/2.5/2.4/3.2/0.6 | -0.65/-0.37/-0.24/-0.42/-0.77/-0.23 | 0.719 / 0.393 | 6.37 / 2.12 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.017 | 0.0154 | 5.3/2.4/7.4/4.1/3.5/7.1 | 0.37/0.14/0.41/0.19/-0.25/0.39 | 0.567 / 0.331 | 11.9 / 13.2 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0208 | 0.0174 | 4.3/3.6/2.5/2.4/3.2/0.6 | -0.65/-0.37/-0.24/-0.42/-0.77/-0.23 | 0.719 / 0.393 | 6.37 / 2.12 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | converged | 0.0752 | 0.0223 | 1.0/2.0/1.0/3.0/1.8/3.1 | -0.67/-0.73/-0.31/-0.48/-0.49/0.29 | 0.942 / 0.303 | 28.7 / 23.5 | 0.885 / 0.638 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.0356 | 0.0368 | 1.6/2.9/1.4/4.0/3.7/2.1 | -0.18/-0.32/-0.26/-0.43/-0.67/-0.36 | 0.549 / 0.416 | 24.2 / 26.3 | 0.608 / 0.571 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | UNSTABLE | 0.0645 | 40.6 | 6.7/27.6/96.7/47.0/96.0/172.9 | 1.09/3.63/9.32/14.67/-16.71/0.39 | 2.77 / 16.1 | 421 / 7.28e+06 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0633 | 0.0158 | 3.6/4.4/8.0/8.9/12.1/6.8 | -0.10/0.83/0.62/0.52/0.76/-0.01 | 0.533 / 0.71 | 1.24 / 37.6 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | UNSTABLE | 0.138 | 92.7 | 5.4/24.5/87.9/76.1/174.5/177.9 | -0.93/-9.45/22.81/11.92/0.44/0.08 | 4.12 / 7.77 | 6.77e+03 / 7.22e+07 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | UNSTABLE | 0.236 | 85.6 | 10.7/58.0/118.3/157.8/144.6/169.9 | 2.85/9.89/-11.30/-2.70/-2.69/-0.48 | 6.87 / 7.39 | 5.68e+03 / 5.6e+07 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | UNSTABLE | 0.102 | 35.2 | 6.3/20.9/62.7/73.3/40.3/97.9 | -1.12/-3.65/-8.67/-14.85/-12.66/-5.87 | 3.57 / 13.4 | 740 / 5.32e+06 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | UNSTABLE | 0.0632 | 76.1 | 7.8/24.1/26.8/42.0/174.9/179.5 | 1.42/2.97/5.13/19.25/-0.36/0.02 | 1.99 / 8.27 | 210 / 4.16e+07 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | converged | 0.163 | 0.027 | 21.2/38.7/37.4/28.8/15.5/7.2 | 1.47/1.93/1.34/0.36/0.50/-0.30 | 1.36 / 0.702 | 563 / 567 | 1.07 / 0.741 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | slow | 0.1 | 0.084 | 5.5/1.3/0.8/1.0/1.4/2.8 | 0.55/-0.92/-1.01/-1.04/-0.89/-0.03 | 0.75 / 0.728 | 53.4 / 4.21e+03 | 1.02 / 0.891 |

### A=2 cm, low (0.25+0.02k Hz)


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0166 | 0.0179 | 0.9/2.3/3.7/1.5/0.6/0.8 | -0.44/0.13/0.20/0.01/-0.03/-0.33 | 0.49 / 0.237 | 0.787 / 0.82 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0167 | 0.0129 | 4.4/5.3/4.6/4.5/4.3/2.7 | -1.00/-0.80/-0.46/-0.57/-0.15/-0.38 | 1.06 / 0.515 | 13.6 / 7.86 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | UNSTABLE | 9.01 | 233 | 61.4/99.5/178.6/175.8/177.8/178.5 | -8.74/10.74/0.26/-0.22/-0.08/-0.04 | 15.7 / 0.512 | 3.47e+06 / 6.58e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | converged | 0.0437 | 0.0165 | 12.5/21.9/22.6/15.0/14.5/7.7 | -2.07/-2.97/-2.20/-1.47/-1.28/-0.75 | 2.63 / 1.57 | 683 / 856 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | UNSTABLE | 9.01 | 233 | 61.4/99.5/178.6/175.8/177.8/178.5 | -8.74/10.74/0.26/-0.22/-0.08/-0.04 | 15.7 / 0.512 | 3.47e+06 / 6.58e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | converged | 0.0437 | 0.0165 | 12.5/21.9/22.6/15.0/14.5/7.7 | -2.07/-2.97/-2.20/-1.47/-1.28/-0.75 | 2.63 / 1.57 | 683 / 856 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | converged | 0.168 | 0.0338 | 3.5/21.8/11.4/2.2/4.5/2.8 | -2.20/-1.64/-0.68/-0.12/0.03/0.04 | 1.69 / 0.302 | 307 / 10.4 | 1.09 / 1.06 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | slow | 0.0332 | 0.0911 | 9.7/5.8/7.9/7.5/8.4/4.7 | -1.98/-1.10/-0.96/-0.97/-0.64/-0.57 | 1.46 / 0.972 | 48 / 326 | 0.904 / 1.03 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.014 | 0.0116 | 1.0/0.9/1.2/0.1/0.6/1.6 | -0.38/-0.02/0.08/-0.08/0.09/0.03 | 0.208 / 0.172 | 0.593 / 0.503 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0177 | 0.0129 | 1.7/1.5/0.3/0.7/0.3/1.0 | -0.60/-0.45/-0.18/-0.20/-0.07/-0.29 | 0.369 / 0.256 | 0.51 / 0.473 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.016 | 0.0153 | 4.3/1.8/2.3/1.2/0.5/1.7 | 0.70/0.29/0.46/0.03/0.09/0.13 | 0.559 / 0.24 | 2.3 / 1.16 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0203 | 0.0156 | 2.6/4.0/0.8/0.6/1.4/4.6 | -0.74/-0.81/-0.21/-0.23/-0.18/-0.54 | 0.554 / 0.363 | 3.53 / 1.99 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.016 | 0.0153 | 4.3/1.8/2.3/1.2/0.5/1.7 | 0.70/0.29/0.46/0.03/0.09/0.13 | 0.559 / 0.24 | 2.3 / 1.16 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0203 | 0.0156 | 2.6/4.0/0.8/0.6/1.4/4.6 | -0.74/-0.81/-0.21/-0.23/-0.18/-0.54 | 0.554 / 0.363 | 3.53 / 1.99 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | converged | 0.0353 | 0.0179 | 0.6/0.3/0.3/0.3/1.8/1.4 | -0.59/-0.26/0.16/-0.06/0.04/0.08 | 0.541 / 0.203 | 2.37 / 1.89 | 0.94 / 0.744 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.0299 | 0.0191 | 0.3/3.5/0.7/0.9/0.7/3.8 | -0.55/-0.66/-0.20/-0.20/-0.07/-0.47 | 0.403 / 0.321 | 2.9 / 2.16 | 0.805 / 0.755 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0409 | 0.0178 | 2.7/0.3/1.6/4.6/1.9/2.1 | 0.99/-0.18/-0.37/-0.41/-0.02/-0.40 | 0.442 / 0.247 | 0.728 / 0.622 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0658 | 0.0155 | 0.8/5.4/2.5/5.5/6.4/5.0 | 0.24/0.79/0.47/0.57/0.61/0.06 | 0.565 / 0.526 | 1.16 / 8.21 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | converged | 0.0524 | 0.0161 | 2.8/8.1/9.1/15.1/15.1/6.7 | -0.02/-1.94/-1.39/-1.40/-1.16/-0.76 | 1.02 / 1.31 | 8.36 / 176 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0631 | 0.0185 | 7.6/9.8/13.8/22.2/15.6/11.4 | 2.11/1.54/1.76/2.15/1.63/1.41 | 1.9 / 1.89 | 62.3 / 591 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | converged | 0.0751 | 0.0296 | 4.2/14.7/10.8/11.0/8.6/0.5 | -4.38/-2.21/-0.94/-0.46/0.06/0.39 | 2.18 / 0.472 | 57.9 / 40.1 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | converged | 0.0611 | 0.0208 | 3.6/7.0/12.0/20.4/14.5/10.6 | 1.60/1.30/1.60/1.98/1.54/1.23 | 1.49 / 1.74 | 13 / 414 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | oscillating | 0.284 | 0.117 | 6.4/2.8/0.5/9.4/11.6/9.4 | -1.13/-1.84/-1.58/-1.06/-0.17/0.04 | 1.34 / 0.786 | 407 / 1.29e+03 | 1.08 / 0.874 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | slow | 0.116 | 0.143 | 6.3/4.4/8.1/5.9/4.1/2.9 | 0.91/2.00/1.95/1.89/1.20/0.73 | 1.4 / 1.56 | 74.9 / 964 | 1.15 / 1 |

### A=2 cm, mid (0.5+0.04k Hz)


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0165 | 0.0177 | 1.8/3.0/3.2/0.7/0.3/1.4 | -0.43/0.25/0.20/-0.10/-0.44/-0.33 | 0.264 / 0.276 | 0.437 / 0.701 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0167 | 0.0131 | 2.6/2.8/1.4/2.2/2.7/2.0 | -0.94/-0.63/-0.43/-0.56/-1.08/-0.42 | 0.724 / 0.43 | 1.56 / 0.674 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | UNSTABLE | 9.05 | 186 | 43.8/128.4/140.0/144.1/175.0/179.3 | -6.90/8.09/3.61/2.60/0.21/0.01 | 14.8 / 3.11 | 4.02e+06 / 3.39e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0215 | 0.0145 | 0.7/6.1/1.9/3.5/0.3/3.2 | -0.07/1.39/0.37/0.21/-0.33/-0.31 | 0.597 / 0.308 | 14.9 / 3.05 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | UNSTABLE | 9.05 | 186 | 43.8/128.4/140.0/144.1/175.0/179.3 | -6.90/8.09/3.61/2.60/0.21/0.01 | 14.8 / 3.11 | 4.02e+06 / 3.39e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0215 | 0.0145 | 0.7/6.1/1.9/3.5/0.3/3.2 | -0.07/1.39/0.37/0.21/-0.33/-0.31 | 0.597 / 0.308 | 14.9 / 3.05 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | oscillating | 0.331 | 0.0737 | 4.3/3.0/4.2/3.2/2.3/4.0 | -2.51/-1.71/-0.68/-0.31/-0.68/-0.22 | 2.44 / 0.277 | 1.53e+03 / 45.9 | 1.21 / 0.992 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | converged | 0.0578 | 0.0344 | 1.0/4.5/1.1/0.6/3.2/3.0 | -0.16/0.29/-0.40/-0.41/-1.15/-0.51 | 0.367 / 0.503 | 7.98 / 13.1 | 0.958 / 0.843 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.014 | 0.0117 | 0.1/0.3/1.5/1.2/1.5/1.5 | -0.27/-0.13/-0.09/-0.02/-0.29/-0.13 | 0.136 / 0.215 | 0.554 / 0.558 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0179 | 0.0134 | 0.2/0.3/0.4/0.1/0.7/0.1 | -0.40/-0.26/-0.41/-0.13/-0.65/-0.25 | 0.345 / 0.314 | 0.514 / 0.503 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | converged | 0.0158 | 0.0152 | 3.2/0.0/3.0/2.8/3.6/2.6 | 0.49/0.05/0.01/-0.01/-0.18/-0.13 | 0.306 / 0.264 | 1.32 / 3.69 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0204 | 0.0163 | 0.9/4.2/2.8/0.2/1.5/1.5 | 0.17/0.32/-0.11/-0.17/-0.76/-0.14 | 0.173 / 0.383 | 1.55 / 1.32 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | converged | 0.0158 | 0.0152 | 3.2/0.0/3.0/2.8/3.6/2.6 | 0.49/0.05/0.01/-0.01/-0.18/-0.13 | 0.306 / 0.264 | 1.32 / 3.69 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0204 | 0.0163 | 0.9/4.2/2.8/0.2/1.5/1.5 | 0.17/0.32/-0.11/-0.17/-0.76/-0.14 | 0.173 / 0.383 | 1.55 / 1.32 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | converged | 0.0446 | 0.0167 | 2.3/1.3/3.3/1.1/2.8/2.4 | -0.75/-0.44/-0.11/-0.07/-0.24/-0.16 | 0.645 / 0.266 | 8.94 / 9.87 | 0.73 / 0.475 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | converged | 0.0252 | 0.0194 | 3.9/3.6/2.3/0.8/2.5/2.2 | 0.30/0.10/-0.19/-0.18/-0.79/-0.11 | 0.209 / 0.409 | 9.3 / 7.85 | 0.579 / 0.463 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0423 | 0.0174 | 4.0/1.0/1.3/0.5/0.7/0.5 | 0.59/-0.13/-0.37/-0.10/-0.13/-0.31 | 0.45 / 0.251 | 0.707 / 0.421 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0643 | 0.0163 | 0.3/6.6/3.1/4.0/7.7/3.2 | -0.09/1.21/0.25/0.59/0.57/-0.11 | 0.735 / 0.506 | 1.63 / 4.19 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | UNSTABLE | 0.071 | 28.7 | 3.6/23.9/63.9/60.3/82.7/118.1 | -1.37/-3.17/-6.71/-15.11/27.47/5.79 | 2.76 / 18.2 | 213 / 2.95e+06 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0611 | 0.0187 | 6.8/15.7/11.4/17.1/23.6/13.9 | 2.11/1.83/1.08/1.76/2.21/1.13 | 1.85 / 1.51 | 87.6 / 652 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | UNSTABLE | 0.114 | 68.6 | 10.8/110.7/84.8/123.4/118.1/166.3 | 3.88/8.65/17.53/17.72/5.65/0.78 | 4.15 / 8.22 | 1.63e+04 / 3.01e+07 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | oscillating | 0.0615 | 0.0207 | 6.4/19.1/13.6/18.8/23.0/13.4 | 2.23/2.19/1.28/1.79/2.19/1.13 | 2.18 / 1.52 | 207 / 669 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | converged | 0.163 | 0.0459 | 3.9/8.3/7.1/4.6/2.8/6.7 | 0.68/-0.38/-0.73/0.22/-0.07/-1.05 | 0.486 / 0.466 | 23.8 / 46.1 | 0.985 / 0.987 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | converged | 0.0619 | 0.0457 | 2.9/15.6/6.4/11.7/15.9/9.7 | 1.30/1.39/0.64/1.42/1.80/0.66 | 1.27 / 1.2 | 56.7 / 553 | 0.877 / 0.963 |

### A=2 cm, high (1+0.08k Hz)


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0168 | 0.0195 | 0.6/4.4/5.0/2.1/1.3/0.4 | -0.15/0.42/0.20/0.12/-0.52/-0.23 | 0.533 / 0.429 | 0.761 / 1.81 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0176 | 0.0135 | 1.1/0.5/0.4/0.1/0.4/1.0 | -0.36/-0.47/-0.39/-0.28/-1.58/-0.33 | 0.634 / 0.49 | 0.522 / 0.534 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | oscillating | 0.0227 | 0.0223 | 2.3/4.8/3.1/3.3/4.2/9.0 | -0.60/-0.54/-0.32/-0.22/-0.61/0.38 | 0.535 / 0.453 | 2.13 / 14 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0221 | 0.0151 | 1.2/1.1/4.8/1.1/0.8/2.1 | -0.52/-0.30/-0.46/-0.25/-1.19/0.10 | 0.72 / 0.434 | 4.35 / 1.81 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | oscillating | 0.0227 | 0.0223 | 2.3/4.8/3.1/3.3/4.2/9.0 | -0.60/-0.54/-0.32/-0.22/-0.61/0.38 | 0.535 / 0.453 | 2.13 / 14 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0221 | 0.0151 | 1.2/1.1/4.8/1.1/0.8/2.1 | -0.52/-0.30/-0.46/-0.25/-1.19/0.10 | 0.72 / 0.434 | 4.35 / 1.81 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | converged | 0.125 | 0.0413 | 1.5/1.1/5.6/2.4/6.4/12.0 | -0.55/0.10/0.12/0.11/-0.10/0.44 | 0.51 / 0.439 | 31.8 / 47.1 | 0.924 / 0.651 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | slow | 0.124 | 0.0554 | 2.0/3.7/2.8/0.2/1.1/0.6 | -0.58/-1.83/-1.57/-0.87/-1.70/-0.03 | 1.39 / 0.782 | 233 / 372 | 1.09 / 0.903 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.0141 | 0.0135 | 2.2/1.9/2.3/1.8/2.2/2.6 | -0.05/-0.11/-0.21/-0.32/-0.65/0.05 | 0.524 / 0.436 | 1.04 / 0.982 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0182 | 0.0159 | 2.2/2.1/1.1/1.4/0.9/1.2 | -0.06/0.13/-0.32/-0.52/-1.00/-0.11 | 0.533 / 0.5 | 1.02 / 0.669 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | converged | 0.0168 | 0.0161 | 5.1/1.2/5.0/2.7/1.7/4.8 | 0.20/-0.22/0.03/-0.17/-0.74/0.27 | 0.609 / 0.442 | 4.93 / 3.62 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0205 | 0.0193 | 0.5/1.2/1.0/0.5/0.8/1.0 | -0.04/0.48/-0.09/-0.42/-1.02/-0.04 | 0.56 / 0.484 | 1.33 / 1.07 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | converged | 0.0168 | 0.0161 | 5.1/1.2/5.0/2.7/1.7/4.8 | 0.20/-0.22/0.03/-0.17/-0.74/0.27 | 0.609 / 0.442 | 4.93 / 3.62 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0205 | 0.0193 | 0.5/1.2/1.0/0.5/0.8/1.0 | -0.04/0.48/-0.09/-0.42/-1.02/-0.04 | 0.56 / 0.484 | 1.33 / 1.07 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | oscillating | 0.0666 | 0.0364 | 3.2/0.1/2.5/0.3/0.9/4.7 | 0.19/-0.36/-0.02/-0.27/-0.71/0.29 | 0.651 / 0.436 | 82.4 / 86.5 | 0.592 / 0.368 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.0552 | 0.036 | 0.4/0.5/1.0/0.3/1.2/0.5 | 0.06/0.18/-0.24/-0.46/-0.91/-0.15 | 0.53 / 0.485 | 86.9 / 91.2 | 0.492 / 0.39 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0467 | 0.0168 | 6.5/1.5/2.9/1.9/2.6/1.2 | 1.04/0.36/-0.18/-0.51/0.05/-0.39 | 0.862 / 0.469 | 3.26 / 0.766 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0593 | 0.0153 | 0.6/5.4/3.5/3.7/5.6/2.8 | 0.32/1.30/0.05/-0.14/0.35/-0.32 | 1.02 / 0.602 | 1.84 / 2.07 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | converged | 0.0572 | 0.0162 | 5.7/2.3/5.6/5.7/3.1/5.0 | 0.52/0.70/0.27/-0.03/0.59/0.03 | 0.773 / 0.652 | 7.3 / 8.88 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.058 | 0.0157 | 5.1/9.8/11.1/12.1/9.5/3.0 | 1.08/1.97/0.89/0.11/1.33/-0.25 | 1.42 / 0.883 | 16.1 / 30.1 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | converged | 0.0573 | 0.0285 | 6.7/1.0/3.5/3.8/2.5/4.2 | 0.60/0.40/-0.08/-0.22/0.35/-0.01 | 0.763 / 0.542 | 12.2 / 3.87 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | converged | 0.0561 | 0.0205 | 4.5/10.3/11.6/12.9/10.0/3.3 | 0.97/2.11/0.99/0.19/1.41/-0.21 | 1.42 / 0.934 | 17.1 / 38.8 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | converged | 0.145 | 0.034 | 2.6/5.4/0.1/3.6/4.3/5.1 | 0.49/0.84/0.52/0.26/0.96/-0.05 | 0.87 / 0.813 | 23.3 / 50.2 | 0.854 / 0.654 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | converged | 0.069 | 0.0301 | 7.3/8.8/14.5/10.9/8.5/2.3 | 0.92/1.17/0.57/0.00/0.99/-0.45 | 1.06 / 0.806 | 27.5 / 41.9 | 0.541 / 0.564 |

### A=3 cm, low (0.25+0.02k Hz)


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0166 | 0.0179 | 0.5/2.3/2.7/1.2/0.6/0.2 | -0.25/0.20/0.19/0.00/0.04/-0.23 | 0.304 / 0.254 | 0.447 / 0.567 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.017 | 0.0125 | 2.9/2.6/2.3/2.4/2.1/1.4 | -0.77/-0.53/-0.24/-0.42/0.11/-0.32 | 0.75 / 0.4 | 2.03 / 1.3 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | oscillating | 0.0252 | 0.0194 | 4.7/5.8/3.0/1.4/2.0/2.4 | -1.70/-1.11/-0.30/0.01/0.14/-0.02 | 1.76 / 0.264 | 64.2 / 1.3 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0228 | 0.0138 | 11.1/6.6/7.6/6.0/4.7/2.0 | -1.99/-1.25/-0.69/-0.70/0.01/-0.19 | 1.57 / 0.634 | 51.1 / 23.6 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | oscillating | 0.0252 | 0.0194 | 4.7/5.8/3.0/1.4/2.0/2.4 | -1.70/-1.11/-0.30/0.01/0.14/-0.02 | 1.76 / 0.264 | 64.2 / 1.3 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0228 | 0.0138 | 11.1/6.6/7.6/6.0/4.7/2.0 | -1.99/-1.25/-0.69/-0.70/0.01/-0.19 | 1.57 / 0.634 | 51.1 / 23.6 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | oscillating | 0.0595 | 0.034 | 2.2/1.7/3.3/4.8/0.3/0.3 | -0.98/-0.33/0.12/0.08/0.05/-0.15 | 0.649 / 0.3 | 4.52 / 2.9 | 1.17 / 0.963 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | converged | 0.0285 | 0.0191 | 8.7/3.8/5.7/5.1/5.4/2.3 | -1.79/-0.87/-0.58/-0.66/0.03/-0.24 | 1.23 / 0.609 | 18.7 / 18.2 | 0.864 / 0.878 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.0139 | 0.0116 | 0.0/0.9/0.8/0.1/0.5/1.3 | -0.16/-0.07/0.01/-0.10/0.19/0.02 | 0.124 / 0.24 | 0.574 / 0.5 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0177 | 0.0128 | 1.0/1.0/0.1/0.4/0.1/0.4 | -0.45/-0.39/-0.15/-0.17/0.07/-0.24 | 0.31 / 0.274 | 0.505 / 0.477 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.0156 | 0.0151 | 3.3/1.5/1.4/1.2/0.9/1.3 | 0.73/0.17/0.24/-0.06/0.08/0.10 | 0.48 / 0.242 | 1.37 / 1.06 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0201 | 0.0153 | 1.1/3.2/0.3/0.1/0.0/2.9 | -0.45/-0.70/-0.07/-0.16/0.05/-0.45 | 0.436 / 0.324 | 2.03 / 1.19 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.0156 | 0.0151 | 3.3/1.5/1.4/1.2/0.9/1.3 | 0.73/0.17/0.24/-0.06/0.08/0.10 | 0.48 / 0.242 | 1.37 / 1.06 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0201 | 0.0153 | 1.1/3.2/0.3/0.1/0.0/2.9 | -0.45/-0.70/-0.07/-0.16/0.05/-0.45 | 0.436 / 0.324 | 2.03 / 1.19 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | oscillating | 0.029 | 0.0202 | 0.4/0.4/0.1/0.1/1.6/1.3 | -0.21/-0.18/0.12/-0.05/0.12/0.06 | 0.322 / 0.278 | 2.91 / 2.59 | 0.828 / 0.648 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.0305 | 0.017 | 0.1/3.0/0.2/0.4/0.2/2.5 | -0.45/-0.67/-0.14/-0.17/0.11/-0.40 | 0.396 / 0.332 | 3.48 / 2.78 | 0.756 / 0.644 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0409 | 0.018 | 2.2/0.3/1.5/4.0/1.2/1.5 | 1.02/-0.30/-0.42/-0.40/0.06/-0.45 | 0.373 / 0.309 | 0.501 / 0.547 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0653 | 0.0154 | 0.4/4.8/1.8/3.4/2.4/2.3 | 0.46/0.75/0.35/0.37/0.31/-0.20 | 0.662 / 0.363 | 1.15 / 1.26 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | UNSTABLE | 3.36 | 148 | 18.4/129.6/116.2/168.6/175.2/176.8 | 5.25/-11.68/-7.33/-0.72/-0.19/-0.09 | 12.4 / 1.83 | 7.67e+05 / 2.8e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0618 | 0.0166 | 5.3/5.8/6.8/11.7/4.3/4.1 | 1.85/1.12/0.99/1.13/0.59/0.32 | 1.43 / 0.934 | 10.9 / 39.2 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | UNSTABLE | 3.95 | 152 | 20.9/131.5/135.0/174.3/177.1/178.0 | 6.43/-9.97/-5.44/-0.35/-0.11/-0.06 | 12.4 / 1.3 | 1.01e+06 / 3.02e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | converged | 0.0602 | 0.0211 | 2.8/4.6/6.6/12.2/5.6/4.8 | 1.43/1.05/1.02/1.20/0.72/0.38 | 1.2 / 0.999 | 3.99 / 48.4 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | slow | 0.448 | 0.103 | 2.5/3.8/3.7/0.7/0.6/5.2 | 1.97/-0.20/-0.30/-0.38/-0.31/-0.32 | 0.83 / 0.39 | 9.7 / 7.23 | 0.754 / 0.892 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | converged | 0.0616 | 0.0342 | 4.0/6.2/9.6/14.6/7.4/7.0 | 1.13/1.10/1.19/1.17/0.58/0.23 | 0.956 / 0.975 | 4.29 / 79.9 | 0.696 / 0.898 |

### A=3 cm, mid (0.5+0.04k Hz)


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

### A=3 cm, high (1+0.08k Hz)


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0177 | 0.0204 | 1.4/3.6/3.3/1.7/1.2/0.4 | 0.19/0.31/-0.08/0.09/-0.74/-0.13 | 0.774 / 0.592 | 1.11 / 0.894 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0193 | 0.0144 | 1.3/1.6/1.6/0.9/0.4/0.0 | 0.17/-0.18/-0.35/-0.15/-1.83/-0.19 | 0.713 / 0.637 | 0.516 / 0.662 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | oscillating | 0.025 | 0.0235 | 2.1/0.1/0.0/1.2/2.5/7.7 | 0.26/0.14/-0.08/0.02/-0.56/0.42 | 0.99 / 0.587 | 6.93 / 5.57 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0224 | 0.0174 | 0.5/0.5/3.7/1.4/0.9/2.5 | -0.27/-0.59/-0.73/-0.37/-1.90/0.17 | 0.818 / 0.658 | 1.56 / 1.65 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | oscillating | 0.025 | 0.0235 | 2.1/0.1/0.0/1.2/2.5/7.7 | 0.26/0.14/-0.08/0.02/-0.56/0.42 | 0.99 / 0.587 | 6.93 / 5.57 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0224 | 0.0174 | 0.5/0.5/3.7/1.4/0.9/2.5 | -0.27/-0.59/-0.73/-0.37/-1.90/0.17 | 0.818 / 0.658 | 1.56 / 1.65 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | converged | 0.112 | 0.0333 | 1.2/4.0/6.3/1.7/2.8/9.1 | 0.29/0.68/0.23/0.18/-0.13/0.44 | 1.14 / 0.582 | 80.3 / 75.1 | 0.84 / 0.492 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | converged | 0.0812 | 0.034 | 1.2/3.4/1.3/2.4/1.5/2.7 | -0.38/-0.61/-0.83/-0.54/-2.03/0.02 | 0.938 / 0.717 | 75.1 / 77.8 | 0.791 / 0.463 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.0146 | 0.0147 | 2.6/2.0/2.1/1.8/2.3/2.6 | -0.09/-0.13/-0.33/-0.41/-0.94/0.12 | 0.788 / 0.648 | 1.27 / 1.1 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0193 | 0.0178 | 2.5/1.8/1.3/1.6/1.3/1.8 | -0.14/0.12/-0.36/-0.64/-1.29/0.00 | 0.818 / 0.691 | 1.14 / 0.862 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | converged | 0.0172 | 0.0175 | 4.4/1.1/4.4/2.7/1.8/4.2 | 0.02/-0.24/-0.06/-0.29/-1.03/0.28 | 0.863 / 0.649 | 3.08 / 2.96 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0215 | 0.0214 | 1.3/1.9/1.1/0.7/0.1/1.7 | 0.23/0.59/-0.24/-0.60/-1.34/0.09 | 0.87 / 0.69 | 2.2 / 1.23 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | converged | 0.0172 | 0.0175 | 4.4/1.1/4.4/2.7/1.8/4.2 | 0.02/-0.24/-0.06/-0.29/-1.03/0.28 | 0.863 / 0.649 | 3.08 / 2.96 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0215 | 0.0214 | 1.3/1.9/1.1/0.7/0.1/1.7 | 0.23/0.59/-0.24/-0.60/-1.34/0.09 | 0.87 / 0.69 | 2.2 / 1.23 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | oscillating | 0.0754 | 0.0435 | 4.2/0.5/1.8/0.8/1.8/4.5 | 0.35/-0.31/-0.13/-0.34/-0.99/0.27 | 0.859 / 0.636 | 183 / 192 | 0.488 / 0.321 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.073 | 0.0389 | 1.2/1.0/1.1/0.5/0.5/1.6 | 0.06/0.31/-0.35/-0.59/-1.21/-0.03 | 0.78 / 0.674 | 194 / 204 | 0.443 / 0.316 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0499 | 0.0166 | 6.1/2.1/2.5/1.6/2.1/1.1 | 0.94/0.42/-0.46/-0.79/-0.13/-0.51 | 0.994 / 0.695 | 2.48 / 0.598 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0556 | 0.015 | 1.3/4.2/2.7/2.5/3.6/1.8 | 0.57/1.16/-0.36/-0.57/-0.07/-0.46 | 1.15 / 0.787 | 1.29 / 0.835 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | converged | 0.059 | 0.016 | 8.7/1.9/1.8/2.3/0.3/1.3 | 0.88/0.36/-0.64/-0.70/-0.18/-0.33 | 0.992 / 0.705 | 15.4 / 1.31 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0537 | 0.0152 | 3.9/5.5/6.0/5.8/5.0/1.2 | 1.03/1.39/0.10/-0.78/0.51/-0.67 | 1.32 / 0.825 | 4.03 / 2.58 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | converged | 0.0592 | 0.0285 | 8.8/1.7/2.0/2.5/0.8/1.3 | 0.91/0.39/-0.58/-0.67/-0.10/-0.34 | 0.998 / 0.704 | 14.4 / 1.52 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | oscillating | 0.0517 | 0.021 | 3.7/5.6/6.1/6.1/5.1/1.2 | 0.98/1.42/0.15/-0.75/0.54/-0.66 | 1.33 / 0.832 | 3.93 / 2.98 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | converged | 0.0955 | 0.0271 | 7.2/1.1/1.3/2.1/0.6/0.2 | 0.86/0.45/-0.44/-0.64/0.10/-0.45 | 1.03 / 0.708 | 52.3 / 34.6 | 0.614 / 0.452 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | converged | 0.0688 | 0.0351 | 7.9/4.4/6.4/2.6/2.5/1.2 | 1.01/0.86/-0.11/-0.79/0.28/-0.73 | 1.15 / 0.818 | 45.8 / 41.2 | 0.458 / 0.422 |
