| configuration | converging (all / rungs 2-3 / rung 4) | formation RMS @60 s, converging, dither removed [m] | same, raw [m] | max rotation error 10-60 s [deg] | filter rotation std @60 s [deg] | NEES/dof rungs 1-3, 10-20 s / last 30 s | curvature-free NEES/dof rungs 1-3, 10-20 s / last 30 s | horizontal rel. bias error RMS, last 30 s (true RMS) [m/s^2] | bias NEES/dof, last 30 s | extra dither accel RMS [m/s^2] | max cap activations | steady offset (RMS last 30 s, dither removed, non-diverged) [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| tilt 0.5 deg phys, k_p/k_v/k_i 1/1/0, GM bias, A=3 cm, mid | 0/18 / 0/12 / 0/0 | - | - | 2.8-19.4 | 2.3-4.9 | 0.39-12 / 0.42-2.8e+02 | 0.31-1.7 / 0.35-3.7 | 0.038-0.059 (0.12-0.15) | 0.83-1.3 | 0.51-0.98 | 2524 | 0.0855-0.193 |
| tilt 1 deg phys, k_p/k_v/k_i 1/1/0, GM bias, A=3 cm, mid | 0/18 / 0/12 / 0/0 | - | - | 3.0-176.4 | 2.6-5 | 0.44-46 / 0.48-1.3e+08 | 0.3-2.3 / 0.34-1.5e+04 | 0.067-0.17 (0.23-0.27) | 0.83-5 | 0.51-0.98 | 3741 | 0.156-0.329 |

### tilt 0.5 deg phys, k_p/k_v/k_i 1/1/0, GM bias, A=3 cm, mid


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | slow | 0.145 | 0.175 | 2.7/1.0/1.0/2.8/0.7/1.8 | 0.92/0.05/0.55/-0.03/0.87/0.35 | 0.871 / 0.782 | 1.14 / 0.604 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.168 | 0.124 | 1.6/2.4/1.2/4.3/0.5/2.9 | -2.10/0.69/-1.54/1.12/-2.28/1.04 | 1.55 / 1.09 | 0.647 / 1.06 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | oscillating | 0.144 | 0.154 | 5.9/3.5/2.8/4.5/0.5/3.3 | -1.73/-1.33/0.33/-1.92/-1.48/0.70 | 0.924 / 1.11 | 4.29 / 5.36 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.169 | 0.131 | 4.9/6.6/15.4/7.6/0.9/4.0 | -3.12/1.73/-4.70/2.89/-1.87/1.62 | 1.79 / 2.1 | 4.77 / 53 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | oscillating | 0.144 | 0.154 | 5.9/3.5/2.8/4.5/0.5/3.3 | -1.73/-1.33/0.33/-1.92/-1.48/0.70 | 0.924 / 1.11 | 4.29 / 5.36 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.169 | 0.131 | 4.9/6.6/15.4/7.6/0.9/4.0 | -3.12/1.73/-4.70/2.89/-1.87/1.62 | 1.79 / 2.1 | 4.77 / 53 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | oscillating | 0.0889 | 0.101 | 3.9/0.0/2.2/2.4/0.2/0.7 | 1.27/-0.39/0.34/-1.52/-0.75/-0.52 | 0.561 / 0.813 | 0.727 / 0.417 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.109 | 0.0685 | 1.3/0.9/0.4/1.6/0.9/3.1 | -0.28/-0.34/-0.90/0.18/-0.73/0.47 | 0.268 / 0.595 | 0.393 / 0.465 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.0873 | 0.103 | 1.4/1.1/2.8/2.6/0.1/3.5 | 0.20/0.34/0.24/-1.90/-0.86/0.24 | 1.02 / 1.04 | 1.43 / 2.55 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.11 | 0.0736 | 3.7/2.9/1.1/0.3/2.8/5.5 | 0.96/0.13/-1.23/0.17/0.33/0.68 | 0.479 / 0.929 | 1.81 / 2.31 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.0873 | 0.103 | 1.4/1.1/2.8/2.6/0.1/3.5 | 0.20/0.34/0.24/-1.90/-0.86/0.24 | 1.02 / 1.04 | 1.43 / 2.55 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.11 | 0.0736 | 3.7/2.9/1.1/0.3/2.8/5.5 | 0.96/0.13/-1.23/0.17/0.33/0.68 | 0.479 / 0.929 | 1.81 / 2.31 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | oscillating | 0.167 | 0.156 | 2.7/4.9/0.3/2.8/6.9/2.0 | 0.32/0.73/-1.11/0.23/1.22/0.08 | 0.605 / 1.27 | 0.709 / 5.58 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | slow | 0.233 | 0.109 | 5.7/5.3/6.3/4.0/2.3/0.3 | -3.80/2.14/1.31/1.24/-3.14/-0.99 | 2.17 / 1.96 | 2.58 / 1.76 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | oscillating | 0.166 | 0.149 | 1.4/14.1/1.2/7.7/7.1/3.9 | -0.23/2.02/-1.60/0.80/2.40/-0.84 | 0.982 / 1.83 | 12.4 / 12.7 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.238 | 0.139 | 1.8/9.2/13.9/19.2/16.1/1.4 | -2.09/2.63/3.22/2.93/0.49/-2.11 | 1.85 / 2.36 | 3.16 / 268 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | oscillating | 0.166 | 0.15 | 0.9/14.1/0.9/7.6/6.7/4.0 | -0.41/2.04/-1.52/0.76/2.35/-0.87 | 0.985 / 1.81 | 12.1 / 11.8 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | oscillating | 0.234 | 0.142 | 1.0/9.6/13.1/19.4/16.8/1.8 | -1.85/2.63/3.03/3.01/0.67/-2.30 | 1.74 / 2.36 | 3.58 / 281 | 0 / 0 |

### tilt 1 deg phys, k_p/k_v/k_i 1/1/0, GM bias, A=3 cm, mid


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.287 | 0.326 | 3.4/0.0/1.7/0.5/2.9/2.2 | 1.36/0.09/1.06/0.14/2.10/0.60 | 1.1 / 1.39 | 0.978 / 1.55 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.323 | 0.251 | 4.0/5.8/4.3/6.3/3.9/5.1 | -3.72/2.29/-3.47/1.95/-3.63/2.73 | 2.41 / 2.04 | 2.46 / 3.13 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | slow | 0.285 | 0.31 | 2.8/2.8/1.5/5.8/0.3/2.3 | -0.73/-1.40/-1.02/-1.24/-0.78/-0.13 | 1.1 / 1.55 | 9.96 / 6.13 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.327 | 0.266 | 3.5/14.7/3.4/5.8/7.1/5.2 | -3.19/3.90/-3.67/1.66/-3.42/2.59 | 2.08 / 2.35 | 15.1 / 12.5 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | slow | 0.285 | 0.31 | 2.8/2.8/1.5/5.8/0.3/2.3 | -0.73/-1.40/-1.02/-1.24/-0.78/-0.13 | 1.1 / 1.55 | 9.96 / 6.13 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.327 | 0.266 | 3.5/14.7/3.4/5.8/7.1/5.2 | -3.19/3.90/-3.67/1.66/-3.42/2.59 | 2.08 / 2.35 | 15.1 / 12.5 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | oscillating | 0.164 | 0.184 | 4.3/0.4/1.7/3.3/0.2/0.2 | 1.38/0.04/0.19/-1.92/-0.61/-0.76 | 0.661 / 1.13 | 0.644 / 0.48 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.206 | 0.13 | 2.5/0.1/0.1/2.0/0.9/3.0 | 0.43/-0.77/-1.12/0.39/-0.69/0.30 | 0.41 / 0.851 | 0.442 / 0.549 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.161 | 0.185 | 1.7/3.2/0.7/3.8/0.8/3.2 | 0.16/1.53/-0.25/-2.40/-0.59/0.52 | 1.41 / 1.53 | 1.75 / 4.65 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.207 | 0.136 | 3.9/2.0/1.3/0.6/4.6/5.2 | 1.29/-0.04/-1.53/1.08/1.14/0.31 | 0.664 / 1.28 | 1.55 / 3.24 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.161 | 0.185 | 1.7/3.2/0.7/3.8/0.8/3.2 | 0.16/1.53/-0.25/-2.40/-0.59/0.52 | 1.41 / 1.53 | 1.75 / 4.65 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.207 | 0.136 | 3.9/2.0/1.3/0.6/4.6/5.2 | 1.29/-0.04/-1.53/1.08/1.14/0.31 | 0.664 / 1.28 | 1.55 / 3.24 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | oscillating | 0.316 | 0.31 | 0.6/5.6/0.8/0.1/1.8/2.8 | -0.48/0.65/-1.78/-0.24/-0.65/-0.60 | 0.527 / 1.76 | 0.548 / 1.73 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | slow | 0.393 | 0.212 | 12.4/20.6/26.2/4.2/15.6/6.5 | -6.93/6.91/6.25/-2.37/-4.32/0.50 | 4.22 / 2.92 | 33.1 / 105 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | oscillating | 0.311 | 0.31 | 6.8/13.2/0.2/7.0/4.2/1.2 | -2.46/1.84/-2.30/0.59/-1.36/-1.01 | 1.65 / 2.06 | 12.9 / 1.85 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | UNSTABLE | 0.409 | 142 | 8.5/23.3/156.7/171.5/175.4/176.4 | -5.67/7.56/5.42/0.63/0.25/0.11 | 4.61 / 1.28 | 43 / 1.25e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | oscillating | 0.31 | 0.31 | 7.2/13.5/0.6/6.7/4.3/1.3 | -2.58/1.93/-2.25/0.52/-1.32/-1.04 | 1.7 / 2.06 | 14.1 / 1.93 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | UNSTABLE | 0.406 | 141 | 8.2/23.8/144.2/171.2/176.4/176.1 | -5.60/7.64/7.91/0.64/0.16/0.13 | 4.6 / 1.72 | 46 / 1.22e+08 | 0 / 0 |
