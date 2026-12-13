| configuration | converging (all / rungs 2-3 / rung 4) | formation RMS @60 s, converging, dither removed [m] | same, raw [m] | max rotation error 10-60 s [deg] | filter rotation std @60 s [deg] | NEES/dof rungs 1-3, 10-20 s / last 30 s | curvature-free NEES/dof rungs 1-3, 10-20 s / last 30 s | horizontal rel. bias error RMS, last 30 s (true RMS) [m/s^2] | bias NEES/dof, last 30 s | extra dither accel RMS [m/s^2] | max cap activations | steady offset (RMS last 30 s, dither removed, non-diverged) [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| tilt 0.5 deg phys, k_p/k_v/k_i 4/4/0, GM bias, A=3 cm, mid | 12/18 / 8/12 / 0/0 | 0.026-0.0448 | 0.044-0.0725 | 2.7-24.4 | 2.2-4.9 | 0.4-21 / 0.42-3.4e+02 | 0.31-1.5 / 0.35-4.5 | 0.038-0.059 (0.12-0.15) | 0.83-1.3 | 0.51-0.98 | 3041 | 0.035-0.0623 |
| tilt 1 deg phys, k_p/k_v/k_i 4/4/0, GM bias, A=3 cm, mid | 3/18 / 2/12 / 0/0 | 0.0454-0.0472 | 0.0554-0.0574 | 2.6-29.2 | 2.5-5 | 0.39-2e+02 / 0.44-8.6e+02 | 0.32-4 / 0.34-5.8 | 0.067-0.1 (0.23-0.27) | 0.83-1.4 | 0.51-0.98 | 3811 | 0.0546-0.102 |

### tilt 0.5 deg phys, k_p/k_v/k_i 4/4/0, GM bias, A=3 cm, mid


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | slow | 0.0452 | 0.0682 | 2.5/3.2/2.1/1.5/0.4/1.2 | 0.90/0.67/0.26/-0.06/0.13/-0.42 | 0.935 / 0.641 | 0.914 / 0.47 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.059 | 0.039 | 2.8/0.9/1.2/4.5/0.8/1.6 | -1.95/0.55/-1.07/1.26/-2.37/0.73 | 1.28 / 1.16 | 0.617 / 1.48 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | slow | 0.0471 | 0.0559 | 0.8/1.3/4.8/0.4/4.9/0.7 | -0.80/0.24/1.07/-0.94/-1.05/-0.10 | 0.585 / 0.955 | 5.12 / 4.38 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0618 | 0.0418 | 5.2/7.8/24.4/6.1/9.8/2.0 | -2.79/1.16/-6.55/3.56/0.26/0.75 | 1.52 / 2.53 | 5.15 / 344 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | slow | 0.0471 | 0.0559 | 0.8/1.3/4.8/0.4/4.9/0.7 | -0.80/0.24/1.07/-0.94/-1.05/-0.10 | 0.585 / 0.955 | 5.12 / 4.38 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0618 | 0.0418 | 5.2/7.8/24.4/6.1/9.8/2.0 | -2.79/1.16/-6.55/3.56/0.26/0.75 | 1.52 / 2.53 | 5.15 / 344 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | oscillating | 0.036 | 0.0404 | 3.3/0.2/2.3/2.4/0.0/0.5 | 0.74/-0.43/0.39/-1.48/-0.72/-0.69 | 0.43 / 0.793 | 0.512 / 0.419 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0431 | 0.026 | 1.7/0.6/0.3/1.2/0.8/2.7 | -0.02/-0.33/-0.66/-0.07/-0.88/0.22 | 0.343 / 0.548 | 0.404 / 0.45 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.0371 | 0.0448 | 0.1/1.6/3.8/1.1/0.2/2.2 | -0.18/0.20/0.57/-1.09/-1.03/-0.04 | 0.959 / 1.05 | 1.2 / 2.68 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0449 | 0.0285 | 2.9/2.3/1.5/0.4/0.8/4.2 | 0.39/0.30/-0.52/-0.70/0.41/0.73 | 0.448 / 0.91 | 1.6 / 1.93 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.0371 | 0.0448 | 0.1/1.6/3.8/1.1/0.2/2.2 | -0.18/0.20/0.57/-1.09/-1.03/-0.04 | 0.959 / 1.05 | 1.2 / 2.68 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0449 | 0.0285 | 2.9/2.3/1.5/0.4/0.8/4.2 | 0.39/0.30/-0.52/-0.70/0.41/0.73 | 0.448 / 0.91 | 1.6 / 1.93 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | slow | 0.0631 | 0.0503 | 2.8/5.6/1.1/2.4/8.2/1.3 | 1.01/1.25/-1.60/0.88/1.23/-0.41 | 1.04 / 1.44 | 0.963 / 9.73 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.101 | 0.0326 | 7.5/1.7/8.9/6.3/2.2/2.5 | -3.45/1.93/1.80/0.96/-3.10/-0.64 | 2 / 1.96 | 7.7 / 6.41 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | slow | 0.0628 | 0.0524 | 3.3/16.4/3.9/5.1/7.6/9.3 | 1.32/3.37/-2.52/1.43/2.24/-2.31 | 1.75 / 1.86 | 19.7 / 13.5 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.104 | 0.0416 | 1.1/0.9/10.1/15.6/15.6/7.2 | -1.96/0.97/3.31/3.31/0.93/-3.57 | 1.44 / 2.64 | 2.09 / 317 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | slow | 0.0641 | 0.0546 | 2.5/16.8/4.4/5.1/7.3/9.6 | 1.14/3.50/-2.75/1.39/2.10/-2.40 | 1.79 / 1.86 | 21.1 / 12.3 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | oscillating | 0.102 | 0.0426 | 0.6/0.6/9.6/15.6/15.2/7.3 | -1.79/0.83/3.19/3.35/0.76/-3.57 | 1.33 / 2.63 | 1.91 / 315 | 0 / 0 |

### tilt 1 deg phys, k_p/k_v/k_i 4/4/0, GM bias, A=3 cm, mid


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | slow | 0.0803 | 0.119 | 4.0/1.3/3.0/0.1/1.6/0.2 | 1.73/0.29/0.66/0.17/1.17/-1.15 | 1.26 / 1.04 | 1.52 / 0.888 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0991 | 0.0721 | 5.7/3.9/3.6/6.6/7.7/3.7 | -3.14/2.01/-2.41/1.93/-4.75/1.92 | 1.89 / 2.09 | 1.72 / 3.54 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | slow | 0.081 | 0.107 | 3.1/1.8/2.9/2.5/5.4/3.2 | -1.18/0.99/0.59/-0.65/-0.37/-1.21 | 1.03 / 1.21 | 3.12 / 3.4 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.104 | 0.0841 | 8.4/11.7/12.1/8.1/1.0/3.7 | -4.02/3.16/-5.15/2.78/-2.20/2.12 | 2.2 / 2.38 | 10 / 25.7 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | slow | 0.081 | 0.107 | 3.1/1.8/2.9/2.5/5.4/3.2 | -1.18/0.99/0.59/-0.65/-0.37/-1.21 | 1.03 / 1.21 | 3.12 / 3.4 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.104 | 0.0841 | 8.4/11.7/12.1/8.1/1.0/3.7 | -4.02/3.16/-5.15/2.78/-2.20/2.12 | 2.2 / 2.38 | 10 / 25.7 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | oscillating | 0.057 | 0.0649 | 3.8/0.2/2.1/3.5/0.1/0.1 | 0.77/-0.18/0.27/-1.93/-0.63/-1.34 | 0.658 / 1.07 | 0.507 / 0.444 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0681 | 0.0454 | 1.9/0.3/0.2/1.4/1.2/2.6 | 0.11/-0.45/-0.82/-0.05/-1.19/0.12 | 0.375 / 0.796 | 0.389 / 0.534 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.058 | 0.0696 | 0.1/3.4/2.8/2.3/0.4/1.9 | -0.21/1.03/0.45/-1.39/-1.09/-0.44 | 1.08 / 1.48 | 1.13 / 4.04 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0704 | 0.0472 | 2.3/1.9/2.0/0.3/0.7/4.0 | -0.05/0.18/-0.35/-0.50/0.58/0.82 | 0.538 / 1.17 | 1.27 / 2.01 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.058 | 0.0696 | 0.1/3.4/2.8/2.3/0.4/1.9 | -0.21/1.03/0.45/-1.39/-1.09/-0.44 | 1.08 / 1.48 | 1.13 / 4.04 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0704 | 0.0472 | 2.3/1.9/2.0/0.3/0.7/4.0 | -0.05/0.18/-0.35/-0.50/0.58/0.82 | 0.538 / 1.17 | 1.27 / 2.01 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | oscillating | 0.0972 | 0.0944 | 4.3/4.0/2.2/1.1/10.6/0.7 | 1.47/0.92/-2.29/1.89/0.75/-0.91 | 1 / 2 | 1.04 / 22.2 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.141 | 0.0583 | 17.0/7.5/13.9/5.4/12.7/2.3 | -6.45/5.45/3.17/0.32/-5.21/1.04 | 4.2 / 2.52 | 125 / 19.4 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | oscillating | 0.0951 | 0.0975 | 0.6/15.9/7.4/5.5/5.3/13.0 | 0.34/4.22/-4.57/2.84/0.84/-3.73 | 1.74 / 2.69 | 10.9 / 14.7 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.14 | 0.0835 | 15.2/3.4/27.4/29.2/0.8/2.0 | -6.63/4.60/9.37/4.89/-2.07/-0.09 | 4.7 / 4.18 | 184 / 857 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | oscillating | 0.0954 | 0.0981 | 0.2/16.6/7.3/5.4/5.3/12.8 | 0.24/4.39/-4.58/2.80/0.91/-3.73 | 1.83 / 2.71 | 13 / 14.2 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | oscillating | 0.137 | 0.0812 | 15.7/3.1/27.0/28.5/1.4/1.0 | -6.78/4.55/9.20/4.79/-2.58/-0.23 | 4.76 / 4.09 | 205 / 766 | 0 / 0 |
