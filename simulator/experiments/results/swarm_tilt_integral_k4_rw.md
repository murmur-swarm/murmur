| configuration | converging (all / rungs 2-3 / rung 4) | formation RMS @60 s, converging, dither removed [m] | same, raw [m] | max rotation error 10-60 s [deg] | filter rotation std @60 s [deg] | NEES/dof rungs 1-3, 10-20 s / last 30 s | curvature-free NEES/dof rungs 1-3, 10-20 s / last 30 s | horizontal rel. bias error RMS, last 30 s (true RMS) [m/s^2] | bias NEES/dof, last 30 s | extra dither accel RMS [m/s^2] | max cap activations | steady offset (RMS last 30 s, dither removed, non-diverged) [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| tilt 1 deg phys, k_p/k_v/k_i 4/4/2, RW bias, A=3 cm, mid | 16/18 / 10/12 / 0/0 | 0.029-0.0485 | 0.0458-0.0763 | 2.9-179.7 | 2.6-4.9 | 0.44-1.2e+02 / -3.2e+25-1.3e+68 | 0.32-3.3 / -1e+31-2.6e+73 | 0.068-1.1e+75 (0.23-0.27) | -6.8e+25-5.3e+67 | 0.51-0.98 | 3705 | 0.0394-0.0651 |

### tilt 1 deg phys, k_p/k_v/k_i 4/4/2, RW bias, A=3 cm, mid


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | converged | 0.0542 | 0.0451 | 4.2/0.6/1.3/1.2/0.1/1.0 | 1.78/-0.16/-0.07/-0.35/0.60/-2.12 | 1.25 / 1.04 | 1.47 / 0.579 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0601 | 0.0485 | 4.9/7.2/1.7/7.4/6.6/2.4 | -2.61/3.32/-1.57/2.11/-3.89/1.70 | 2.02 / 2.21 | 1.62 / 4.33 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | converged | 0.0609 | 0.0319 | 3.5/1.7/0.8/5.2/8.4/1.3 | -1.68/0.99/-0.27/-1.52/-1.96/-0.10 | 1.07 / 1.44 | 2.62 / 6.52 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0662 | 0.041 | 6.8/14.1/0.5/14.2/3.4/8.2 | -3.38/4.85/-0.82/4.20/-0.45/2.84 | 3.01 / 3.36 | 43.4 / 102 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | converged | 0.0609 | 0.0319 | 3.5/1.7/0.8/5.2/8.4/1.3 | -1.68/0.99/-0.27/-1.52/-1.96/-0.10 | 1.07 / 1.44 | 2.62 / 6.52 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0662 | 0.041 | 6.8/14.1/0.5/14.2/3.4/8.2 | -3.38/4.85/-0.82/4.20/-0.45/2.84 | 3.01 / 3.36 | 43.4 / 102 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.0351 | 0.0384 | 3.6/0.2/1.7/3.4/0.2/0.2 | 0.56/-0.39/-0.06/-1.85/-0.41/-1.33 | 0.881 / 1.12 | 0.458 / 0.452 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0481 | 0.0311 | 2.3/0.9/0.9/1.7/1.5/2.9 | 0.44/0.01/-0.04/0.08/-1.44/0.30 | 0.301 / 0.827 | 0.44 / 0.571 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | converged | 0.0383 | 0.0406 | 0.5/3.3/3.5/2.1/0.3/2.0 | -0.62/1.02/0.15/-1.29/-0.96/-0.23 | 1.42 / 1.56 | 1.27 / 4.3 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0508 | 0.0384 | 2.9/2.5/2.7/1.3/0.3/4.6 | 0.35/0.75/0.51/-0.42/0.20/1.40 | 0.691 / 1.23 | 1.55 / 1.98 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | converged | 0.0383 | 0.0406 | 0.5/3.3/3.5/2.1/0.3/2.0 | -0.62/1.02/0.15/-1.29/-0.96/-0.23 | 1.42 / 1.56 | 1.27 / 4.3 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0508 | 0.0384 | 2.9/2.5/2.7/1.3/0.3/4.6 | 0.35/0.75/0.51/-0.42/0.20/1.40 | 0.691 / 1.23 | 1.55 / 1.98 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0485 | 0.0341 | 7.4/4.3/4.4/4.4/15.2/7.0 | 2.63/0.90/-3.02/3.31/2.49/-3.49 | 1.53 / 3.36 | 4.96 / 207 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0648 | 0.029 | 17.1/13.6/16.6/1.6/6.5/6.6 | -6.41/7.43/3.21/-1.20/-1.34/0.69 | 4.87 / 1.47 | 104 / 15.1 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | converged | 0.0498 | 0.0388 | 3.1/16.5/7.6/6.7/8.3/20.3 | 1.40/4.64/-4.71/4.01/1.20/-7.26 | 1.93 / 3.98 | 13.5 / 88.1 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | UNSTABLE | 0.0639 | 87 | 13.3/15.5/170.0/179.7/-/- | -6.17/8.68/1.31/-0.09/-/- | 5.06 / 9 | 105 / 1.31e+68 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | converged | 0.0541 | 0.0413 | 2.5/17.6/7.1/6.7/8.7/19.5 | 1.33/4.93/-4.54/4.06/1.52/-6.98 | 2.09 / 4.01 | 17.2 / 94.2 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | UNSTABLE | 0.0645 | 87.8 | 14.1/15.4/166.2/179.5/-/- | -6.40/8.82/2.31/-0.03/-/- | 5.17 / 8.99 | 125 / -3.2e+25 | 0 / 0 |
