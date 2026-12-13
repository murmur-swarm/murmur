| configuration | converging (all / rungs 2-3 / rung 4) | formation RMS @60 s, converging, dither removed [m] | same, raw [m] | max rotation error 10-60 s [deg] | filter rotation std @60 s [deg] | NEES/dof rungs 1-3, 10-20 s / last 30 s | curvature-free NEES/dof rungs 1-3, 10-20 s / last 30 s | horizontal rel. bias error RMS, last 30 s (true RMS) [m/s^2] | bias NEES/dof, last 30 s | extra dither accel RMS [m/s^2] | max cap activations | steady offset (RMS last 30 s, dither removed, non-diverged) [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| tilt 1 deg phys, k_p/k_v/k_i 4/4/2, GM bias, A=5 cm, mid | 15/18 / 10/12 / 0/0 | 0.0323-0.0436 | 0.0573-0.109 | 2.1-17.9 | 1.8-4.7 | 0.4-17 / 0.41-8.9 | 0.31-1.3 / 0.36-1.8 | 0.066-0.11 (0.23-0.27) | 0.83-1.4 | 0.86-1.6 | 1090 | 0.0407-0.0636 |

### tilt 1 deg phys, k_p/k_v/k_i 4/4/2, GM bias, A=5 cm, mid


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | slow | 0.0548 | 0.0505 | 2.9/0.8/1.7/1.5/0.7/0.8 | 1.10/0.02/0.19/0.40/0.66/-1.61 | 0.814 / 1.05 | 0.544 / 0.514 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0605 | 0.0436 | 2.6/4.3/1.5/3.6/3.7/3.1 | -2.37/1.49/-1.36/0.47/-3.59/1.43 | 1.47 / 1.63 | 0.456 / 0.934 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | converged | 0.0591 | 0.0398 | 0.0/0.4/2.6/1.0/1.7/3.4 | 0.04/-0.01/0.91/-0.53/0.25/-2.17 | 1.15 / 1.21 | 3.85 / 1.68 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0632 | 0.0513 | 4.4/9.8/2.2/5.8/3.5/4.1 | -3.19/2.29/-1.92/0.97/-3.31/1.90 | 1.93 / 2.1 | 6.87 / 6.74 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | converged | 0.0591 | 0.0398 | 0.0/0.4/2.6/1.0/1.7/3.4 | 0.04/-0.01/0.91/-0.53/0.25/-2.17 | 1.15 / 1.21 | 3.85 / 1.68 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0632 | 0.0513 | 4.4/9.8/2.2/5.8/3.5/4.1 | -3.19/2.29/-1.92/0.97/-3.31/1.90 | 1.93 / 2.1 | 6.87 / 6.74 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.0354 | 0.0393 | 2.3/0.9/1.4/1.3/0.5/0.2 | -0.13/0.01/-0.05/-1.07/-0.81/-1.52 | 0.622 / 0.912 | 0.4 / 0.409 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0493 | 0.0323 | 1.5/0.8/0.5/1.2/0.2/2.1 | -0.29/-0.31/-0.60/-0.06/-1.23/-0.05 | 0.338 / 0.8 | 0.4 / 0.463 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | converged | 0.0386 | 0.0431 | 0.1/3.2/2.7/0.8/1.2/1.6 | -0.86/0.82/0.43/-0.47/-2.10/-0.65 | 0.963 / 1.34 | 1.06 / 2.62 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0517 | 0.0392 | 2.2/2.4/1.9/0.2/1.4/3.4 | -0.37/0.44/-0.13/-0.77/0.09/0.75 | 0.66 / 0.955 | 1.2 / 1.41 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | converged | 0.0386 | 0.0431 | 0.1/3.2/2.7/0.8/1.2/1.6 | -0.86/0.82/0.43/-0.47/-2.10/-0.65 | 0.963 / 1.34 | 1.06 / 2.62 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0517 | 0.0392 | 2.2/2.4/1.9/0.2/1.4/3.4 | -0.37/0.44/-0.13/-0.77/0.09/0.75 | 0.66 / 0.955 | 1.2 / 1.41 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0486 | 0.0415 | 2.7/4.2/1.5/4.9/1.9/0.6 | 0.44/1.28/-2.15/2.18/-0.32/-0.95 | 0.851 / 1.61 | 0.426 / 2.64 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0613 | 0.04 | 6.3/7.7/1.6/4.3/6.5/2.8 | -4.76/3.14/0.42/1.48/-5.19/0.40 | 2.62 / 2.38 | 2.03 / 1.19 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | converged | 0.0494 | 0.0371 | 0.8/17.7/5.2/5.4/3.0/7.3 | 0.54/5.04/-3.35/2.19/2.06/-2.37 | 2.04 / 2.03 | 16.2 / 7.15 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0598 | 0.0371 | 5.4/8.2/4.0/3.8/10.4/0.2 | -4.25/2.79/1.66/1.45/-6.61/-0.12 | 2.61 / 2.67 | 3.01 / 8.63 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | converged | 0.0537 | 0.0417 | 0.7/17.9/5.2/5.5/3.0/7.5 | 0.50/5.11/-3.35/2.19/1.95/-2.41 | 2.08 / 2.02 | 17.4 / 7.36 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | oscillating | 0.0591 | 0.0373 | 5.4/7.9/3.6/3.7/10.5/0.3 | -4.17/2.64/1.51/1.47/-6.69/-0.10 | 2.57 / 2.69 | 2.97 / 8.94 | 0 / 0 |
