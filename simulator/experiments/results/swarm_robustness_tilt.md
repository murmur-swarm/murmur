| configuration | converging (all / rungs 2-3 / rung 4) | formation RMS @60 s, converging, dither removed [m] | same, raw [m] | max rotation error 10-60 s [deg] | filter rotation std @60 s [deg] | NEES/dof rungs 1-3, 10-20 s / last 30 s | curvature-free NEES/dof rungs 1-3, 10-20 s / last 30 s | horizontal rel. bias error RMS, last 30 s (true RMS) [m/s^2] | bias NEES/dof, last 30 s | extra dither accel RMS [m/s^2] | max cap activations |
|---|---|---|---|---|---|---|---|---|---|---|---|
| tilt 0.5 deg, step-2 tuning | 0/24 / 0/12 / 0/6 | - | - | 14.8-178.2 | 0.13-1.1 | 51-9.2e+05 / 3e+02-7.6e+08 | 26-2.2e+05 / 52-8.8e+04 | 0.065-0.46 (0.12-0.15) | 3.3e+02-9.2e+03 | 0.51-0.98 | 0 |
| tilt 0.5 deg, tuned bias Q | 16/24 / 8/12 / 2/6 | 0.0189-0.0405 | 0.0365-0.064 | 2.5-72.1 | 2.2-5.5 | 0.41-27 / 0.41-9.9e+143 | 0.31-2.1 / 0.34-5.5e+155 | 0.038-8.5e+75 (0.12-0.18) | 0.81-4.7e+143 | 0.51-0.98 | 0 |
| tilt 1 deg, step-2 tuning | 0/24 / 0/12 / 0/6 | - | - | 10.7-180.0 | 0.11-0.63 | 1.1e+02-3.2e+07 / 4.8e+03-1.6e+09 | 99-3.2e+05 / 2.5e+02-1e+05 | 0.13-0.47 (0.23-0.27) | 1.2e+03-8.8e+03 | 0.51-0.98 | 0 |
| tilt 1 deg, tuned bias Q | 12/24 / 6/12 / 1/6 | 0.0235-0.0443 | 0.0414-0.0604 | 3.2-179.9 | 1.3-7.1 | 0.44-1.2e+03 / -9.6e+90-1.4e+08 | 0.3-15 / -2.4e+99-2e+29 | 0.068-2.2e+127 (0.23-0.28) | -1.4e+28-5.6e+122 | 0.51-0.98 | 0 |
| tilt 1 deg, tuned, + physical thrust tilt | 0/24 / 0/12 / 0/6 | - | - | 3.1-175.2 | 1.8-6.6 | 0.45-1.6e+02 / 0.48-3.5e+110 | 0.29-7.5 / 0.33-5.3e+125 | 0.068-7.6e+58 (0.21-0.27) | 0.79-1.2e+110 | 0.51-0.98 | 0 |

### tilt 0.5 deg, step-2 tuning


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | UNSTABLE | 3.46 | 245 | 26.5/104.5/171.1/172.8/173.4/173.3 | -10.48/18.22/-0.52/0.35/0.21/0.17 | 12.3 / 0.297 | 9.22e+05 / 7.58e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | slow | 0.215 | 0.204 | 15.0/7.2/42.9/43.8/14.9/0.5 | 1.28/-0.89/-6.04/-4.62/-1.46/2.67 | 0.575 / 3.65 | 198 / 1.18e+04 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | UNSTABLE | 1.73 | 176 | 36.8/71.8/48.7/117.2/163.1/175.3 | -6.19/18.40/7.31/4.01/0.77/0.14 | 9.04 / 3.23 | 5.8e+05 / 2.84e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.213 | 0.216 | 14.8/1.9/27.6/20.7/21.0/25.7 | 0.78/0.75/-3.41/-0.23/1.94/3.31 | 0.999 / 2.43 | 206 / 2.24e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | UNSTABLE | 1.73 | 176 | 36.8/71.8/48.7/117.2/163.1/175.3 | -6.19/18.40/7.31/4.01/0.77/0.14 | 9.04 / 3.23 | 5.8e+05 / 2.84e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.213 | 0.216 | 14.8/1.9/27.6/20.7/21.0/25.7 | 0.78/0.75/-3.41/-0.23/1.94/3.31 | 0.999 / 2.43 | 206 / 2.24e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | slow | 0.626 | 0.298 | 23.0/14.7/4.9/8.7/5.9/21.4 | -0.64/1.43/2.55/0.19/0.66/3.01 | 1.17 / 1.74 | 1.9e+03 / 7.56e+03 | 1.11 / 1.07 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | oscillating | 0.24 | 0.955 | 14.8/2.2/7.7/8.5/11.3/8.6 | 0.69/0.26/-3.24/1.35/2.96/0.23 | 1.06 / 2.69 | 222 / 2.29e+04 | 0.869 / 1.07 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | oscillating | 0.148 | 0.206 | 5.6/10.0/6.7/1.0/6.6/19.4 | -0.88/-0.87/1.59/-1.34/-3.44/-2.59 | 0.825 / 2.28 | 51.3 / 302 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.184 | 0.159 | 3.1/14.9/24.2/18.6/7.9/21.7 | 2.11/2.19/2.15/0.64/-4.05/-3.17 | 2.7 / 3.27 | 559 / 2.47e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.149 | 0.202 | 8.4/8.7/8.9/3.3/5.6/17.6 | -1.17/-0.43/1.93/-1.44/-3.38/-2.27 | 0.699 / 2.28 | 60.9 / 297 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.2 | 0.196 | 4.4/23.7/38.6/29.6/2.2/25.3 | 3.45/4.17/4.62/2.40/-3.03/-5.74 | 4.12 / 4.31 | 1.75e+03 / 7.78e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.149 | 0.202 | 8.4/8.7/8.9/3.3/5.6/17.6 | -1.17/-0.43/1.93/-1.44/-3.38/-2.27 | 0.699 / 2.28 | 60.9 / 297 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.2 | 0.196 | 4.4/23.7/38.6/29.6/2.2/25.3 | 3.45/4.17/4.62/2.40/-3.03/-5.74 | 4.12 / 4.31 | 1.75e+03 / 7.78e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | slow | 0.256 | 0.227 | 7.8/7.6/14.7/16.3/3.8/11.4 | -0.52/-0.61/1.14/-1.55/-3.48/-1.84 | 0.545 / 2.05 | 93.7 / 1.07e+03 | 0.622 / 0.735 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.54 | 1.51 | 3.1/5.9/4.0/17.7/13.7/11.3 | 3.20/4.26/2.57/1.37/-3.81/-4.77 | 2.97 / 3.84 | 5.82e+03 / 1.57e+04 | 0.978 / 0.861 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | UNSTABLE | 0.51 | 107 | 0.6/32.8/132.4/145.4/164.2/174.5 | 3.37/14.08/-7.55/-3.99/-0.93/-0.20 | 8.98 / 5.01 | 6.34e+03 / 1.09e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | UNSTABLE | 0.241 | 152 | 2.8/78.4/147.3/178.2/173.4/173.6 | -2.99/-8.82/5.09/0.17/0.26/0.18 | 4.46 / 1.01 | 7.91e+03 / 2.99e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | UNSTABLE | 1.61 | 148 | 4.3/76.6/120.4/156.8/174.1/178.0 | 4.59/-17.69/-5.30/-1.40/-0.21/-0.05 | 8.87 / 2.44 | 3.12e+05 / 2.71e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | UNSTABLE | 0.206 | 42 | 9.7/17.8/23.9/59.8/75.7/126.0 | -0.20/4.11/4.26/-18.07/-17.42/-3.96 | 1.49 / 10.9 | 234 / 7.59e+06 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | UNSTABLE | 1.62 | 147 | 4.9/76.6/115.1/157.5/174.2/177.9 | 4.80/-17.79/-5.68/-1.37/-0.21/-0.06 | 8.94 / 2.46 | 3.12e+05 / 2.71e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | UNSTABLE | 0.203 | 49.3 | 9.6/20.0/27.7/59.4/85.5/174.5 | -0.32/4.66/5.23/-18.20/-12.53/-0.46 | 1.67 / 10.5 | 317 / 1.19e+07 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | UNSTABLE | 0.668 | 10.8 | 10.6/81.5/37.8/26.7/25.3/27.8 | 6.60/9.44/6.53/2.11/2.20/2.15 | 7.31 / 4.72 | 2.73e+04 / 9.69e+05 | 1.33 / 1.27 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | UNSTABLE | 0.318 | 1.76 | 2.8/28.8/37.0/82.2/30.6/30.7 | -1.63/0.70/0.48/5.30/-9.65/3.48 | 1.26 / 7.13 | 363 / 1.14e+05 | 1.05 / 1.03 |

### tilt 0.5 deg, tuned bias Q


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | converged | 0.0292 | 0.0366 | 2.5/1.0/0.0/2.3/0.7/0.4 | 0.88/-0.34/0.07/-0.42/0.31/-0.36 | 0.866 / 0.654 | 1.35 / 0.488 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.034 | 0.0202 | 1.6/5.1/0.6/4.0/0.3/1.1 | -1.48/1.73/-0.46/1.03/-1.63/0.53 | 1.12 / 1.03 | 0.571 / 0.971 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | oscillating | 0.0383 | 0.0783 | 5.6/3.9/1.1/5.5/10.4/1.6 | -1.69/-1.97/-0.25/-2.24/-2.39/1.80 | 1.07 / 1.33 | 5.38 / 9.67 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | UNSTABLE | 0.0424 | 0.617 | 4.1/9.4/-/-/-/- | -2.32/3.00/-/-/-/- | 1.49 / 2.65 | 9.7 / 9.91e+143 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | oscillating | 0.0383 | 0.0783 | 5.6/3.9/1.1/5.5/10.4/1.6 | -1.69/-1.97/-0.25/-2.24/-2.39/1.80 | 1.07 / 1.33 | 5.38 / 9.67 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | UNSTABLE | 0.0424 | 0.617 | 4.1/9.4/-/-/-/- | -2.32/3.00/-/-/-/- | 1.49 / 2.65 | 9.7 / 9.91e+143 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | oscillating | 0.105 | 0.142 | 3.3/3.1/5.1/7.1/1.9/1.2 | -1.51/-0.95/-0.05/-2.14/-3.29/1.54 | 0.897 / 1.84 | 5.77 / 175 | 0.942 / 0.98 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | oscillating | 0.0869 | 0.106 | 3.5/13.6/0.2/4.6/1.4/5.6 | -1.71/3.46/-0.47/1.29/-2.54/1.73 | 1.57 / 1.28 | 14.3 / 9.91 | 0.916 / 0.869 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.024 | 0.0218 | 3.7/0.1/2.1/1.9/0.6/0.8 | 1.17/-0.61/0.24/-1.38/-0.36/-0.30 | 0.602 / 0.775 | 0.652 / 0.412 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | converged | 0.0295 | 0.0189 | 1.7/1.5/1.2/1.8/0.7/3.2 | 0.09/0.03/-0.32/0.32/-0.77/0.51 | 0.216 / 0.514 | 0.41 / 0.471 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | converged | 0.0272 | 0.0235 | 1.1/0.9/3.5/2.0/0.9/3.7 | 0.01/0.21/0.32/-1.75/-0.36/0.52 | 1.35 / 1.03 | 1.71 / 3.15 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | converged | 0.0331 | 0.0225 | 4.3/3.6/2.1/0.5/3.1/5.4 | 1.41/0.68/-0.60/0.27/0.31/0.85 | 0.771 / 0.793 | 2.45 / 2.18 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | converged | 0.0272 | 0.0235 | 1.1/0.9/3.5/2.0/0.9/3.7 | 0.01/0.21/0.32/-1.75/-0.36/0.52 | 1.35 / 1.03 | 1.71 / 3.15 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | converged | 0.0331 | 0.0225 | 4.3/3.6/2.1/0.5/3.1/5.4 | 1.41/0.68/-0.60/0.27/0.31/0.85 | 0.771 / 0.793 | 2.45 / 2.18 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | converged | 0.0484 | 0.0405 | 2.3/0.9/2.8/4.9/3.0/4.5 | -0.17/0.56/0.28/-1.84/-0.02/0.34 | 0.917 / 1.09 | 3.95 / 5.96 | 0.567 / 0.526 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.0581 | 0.0258 | 5.3/3.4/2.9/0.3/3.4/4.5 | 0.89/0.75/-0.11/0.19/0.25/0.49 | 0.661 / 0.749 | 5.03 / 4.5 | 0.624 / 0.577 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0558 | 0.0254 | 2.7/5.2/0.8/3.5/12.8/3.7 | 0.74/0.89/-0.16/0.29/1.71/-0.24 | 0.852 / 1.97 | 0.803 / 30.4 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0692 | 0.0283 | 3.8/4.6/7.0/2.7/0.8/4.2 | -2.95/2.13/2.11/0.81/-2.85/-1.66 | 1.8 / 2.27 | 1.17 / 2.61 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | oscillating | 0.0611 | 0.0241 | 1.6/18.4/4.9/6.4/6.9/19.6 | 0.07/3.31/-0.08/0.44/5.35/4.51 | 1.4 / 4.02 | 27 / 227 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0713 | 0.0249 | 1.9/3.0/2.0/9.3/14.0/4.5 | -0.33/1.48/-0.72/2.05/0.85/1.26 | 0.982 / 1.75 | 1.82 / 153 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | oscillating | 0.0639 | 0.0354 | 0.2/18.6/8.3/6.5/5.9/19.0 | -0.45/3.44/0.72/0.24/5.34/4.39 | 1.44 / 3.88 | 26.4 / 196 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | oscillating | 0.07 | 0.0272 | 2.9/2.4/3.4/11.6/18.7/5.5 | -0.04/1.13/0.21/3.01/2.09/1.19 | 0.818 / 2.51 | 2.1 / 320 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | oscillating | 0.175 | 1.59 | 5.6/8.7/0.6/8.0/0.5/0.1 | -1.60/3.67/1.47/0.52/8.21/1.90 | 1.59 / 4.41 | 20.2 / 6.54e+03 | 0.875 / 0.958 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | slow | 0.133 | 0.147 | 3.8/13.4/72.1/61.1/16.3/6.1 | -2.50/3.46/2.89/1.63/-0.86/0.82 | 2.43 / 1.49 | 27.2 / 3.65e+03 | 1.08 / 0.852 |

### tilt 1 deg, step-2 tuning


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | UNSTABLE | 27.2 | 301 | 101.2/166.8/175.1/174.5/172.9/172.3 | 13.40/-0.89/0.26/0.19/0.18/0.16 | 9.53 / 0.19 | 3.22e+07 / 1.34e+09 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | UNSTABLE | 0.449 | 28.6 | 20.1/1.7/30.8/7.2/60.7/145.6 | 1.78/2.99/-3.86/2.69/7.94/-5.28 | 1.83 / 8.21 | 851 / 2.07e+06 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | UNSTABLE | 26.8 | 301 | 103.0/167.0/175.1/174.5/172.9/172.4 | 12.59/-0.87/0.26/0.19/0.18/0.16 | 9.63 / 0.19 | 3.15e+07 / 1.33e+09 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | UNSTABLE | 0.42 | 30.3 | 12.0/4.8/22.4/0.3/64.7/146.1 | -1.24/0.62/-2.08/4.11/9.10/-4.92 | 3.56 / 8.59 | 267 / 2.37e+06 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | UNSTABLE | 26.8 | 301 | 103.0/167.0/175.1/174.5/172.9/172.4 | 12.59/-0.87/0.26/0.19/0.18/0.16 | 9.63 / 0.19 | 3.15e+07 / 1.33e+09 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | UNSTABLE | 0.42 | 30.3 | 12.0/4.8/22.4/0.3/64.7/146.1 | -1.24/0.62/-2.08/4.11/9.10/-4.92 | 3.56 / 8.59 | 267 / 2.37e+06 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | UNSTABLE | 1.31 | 8.91 | 47.0/60.7/25.7/52.7/5.1/1.9 | -1.31/0.32/3.05/1.46/1.92/-3.62 | 0.6 / 4.42 | 2.87e+04 / 1.59e+05 | 1.03 / 0.992 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | UNSTABLE | 0.537 | 38.1 | 14.1/29.2/33.8/16.8/5.6/1.7 | -0.47/-1.30/-2.36/5.53/7.67/-1.78 | 2.99 / 5.6 | 2.88e+03 / 1.97e+06 | 1.01 / 1.17 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | oscillating | 0.295 | 0.471 | 3.7/15.5/6.0/4.3/16.9/42.0 | -0.45/-2.32/1.99/-3.16/-6.03/-6.13 | 1.32 / 4.63 | 185 / 4.77e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | UNSTABLE | 10.6 | 265 | 27.6/165.3/172.3/173.1/173.6/173.3 | -7.44/2.75/0.50/0.27/0.18/0.15 | 12.6 / 0.264 | 1.09e+07 / 1.63e+09 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.295 | 0.453 | 4.5/9.6/9.2/7.8/20.1/39.7 | -0.09/-1.04/1.91/-4.48/-6.31/-5.47 | 0.569 / 5.03 | 108 / 5.69e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | UNSTABLE | 0.385 | 25.4 | 7.6/23.7/37.0/23.1/22.9/157.7 | 2.87/4.07/4.02/0.59/-9.14/4.36 | 4.21 / 8.19 | 2.78e+03 / 2.36e+06 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.295 | 0.453 | 4.5/9.6/9.2/7.8/20.1/39.7 | -0.09/-1.04/1.91/-4.48/-6.31/-5.47 | 0.569 / 5.03 | 108 / 5.69e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | UNSTABLE | 0.385 | 25.4 | 7.6/23.7/37.0/23.1/22.9/157.7 | 2.87/4.07/4.02/0.59/-9.14/4.36 | 4.21 / 8.19 | 2.78e+03 / 2.36e+06 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | slow | 0.716 | 0.409 | 5.4/3.0/1.9/10.7/2.7/9.7 | 3.20/1.49/1.36/-3.42/-1.71/2.21 | 2.41 / 2.39 | 659 / 3.37e+03 | 0.738 / 0.69 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | UNSTABLE | 1.38 | 72.5 | 19.8/80.9/146.0/164.9/177.1/161.9 | 5.11/20.50/3.54/-0.21/-0.51/-1.06 | 11.3 / 1 | 7.62e+04 / 1.95e+07 | 1.02 / 1.24 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | oscillating | 0.45 | 0.719 | 7.0/29.9/33.9/11.1/5.4/82.4 | 4.69/7.09/3.17/-0.93/0.11/13.61 | 6.1 / 6.36 | 432 / 7.15e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | UNSTABLE | 0.5 | 158 | 14.7/142.8/180.0/176.2/174.3/174.1 | -7.08/1.14/0.76/0.25/0.21/0.16 | 5.74 / 0.356 | 1.35e+05 / 3.41e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | UNSTABLE | 3.37 | 181 | 4.8/120.0/165.4/176.4/171.5/167.7 | 4.38/-14.23/0.95/-0.18/-0.28/-0.30 | 12 / 0.29 | 6.36e+05 / 4.91e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | UNSTABLE | 0.764 | 164 | 19.1/98.9/167.8/177.5/174.5/173.2 | -7.76/11.68/-0.88/0.17/0.20/0.18 | 6.18 / 0.368 | 2.07e+05 / 3.76e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | UNSTABLE | 2.88 | 177 | 5.5/103.5/173.4/174.6/170.4/165.9 | 4.73/-17.07/0.32/-0.27/-0.32/-0.36 | 11.5 / 0.322 | 4.95e+05 / 4.59e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | UNSTABLE | 0.719 | 164 | 18.2/103.9/168.0/177.6/174.6/173.2 | -7.62/10.12/-0.84/0.17/0.20/0.18 | 5.98 / 0.375 | 1.96e+05 / 3.73e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | UNSTABLE | 1.21 | 95.4 | 9.3/25.8/15.0/30.3/27.5/18.3 | 7.66/21.23/1.10/0.88/1.03/0.85 | 11.5 / 0.806 | 1.91e+04 / 4.37e+07 | 1.04 / 1.42 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | UNSTABLE | 0.873 | 44.6 | 14.0/9.4/49.8/46.8/163.6/179.7 | -6.30/-3.09/5.56/-10.76/-2.28/0.15 | 7.5 / 7.91 | 4.44e+03 / 5.07e+06 | 1.11 / 1.29 |

### tilt 1 deg, tuned bias Q


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | converged | 0.0349 | 0.0443 | 4.1/1.4/0.8/0.9/0.0/1.6 | 1.40/-1.11/0.59/-0.93/0.71/-1.75 | 0.884 / 1.17 | 1.02 / 0.709 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0466 | 0.0235 | 4.5/10.4/0.7/4.4/0.9/1.7 | -2.79/4.18/-0.73/0.96/-1.05/1.54 | 2.27 / 1.28 | 4.73 / 1.23 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | oscillating | 0.0499 | 0.115 | 2.3/2.3/4.3/7.1/7.8/3.8 | -0.54/-2.42/-2.85/-2.63/-3.18/3.05 | 1.55 / 2.03 | 18 / 14.1 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0687 | 0.0373 | 3.1/20.5/12.7/7.6/0.2/8.9 | -1.88/6.88/3.10/-3.47/-3.18/2.27 | 2.7 / 3.51 | 63.8 / 72.7 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | oscillating | 0.0499 | 0.115 | 2.3/2.3/4.3/7.1/7.8/3.8 | -0.54/-2.42/-2.85/-2.63/-3.18/3.05 | 1.55 / 2.03 | 18 / 14.1 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0687 | 0.0373 | 3.1/20.5/12.7/7.6/0.2/8.9 | -1.88/6.88/3.10/-3.47/-3.18/2.27 | 2.7 / 3.51 | 63.8 / 72.7 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | oscillating | 0.173 | 0.378 | 0.7/1.3/5.4/6.9/2.5/0.9 | 0.38/-0.25/-1.71/-1.70/-1.20/2.18 | 2.35 / 1.84 | 40.8 / 80 | 0.994 / 0.954 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | UNSTABLE | 0.167 | 0.0876 | 0.0/18.5/9.9/5.9/-/- | -0.95/5.67/2.93/-1.82/-/- | 2.28 / 5.12 | 50.6 / 1.25e+11 | 1.09 / 0.917 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.0297 | 0.0273 | 4.1/0.0/1.3/2.9/0.1/0.3 | 1.05/-0.43/-0.26/-1.75/-0.42/-0.89 | 0.826 / 1.13 | 0.548 / 0.455 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | converged | 0.0351 | 0.0246 | 3.2/0.9/1.2/1.8/1.1/3.2 | 1.14/-0.20/-0.17/0.26/-1.04/0.43 | 0.582 / 0.699 | 0.564 / 0.543 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | converged | 0.034 | 0.0306 | 1.0/2.8/2.5/3.6/1.7/3.0 | -0.46/1.31/-0.17/-2.40/-0.08/0.54 | 2.01 / 1.59 | 2.73 / 5.49 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | converged | 0.039 | 0.0288 | 4.6/2.5/1.8/0.5/3.9/5.6 | 1.95/0.63/-0.66/0.71/0.62/0.84 | 0.989 / 0.981 | 2.45 / 2.63 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | converged | 0.034 | 0.0306 | 1.0/2.8/2.5/3.6/1.7/3.0 | -0.46/1.31/-0.17/-2.40/-0.08/0.54 | 2.01 / 1.59 | 2.73 / 5.49 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | converged | 0.039 | 0.0288 | 4.6/2.5/1.8/0.5/3.9/5.6 | 1.95/0.63/-0.66/0.71/0.62/0.84 | 0.989 / 0.981 | 2.45 / 2.63 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | slow | 0.0654 | 0.0548 | 3.8/3.0/2.0/6.1/3.5/4.9 | 0.09/1.33/0.46/-2.50/0.26/0.54 | 1.19 / 1.67 | 3.12 / 7.8 | 0.646 / 0.576 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | converged | 0.0693 | 0.0327 | 6.2/3.2/2.3/0.6/3.2/4.7 | 1.70/0.97/0.12/0.61/0.05/0.54 | 1.03 / 0.9 | 3.93 / 3.74 | 0.638 / 0.622 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0619 | 0.0277 | 0.5/4.7/1.4/1.9/12.2/0.9 | -0.55/0.89/-0.98/0.01/2.43/-1.18 | 0.601 / 2.43 | 0.435 / 27.5 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | UNSTABLE | 0.0794 | 147 | 9.2/20.1/159.0/177.6/175.3/172.3 | -5.97/7.90/3.22/0.14/0.19/0.24 | 3.98 / 0.668 | 31.5 / 1.39e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | UNSTABLE | 0.15 | 33.2 | 23.1/29.8/29.2/12.2/30.9/179.9 | 8.47/8.92/9.06/1.09/-14.79/0.12 | 7.62 / 7.47 | 1.23e+03 / 2.31e+06 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | UNSTABLE | 0.0784 | 1.08 | 1.2/4.5/2.8/5.4/-/- | -1.73/2.78/1.12/-0.40/-/- | 2.12 / 2.86 | 4.08 / -4.74e+25 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | UNSTABLE | 0.0726 | 99.7 | 3.8/19.5/172.0/172.0/85.1/- | -1.79/4.70/2.34/0.66/-0.99/- | 2.36 / 7.44 | 38.7 / -4.9e+27 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | UNSTABLE | 0.0779 | 93.2 | 1.0/10.7/150.1/176.1/-/- | -1.63/2.37/-5.43/-0.23/-/- | 2.06 / 6.92 | 4.68 / -9.61e+90 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | UNSTABLE | - | 0.506 | -/-/-/-/-/- | -/-/-/-/-/- | - / 0.766 | - / 3.69e+19 | - / 0.634 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | UNSTABLE | 0.199 | 0.803 | 18.1/69.0/-/-/-/- | -7.51/14.08/-/-/-/- | 6.49 / 5.36 | 2.27e+04 / 2.2e+122 | 0.907 / 0.811 |

### tilt 1 deg, tuned, + physical thrust tilt


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | slow | 0.278 | 0.32 | 3.5/1.1/0.2/0.8/0.4/1.1 | 1.38/-0.49/0.37/-0.51/0.62/-1.25 | 1 / 0.946 | 0.809 / 0.577 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.313 | 0.243 | 3.5/10.2/0.4/5.9/0.0/4.6 | -3.32/3.59/-1.56/1.52/-1.96/2.13 | 2.32 / 1.77 | 3.79 / 3.59 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | slow | 0.276 | 0.294 | 3.0/4.5/2.1/7.5/8.5/2.4 | -1.01/-2.34/-1.62/-2.15/-3.64/2.12 | 1.26 / 2 | 11.4 / 12 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | UNSTABLE | 0.319 | 53.6 | 1.3/20.5/5.2/1.6/22.3/175.2 | -2.06/5.79/-1.26/-0.20/25.72/0.33 | 2.19 / 7.61 | 43.4 / 5.36e+06 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | slow | 0.276 | 0.294 | 3.0/4.5/2.1/7.5/8.5/2.4 | -1.01/-2.34/-1.62/-2.15/-3.64/2.12 | 1.26 / 2 | 11.4 / 12 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | UNSTABLE | 0.319 | 53.6 | 1.3/20.5/5.2/1.6/22.3/175.2 | -2.06/5.79/-1.26/-0.20/25.72/0.33 | 2.19 / 7.61 | 43.4 / 5.36e+06 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | oscillating | 0.333 | 1.38 | 0.1/2.1/5.7/8.8/4.4/4.5 | 0.11/-0.71/-1.04/-1.90/-0.36/-0.36 | 1.74 / 1.64 | 17.4 / 7.42e+03 | 0.668 / 0.964 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | UNSTABLE | 0.356 | 0.294 | 2.9/22.7/21.6/9.1/-/- | -2.43/6.01/2.10/-3.32/-/- | 2.56 / 4.48 | 47.3 / 2.74e+13 | 0.709 / 0.953 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | oscillating | 0.156 | 0.176 | 4.0/0.2/1.2/3.1/0.2/0.1 | 1.15/-0.12/-0.15/-1.82/-0.55/-0.83 | 0.812 / 1.19 | 0.538 / 0.482 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.193 | 0.128 | 3.1/0.7/1.1/2.2/1.2/3.1 | 0.88/-0.41/-0.50/0.39/-0.90/0.32 | 0.469 / 0.774 | 0.545 / 0.576 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.153 | 0.177 | 0.8/3.0/1.6/3.8/1.0/3.4 | -0.34/1.62/-0.12/-2.50/-0.30/0.59 | 1.94 / 1.67 | 2.98 / 5.86 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.194 | 0.133 | 4.4/3.3/1.5/0.9/4.2/5.2 | 1.73/0.71/-1.16/1.09/0.85/0.49 | 0.815 / 1.14 | 1.95 / 2.9 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.153 | 0.177 | 0.8/3.0/1.6/3.8/1.0/3.4 | -0.34/1.62/-0.12/-2.50/-0.30/0.59 | 1.94 / 1.67 | 2.98 / 5.86 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.194 | 0.133 | 4.4/3.3/1.5/0.9/4.2/5.2 | 1.73/0.71/-1.16/1.09/0.85/0.49 | 0.815 / 1.14 | 1.95 / 2.9 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | oscillating | 0.165 | 0.198 | 4.0/3.2/2.0/6.6/2.8/5.2 | 0.33/1.55/0.52/-2.55/-0.09/0.53 | 1.18 / 1.74 | 3.19 / 7.72 | 0.534 / 0.469 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.202 | 0.134 | 5.8/4.1/1.6/1.4/3.2/4.4 | 1.33/1.08/-0.28/0.90/0.08/0.17 | 0.84 / 1.03 | 3.61 / 3.95 | 0.511 / 0.506 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | oscillating | 0.308 | 0.295 | 0.9/4.8/2.2/3.6/2.3/0.9 | -0.49/0.37/-1.14/0.11/0.39/-0.66 | 0.612 / 1.77 | 0.453 / 1.8 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | UNSTABLE | 0.378 | 117 | 8.2/20.4/25.5/163.8/168.4/167.5 | -6.93/8.10/-22.62/-1.87/-0.69/-0.47 | 4.35 / 8.25 | 33.7 / 7.24e+07 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | oscillating | 0.296 | 0.299 | 9.4/26.0/1.6/8.2/9.9/4.5 | -3.63/5.74/-0.82/0.91/-5.53/0.90 | 3.17 / 2.59 | 148 / 52 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | UNSTABLE | 0.401 | 97.7 | 2.3/8.1/32.6/153.6/163.4/- | -1.62/2.51/17.73/3.34/1.09/- | 2.72 / 8.66 | 24.3 / 3.52e+110 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | oscillating | 0.294 | 0.299 | 11.2/26.3/1.2/4.6/11.8/7.2 | -4.29/6.06/-0.51/-0.09/-6.17/0.09 | 3.4 / 3.31 | 163 / 99.9 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | UNSTABLE | 0.399 | 33.7 | 2.6/16.9/13.8/13.2/69.9/168.0 | -1.49/4.79/3.76/0.97/20.44/1.43 | 3.04 / 9.24 | 46.9 / 2.27e+06 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | UNSTABLE | 0.394 | 0.32 | 25.7/13.5/0.8/13.4/-/- | -9.56/5.91/7.10/2.39/-/- | 4.45 / 4.45 | 308 / 6.13e+40 | 0.78 / 0.908 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | UNSTABLE | 0.491 | 1.84 | 19.5/25.9/31.4/23.9/15.9/3.8 | -8.79/8.98/5.76/2.55/2.60/-6.70 | 6.37 / 3.61 | 93.3 / 3.07e+04 | 0.528 / 1.18 |
