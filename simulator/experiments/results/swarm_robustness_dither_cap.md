| configuration | converging (all / rungs 2-3 / rung 4) | formation RMS @60 s, converging, dither removed [m] | same, raw [m] | max rotation error 10-60 s [deg] | filter rotation std @60 s [deg] | NEES/dof rungs 1-3, 10-20 s / last 30 s | curvature-free NEES/dof rungs 1-3, 10-20 s / last 30 s | horizontal rel. bias error RMS, last 30 s (true RMS) [m/s^2] | bias NEES/dof, last 30 s | extra dither accel RMS [m/s^2] | max cap activations |
|---|---|---|---|---|---|---|---|---|---|---|---|
| cap 5 deg, A=1 cm, mid (0.5+0.04k Hz) | 18/24 / 10/12 / 2/6 | 0.0117-0.0289 | 0.0123-0.0319 | 2.5-178.5 | 0.31-5 | 0.58-3.6e+06 / 0.57-6.8e+08 | 0.48-2e+05 / 0.48-6.3e+04 | 0.0034-0.13 (0.037-0.06) | 0.77-1.2e+03 | 0.17-0.33 | 4406 |
| cap 5 deg, A=2 cm, mid (0.5+0.04k Hz) | 22/24 / 10/12 / 6/6 | 0.0117-0.0474 | 0.0178-0.053 | 0.6-178.9 | 0.28-4.5 | 0.44-4.4e+06 / 0.45-3.5e+08 | 0.39-2.1e+05 / 0.44-7.4e+04 | 0.003-0.25 (0.037-0.06) | 0.72-3.8e+03 | 0.34-0.65 | 1663 |
| cap 5 deg, A=2 cm, low (0.25+0.02k Hz) | 20/24 / 10/12 / 4/6 | 0.0116-0.035 | 0.0181-0.0524 | 1.6-180.0 | 0.29-4.8 | 0.51-3.8e+06 / 0.47-5.2e+08 | 0.42-2e+05 / 0.42-6.7e+04 | 0.0029-0.19 (0.037-0.06) | 0.72-1.9e+03 | 0.073-0.13 | 2318 |
| cap 5 deg, A=3 cm, low (0.25+0.02k Hz) | 24/24 / 12/12 / 6/6 | 0.0116-0.034 | 0.0205-0.0606 | 1.1-22.9 | 1.3-3.6 | 0.44-5.1e+02 / 0.48-4e+02 | 0.4-6.1 / 0.42-3.2 | 0.0029-0.0056 (0.037-0.06) | 0.72-1.7 | 0.11-0.19 | 749 |

### cap 5 deg, A=1 cm, mid (0.5+0.04k Hz)


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0193 | 0.0175 | 4.9/4.5/4.6/5.8/7.5/8.1 | -0.83/-0.80/-0.59/-0.51/-0.82/-0.58 | 1.05 / 0.531 | 10.2 / 26.3 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0163 | 0.0155 | 5.8/13.7/19.0/17.7/21.0/14.0 | -1.32/-1.43/-1.82/-1.46/-1.70/-0.76 | 1.42 / 1.34 | 136 / 1.27e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | UNSTABLE | 9.41 | 235 | 74.2/88.5/176.2/176.2/177.9/178.5 | -9.76/11.19/-0.24/-0.19/-0.07/-0.04 | 15.8 / 0.503 | 3.55e+06 / 6.75e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0195 | 0.014 | 0.5/7.1/2.6/5.7/3.2/4.8 | 0.24/1.26/0.49/0.49/0.18/-0.27 | 0.621 / 0.415 | 7.31 / 12.3 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | UNSTABLE | 9.41 | 235 | 74.2/88.5/176.2/176.2/177.9/178.5 | -9.76/11.19/-0.24/-0.19/-0.07/-0.04 | 15.8 / 0.503 | 3.55e+06 / 6.75e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0195 | 0.014 | 0.5/7.1/2.6/5.7/3.2/4.8 | 0.24/1.26/0.49/0.49/0.18/-0.27 | 0.621 / 0.415 | 7.31 / 12.3 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | slow | 0.525 | 0.107 | 3.6/0.2/0.7/2.6/0.0/0.2 | -3.23/-2.99/-1.36/-1.14/-0.61/0.50 | 3.59 / 0.726 | 9.45e+03 / 6.91e+03 | 1.17 / 1.06 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | slow | 0.042 | 0.0754 | 3.8/1.9/9.3/7.9/12.2/10.7 | -0.70/-0.46/-1.24/-1.20/-1.70/-1.09 | 0.737 / 1.21 | 26.1 / 925 | 1.04 / 1.17 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.014 | 0.0117 | 2.6/1.0/2.3/2.3/2.9/2.7 | -0.66/-0.15/0.16/0.12/-0.02/-0.02 | 0.383 / 0.18 | 0.713 / 1.08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0176 | 0.0131 | 2.3/1.1/2.5/1.1/2.2/1.5 | -0.68/-0.43/-0.49/-0.28/-0.60/-0.35 | 0.537 / 0.365 | 0.596 / 0.572 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | converged | 0.0164 | 0.015 | 5.7/0.4/3.9/3.2/5.0/5.0 | 0.78/0.13/0.15/0.05/0.11/0.12 | 0.603 / 0.228 | 4.08 / 7.85 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0205 | 0.016 | 4.2/6.5/1.8/0.9/4.1/0.5 | -0.65/0.35/-0.16/-0.25/-0.84/-0.32 | 0.464 / 0.491 | 3.25 / 4.3 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | converged | 0.0164 | 0.015 | 5.7/0.4/3.9/3.2/5.0/5.0 | 0.78/0.13/0.15/0.05/0.11/0.12 | 0.603 / 0.228 | 4.08 / 7.85 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0205 | 0.016 | 4.2/6.5/1.8/0.9/4.1/0.5 | -0.65/0.35/-0.16/-0.25/-0.84/-0.32 | 0.464 / 0.491 | 3.25 / 4.3 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | converged | 0.0636 | 0.0169 | 6.2/4.8/2.8/2.7/1.1/2.1 | -1.43/-0.81/-0.18/-0.08/0.02/-0.05 | 1.2 / 0.171 | 21.2 / 6.05 | 0.89 / 0.766 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.0317 | 0.0258 | 1.0/4.7/2.6/1.4/4.3/1.0 | 0.12/0.21/-0.05/-0.18/-0.71/-0.25 | 0.142 / 0.403 | 4.09 / 4.18 | 0.77 / 0.771 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0423 | 0.0173 | 6.6/11.2/16.2/12.4/9.5/0.9 | 0.99/0.81/0.60/0.17/-0.09/-0.80 | 1.02 / 0.404 | 39.7 / 140 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0655 | 0.0162 | 1.8/3.8/11.9/16.7/25.2/23.0 | -0.12/0.80/1.07/1.18/1.38/0.67 | 0.426 / 1.13 | 0.584 / 1.01e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | converged | 0.05 | 0.0167 | 0.6/0.9/0.6/12.2/15.3/7.6 | 0.10/0.02/-0.03/1.00/1.03/0.19 | 0.131 / 0.847 | 0.866 / 177 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | converged | 0.0615 | 0.0282 | 9.8/23.8/32.6/33.7/35.0/22.8 | 2.29/2.49/2.52/2.28/2.86/1.87 | 2.14 / 2.28 | 356 / 6.04e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | converged | 0.0503 | 0.0289 | 1.4/8.3/12.2/3.7/5.2/6.6 | -0.22/-0.86/-1.07/-0.20/-0.41/-0.61 | 0.819 / 0.436 | 16.4 / 11 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | converged | 0.059 | 0.024 | 11.6/23.0/35.4/35.7/31.1/20.2 | 2.42/2.53/2.63/2.36/2.51/1.51 | 2.26 / 2.21 | 351 / 5.85e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | slow | 0.252 | 0.132 | 0.6/0.7/6.8/4.2/1.4/1.4 | 1.44/2.50/2.72/1.41/0.87/0.43 | 2.13 / 1.32 | 798 / 4.79e+03 | 1.13 / 1.03 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | oscillating | 0.171 | 0.0831 | 1.5/1.1/4.5/13.7/18.3/16.5 | 1.36/0.66/0.39/0.84/0.87/0.25 | 1.19 / 0.669 | 123 / 230 | 0.886 / 0.926 |

### cap 5 deg, A=2 cm, mid (0.5+0.04k Hz)


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0165 | 0.0177 | 1.8/3.2/3.4/0.8/0.3/1.5 | -0.41/0.28/0.23/-0.10/-0.44/-0.33 | 0.256 / 0.282 | 0.442 / 0.768 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0167 | 0.0132 | 2.7/2.9/1.9/2.3/2.7/1.9 | -0.96/-0.64/-0.46/-0.55/-1.06/-0.41 | 0.74 / 0.423 | 1.69 / 0.663 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | UNSTABLE | 9.4 | 189 | 45.2/132.4/139.6/143.8/173.7/178.9 | -7.13/7.49/3.59/2.52/0.26/0.02 | 14.6 / 3.01 | 4.36e+06 / 3.53e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0218 | 0.0148 | 0.7/6.2/2.5/3.9/0.8/2.9 | -0.01/1.50/0.47/0.28/-0.24/-0.28 | 0.652 / 0.344 | 17 / 3.7 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | UNSTABLE | 9.4 | 189 | 45.2/132.4/139.6/143.8/173.7/178.9 | -7.13/7.49/3.59/2.52/0.26/0.02 | 14.6 / 3.01 | 4.36e+06 / 3.53e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0218 | 0.0148 | 0.7/6.2/2.5/3.9/0.8/2.9 | -0.01/1.50/0.47/0.28/-0.24/-0.28 | 0.652 / 0.344 | 17 / 3.7 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | oscillating | 0.246 | 0.0474 | 4.0/3.3/6.6/2.5/3.8/3.2 | -1.95/-1.09/-0.32/-0.11/-0.42/-0.29 | 1.74 / 0.273 | 563 / 7.43 | 1.2 / 0.929 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | converged | 0.0573 | 0.0345 | 1.0/4.6/0.8/0.8/3.1/3.0 | -0.16/0.33/-0.35/-0.38/-1.12/-0.51 | 0.365 / 0.483 | 7.94 / 12 | 0.944 / 0.825 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.014 | 0.0117 | 0.3/0.4/1.5/1.2/1.5/1.4 | -0.22/-0.12/-0.08/-0.02/-0.29/-0.13 | 0.112 / 0.215 | 0.556 / 0.559 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0178 | 0.0134 | 0.3/0.3/0.4/0.2/0.6/0.1 | -0.43/-0.26/-0.40/-0.13/-0.65/-0.25 | 0.349 / 0.311 | 0.512 / 0.502 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | converged | 0.0159 | 0.015 | 2.8/0.6/2.7/2.6/3.5/2.6 | 0.33/-0.08/-0.06/-0.04/-0.21/-0.13 | 0.256 / 0.257 | 1.22 / 3.25 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0203 | 0.0163 | 0.5/4.1/2.8/0.2/1.5/1.5 | 0.08/0.30/-0.12/-0.17/-0.77/-0.15 | 0.16 / 0.385 | 1.47 / 1.32 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | converged | 0.0159 | 0.015 | 2.8/0.6/2.7/2.6/3.5/2.6 | 0.33/-0.08/-0.06/-0.04/-0.21/-0.13 | 0.256 / 0.257 | 1.22 / 3.25 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0203 | 0.0163 | 0.5/4.1/2.8/0.2/1.5/1.5 | 0.08/0.30/-0.12/-0.17/-0.77/-0.15 | 0.16 / 0.385 | 1.47 / 1.32 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | converged | 0.0452 | 0.0168 | 2.2/1.4/3.2/1.0/2.7/2.4 | -0.75/-0.46/-0.13/-0.08/-0.24/-0.16 | 0.661 / 0.265 | 8.96 / 9.76 | 0.729 / 0.479 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | converged | 0.0245 | 0.0195 | 4.3/3.7/2.3/0.7/2.5/2.2 | 0.36/0.12/-0.17/-0.18/-0.78/-0.11 | 0.222 / 0.405 | 9.43 / 7.85 | 0.567 / 0.465 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.0422 | 0.0174 | 4.9/2.7/2.8/0.5/0.1/1.2 | 0.70/0.10/-0.33/-0.20/-0.23/-0.38 | 0.557 / 0.284 | 1.99 / 0.452 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0643 | 0.0162 | 0.2/7.1/6.8/4.7/6.9/2.4 | -0.03/1.21/0.42/0.46/0.37/-0.27 | 0.723 / 0.437 | 1.62 / 4.7 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | converged | 0.0528 | 0.0168 | 1.5/1.9/0.9/7.6/2.6/7.1 | -0.60/-0.18/-0.63/0.31/-0.17/-1.05 | 0.871 / 0.478 | 7.4 / 14.5 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0607 | 0.0188 | 6.4/11.9/12.0/17.2/24.7/14.0 | 1.85/1.57/1.13/1.77/2.21/1.08 | 1.5 / 1.52 | 24.2 / 753 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | converged | 0.0533 | 0.0293 | 1.5/0.9/2.3/6.2/1.0/7.8 | -0.52/-0.30/-0.79/0.15/-0.37/-1.12 | 0.978 / 0.51 | 16.4 / 8.87 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | converged | 0.0587 | 0.0211 | 6.7/14.7/14.2/18.9/24.2/13.3 | 2.02/1.80/1.28/1.78/2.15/1.03 | 1.77 / 1.5 | 59.1 / 777 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | converged | 0.0948 | 0.0343 | 0.5/5.0/2.9/9.4/9.3/4.1 | -0.03/0.00/-0.03/0.88/0.67/-0.60 | 0.272 / 0.644 | 5.48 / 79.5 | 0.979 / 0.732 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | converged | 0.0603 | 0.036 | 2.6/14.3/11.4/14.6/18.4/11.5 | 1.24/1.39/0.95/1.54/1.89/0.71 | 1.2 / 1.3 | 49.5 / 919 | 0.845 / 1.06 |

### cap 5 deg, A=2 cm, low (0.25+0.02k Hz)


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0165 | 0.0179 | 0.8/2.6/3.9/1.7/0.7/0.7 | -0.42/0.17/0.24/0.04/-0.02/-0.32 | 0.463 / 0.238 | 0.741 / 0.901 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.0167 | 0.013 | 4.5/5.3/4.7/4.6/4.6/2.8 | -1.02/-0.81/-0.47/-0.57/-0.17/-0.37 | 1.07 / 0.518 | 14.2 / 8.23 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | UNSTABLE | 9.62 | 216 | 70.0/95.4/155.8/152.7/173.2/180.0 | -9.53/10.52/2.23/1.46/0.23/-0.01 | 15.5 / 1.8 | 3.85e+06 / 5.21e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | converged | 0.0465 | 0.0192 | 12.2/23.9/26.7/18.8/19.6/13.7 | -2.01/-3.23/-2.73/-1.85/-1.90/-1.25 | 2.7 / 2.07 | 794 / 2.09e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | UNSTABLE | 9.62 | 216 | 70.0/95.4/155.8/152.7/173.2/180.0 | -9.53/10.52/2.23/1.46/0.23/-0.01 | 15.5 / 1.8 | 3.85e+06 / 5.21e+08 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | converged | 0.0465 | 0.0192 | 12.2/23.9/26.7/18.8/19.6/13.7 | -2.01/-3.23/-2.73/-1.85/-1.90/-1.25 | 2.7 / 2.07 | 794 / 2.09e+03 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | converged | 0.177 | 0.035 | 17.0/17.0/6.3/0.3/3.3/2.1 | -2.46/-1.48/-0.52/-0.03/0.08/0.01 | 1.57 / 0.243 | 172 / 5.94 | 1.06 / 1.05 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | slow | 0.0333 | 0.087 | 9.6/5.7/7.7/7.3/8.1/4.5 | -1.96/-1.09/-0.95/-0.95/-0.63/-0.56 | 1.45 / 0.961 | 47.9 / 296 | 0.89 / 1.03 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.014 | 0.0116 | 0.8/1.0/1.2/0.1/0.6/1.6 | -0.34/-0.00/0.09/-0.09/0.09/0.03 | 0.192 / 0.172 | 0.603 / 0.504 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0176 | 0.0129 | 1.9/1.6/0.3/0.7/0.3/1.0 | -0.64/-0.45/-0.17/-0.20/-0.07/-0.29 | 0.382 / 0.254 | 0.512 / 0.472 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.0161 | 0.0153 | 4.0/1.8/2.4/1.2/0.5/1.7 | 0.67/0.30/0.47/0.03/0.09/0.12 | 0.555 / 0.243 | 2.13 / 1.16 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.0202 | 0.0156 | 2.7/3.9/0.7/0.5/1.2/4.5 | -0.71/-0.79/-0.19/-0.21/-0.17/-0.54 | 0.537 / 0.356 | 3.44 / 1.93 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.0161 | 0.0153 | 4.0/1.8/2.4/1.2/0.5/1.7 | 0.67/0.30/0.47/0.03/0.09/0.12 | 0.555 / 0.243 | 2.13 / 1.16 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.0202 | 0.0156 | 2.7/3.9/0.7/0.5/1.2/4.5 | -0.71/-0.79/-0.19/-0.21/-0.17/-0.54 | 0.537 / 0.356 | 3.44 / 1.93 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | converged | 0.0344 | 0.018 | 0.3/0.2/0.3/0.3/1.8/1.3 | -0.59/-0.27/0.15/-0.06/0.03/0.08 | 0.524 / 0.203 | 2.3 / 1.88 | 0.934 / 0.744 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.0299 | 0.0191 | 0.4/3.5/0.7/0.9/0.7/3.9 | -0.60/-0.66/-0.19/-0.20/-0.07/-0.47 | 0.406 / 0.319 | 2.88 / 2.16 | 0.802 / 0.756 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.041 | 0.0178 | 3.8/1.6/1.3/4.4/3.8/2.8 | 1.01/-0.10/-0.42/-0.45/-0.15/-0.39 | 0.487 / 0.322 | 1.22 / 0.906 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0657 | 0.0154 | 0.9/5.6/4.7/7.4/9.5/5.3 | 0.23/0.88/0.60/0.61/0.62/-0.13 | 0.617 / 0.563 | 1.11 / 25.2 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | converged | 0.0494 | 0.0173 | 6.3/0.3/1.3/0.4/1.3/7.7 | 0.75/-0.06/-0.28/-0.21/-0.18/0.07 | 0.712 / 0.251 | 11.2 / 5.53 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0622 | 0.0181 | 7.1/9.2/13.0/21.2/17.7/11.8 | 1.98/1.44/1.55/1.87/1.43/1.04 | 1.7 / 1.66 | 35.8 / 642 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | converged | 0.0495 | 0.0291 | 4.2/3.3/5.1/6.8/6.2/2.7 | 0.33/-0.58/-0.77/-0.71/-0.57/-0.17 | 0.373 / 0.649 | 2.86 / 11.3 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | converged | 0.0604 | 0.0208 | 4.3/7.2/12.0/20.5/17.5/11.5 | 1.58/1.28/1.52/1.85/1.45/0.99 | 1.41 / 1.64 | 11.2 / 573 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | converged | 0.115 | 0.0314 | 3.8/5.2/5.2/5.1/2.9/4.9 | 0.67/-0.00/-0.07/-0.06/-0.12/-0.01 | 0.649 / 0.195 | 7.26 / 3.95 | 0.892 / 0.726 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | slow | 0.0735 | 0.132 | 4.6/7.8/7.5/8.0/6.6/4.9 | 1.10/2.00/1.72/1.87/1.36/0.81 | 1.25 / 1.55 | 33.8 / 738 | 0.974 / 1.05 |

### cap 5 deg, A=3 cm, low (0.25+0.02k Hz)


Rotation observability (WP2 step 2). Formation RMS with the known dither removed (= raw RMS without dither); rotation = best-fit common rotation of copy 0's estimate vs truth at 10/20/30/40/50/60 s; spin = best-fit angular rate of the TRUE formation about its centroid at the same times; NEES = swarm position/velocity NEES/dof 10-20 s / last 30 s; mismatch = |F_a+F_b|/|F| RMS 10-20 s / last 30 s:

| variant | v0 [m/s] | structure | rung | seed | verdict | RMS 10-20 s [m] | RMS_end [m] | rotation [deg] @10/20/30/40/50/60 s | spin [deg/s] @10/20/30/40/50/60 s | spin RMS early / late [deg/s] | NEES/dof early / late | mismatch early / late |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 1 | oscillating | 0.0166 | 0.0179 | 0.6/2.4/2.8/1.3/0.6/0.1 | -0.22/0.23/0.21/0.01/0.04/-0.23 | 0.285 / 0.254 | 0.443 / 0.58 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 1 noise-free | 2 | oscillating | 0.017 | 0.0125 | 3.0/2.6/2.3/2.4/2.1/1.4 | -0.79/-0.54/-0.24/-0.42/0.12/-0.32 | 0.762 / 0.399 | 2.14 / 1.28 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 1 | oscillating | 0.0254 | 0.0194 | 5.0/6.1/3.1/1.4/1.9/2.5 | -1.75/-1.14/-0.31/0.02/0.15/-0.01 | 1.8 / 0.263 | 72.9 / 1.32 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 2 +range noise | 2 | oscillating | 0.0228 | 0.0137 | 10.9/6.5/7.5/5.9/4.6/2.1 | -1.93/-1.22/-0.66/-0.69/0.02/-0.20 | 1.54 / 0.624 | 48.5 / 22.4 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 1 | oscillating | 0.0254 | 0.0194 | 5.0/6.1/3.1/1.4/1.9/2.5 | -1.75/-1.14/-0.31/0.02/0.15/-0.01 | 1.8 / 0.263 | 72.9 / 1.32 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 3 +baro noise | 2 | oscillating | 0.0228 | 0.0137 | 10.9/6.5/7.5/5.9/4.6/2.1 | -1.93/-1.22/-0.66/-0.69/0.02/-0.20 | 1.54 / 0.624 | 48.5 / 22.4 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 1 | oscillating | 0.053 | 0.034 | 1.9/1.0/3.8/5.2/0.0/0.2 | -0.91/-0.25/0.18/0.11/0.05/-0.15 | 0.575 / 0.309 | 4 / 3.19 | 1.18 / 0.956 |
| imu_dither_oc | 0.5 | hexagon_2d | 4 +loss/latency | 2 | converged | 0.0275 | 0.019 | 8.5/3.7/5.5/5.0/5.3/2.3 | -1.75/-0.84/-0.56/-0.65/0.04/-0.24 | 1.2 / 0.602 | 17.8 / 17.1 | 0.828 / 0.872 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 1 | converged | 0.0139 | 0.0116 | 0.1/0.9/0.8/0.1/0.5/1.3 | -0.12/-0.06/0.01/-0.10/0.19/0.02 | 0.117 / 0.24 | 0.578 / 0.5 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 1 noise-free | 2 | oscillating | 0.0177 | 0.0128 | 1.1/0.9/0.1/0.3/0.1/0.4 | -0.47/-0.39/-0.14/-0.17/0.07/-0.24 | 0.312 / 0.272 | 0.504 / 0.476 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 1 | oscillating | 0.0157 | 0.0151 | 3.0/1.5/1.4/1.2/1.0/1.3 | 0.69/0.18/0.25/-0.06/0.08/0.10 | 0.486 / 0.243 | 1.33 / 1.06 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 2 +range noise | 2 | oscillating | 0.02 | 0.0153 | 1.1/3.1/0.4/0.2/0.1/2.9 | -0.41/-0.67/-0.05/-0.15/0.05/-0.45 | 0.408 / 0.323 | 1.95 / 1.19 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 1 | oscillating | 0.0157 | 0.0151 | 3.0/1.5/1.4/1.2/1.0/1.3 | 0.69/0.18/0.25/-0.06/0.08/0.10 | 0.486 / 0.243 | 1.33 / 1.06 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 3 +baro noise | 2 | oscillating | 0.02 | 0.0153 | 1.1/3.1/0.4/0.2/0.1/2.9 | -0.41/-0.67/-0.05/-0.15/0.05/-0.45 | 0.408 / 0.323 | 1.95 / 1.19 | 0 / 0 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 1 | oscillating | 0.0295 | 0.0202 | 0.6/0.3/0.1/0.1/1.7/1.3 | -0.19/-0.19/0.11/-0.06/0.12/0.07 | 0.323 / 0.278 | 2.92 / 2.59 | 0.829 / 0.646 |
| imu_dither_oc | 0.5 | hexagram_2d | 4 +loss/latency | 2 | oscillating | 0.0304 | 0.017 | 0.1/3.0/0.1/0.3/0.2/2.5 | -0.48/-0.66/-0.13/-0.17/0.11/-0.40 | 0.392 / 0.331 | 3.47 / 2.78 | 0.754 / 0.644 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 1 | converged | 0.041 | 0.018 | 2.2/0.3/1.5/4.1/1.8/1.5 | 0.92/-0.31/-0.43/-0.40/0.03/-0.43 | 0.355 / 0.317 | 0.506 / 0.606 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 1 noise-free | 2 | oscillating | 0.0653 | 0.0154 | 0.4/4.8/1.9/3.6/3.2/2.3 | 0.46/0.78/0.37/0.38/0.34/-0.24 | 0.684 / 0.381 | 1.17 / 1.63 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 1 | converged | 0.0488 | 0.017 | 12.6/3.4/0.4/0.1/3.4/5.9 | 1.57/0.13/-0.26/-0.20/-0.08/-0.11 | 0.977 / 0.286 | 44.9 / 4.01 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 2 +range noise | 2 | oscillating | 0.0616 | 0.0165 | 5.5/5.6/6.5/11.2/4.8/4.1 | 1.89/1.07/0.94/1.09/0.57/0.28 | 1.39 / 0.906 | 10.5 / 36.9 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 1 | converged | 0.0651 | 0.0296 | 20.2/22.9/14.1/18.6/18.9/9.9 | 3.28/2.41/1.18/1.01/0.53/0.19 | 2.91 / 0.964 | 511 / 396 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 3 +baro noise | 2 | converged | 0.0598 | 0.0211 | 4.0/4.8/6.5/11.8/5.7/4.5 | 1.64/1.02/0.97/1.15/0.66/0.32 | 1.28 / 0.956 | 5.84 / 45.3 | 0 / 0 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 1 | converged | 0.1 | 0.0322 | 6.7/4.4/5.9/7.0/3.5/3.0 | 0.78/-0.40/-0.47/-0.43/-0.14/-0.19 | 0.565 / 0.439 | 32.7 / 3.25 | 0.89 / 0.825 |
| imu_dither_oc | 0.5 | pyramid_3d | 4 +loss/latency | 2 | converged | 0.0612 | 0.031 | 2.5/5.5/8.3/12.4/6.3/6.0 | 1.33/0.99/1.07/1.07/0.53/0.16 | 0.992 / 0.894 | 4.72 / 59.5 | 0.657 / 0.894 |
