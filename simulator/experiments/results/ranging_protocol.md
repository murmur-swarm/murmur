# WP3 step 1: swarm loop on the frame-level ranging protocol

Formations: hexagon_2d, pyramid_3d. Configuration: WP2 step-6 recommendation (swarm EKF, dither 2 cm at 0.25 + 0.02k Hz, OC updates, 5 deg rotation cap, Gauss-Markov tilt states, k_p/k_v/k_i = 4/4/2, mean tilt feedforward, speed limit relative to the formation), physical tilt 0.5 deg, rungs 2, 3, seeds 1, 2, 3, 60 s. Converging: final formation RMS (dither removed) <= 5 cm. Ranges are applied when their REPORT arrives (no time tags; review item R4).

| setting | update rate N=5/6/12 [Hz] | converging (hexagon / hexagram / pyramid) | diverged | final formation RMS, dither removed: median (range) [cm] | steady offset last 30 s [cm] |
|---|---|---|---|---|---|
| ideal 10 Hz | 10 / 10 / 10 | 10/12 (4/6 / 6/6) | 0 | 3.8 (2.1-7.2) | 4.1-6.8 |
| firmware | 9.1 / 7.6 / 2.8 | 7/12 (2/6 / 5/6) | 1 | 4.7 (2.3-7.7) | 4.1-5.9 |
| anchored | 24.1 / 19.8 / 7.3 | 12/12 (6/6 / 6/6) | 0 | 3.6 (1.4-4.4) | 3.2-4.4 |
| firmware + 5% loss | 9.1 / 7.6 / 2.8 | 2/12 (0/6 / 2/6) | 0 | 7.7 (3.4-21.7) | 7.0-48.8 |
| anchored + 5% loss | 24.1 / 19.8 / 7.3 | 2/12 (0/6 / 2/6) | 0 | 6.2 (3.6-32.8) | 4.4-13.9 |

60 runs, 13.0 min wall time.
