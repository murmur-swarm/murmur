## Convergence (converged/runs, median final RMS cm)

| condition | PD2 Kalman | PD3 compl. | PD3+RSL | PD4 all | PD5 CF avoid |
|---|---|---|---|---|---|
| ring_hold | 5/5 3.3 | 5/5 3.2 | – | 5/5 1.9 | 5/5 1.9 |
| ring_hold120 | – | 5/5 2.8 | – | 5/5 1.8 | 5/5 1.8 |
| ring_shrink | 2/5 5.2 | 3/5 4.9 | 5/5 2.0 | 5/5 2.0 | 5/5 2.0 |
| ring_swap | 3/5 4.9 (1 div) | 5/5 2.7 | – | 5/5 2.0 | 5/5 2.0 |
| ring_hold_loss5 | 4/5 4.2 | 4/5 3.9 | – | 5/5 2.6 | 5/5 2.6 |
| layers_hold | 3/5 3.7 (2 div) | 3/5 5.0 | 5/5 4.3 | 5/5 4.3 | 5/5 4.3 |
| layers_hold120 | – | 3/3 4.7 | – | 3/3 3.9 | 3/3 3.9 |
| layers_shrink | 0/5 6.1 (2 div) | 0/5 7.0 | 4/5 4.1 | 4/5 4.1 | 4/5 4.1 |
| layers_hold_loss5 | 3/5 4.4 (1 div) | 0/5 5.4 | 2/5 5.1 | 2/5 5.1 | 2/5 5.1 |
| ring12_hold | – | – | – | 5/5 2.4 | 5/5 2.4 |
| ring12_shrink06 | 0/1 div | 0/1 div | – | 3/3 2.3 | 3/3 2.3 |
| ring12_swap | – | – | – | 3/3 2.5 | 3/3 2.5 |
| layers12_hold | 0/1 div | 0/1 div | – | 3/3 4.6 | 3/3 4.6 |

## PD4 per condition

| condition | seeds | final RMS cm (min / median / max) | max RMS after start m | min separation m |
|---|---|---|---|---|
| ring_hold | 1,2,3,4,5 | 1.6 / 1.9 / 2.5 | 0.86 | 1.59 |
| ring_hold120 | 1,2,3,4,5 | 1.7 / 1.8 / 2.4 | 0.86 | 1.59 |
| ring_shrink | 1,2,3,4,5 | 1.5 / 2.0 / 2.1 | 2.32 | 1.23 |
| ring_swap | 1,2,3,4,5 | 1.9 / 2.0 / 2.4 | 1.21 | 0.77 |
| ring_hold_loss5 | 1,2,3,4,5 | 2.5 / 2.6 / 3.5 | 0.86 | 1.59 |
| layers_hold | 1,2,3,4,5 | 4.0 / 4.3 / 4.7 | 1.90 | 0.52 |
| layers_hold120 | 1,2,3 | 3.7 / 3.9 / 4.3 | 1.90 | 1.68 |
| layers_shrink | 1,2,3,4,5 | 4.0 / 4.1 / 5.2 | 1.90 | 0.52 |
| layers_hold_loss5 | 1,2,3,4,5 | 4.9 / 5.1 / 5.4 | 1.88 | 0.52 |
| ring12_hold | 1,2,3,4,5 | 2.1 / 2.4 / 2.4 | 1.79 | 0.33 |
| ring12_shrink06 | 1,2,3 | 2.2 / 2.3 / 2.3 | 3.43 | 0.33 |
| ring12_swap | 1,2,3 | 2.5 / 2.5 / 4.8 | 1.53 | 0.33 |
| layers12_hold | 1,2,3 | 4.5 / 4.6 / 4.7 | 1.99 | 0.83 |

## Determinism against earlier builds

24 PD4 runs reproduce an earlier run with the same configuration exactly (start/final/max RMS, min separation, last estimator log line); 0 differ.

## Hardware spacing 1.2 m (converged/runs, median final RMS, closest approach after start)

| condition | PD5 (start 6/8 s) | packed + cap | start 4.5 s | start 3 s |
|---|---|---|---|---|
| s12_ring6_hold | 5/5 2.4 cm, min sep 0.41 m | 3/3 2.4 cm, min sep 0.41 m | 5/5 1.9 cm, min sep 0.57 m | 5/5 2.3 cm, min sep 0.88 m |
| s12_ring6_shrink | 5/5 2.8 cm, min sep 0.31 m | 3/3 2.8 cm, min sep 0.31 m | – | 3/3 2.4 cm, min sep 0.39 m |
| s12_ring6_swap | 5/5 2.0 cm, min sep 0.28 m | 3/3 2.0 cm, min sep 0.31 m | – | 3/3 1.9 cm, min sep 0.33 m |
| s12_ring8_hold | 5/5 2.0 cm, min sep 0.20 m | – | – | 3/3 2.1 cm, min sep 0.94 m |
| s12_ring8_shrink | 5/5 2.7 cm, min sep 0.20 m | – | – | 3/3 2.4 cm, min sep 0.37 m |
| s12_ring8_swap | 5/5 2.1 cm, min sep 0.20 m | – | – | 3/3 2.1 cm, min sep 0.31 m |
| s12_ring10_hold | 5/5 2.0 cm, min sep 0.11 m | 3/3 2.0 cm, min sep 0.11 m | – | 3/3 2.0 cm, min sep 0.93 m |
| s12_ring10_shrink | 5/5 2.4 cm, min sep 0.11 m | 3/3 2.3 cm, min sep 0.11 m | – | 3/3 2.1 cm, min sep 0.36 m |
| s12_ring10_swap | 5/5 2.0 cm, min sep 0.11 m | 3/3 2.0 cm, min sep 0.11 m | – | 3/3 2.1 cm, min sep 0.30 m |
