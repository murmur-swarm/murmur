"""Reproduce SRv2 paper Table I / Fig. 11: A hovers, B moves at 1 m/s back and forth
between 1.0 and 2.5 m; A period 100 ms, B 50 ms. Statistics at A of (ground truth - range)
for regular and compensatory distances, split into moving away / moving close.
Ground truth = true distance when the range is computed."""
import json, sys
import numpy as np
from srbaseline.medium import SwarmRangingMedium, MediumConfig

LIBS = {"srv1": "build/srv1-p20-ext1024/libswarm_ranging.so", "srv2": "build/srv2-p20-ext1024/libswarm_ranging.so"}
D0, D1, V = 1.0, 2.5, 1.0
L = D1 - D0

def x_b(t):
    ph = (V * t) % (2 * L)
    return D0 + (ph if ph < L else 2 * L - ph)

def positions(t):
    return np.array([[0.0, 0, 0], [x_b(t), 0, 0]])

def run(version, seed, pa=0.100, pb=0.050, duration=60.0):
    m = SwarmRangingMedium(LIBS[version], 2, positions, MediumConfig(seed=seed, capture_probability=0.7))
    s = m.run(duration, period_override={1: pa, 2: pb})
    m.close()
    out = {}
    for e in s.events:
        if e.node != 1:
            continue
        gt = abs(x_b(e.t))
        moving_away = x_b(e.t + 1e-3) > x_b(e.t)
        # skip turnarounds (within 0.1 m of the ends)
        if gt < D0 + 0.1 or gt > D1 - 0.1:
            continue
        key = ("away" if moving_away else "close", "regular" if e.source == 1 else "compensatory")
        out.setdefault(key, []).append((gt - e.distance_m) * 100)
    return out

if __name__ == "__main__":
    for v in ("srv1", "srv2"):
        agg = {}
        for seed in (1, 2, 3, 4, 5):
            for k, vals in run(v, seed).items():
                agg.setdefault(k, []).extend(vals)
        for k in sorted(agg):
            a = np.array(agg[k])
            print(f"{v} {k[0]:5s} {k[1]:12s} n={len(a):5d} mean {a.mean():+6.2f} cm  std {a.std():5.2f} cm")
