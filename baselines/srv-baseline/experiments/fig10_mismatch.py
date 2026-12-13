"""Reproduce SRv2 paper Fig. 10: two drones, A fixed 100 ms, B 100 -> 20 ms.
Counts at A (as in the paper): receptions from B, distances to B, rate = ranges / receptions.
Mismatch degree M = P_A / P_B."""
import json, sys
import numpy as np
from srbaseline.medium import SwarmRangingMedium, MediumConfig, effective_ranges

LIBS = {"srv1": "build/srv1-p20-ext1024/libswarm_ranging.so", "srv2": "build/srv2-p20-ext1024/libswarm_ranging.so"}
P = np.array([[0.0, 0, 0], [1.5, 0, 0]])

def run(version, pb, seed, duration=60.0):
    m = SwarmRangingMedium(LIBS[version], 2, lambda t: P, MediumConfig(seed=seed, capture_probability=0.7))
    s = m.run(duration, period_override={1: 0.100, 2: pb})
    m.close()
    rec, rng, comp = int(s.received[1, 2]), int(s.ranges[1, 2]), int(s.ranges_comp[1, 2])
    err = [e.distance_m - e.true_m for e in s.events if e.node == 1]
    eff = effective_ranges(s.events, 1, 2)
    return dict(effective_A=eff, eff_rate=eff / max(rec, 1), version=version, pb_ms=pb * 1000, M=0.1 / pb, seed=seed, recv_A=rec, ranges_A=rng, comp_A=comp,
                sent_A=int(s.sent[1]), rate=rng / max(rec, 1), ranges_per_s=rng / duration,
                err_std_cm=float(np.std(err) * 100) if err else None)

if __name__ == "__main__":
    out = open(sys.argv[1], "w")
    for v in ("srv1", "srv2"):
        for pb in (0.100, 0.080, 0.060, 0.050, 0.040, 0.033, 0.025, 0.020):
            for seed in (1, 2, 3):
                out.write(json.dumps(run(v, pb, seed)) + "\n")
