"""Reproduce SRv2 paper Fig. 13: static dense swarm, periods uniform in 40-80 ms,
reception rate and ranging rate vs number of drones, SRv1 vs SRv2.
Rates are per directed pair: received / sent and ranges / sent."""
import json, sys
import numpy as np
from srbaseline.medium import SwarmRangingMedium, MediumConfig, effective_ranges

LIBS = {"srv1": "build/srv1-p40-ext/libswarm_ranging.so",      # SRv1 with 256-byte frames (as SRv2)
        "srv1std": "build/srv1-p40/libswarm_ranging.so",       # SRv1 as shipped (127-byte frames)
        "srv1big": "build/srv1-p40-ext1024/libswarm_ranging.so",  # SRv1, 1024-byte frames (all neighbours fit)
        "srv2": "build/srv2-p40/libswarm_ranging.so",
        "srv2big": "build/srv2-p40-ext1024/libswarm_ranging.so"}

def run(version, n, seed, duration=30.0, **cfgkw):
    rng = np.random.default_rng(1000 + seed)
    P = np.column_stack([rng.uniform(0, 4, n), rng.uniform(0, 4, n), np.zeros(n)])  # 4x4 m floor
    m = SwarmRangingMedium(LIBS[version], n, lambda t: P, MediumConfig(seed=seed, **cfgkw))
    s = m.run(duration)
    m.close()
    pairs = s.sent[1:].sum() * (n - 1)
    err = np.array([e.distance_m - e.true_m for e in s.events])
    eff = sum(effective_ranges(s.events, i, j) for i in range(1, n + 1) for j in range(1, n + 1) if i != j)
    return dict(effective=eff / pairs, version=version, n=n, seed=seed, recv=s.received[1:, 1:].sum() / pairs,
                ranging=s.ranges[1:, 1:].sum() / pairs, comp_share=s.ranges_comp.sum() / max(s.ranges.sum(), 1),
                per_pair_hz=s.ranges[1:, 1:].sum() / (n * (n - 1) * duration),
                err_mean_cm=float(np.mean(err) * 100), err_std_cm=float(np.std(err) * 100),
                err_p99_cm=float(np.percentile(np.abs(err), 99) * 100), frame_bytes=float(np.mean(s.frame_bytes)), **cfgkw)

if __name__ == "__main__":
    # argv: out.jsonl seeds versions(comma) Ns(comma) [key=value medium options]
    out = open(sys.argv[1], "a")
    seeds = int(sys.argv[2])
    versions = sys.argv[3].split(",")
    ns = [int(x) for x in sys.argv[4].split(",")]
    kw = {k: float(v) for k, v in (a.split("=") for a in sys.argv[5:])}
    for n in ns:
        for v in versions:
            for seed in range(1, seeds + 1):
                out.write(json.dumps(run(v, n, seed, **kw)) + "\n"); out.flush()
