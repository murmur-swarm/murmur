import json, sys, collections
import numpy as np
rows = [json.loads(l) for l in open(sys.argv[1])]
g = collections.defaultdict(list)
for r in rows:
    g[(r["speed"], r["n"], r["protocol"])].append(r)
cols = [("cycle_ms", "cycle ms", 1), ("own_rate_hz", "own pair Hz", 1), ("all_pairs_frac", "pairs known", 100), ("aoi_own_ms", "AoI own ms", 1),
        ("aoi_all_ms", "AoI all ms", 1), ("err_label_cm", "err@label cm", 1), ("err_use_cm", "err@use cm", 1),
        ("airtime_frac", "airtime %", 100), ("frame_loss", "frame loss %", 100)]
for sp in sorted({k[0] for k in g}):
    print(f"\n=== speed {sp} m/s ===")
    print(f"{'N':>3} {'protocol':18} " + " ".join(f"{c[1]:>13}" for c in cols))
    for n in sorted({k[1] for k in g}):
        for p in ("murmur", "4z-o2m-shared", "4z-o2m-local", "4z-pairwise-shared", "4z-pairwise-local", "srv2"):
            R = g.get((sp, n, p))
            if not R: continue
            vals = []
            for key, _, scale in cols:
                x = [r[key] for r in R if r[key] is not None]
                vals.append(f"{np.mean(x) * scale:13.1f}" if x else f"{'-':>13}")
            print(f"{n:>3} {p:18} " + " ".join(vals))
