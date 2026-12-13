import json, sys, collections, numpy as np
PAPER = {"srv1": {"recv": [96, 91, 88, 83, 78], "ranging": [82, 71, 64, 57, 50]},
         "srv2": {"recv": [96, 90, 86, 80, 76], "ranging": [95, 90, 85, 79, 74]}}
NS = (5, 10, 15, 20, 25)
rows = [json.loads(l) for l in open(sys.argv[1])]
keys = sorted({tuple((k, r[k]) for k in ("capture_probability", "rx_reenable_s") if k in r) for r in rows})
for key in keys:
    print("medium:", dict(key) or "default")
    g = collections.defaultdict(list)
    for r in rows:
        if tuple((k, r[k]) for k in ("capture_probability", "rx_reenable_s") if k in r) == key:
            g[(r["n"], r["version"])].append(r)
    for v in ("srv1std", "srv1", "srv1big", "srv2", "srv2big"):
        for i, n in enumerate(NS):
            R = g.get((n, v))
            if not R: continue
            f = lambda k: np.mean([r[k] for r in R]); sd = lambda k: np.std([r[k] for r in R])
            pv = PAPER["srv1" if v.startswith("srv1") else "srv2"]
            print(f"  {v:7s} N={n:2d} recv {100*f('recv'):5.1f}±{100*sd('recv'):.1f} (paper~{pv['recv'][i]})  ranging {100*f('ranging'):5.1f}±{100*sd('ranging'):.1f} (paper~{pv['ranging'][i]})  comp {100*f('comp_share'):4.1f}%  per-pair {f('per_pair_hz'):4.1f} Hz  err {f('err_mean_cm'):+.1f}±{f('err_std_cm'):.1f} cm  bytes {f('frame_bytes'):.0f}")
