import json, sys, collections
import numpy as np
import warnings
warnings.simplefilter('ignore')
rows = [json.loads(l) for l in open(sys.argv[1]) if l.strip()]
g = collections.defaultdict(list)
for r in rows:
    g[(r.get("scenario", "hold"), r["structure"], r["variant"])].append(r)
print(f"{'scenario':8} {'structure':10} {'variant':12} {'n':>3} {'converged':>10} {'diverged':>9} {'median cm':>10} {'IQR cm':>14} {'rot deg':>8} {'collisions':>11}")
for (sc, st, v), R in sorted(g.items(), key=lambda kv: (kv[0][0], int(kv[0][1].split(":")[1]) if ":" in kv[0][1] else 0, kv[0][2])):
    rms = np.array([r["final_rms_m"] * 100 for r in R if r.get("final_rms_m") is not None])
    ok = rms[np.isfinite(rms) & (rms < 1e4)]
    rot = [r["final_frame_angle_deg"] for r in R if r.get("final_frame_angle_deg") is not None]
    rot = [x for x in rot if np.isfinite(x)]
    if len(ok) == 0:
        ok = np.array([np.nan])
    if not rot:
        rot = [np.nan]
    print(f"{sc:8} {st:10} {v:12} {len(R):3d} {sum(bool(r['converged']) for r in R):>6}/{len(R):<3} {sum(bool(r['diverged']) for r in R):>9} "
          f"{np.median(ok):10.1f} [{np.percentile(ok,25):5.1f},{np.percentile(ok,75):6.1f}] {np.median(rot):8.1f} "
          f"{sum((r.get('collisions') or 0) > 0 for r in R):>11}")
