"""Summary tables of experiments/campaign_4z.py: python3 experiments/summ_campaign_4z.py OUT/campaign_4z.jsonl"""
import collections
import json
import math
import sys

import numpy as np

rows = [json.loads(l) for l in open(sys.argv[1]) if l.strip()]
err = [r for r in rows if "error" in r]
rows = [r for r in rows if "error" not in r]
if err:
    print(f"{len(err)} runs failed, e.g. {err[0]['variant']} {err[0]['structure']}: {err[0]['error']}\n")

ORDER = ["murmur", "murmur-imuideal", "murmur-host", "4z-o2m-shared", "4z-o2m-shared-ho", "4z-pairwise-shared",
         "4z-o2m-local"]
order = lambda v: ORDER.index(v) if v in ORDER else 99
N = lambda st: int(st.split(":")[1])


def fin(x):
    return x is not None and isinstance(x, (int, float)) and math.isfinite(x) and abs(x) < 1e4


def med(R, k, scale=1.0, fmt="{:.1f}"):
    x = [r[k] * scale for r in R if fin(r.get(k))]
    if not x:
        return "-"
    return fmt.format(np.median(x)) + f" [{fmt.format(np.min(x))}-{fmt.format(np.max(x))}]"


def closed(exp, title, extra=()):
    R = [r for r in rows if r["exp"] == exp]
    if not R:
        return
    print(f"\n=== {exp}: {title} ===")
    g = collections.defaultdict(list)
    for r in R:
        g[(r["scenario"], float(r["loss"]), N(r["structure"]), r["variant"])].append(r)
    hdr = f"{'scen':6} {'loss':>5} {'N':>3} {'variant':20} {'conv':>6} {'div':>4} {'final cm, med [min-max]':>26} {'rot deg':>18} {'coll':>4}"
    for k, _, _ in extra:
        hdr += f" {k:>18}"
    print(hdr)
    for (sc, loss, n, v), G in sorted(g.items(), key=lambda kv: (kv[0][0], kv[0][1], kv[0][2], order(kv[0][3]))):
        conv = sum(bool(r.get("converged")) for r in G)
        div = sum(bool(r.get("diverged")) for r in G)
        coll = sum((r.get("collisions") or 0) > 0 for r in G)
        line = (f"{sc:6} {loss:5.2f} {n:3d} {v:20} {conv:>3}/{len(G):<2} {div:4d} {med(G, 'final_rms_m', 100):>26} "
                f"{med(G, 'final_frame_angle_deg'):>18} {coll:4d}")
        for _, k, sc_ in extra:
            line += f" {med(G, k, sc_):>18}"
        print(line)


closed("A", "hold, 60 s")
closed("B", "frame loss, hold 60 s")
closed("C", "drone 1 (controller / reference) lands at 40 s of 120 s, member timeout 1 s",
       extra=(("min sep m", "min_separation_m", 1.0),))
closed("C2", "drone 3 (4z controller / murmur-host beacon sender) lands at 40 s of 120 s, member timeout 1 s",
       extra=(("min sep m", "min_separation_m", 1.0),))
closed("D", "swap / shrink at 20 s of 100 s", extra=(("max rot deg", "frame_angle_max_deg", 1.0),
                                                     ("min sep m", "min_separation_m", 1.0)))
closed("E", "Murmur with ideal inertial sharing, hold 60 s")

P = [r for r in rows if r["exp"] == "P"]
if P:
    print("\n=== P: protocol level, 1 m/s, 3 seeds, 20 s ===")
    print(f"{'N':>3} {'loss':>5} {'variant':20} {'cycle ms':>9} {'pair Hz':>8} {'known %':>8} {'AoI own ms':>11} {'err@use cm':>11}")
    g = collections.defaultdict(list)
    for r in P:
        g[(N(r["structure"]), float(r["loss"]), r["variant"])].append(r)
    for (n, loss, v), G in sorted(g.items(), key=lambda kv: (kv[0][0], kv[0][1], order(kv[0][2]))):
        m = lambda k, s=1.0: np.mean([r[k] for r in G]) * s
        print(f"{n:3d} {loss:5.2f} {v:20} {m('cycle_ms'):9.1f} {m('own_rate_hz'):8.2f} {m('all_pairs_frac', 100):8.1f} "
              f"{m('aoi_own_ms'):11.1f} {m('err_use_cm'):11.1f}")
