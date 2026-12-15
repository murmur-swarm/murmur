"""Summaries of the Tier B runs (Dec 14, 2026).
usage: python3 tierB_summary.py TIERB_DIR MURMUR_REPO
  TIERB_DIR/b1/<cell>/s<seed>.jsonl  (vehicle_sweep rows, Python, tilt0 and controls)
  TIERB_DIR/b23.jsonl                 (tierB_m.py rows)
Writes TIERB_DIR/summary_b1.txt and TIERB_DIR/summary_b23.txt and prints both."""
import glob
import json
import math
import os
import statistics as st
import sys

D, REPO = sys.argv[1], sys.argv[2]


def load(p):
    return [json.loads(l) for l in open(p) if l.strip()]


def q(xs):
    xs = sorted(xs)
    if not xs:
        return "--"
    if len(xs) < 4:
        return f"{st.median(xs):.1f} [{xs[0]:.1f}-{xs[-1]:.1f}]"
    qs = st.quantiles(xs, n=4)
    return f"{st.median(xs):.1f} [{qs[0]:.1f}-{qs[2]:.1f}]"


def cell_stats(rows):
    ok = [r for r in rows if r.get("final_rms_m") is not None and not r.get("diverged")
          and math.isfinite(r["final_rms_m"])]
    conv = sum(bool(r.get("converged")) for r in rows)
    div = sum(bool(r.get("diverged")) for r in rows)
    err = sum("error" in r or str(r.get("failure", "")).startswith(("Error", "Exception")) for r in rows)
    return conv, len(rows), div, q([100 * r["final_rms_m"] for r in ok]), err


out = []
# ------------------------------------------------------------------ B1
b1 = os.path.join(D, "b1")
if os.path.isdir(b1):
    out.append("B1: Python without the tilt (attitude) error vs the paper preset (E1v3), 10 seeds")
    out.append("cell                      | tilt0: conv  med [IQR] cm  div | E1v3 paper: conv  med [IQR] cm  div")
    ctrl = []
    for cell in sorted(os.listdir(b1)):
        rows = [r for f in glob.glob(os.path.join(b1, cell, "*.jsonl")) for r in load(f)]
        if not rows:
            continue
        name = cell.replace("_tilt0", "").replace("_ctrl", "")
        ref = os.path.join(REPO, "simulator/experiments/results/e1v3", name + ".jsonl")
        refrows = load(ref) if os.path.exists(ref) else []
        if cell.endswith("_ctrl"):
            bys = {r["seed"]: r for r in refrows}
            for r in rows:
                e = bys.get(r["seed"])
                if e is None or float(e["duration_s"]) != float(r["duration_s"]):
                    continue
                same = abs(e["final_rms_m"] - r["final_rms_m"]) < 1e-6
                ctrl.append(f"  control {name} seed {r['seed']}: rerun {r['final_rms_m']:.6f} m, "
                            f"E1v3 {e['final_rms_m']:.6f} m -> {'same (<1 um)' if same else 'DIFFERENT'}")
            continue
        c, n, dv, med, err = cell_stats(rows)
        rc, rn, rdv, rmed, _ = cell_stats(refrows) if refrows else (0, 0, 0, "--", 0)
        out.append(f"{name:25s} | {c:2d}/{n:<2d} {med:>18s} {dv:2d} | {rc:2d}/{rn:<2d} {rmed:>18s} {rdv:2d}"
                   + (f"  ({err} runs with errors)" if err else ""))
    out.append("Controls (paper preset rerun with the same runner; must equal the published E1v3 rows):")
    out += ctrl or ["  none found"]
    open(os.path.join(D, "summary_b1.txt"), "w").write("\n".join(out) + "\n")
    print("\n".join(out))

# ------------------------------------------------------------------ B2/B3
p = os.path.join(D, "b23.jsonl")
if os.path.exists(p):
    rows = load(p)
    errs = [r for r in rows if "error" in r]
    rows = [r for r in rows if "error" not in r]
    o = ["", "B2/B3: firmware-model ablation (hold 60 s, 3-m ring, known start, 10 seeds)",
         "L = physical link model off (5-cm Gaussian noise), U = immediate update, I = ideal inertial sharing,",
         "0 = without the preset's 0.5 % base loss; M_h = Murmur's schedule in the 4z engine",
         "variant  N   loss | conv  median [IQR] cm  div"]
    order = ["M", "M-I", "M-U", "M-L", "M-LU", "M-LUI", "M-LUI0", "M_h"]
    for loss in sorted({r["loss"] for r in rows}):
        for n in sorted({int(r["structure"].split(":")[1]) for r in rows}):
            for v in order:
                G = [r for r in rows if r["tierB"] == v and r["loss"] == loss and r["structure"] == f"ring:{n}"]
                if not G:
                    continue
                c, m, dv, med, _ = cell_stats(G)
                o.append(f"{v:8s} {n:2d} {100 * loss:4.0f}% | {c:2d}/{m:<2d} {med:>18s} {dv:2d}")
            o.append("")
    # reproducibility against the published 4z campaign
    ref = os.path.join(REPO, "baselines/srv-baseline/results/ieee4z/campaign/campaign_4z.jsonl")
    if os.path.exists(ref):
        pub = {}
        for r in load(ref):
            if r["exp"] in ("A", "B") and r["variant"] in ("murmur", "murmur-host"):
                pub[("M" if r["variant"] == "murmur" else "M_h", r["structure"], float(r["loss"]), r["seed"])] = r
        same = diff = 0
        maxd = 0.0
        ex = []
        for r in rows:
            k = (r["tierB"], r["structure"], float(r["loss"]), r["seed"])
            if k in pub and float(pub[k]["duration"]) == float(r["duration"]):
                d = abs(pub[k]["final_rms_m"] - r["final_rms_m"])
                if d < 1e-6:
                    same += 1
                    maxd = max(maxd, d)
                else:
                    diff += 1
                    ex.append(f"  {k}: rerun {r['final_rms_m']} vs published {pub[k]['final_rms_m']}")
        o.append(f"Reproduction of published campaign_4z rows (M, M_h): {same} equal to < 1 um (largest difference {maxd:.1e} m), {diff} different")
        o += ex[:10]
    if errs:
        o.append(f"{len(errs)} runs failed, e.g. {errs[0].get('tierB')} {errs[0].get('structure')}: {errs[0]['error']}")
    open(os.path.join(D, "summary_b23.txt"), "w").write("\n".join(o) + "\n")
    print("\n".join(o))
