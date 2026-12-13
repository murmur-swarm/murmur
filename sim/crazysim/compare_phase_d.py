#!/usr/bin/env python3
"""Compare Phase D CrazySim campaigns (PD2, PD3, PD3+RSL, PD4).

Usage: python3 compare_phase_d.py [--pd4 PATH] [--md OUT.md]

Conditions are keyed by the check name without the seed suffix and the
leading campaign letter (e.g. "ring_hold_loss5"), so differently lettered
campaigns line up. Converged = final RMS formation error < 5 cm (the
campaign's own 'converged' flag). Diverged = final RMS > 0.5 m.
The determinism section compares runs that share (check, n, seconds, seed)
between PD4 and the earlier single-fix campaigns.
"""
import argparse, json, re, statistics as st
from pathlib import Path

HERE = Path(__file__).resolve().parent / "results"
CAMPAIGNS = [
    ("PD2 Kalman", HERE / "phase_d_sitl_pd2.jsonl"),
    ("PD3 compl.", HERE / "phase_d_sitl_pd3.jsonl"),
    ("PD3+RSL", HERE / "phase_d_sitl_pd3_rsl.jsonl"),
    ("PD4 all", HERE / "phase_d_sitl_pd4.jsonl"),
    ("PD5 CF avoid", HERE / "phase_d_sitl_pd5.jsonl"),
]
ORDER = ["ring_hold", "ring_hold120", "ring_shrink", "ring_swap", "ring_hold_loss5",
         "layers_hold", "layers_hold120", "layers_shrink", "layers_hold_loss5",
         "ring12_hold", "ring12_shrink06", "ring12_swap", "layers12_hold"]


def cond(r):
    name = r["check"].split("/")[-1]
    name = re.sub(r"_seed\d+(_rerun)?$", "", name)
    name = re.sub(r"^[a-z]_", "", name)
    if r["n"] == 12 and "12" not in name:
        name = name.replace("ring_", "ring12_").replace("layers_", "layers12_")
    return name


def load(path):
    rows = {}
    if not path.exists():
        return rows
    for line in open(path):
        r = json.loads(line)
        if r["check"].split("/")[-1].startswith("dump_"):
            continue
        rows[(cond(r), r["seed"])] = r  # later reruns replace earlier ones
    return rows


def cell(rs):
    if not rs:
        return "–"
    ok = sum(r["converged"] for r in rs)
    fin = [100 * r["final_rms_m"] for r in rs]
    div = sum(r["final_rms_m"] > 0.5 for r in rs)
    med = st.median(fin)
    s = f"{ok}/{len(rs)} {med:.1f}" if med < 100 else f"{ok}/{len(rs)} div"
    if div and med < 100:
        s += f" ({div} div)"
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pd4", type=Path)
    ap.add_argument("--md", type=Path)
    a = ap.parse_args()
    camps = [(n, a.pd4 if (a.pd4 and n.startswith("PD4")) else p) for n, p in CAMPAIGNS]
    camps = [(n, p) for n, p in camps if p.exists()]
    data = {n: load(p) for n, p in camps}
    conds = [c for c in ORDER if any(k[0] == c for d in data.values() for k in d)]
    out = ["## Convergence (converged/runs, median final RMS cm)", "",
           "| condition | " + " | ".join(n for n, _ in camps) + " |",
           "|---|" + "---|" * len(camps)]
    for c in conds:
        out.append(f"| {c} | " + " | ".join(
            cell([r for k, r in sorted(d.items()) if k[0] == c]) for d in data.values()) + " |")

    pd4 = data[[n for n, _ in camps if n.startswith("PD4")][0]]
    out += ["", "## PD4 per condition", "",
            "| condition | seeds | final RMS cm (min / median / max) | max RMS after start m | min separation m |",
            "|---|---|---|---|---|"]
    for c in conds:
        rs = [r for k, r in sorted(pd4.items()) if k[0] == c]
        if not rs:
            continue
        f = [100 * r["final_rms_m"] for r in rs]
        out.append(f"| {c} | {','.join(str(r['seed']) for r in rs)} | "
                   f"{min(f):.1f} / {st.median(f):.1f} / {max(f):.1f} | "
                   f"{max(r['max_rms_after_start_m'] for r in rs):.2f} | "
                   f"{min(r['min_separation_m'] for r in rs):.2f} |")

    # determinism: identical configuration in an earlier campaign?
    fields = ["start_rms_m", "final_rms_m", "max_rms_after_start_m", "min_separation_m", "last_est_node1"]
    earlier = {}
    for n in ("PD3+RSL",):
        earlier.update({k: (n, r) for k, r in data[n].items()})
    for line in open(HERE / "phase_d_sitl_n12_speedref.jsonl"):
        r = json.loads(line)
        earlier[(cond(r), r["seed"])] = ("n12_speedref", r)
    same = diff = 0
    notes = []
    for k, r in sorted(pd4.items()):
        if k not in earlier:
            continue
        src, e = earlier[k]
        if e["seconds"] != r["seconds"]:
            continue
        bad = [f for f in fields if e.get(f) != r.get(f)]
        if bad:
            diff += 1
            notes.append(f"- {k[0]} seed {k[1]} vs {src}: differs in {', '.join(bad)}")
        else:
            same += 1
    out += ["", "## Determinism against earlier builds",
            f"", f"{same} PD4 runs reproduce an earlier run with the same configuration exactly "
                 f"(start/final/max RMS, min separation, last estimator log line); {diff} differ."] + notes
    # hardware spacing 1.2 m: PD5 (full covariance) vs packed covariance + margin cap
    # (pk_) vs guidance start 3 s / 4.5 s (st3_ / st4.5_)
    def load_tagged(path, prefix):
        rows = {}
        if not path.exists():
            return rows
        for line in open(path):
            r = json.loads(line)
            name = r["check"].split("/")[-1]
            if not name.startswith(prefix + "s12_"):
                continue
            name = re.sub(r"_seed\d+$", "", name[len(prefix):])
            rows.setdefault(name, []).append(r)
        return rows
    s12 = [("PD5 (start 6/8 s)", load_tagged(HERE / "phase_d_sitl_pd5.jsonl", "")),
           ("packed + cap", load_tagged(HERE / "phase_e_sitl_pk.jsonl", "pk_")),
           ("start 4.5 s", load_tagged(HERE / "phase_e_sitl_start.jsonl", "st4.5_")),
           ("start 3 s", load_tagged(HERE / "phase_e_sitl_start.jsonl", "st3_"))]
    names = sorted({k for _, d in s12 for k in d}, key=lambda k: (int(re.search(r"ring(\d+)", k).group(1)), k))
    if names:
        def cell12(rs):
            if not rs:
                return "–"
            f = [100 * r["final_rms_m"] for r in rs]
            return (f"{sum(r['converged'] for r in rs)}/{len(rs)} {st.median(f):.1f} cm, "
                    f"min sep {min(r['min_separation_m'] for r in rs):.2f} m")
        out += ["", "## Hardware spacing 1.2 m (converged/runs, median final RMS, closest approach after start)", "",
                "| condition | " + " | ".join(n for n, _ in s12) + " |", "|---|" + "---|" * len(s12)]
        for k in names:
            out.append(f"| {k} | " + " | ".join(cell12(d.get(k, [])) for _, d in s12) + " |")
    text = "\n".join(out)
    print(text)
    if a.md:
        a.md.write_text(text + "\n")


if __name__ == "__main__":
    main()
