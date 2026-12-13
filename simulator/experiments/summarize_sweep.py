"""Summarise vehicle_sweep JSONL files: one row per (structure, scenario).

    python -m simulator.experiments.summarize_sweep RESULTS_DIR_OR_FILES... [--md OUT.md]

Converged = the run's own flag (final RMS < 5 cm); rates with 95 % Wilson
intervals; final RMS median and interquartile range in cm.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics as st
from collections import defaultdict
from pathlib import Path


def wilson(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
    if n == 0:
        return (0.0, 1.0)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def n_of(structure: str) -> int:
    return int(structure.split(":")[1]) if ":" in structure else 0


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="+", type=Path)
    ap.add_argument("--md", type=Path)
    a = ap.parse_args()
    files = [f for p in a.paths for f in (sorted(p.glob("*.jsonl")) if p.is_dir() else [p])]
    groups = defaultdict(dict)
    for f in files:
        for line in open(f, encoding="utf-8"):
            r = json.loads(line)
            key = (r.get("tag"), r["structure"], r["scenario"])
            groups[key][r["seed"]] = r          # a rerun of a seed replaces it
    out = ["| tag | structure | scenario | runs | converged (95 % CI) | final RMS cm median [IQR] | "
           "diverged | collisions | min sep m | failures |",
           "|---|---|---|---|---|---|---|---|---|---|"]
    for (tag, s, sc) in sorted(groups, key=lambda k: (k[0] or "", k[1].split(":")[0], n_of(k[1]), k[2])):
        rs = list(groups[(tag, s, sc)].values())
        ok = [r for r in rs if not r.get("failure")]
        k = sum(bool(r.get("converged")) for r in ok)
        lo, hi = wilson(k, len(rs))
        fin = sorted(100 * r["final_rms_m"] for r in ok if r.get("final_rms_m") is not None)
        if fin:
            q = st.quantiles(fin, n=4) if len(fin) > 1 else [fin[0]] * 3
            fs = f"{st.median(fin):.1f} [{q[0]:.1f}–{q[2]:.1f}]"
        else:
            fs = "–"
        div = sum(bool(r.get("diverged")) for r in ok)
        col = sum(int(r.get("collisions") or 0) for r in ok)
        seps = [r["min_separation_m"] for r in ok if r.get("min_separation_m") is not None]
        fails = len(rs) - len(ok)
        out.append(f"| {tag} | {s} | {sc} | {len(rs)} | {k}/{len(rs)} ({100*lo:.0f}–{100*hi:.0f} %) | {fs} | "
                   f"{div} | {col} | {min(seps):.2f} | {fails} |" if seps else
                   f"| {tag} | {s} | {sc} | {len(rs)} | {k}/{len(rs)} | {fs} | {div} | {col} | – | {fails} |")
    text = "\n".join(out)
    print(text)
    if a.md:
        a.md.write_text(text + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
