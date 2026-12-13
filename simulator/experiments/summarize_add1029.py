"""Summary tables of the additional experiments of Oct 29, 2026 (RS1-RS8, LI, LH).

    python -m simulator.experiments.summarize_add1029 <results dir> <out.md> [<crazysim lh campaign.jsonl>]

<results dir> holds one folder per experiment (RS1, RS2, ...), each with
<cell>__s<a>-<b>.jsonl files (one per 5-seed job); cells are merged.
Also writes <out>.json with the numbers behind every table row.
"""
from __future__ import annotations

import glob
import json
import math
import os
import sys
from collections import defaultdict

import numpy as np

from simulator.experiments.campaign import wilson


def load(folder: str) -> dict[str, list[dict]]:
    cells: dict[str, list[dict]] = defaultdict(list)
    for path in sorted(glob.glob(os.path.join(folder, "*.jsonl"))):
        cell = os.path.basename(path).split("__s")[0].replace(".jsonl", "")
        seen = set()
        for line in open(path, encoding="utf-8"):
            line = line.strip()
            if not line:
                continue
            row = json.loads(line)
            key = row.get("seed")
            if key in seen:
                continue
            seen.add(key)
            cells[cell].append(row)
    return dict(cells)


def q(values, scale=1.0, fmt="{:.1f}"):
    v = np.asarray([x for x in values if x is not None and np.isfinite(x)], float) * scale
    if v.size == 0:
        return "–"
    return f"{fmt.format(np.median(v))} [{fmt.format(np.percentile(v, 25))}–{fmt.format(np.percentile(v, 75))}]"


def ci(k, n):
    lo, hi = wilson(k, n)
    return f"{k}/{n} ({100 * lo:.0f}–{100 * hi:.0f} %)"


def angle_err(r):
    a, c = r.get("alpha_true_deg"), r.get("alpha_chosen_deg")
    if a is None or c is None:
        return None
    return abs((c - a + 180.0) % 360.0 - 180.0)


def rs_table(cells: dict, title: str, *, start_cols: bool, heading_cols: bool = False) -> tuple[str, list]:
    head = ["cell", "runs", "converged (95 % CI)", "final RMS cm, all runs", "final RMS cm, converged",
            "collisions (runs)", "min sep pre-start m", "min sep guided m", "frame angle final deg",
            "rel.-position error final cm"]
    if start_cols:
        head += ["mirror correct", "rotation error deg"]
    if heading_cols:
        head += ["heading error max deg"]
    lines = [f"### {title}", "", "| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    data = []
    for cell in sorted(cells):
        rows = cells[cell]
        n = len(rows)
        conv = sum(bool(r.get("converged")) for r in rows)
        coll = sum(1 for r in rows if (r.get("collisions") or 0) > 0)
        rms_all = [r.get("final_rms_m") for r in rows]
        rms_conv = [r.get("final_rms_m") for r in rows if r.get("converged")]
        pre = [r.get("min_sep_prestart_m") for r in rows if r.get("min_sep_prestart_m") is not None]
        post = [r.get("min_sep_guided_m") for r in rows if r.get("min_sep_guided_m") is not None]
        cols = [cell, str(n), ci(conv, n), q(rms_all, 100), q(rms_conv, 100), f"{coll}",
                f"{np.min(pre):.2f}" if pre else "–", f"{np.min(post):.2f}" if post else "–",
                q([r.get("final_frame_angle_deg") for r in rows]),
                q([r.get("final_relpos_rms_m") for r in rows], 100)]
        entry = dict(cell=cell, runs=n, converged=conv, collisions_runs=coll,
                     final_rms_median_cm=float(np.median([x for x in rms_all if x is not None and np.isfinite(x)]) * 100)
                     if any(x is not None and np.isfinite(x) for x in rms_all) else None,
                     min_sep_prestart_m=float(np.min(pre)) if pre else None,
                     min_sep_guided_m=float(np.min(post)) if post else None)
        if start_cols:
            mir = [r for r in rows if r.get("mirror_true") is not None and r.get("mirror_chosen") is not None]
            ok = sum(1 for r in mir if r["mirror_true"] == r["mirror_chosen"])
            cols += [f"{ok}/{len(mir)}" if mir else "–", q([angle_err(r) for r in rows])]
            entry.update(mirror_correct=ok, mirror_runs=len(mir))
        if heading_cols:
            cols += [q([r.get("heading_err_max_abs_deg") for r in rows])]
        lines.append("| " + " | ".join(cols) + " |")
        data.append(entry)
    return "\n".join(lines) + "\n", data


def li_table(cells: dict) -> tuple[str, list]:
    head = ["cell", "runs", "formation error m, last 60 s", "estimate error m, last 60 s", "formation error at 60 s m",
            "at 300 s m", "max m"]
    lines = ["### LI: Li-style per-pair filter + leader-follower (300 s)", "", "| " + " | ".join(head) + " |",
             "|" + "---|" * len(head)]
    data = []
    for cell in sorted(cells):
        rows = cells[cell]
        cols = [cell, str(len(rows)), q([r.get("formation_err_last60_m") for r in rows], 1, "{:.2f}"),
                q([r.get("estimate_err_last60_m") for r in rows], 1, "{:.2f}"),
                q([r.get("formation_err_at_60s_m") for r in rows], 1, "{:.2f}"),
                q([r.get("formation_err_at_300s_m") for r in rows], 1, "{:.2f}"),
                q([r.get("formation_err_max_m") for r in rows], 1, "{:.2f}")]
        lines.append("| " + " | ".join(cols) + " |")
        data.append(dict(cell=cell, runs=len(rows),
                         formation_err_last60_median_m=float(np.median([r["formation_err_last60_m"] for r in rows]))))
    return "\n".join(lines) + "\n", data


def lh_table(path: str) -> tuple[str, list]:
    rows = [json.loads(l) for l in open(path, encoding="utf-8") if l.strip()]
    cells = defaultdict(list)
    for r in rows:
        tag = r.get("tag") or str(r.get("check", "")).split("/")[-1]
        cells[tag.rsplit("_seed", 1)[0]].append(r)
    keys = sorted({k for r in rows for k in r})
    head = ["cell (CrazySim, firmware in the loop, 300 s hold)", "runs", "converged", "final RMS cm",
            "max RMS after start cm", "min separation m"]
    lines = ["### LH: CrazySim long hover, dither on/off", "", "| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    data = []
    for cell in sorted(cells):
        rs = cells[cell]
        conv = sum(bool(r.get("converged")) for r in rs)
        seps = [r.get("min_separation_m") for r in rs if r.get("min_separation_m") is not None]
        lines.append(f"| {cell} | {len(rs)} | {ci(conv, len(rs))} | {q([r.get('final_rms_m') for r in rs], 100)} | "
                     f"{q([r.get('max_rms_after_start_m') for r in rs], 100)} | {(f'{min(seps):.2f}' if seps else '–')} |")
        data.append(dict(cell=cell, runs=len(rs), converged=conv,
                         final_rms_median_cm=float(np.median([r['final_rms_m'] for r in rs])) * 100))
    lines.append("")
    lines.append(f"(row keys: {', '.join(keys)})")
    return "\n".join(lines) + "\n", data


TITLES = {
    "RS1": ("RS1: random start, aligned headings (3 s dither-only window, 90 s)", True, False),
    "RS2": ("RS2: random start, window length (bank + shared assignment)", True, False),
    "RS3": ("RS3: heading misalignment without heading states (known start, 120 s)", False, False),
    "RS4": ("RS4: heading misalignment with heading states (known start, 3 s pre-start, 120 s)", False, True),
    "RS5": ("RS5: heading drift over 300 s", False, True),
    "RS6": ("RS6: random start and random headings (bank + heading states, 90 s)", True, True),
    "RS7": ("RS7: long static hover, dither on/off (known start, 300 s)", False, False),
    "RS8": ("RS8: drop-out of drone 2 at 40 s (120 s)", False, False),
}


def main() -> None:
    folder, out = sys.argv[1], sys.argv[2]
    lh = sys.argv[3] if len(sys.argv) > 3 else None
    parts = ["# Additional experiments (Oct 29, 2026)", "",
             "Python simulator, paper preset (Crazyflie reference configuration). Converged = final "
             "formation RMS <= 5 cm (median over the last 20 % of the run). Frame angle = rotation of copy 0's "
             "estimate relative to the true formation; rel.-position error = RMS error of the estimated relative "
             "position vectors (copy 0). Final values: median over the last 20 % of the run.", ""]
    numbers = {}
    for exp, (title, start_cols, heading_cols) in TITLES.items():
        path = os.path.join(folder, exp)
        if not os.path.isdir(path):
            continue
        cells = load(path)
        if not cells:
            continue
        text, data = rs_table(cells, title, start_cols=start_cols, heading_cols=heading_cols)
        parts.append(text)
        numbers[exp] = data
    li = os.path.join(folder, "LI")
    if os.path.isdir(li) and load(li):
        text, data = li_table(load(li))
        parts.append(text)
        numbers["LI"] = data
    if lh and os.path.exists(lh):
        text, data = lh_table(lh)
        parts.append(text)
        numbers["LH"] = data
    with open(out, "w", encoding="utf-8") as fh:
        fh.write("\n".join(parts))
    with open(os.path.splitext(out)[0] + ".json", "w", encoding="utf-8") as fh:
        json.dump(numbers, fh, indent=1)
    print("\n".join(parts))


if __name__ == "__main__":
    main()
