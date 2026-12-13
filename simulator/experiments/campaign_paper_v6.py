"""Figures data, tables and numbers of the final campaign F (v6) for the paper.

Reads results/campaign_v6/F.jsonl and, where present, the re-run rows of
results/campaign_v6_fix/F.jsonl (same run ids; they replace the originals:
F6 silent drone and F4 spacing 8 m after the hold-course fix, 2026-10-21).

Writes into the paper directory:
  Figures/data/campaign_size_ring.dat, campaign_size_layers.dat
                                     F1, median / IQR / converged per structure
  Figures/data/campaign_rate.dat     F1 + F2, error versus per-pair update rate
  Figures/data/campaign_loss.dat     F1 (0 %) + F3, error and copy divergence
  Tables/campaign_link.tex           F4 physical link
  Tables/campaign_sensors.tex        F5 sensor and ranging realism
  Tables/campaign_safety.tex         F6 conflict scenarios
  Tables/campaign_ablation.tex       F7 baseline + F8 ablation
  campaign_numbers.json              every number quoted in the text

Usage:
    python -m simulator.experiments.campaign_paper_v6 --paper <paper dir>
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

RESULTS = Path(__file__).resolve().parent / "results"


def load_rows(results: Path = RESULTS) -> dict[str, list[dict]]:
    rows: dict[str, dict] = {}
    for path in (results / "campaign_v6" / "F.jsonl", results / "campaign_v6_fix" / "F.jsonl"):
        if not path.exists():
            continue
        for line in path.read_text(encoding="utf-8").splitlines():
            if line.strip():
                row = json.loads(line)
                rows[row["run_id"]] = row          # the fix file comes last and replaces
    by_label: dict[str, list[dict]] = {}
    for row in rows.values():
        by_label.setdefault(row["label"], []).append(row)
    return by_label


def _rms_cm(row: dict) -> float:
    value = row.get("final_rms_m")
    if value is None or not math.isfinite(value) or row.get("diverged"):
        return math.inf
    return 100.0 * value


def stats(rows: list[dict]) -> dict:
    rms = np.asarray([_rms_cm(r) for r in rows], dtype=float)
    finite = rms[np.isfinite(rms)]
    q1, med, q3 = (np.percentile(rms, [25, 50, 75], method="linear") if np.all(np.isfinite(rms))
                   else (_inf_pct(rms, 25), _inf_pct(rms, 50), _inf_pct(rms, 75)))
    nees = [r["nees_per_dof_median"] for r in rows if r.get("nees_per_dof_median") is not None]
    ttf = [r["time_to_failure_s"] for r in rows if r.get("time_to_failure_s") is not None]
    return dict(
        runs=len(rows),
        converged=int(sum(bool(r["converged"]) for r in rows)),
        diverged=int(sum(bool(r["diverged"]) for r in rows)),
        rms_median=float(med), rms_q1=float(q1), rms_q3=float(q3),
        rms_max_finite=float(finite.max()) if finite.size else math.inf,
        collisions=int(sum(r["collisions"] for r in rows)),
        collision_runs=int(sum(r["collisions"] > 0 for r in rows)),
        collisions_intact=int(sum((r.get("collisions_intact") or 0) for r in rows)),
        min_sep_median=float(np.median([r["min_separation_m"] for r in rows])),
        min_sep_min=float(min(r["min_separation_m"] for r in rows)),
        near_misses=int(sum(r["near_misses"] for r in rows)),
        rate_hz=float(np.median([r.get("update_rate_hz") or 0.0 for r in rows])),
        divergence_median_cm=float(np.median([100.0 * r["copy_divergence_max_m"] for r in rows])),
        nees_median=float(np.median(nees)) if nees else None,
        time_to_failure_median_s=float(np.median(ttf)) if ttf else None,
        time_to_failure_range_s=[float(min(ttf)), float(max(ttf))] if ttf else None,
        link_loss_median=float(np.median([r.get("link_loss_ratio") or 0.0 for r in rows])),
        link_min_margin_median_db=(float(np.median([r["link_min_margin_db"] for r in rows
                                                     if r.get("link_min_margin_db") is not None]))
                                   if any(r.get("link_min_margin_db") is not None for r in rows) else None),
        ranging_ratio_median=float(np.median([r.get("ranging_ratio") or 0.0 for r in rows])),
    )


def _inf_pct(values: np.ndarray, q: float) -> float:
    ordered = np.sort(values)
    k = (len(ordered) - 1) * q / 100.0
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    if not math.isfinite(ordered[hi]):
        return math.inf
    return float(ordered[lo] + (ordered[hi] - ordered[lo]) * (k - lo))


def fmt(value: float, digits: int = 1) -> str:
    if value is None:
        return "--"
    if not math.isfinite(value):
        return "div."
    return f"{value:.{digits}f}"


def conv(s: dict) -> str:
    return f"{s['converged']}/{s['runs']}"


PLOT_TOP_CM = 12.0   # error bars of runs beyond the plot (diverged) are drawn to the top


def _errm(s: dict) -> float:
    return max(0.0, s["rms_median"] - s["rms_q1"])


def _errp(s: dict) -> float:
    top = min(s["rms_q3"], PLOT_TOP_CM) if math.isfinite(s["rms_q3"]) else PLOT_TOP_CM
    return max(0.0, top - s["rms_median"])


def write_data(paper: Path, by: dict[str, list[dict]], numbers: dict) -> None:
    data = paper / "Figures" / "data"
    data.mkdir(parents=True, exist_ok=True)
    # F1 size: one file per formation family (pgfplots reads them directly)
    header = "N rms q1 q3 errm errp conv_pct"
    families: dict[str, list[str]] = {"ring": [header], "layers": [header]}
    for structure in ("ring:3", "ring:4", "ring:5", "ring:6", "ring:8", "ring:10", "ring:12",
                      "layers:6", "layers:12"):
        s = stats(by[f"F1 size | {structure}"])
        numbers[f"F1 {structure}"] = s
        family, n = structure.split(":")
        families[family].append(f"{n} {s['rms_median']:.3f} {s['rms_q1']:.3f} {s['rms_q3']:.3f} "
                                f"{_errm(s):.3f} {_errp(s):.3f} {100 * s['converged'] / s['runs']:.0f}")
    for family, lines in families.items():
        (data / f"campaign_size_{family}.dat").write_text("\n".join(lines) + "\n", encoding="utf-8")
    # rate: one row per N, columns per timing (F1 anchored + F2)
    timings = (("anchored", "F1 size | ring:{n}"),
               ("radio08", "F2 timing | ring:{n} radio 6.8M/128 turnaround 0.8 ms"),
               ("radio05", "F2 timing | ring:{n} radio 6.8M/128 turnaround 0.5 ms"),
               ("firmware", "F2 timing | ring:{n} firmware"))
    lines = ["N " + " ".join(f"rate_{t} rms_{t} errm_{t} errp_{t}" for t, _ in timings)]
    for n in (6, 10, 12):
        cells = [str(n)]
        for timing, label in timings:
            s = stats(by[label.format(n=n)])
            numbers[f"F2 N={n} {timing}"] = s
            cells += [f"{s['rate_hz']:.2f}", f"{s['rms_median']:.3f}", f"{_errm(s):.3f}", f"{_errp(s):.3f}"]
        lines.append(" ".join(cells))
    (data / "campaign_rate.dat").write_text("\n".join(lines) + "\n", encoding="utf-8")
    # loss
    lines = ["loss_pct rms4 rms6 rms10 rms12 div4 div6 div10 div12"]
    for loss in (0.0, 0.01, 0.02, 0.05, 0.10, 0.20):
        rms, div = [], []
        for n in (4, 6, 10, 12):
            label = f"F1 size | ring:{n}" if loss == 0.0 else f"F3 loss | ring:{n} {loss:g}"
            s = stats(by[label])
            numbers[f"F3 N={n} loss {loss:g}"] = s
            rms.append(s["rms_median"])
            div.append(s["divergence_median_cm"])
        lines.append(f"{100 * loss:g} " + " ".join(f"{v:.3f}" for v in rms) + " "
                     + " ".join(f"{v:.2f}" for v in div))
    (data / "campaign_loss.dat").write_text("\n".join(lines) + "\n", encoding="utf-8")


HEADER = "% Generated by simulator/experiments/campaign_paper_v6.py from campaign F (do not edit).\n"


def table_link(by, numbers) -> str:
    radios = [("6m8_p128", "6.8M, 128"), ("6m8_p512", "6.8M, 512"),
              ("850k_p1024", "850k, 1024"), ("110k_p1024", "110k, 1024")]
    rows = []
    for key, name in radios:
        cells = [name]
        for n in (6, 12):
            s3 = stats(by[f"F4 link | ring:{n} {key} spacing 3 m"])
            s8 = stats(by[f"F4 link | ring:{n} {key} spacing 8 m"])
            numbers[f"F4 N={n} {key} 3m"] = s3
            numbers[f"F4 N={n} {key} 8m"] = s8
            cells += [fmt(s3["rate_hz"], 1), fmt(s3["rms_median"]), fmt(s8["rms_median"])]
            if n == 12:
                cells.append(fmt(100 * s8["link_loss_median"], 1))
        rows.append(" & ".join(cells) + r" \\")
    return HEADER + r"""\begin{table}[t]
\centering
\caption{Physical Link (F4): Per-Pair Update Rate [Hz], Median Final Formation \ac{RMSE} [cm] at 3~m and 8~m Spacing, and Median Link-Limited Frame Loss [\%] at 8~m ($N=12$; below 0.5\% for $N=6$)}
\label{tab:campaign_link}
\footnotesize
\setlength{\tabcolsep}{3pt}
\begin{tabular}{lccccccc}
\toprule
 & \multicolumn{3}{c}{$N=6$} & \multicolumn{4}{c}{$N=12$} \\
\cmidrule(lr){2-4}\cmidrule(lr){5-8}
Radio setting & Rate & 3 m & 8 m & Rate & 3 m & 8 m & Loss \\
\midrule
""" + "\n".join(rows) + r"""
\bottomrule
\end{tabular}
\end{table}
"""


def table_sensors(by, numbers) -> str:
    conditions = [
        ("link nominal", r"Link model, nominal"),
        ("link, APS011 bias corrected", r"\quad bias corrected"),
        ("link, noise floor 5 cm", r"\quad noise floor 5 cm"),
        ("link, antenna delay residual 5 cm", r"\quad antenna delay 5 cm"),
        ("link, tilt 0 deg", r"\quad tilt error $0^\circ$"),
        ("link, tilt 1 deg", r"\quad tilt error $1^\circ$"),
        ("link, manoeuvre tilt coupling 0.3", r"\quad maneuver tilt 0.3"),
    ]
    rows = []
    for key, name in conditions:
        cells = [name]
        for n in (6, 10):
            s = stats(by[f"F5 sensors | ring:{n} {key}"])
            numbers[f"F5 N={n} {key}"] = s
            cells += [conv(s), f"{fmt(s['rms_median'])} [{fmt(s['rms_q1'])}, {fmt(s['rms_q3'])}]"]
        rows.append(" & ".join(cells) + r" \\")
    return HEADER + r"""\begin{table}[t]
\centering
\caption{Sensor and Ranging Realism (F5, Physical Link at 6.8~Mb/s, 3~m Spacing): Converged Runs and Final Formation \ac{RMSE} [cm], Median [IQR]}
\label{tab:campaign_sensors}
\footnotesize
\setlength{\tabcolsep}{2pt}
\begin{tabular}{lcccc}
\toprule
 & \multicolumn{2}{c}{$N=6$} & \multicolumn{2}{c}{$N=10$} \\
\cmidrule(lr){2-3}\cmidrule(lr){4-5}
Condition & Conv. & \ac{RMSE} & Conv. & \ac{RMSE} \\
\midrule
""" + "\n".join(rows) + r"""
\bottomrule
\end{tabular}
\end{table}
"""


def table_safety(by, numbers) -> str:
    scenarios = [("swap", "Swap of neighbors"), ("squeeze 0.9 m", "Squeeze to 0.9 m"),
                 ("shrink x0.5", r"Shrink $\times 0.5$"), ("drone 2 silent 20-25 s", "Drone 2 silent 5 s")]
    rows = []
    for structure, title in (("ring:6", "$N=6$ ring"), ("ring:10", "$N=10$ ring"),
                             ("ring:12", "$N=12$ ring"), ("layers:12", "$N=12$ two layers")):
        rows.append(r"\multicolumn{5}{l}{\emph{" + title + r"}} \\")
        for key, name in scenarios:
            s = stats(by[f"F6 safety | {structure} {key}"])
            numbers[f"F6 {structure} {key}"] = s
            rows.append(f"{name} & {s['collision_runs']}/{s['runs']} & {fmt(s['min_sep_median'], 2)} "
                        f"& {conv(s)} & {fmt(s['rms_median'])}" + r" \\")
    return HEADER + r"""\begin{table}[t]
\centering
\caption{Conflict Scenarios (F6): Runs With a Collision, Median Minimum Center Separation [m], Converged Runs, and Median Final Formation \ac{RMSE} [cm]}
\label{tab:campaign_safety}
\footnotesize
\setlength{\tabcolsep}{3pt}
\begin{tabular}{lcccc}
\toprule
Scenario & Coll. & Min.\ sep. & Conv. & \ac{RMSE} \\
\midrule
""" + "\n".join(rows) + r"""
\bottomrule
\end{tabular}
\end{table}
"""


def table_ablation(by, numbers) -> str:
    entries = [
        ("v6 full", "Full system, hold", None),
        ("full, swap", "Full system, swap", "swap"),
        ("- braking, swap", r"\quad without braking condition, swap", "swap"),
        ("full, 5% loss", r"Full system, 5\% loss", None),
        ("- readiness fix (v5 gate), 5% loss", r"\quad command only after all ranges, 5\% loss", None),
        ("- tilt states/feedforward", r"Without tilt feedforward", None),
        ("- OC", r"Without \acs{OC} update", None),
        ("- dither", "Without dither and \\acs{OC}", None),
    ]
    rows = []
    for key, name, _ in entries:
        cells = [name]
        for n in (6, 10):
            label_key = key.replace(", 5% loss", "") if key.startswith("- readiness") else key
            s = stats(by[f"F8 ablation | ring:{n} {label_key}"])
            numbers[f"F8 N={n} {key}"] = s
            extra = f" ({s['collision_runs']})" if s["collision_runs"] else ""
            cells += [conv(s), fmt(s["rms_median"]) + extra]
        rows.append(" & ".join(cells) + r" \\")
    rows.append(r"\midrule")
    for key, name in (("swarm EKF", r"Swarm \ac{EKF}, ideal 10 Hz"), ("per-pair EKF", r"Per-pair \acp{EKF}, ideal 10 Hz")):
        cells = [name]
        for n in (6, 10):
            s = stats(by[f"F7 baseline | ring:{n} {key}"])
            numbers[f"F7 N={n} {key}"] = s
            extra = f" ({s['collision_runs']})" if s["collision_runs"] else ""
            cells += [conv(s), fmt(s["rms_median"]) + extra]
        rows.append(" & ".join(cells) + r" \\")
    return HEADER + r"""\begin{table}[t]
\centering
\caption{Ablation (F8) and Baseline (F7): Converged Runs and Median Final Formation \ac{RMSE} [cm]; Runs With a Collision in Parentheses}
\label{tab:campaign_ablation}
\footnotesize
\setlength{\tabcolsep}{2.5pt}
\begin{tabular}{lcccc}
\toprule
 & \multicolumn{2}{c}{$N=6$} & \multicolumn{2}{c}{$N=10$} \\
\cmidrule(lr){2-3}\cmidrule(lr){4-5}
Configuration & Conv. & \ac{RMSE} & Conv. & \ac{RMSE} \\
\midrule
""" + "\n".join(rows) + r"""
\bottomrule
\end{tabular}
\end{table}
"""


def totals(by: dict[str, list[dict]]) -> dict:
    rows = [r for rs in by.values() for r in rs]
    def group(prefix):
        return [r for r in rows if r["label"].startswith(prefix)]
    nominal = [r for r in rows if not r["label"].startswith(("F7", "F8"))]
    return dict(
        runs=len(rows),
        collisions=int(sum(r["collisions"] for r in rows)),
        collision_runs=int(sum(r["collisions"] > 0 for r in rows)),
        collisions_baseline=int(sum(r["collisions"] for r in group("F7"))),
        collisions_ablation=int(sum(r["collisions"] for r in group("F8"))),
        collisions_other=int(sum(r["collisions"] for r in nominal)),
        collisions_other_runs=[(r["label"], r["seed"], r["collisions"], bool(r["diverged"]),
                                round(100 * r["final_rms_m"], 1) if math.isfinite(r["final_rms_m"]) else None)
                               for r in nominal if r["collisions"]],
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--paper", type=Path, required=True, help="paper directory (with Figures/ and Tables/)")
    parser.add_argument("--results", type=Path, default=RESULTS)
    args = parser.parse_args()
    by = load_rows(args.results)
    numbers: dict = {}
    write_data(args.paper, by, numbers)
    tables = args.paper / "Tables"
    tables.mkdir(parents=True, exist_ok=True)
    (tables / "campaign_link.tex").write_text(table_link(by, numbers), encoding="utf-8")
    (tables / "campaign_sensors.tex").write_text(table_sensors(by, numbers), encoding="utf-8")
    (tables / "campaign_safety.tex").write_text(table_safety(by, numbers), encoding="utf-8")
    (tables / "campaign_ablation.tex").write_text(table_ablation(by, numbers), encoding="utf-8")
    numbers["totals"] = totals(by)
    (args.paper / "campaign_numbers.json").write_text(
        json.dumps(numbers, indent=1, default=lambda v: None if isinstance(v, float) and not math.isfinite(v) else v),
        encoding="utf-8")
    print(json.dumps(numbers["totals"], indent=1))


if __name__ == "__main__":
    main()
