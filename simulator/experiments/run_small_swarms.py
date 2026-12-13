"""Small swarms (N = 3-5): what fixes the failures of E1v3 ring:4 (Dec 12, 2026).

E1v3 (paper preset, 3 m, 10 seeds) at N = 4: hold 6/10, shrink 5/10, swap 0/10.
Probes on Dec 12 (ring:4, paper preset):
  * swap: stuck at ~1.2 m final RMS with no crossing (closest approach 2.4 m),
    also with guidance on (near-)true states (mode=swarm_true, seed 1):
    an undesired equilibrium of the distance-only guidance, not estimation.
  * hold: failures are the estimate rotating away (frame angle 100-180 deg),
    either within 5 s (seed 6) or after about 40 s (seeds 4, 5, 8). Capping
    the gain at its nominal value (speed_coef_ref_neighbours = N - 1) did not
    help seeds 4-8; zero tilt error or a 10-cm murmur fixed seed 4, not seed 6.
    campaign_v6 S5 (older preset) also found small swarms tilt-limited: ring:4
    converged 10/10 without tilt error and 3-8/10 at 0.5 deg.

Grid (vehicle_sweep, paper preset, 140 s runs, change at 20 s, shrink x0.5):
    structures   ring:3, ring:4, ring:5
    spacings     3 m, 1.2 m
    hold, shrink: murmur amplitude {5, 10 cm} x base frequency {0.25, 0.40 Hz}
                  x gain cap {off, on}  (8 configs; a5_f25_cap0 = paper)
                  + tilt0 (paper preset without tilt error: diagnostic only)
    swap:         paper and the strongest config (a10_f40_cap1)
    10 seeds per cell -> 1200 runs

One process per run (OMP_NUM_THREADS=1); finished runs are skipped, so the
script can be restarted. Output: <out>/<cell>/s<seed>.jsonl and
<out>/summary.md.

    python -m simulator.experiments.run_small_swarms [--out results/small_swarms] [--jobs N]
        [--seeds 10] [--only TEXT] [--dry-run]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import statistics as st
import subprocess
import sys
import time
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor, as_completed

STRUCTURES = ("ring:3", "ring:4", "ring:5")
SPACINGS = ("3", "1.2")


def configs(n: int) -> dict[str, list[str]]:
    out = {}
    for amp in (0.05, 0.10):
        for hz in (0.25, 0.40):
            for cap in (0, 1):
                name = f"a{round(amp * 100)}_f{round(hz * 100)}_cap{cap}"
                ov = [f"dither_amplitude_m={amp}", f"dither_base_hz={hz}"]
                if cap:   # coefficient never above its N = 6 value: ref / (N - 1) = 1
                    ov.append(f"speed_coef_ref_neighbours={float(n - 1)}")
                out[name] = ov
    out["tilt0"] = ["true_tilt_deg=0.0"]
    return out


def cells():
    for st_ in STRUCTURES:
        n = int(st_.split(":")[1])
        cfg = configs(n)
        for sp in SPACINGS:
            for scen in ("hold", "shrink", "swap"):
                names = (["a5_f25_cap0", "a10_f40_cap1"] if scen == "swap" else list(cfg))
                for name in names:
                    cell = f"{st_.replace(':', '')}_{sp.replace('.', 'p')}m_{scen}_{name}"
                    yield cell, st_, sp, scen, name, cfg[name]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="results/small_swarms")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--only", default="", help="only cells whose name contains this text")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    todo = []
    for cell, st_, sp, scen, name, ov in cells():
        if args.only and args.only not in cell:
            continue
        for seed in range(1, args.seeds + 1):
            path = os.path.join(args.out, cell, f"s{seed}.jsonl")
            if os.path.exists(path) and os.path.getsize(path) > 0:
                continue
            cmd = [sys.executable, "-m", "simulator.experiments.vehicle_sweep", "--tag", cell,
                   "--structure", st_, "--scenario", scen, "--seeds", str(seed), "--duration", "140",
                   "--switch", "20", "--param", "0.5", "--spacing", sp, "--preset", "paper",
                   "--out", path, *ov]
            todo.append((cell, seed, path, cmd))
    print(f"{len(todo)} runs to do on {args.jobs} workers", flush=True)
    if args.dry_run:
        for _, _, _, cmd in todo[:3]:
            print(" ".join(cmd))
        return 0

    env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
    t0 = time.time()

    def run(job):
        cell, seed, path, cmd = job
        os.makedirs(os.path.dirname(path), exist_ok=True)
        tmp = path + ".tmp"
        if os.path.exists(tmp):
            os.remove(tmp)
        cmd = cmd[:cmd.index("--out") + 1] + [tmp] + cmd[cmd.index("--out") + 2:]
        r = subprocess.run(cmd, env=env, capture_output=True, text=True)
        if r.returncode == 0 and os.path.exists(tmp):
            os.replace(tmp, path)
        return cell, seed, r.returncode, r.stderr[-300:]

    done = 0
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        for fut in as_completed([pool.submit(run, j) for j in todo]):
            cell, seed, rc, err = fut.result()
            done += 1
            el = time.time() - t0
            eta = el / done * (len(todo) - done)
            print(f"[{done}/{len(todo)} {el / 60:.0f} min, ~{eta / 60:.0f} min left] {cell} s{seed}"
                  + (f" rc={rc} {err}" if rc else ""), flush=True)
    write_summary(args.out)
    return 0


def write_summary(out: str) -> None:
    rows = defaultdict(list)
    for cell in sorted(os.listdir(out)):
        d = os.path.join(out, cell)
        if not os.path.isdir(d):
            continue
        for f in os.listdir(d):
            if f.endswith(".jsonl"):
                for line in open(os.path.join(d, f), encoding="utf-8"):
                    rows[cell].append(json.loads(line))
    lines = ["| N | spacing | scenario | config | converged | final RMS cm median [IQR] | diverged | max frame angle deg (median) | min sep m | collisions |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for cell in sorted(rows, key=lambda c: (c.split("_")[0], c.split("_")[1], c.split("_")[2], c)):
        rs = rows[cell]
        ring, sp, scen, *cfg = cell.split("_")
        conv = sum(bool(r.get("converged")) for r in rs)
        fin = sorted(r["final_rms_m"] * 100 for r in rs if r.get("final_rms_m") is not None and math.isfinite(r["final_rms_m"]))
        med = f"{st.median(fin):.1f}" if fin else "-"
        iqr = f"[{fin[len(fin) // 4]:.1f}-{fin[(3 * len(fin)) // 4]:.1f}]" if len(fin) >= 4 else ""
        div = sum(bool(r.get("diverged")) for r in rs)
        ang = st.median(r.get("frame_angle_max_deg", float("nan")) for r in rs)
        sep = min(r.get("min_separation_m", float("inf")) for r in rs)
        col = sum(int(r.get("collisions") or 0) for r in rs)
        lines.append(f"| {ring[4:]} | {sp.replace('p', '.')} | {scen} | {'_'.join(cfg)} | {conv}/{len(rs)} | {med} {iqr} | {div} | {ang:.0f} | {sep:.2f} | {col} |")
    path = os.path.join(out, "summary.md")
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("# Small swarms (run_small_swarms.py)\n\n" + "\n".join(lines) + "\n")
    print("summary:", path)


if __name__ == "__main__":
    sys.exit(main())
