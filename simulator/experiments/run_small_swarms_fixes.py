"""Small-swarm fixes and regression check (Dec 13, 2026).

Two guidance-side fixes found after run_small_swarms.py (both opt-in, defaults unchanged):
  band  runtime.guidance_integral_error_band_factor = 1.0: the integrator
        freeze band grows with the formation (max(1 m, largest target
        distance)); with the fixed 1-m band the integrators of a 3-m
        formation stay frozen during swaps, and N = 5 swaps at 3 m stick.
  ramp  gradual formation change (RunSpec.target_ramp_s = 15 s): the target
        shape moves from the old to the new slots with lateral offsets for
        slot changers, instead of jumping; fixes the N = 4 swap equilibrium.

Suites (Python, paper preset, 140 s, change at 20 s, shrink x0.5, 10 seeds):
  small  N = 3, 4, 5 with the murmur that worked best in run_small_swarms
         (N = 3: 10 cm 0.40 Hz; N = 4: 10 cm 0.40 Hz + gain cap; N = 5: 10 cm 0.40 Hz)
  large  N = 6, 8, 10 with the paper preset (regression: do the fixes change anything?)
  hold: none / band; shrink and swap: none / band / ramp / band_ramp (no swap at N = 3:
  exchanging two corners of a triangle leaves every distance unchanged).

    python -m simulator.experiments.run_small_swarms_fixes [--out results/small_swarms_fixes]
        [--jobs N] [--seeds 10] [--only TEXT] [--dry-run]
"""
from __future__ import annotations

import argparse
import os
import sys
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor, as_completed

from simulator.experiments.run_small_swarms import write_summary

RAMP_S = 15.0
MURMUR = {
    3: ["dither_amplitude_m=0.1", "dither_base_hz=0.4"],
    4: ["dither_amplitude_m=0.1", "dither_base_hz=0.4", "speed_coef_ref_neighbours=3.0"],
    5: ["dither_amplitude_m=0.1", "dither_base_hz=0.4"],
}
FIXES = {
    "none": ([], []),
    "band": (["integral_band_factor=1.0"], []),
    "ramp": ([], ["--ramp", str(RAMP_S)]),
    "bandramp": (["integral_band_factor=1.0"], ["--ramp", str(RAMP_S)]),
}


def cells():
    for n in (3, 4, 5, 6, 8, 10):
        base = MURMUR.get(n, [])
        for sp in ("3", "1.2"):
            for scen in ("hold", "shrink", "swap"):
                if scen == "swap" and n == 3:
                    continue
                for fix in (("none", "band") if scen == "hold" else tuple(FIXES)):
                    ov, flags = FIXES[fix]
                    cell = f"ring{n}_{sp.replace('.', 'p')}m_{scen}_{fix}"
                    yield cell, f"ring:{n}", sp, scen, base + ov, flags


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="results/small_swarms_fixes")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--only", default="")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()
    todo = []
    for cell, st_, sp, scen, ov, flags in cells():
        if args.only and args.only not in cell:
            continue
        for seed in range(1, args.seeds + 1):
            path = os.path.join(args.out, cell, f"s{seed}.jsonl")
            if os.path.exists(path) and os.path.getsize(path) > 0:
                continue
            cmd = [sys.executable, "-m", "simulator.experiments.vehicle_sweep", "--tag", cell,
                   "--structure", st_, "--scenario", scen, "--seeds", str(seed), "--duration", "140",
                   "--switch", "20", "--param", "0.5", "--spacing", sp, "--preset", "paper",
                   *flags, "--out", path + ".tmp", *ov]
            n = int(st_.split(":")[1])
            todo.append((n, cell, seed, path, cmd))
    todo.sort(key=lambda j: -j[0])          # big swarms first: better packing on many cores
    print(f"{len(todo)} runs to do on {args.jobs} workers", flush=True)
    if args.dry_run:
        for j in todo[:2] + todo[-2:]:
            print(" ".join(j[4]))
        return 0
    env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1")
    t0 = time.time()

    def run(job):
        _, cell, seed, path, cmd = job
        os.makedirs(os.path.dirname(path), exist_ok=True)
        if os.path.exists(path + ".tmp"):
            os.remove(path + ".tmp")
        r = subprocess.run(cmd, env=env, capture_output=True, text=True)
        if r.returncode == 0 and os.path.exists(path + ".tmp"):
            os.replace(path + ".tmp", path)
        return cell, seed, r.returncode, r.stderr[-300:]

    done = 0
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        for fut in as_completed([pool.submit(run, j) for j in todo]):
            cell, seed, rc, err = fut.result()
            done += 1
            el = time.time() - t0
            print(f"[{done}/{len(todo)} {el / 60:.0f} min, ~{el / done * (len(todo) - done) / 60:.0f} min left] {cell} s{seed}"
                  + (f" rc={rc} {err}" if rc else ""), flush=True)
    write_summary(args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
