"""WP3 step 1: the swarm loop on the frame-level ranging protocol.

Runs the WP2 step-6 configuration (swarm EKF + dither + OC + 5 deg rotation
cap, Gauss-Markov tilt states, gains k_p/k_v/k_i = 4/4/2, mean tilt
feedforward, speed limit relative to the formation, physical tilt 0.5 deg,
dither 2 cm at 0.25 + 0.02k Hz) with the ranges produced by
``simulator/core/uwb_protocol.py`` instead of the idealised sampler:

* ``ideal``          -- every pair at one instant, 10 Hz, to every copy (WP2)
* ``firmware``       -- committed firmware timing (132 ms cycle at N = 6)
* ``anchored``       -- radio-anchored target (50.5 ms cycle at N = 6)
* ``... + loss p``   -- every frame type lost with probability p per receiver

Ranges are still applied by the current filter at the step they arrive
(no time tags yet; review item R4), so this measures what the protocol's
rate and delivery latency cost the existing pipeline.

Usage:
    python -m simulator.experiments.ranging_protocol_diagnostic --seeds 1 2 3 --workers 2
Writes simulator/experiments/results/ranging_protocol.md.
"""

from __future__ import annotations

import argparse
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from dataclasses import replace
from pathlib import Path

import numpy as np

from simulator.core.uwb_protocol import ProtocolTiming
from simulator.experiments.ekf_ladder_diagnostic import Case, CaseResult, run_case

CONVERGED_RMS_M = 0.05
STRUCTURES = {"hexagon_2d": 6, "hexagram_2d": 12, "pyramid_3d": 5}
SETTINGS = (
    ("ideal 10 Hz", dict(ranging_protocol="ideal")),
    ("firmware", dict(ranging_protocol="interleaved", ranging_timing="firmware")),
    ("anchored", dict(ranging_protocol="interleaved", ranging_timing="anchored")),
    ("firmware + 5% loss", dict(ranging_protocol="interleaved", ranging_timing="firmware", ranging_frame_loss=0.05)),
    ("anchored + 5% loss", dict(ranging_protocol="interleaved", ranging_timing="anchored", ranging_frame_loss=0.05)),
)
STEP6 = dict(
    variant="imu_dither_oc",
    tilt_deg=0.5,
    tilt_tuned=True,
    tilt_physical=True,
    integral_gain=2.0,
    tilt_feedforward="mean",
    speed_limit_reference="formation",
    position_gain=4.0,
    velocity_gain=4.0,
    rotation_cap_deg=5.0,
    dither_amplitude_m=0.02,
    dither_base_hz=0.25,
    dither_step_hz=0.02,
)
RESULTS = Path(__file__).resolve().parent / "results" / "ranging_protocol.md"


def jobs(seeds, rungs, duration_s, structures=tuple(STRUCTURES)):
    out = []
    for label, setting in SETTINGS:
        for structure in structures:
            for rung in rungs:
                for seed in seeds:
                    case = Case(structure, rung, "swarm", seed=seed, duration_s=duration_s, **STEP6)
                    out.append((label, replace(case, **setting)))
    return out


def _run(job):
    label, case = job
    return label, run_case(case)


def converging(r: CaseResult) -> bool:
    return r.verdict != "UNSTABLE" and r.final_rms_dedither_m <= CONVERGED_RMS_M


def _rng(values, fmt=".1f"):
    values = [v for v in values if np.isfinite(v)]
    if not values:
        return "--"
    lo, hi = min(values), max(values)
    return f"{lo:{fmt}}" if abs(hi - lo) < 1e-9 else f"{lo:{fmt}}-{hi:{fmt}}"


def table(results):
    head = (
        "| setting | update rate N=5/6/12 [Hz] | converging (hexagon / hexagram / pyramid) | diverged | "
        "final formation RMS, dither removed: median (range) [cm] | steady offset last 30 s [cm] |\n"
        "|---|---|---|---|---|---|"
    )
    rows = [head]
    for label, _ in SETTINGS:
        rs = [r for lab, r in results if lab == label]
        if not rs:
            continue
        if "ideal" in label:
            rate = "10 / 10 / 10"
        else:
            preset = "firmware" if "firmware" in label else "anchored"
            rate = " / ".join(
                f"{1.0 / ProtocolTiming.preset(preset, n).cycle_s:.1f}" for n in (5, 6, 12)
            )
        per = " / ".join(
            f"{sum(converging(r) for r in rs if r.case.structure == s)}/"
            f"{sum(r.case.structure == s for r in rs)}"
            for s in STRUCTURES
            if any(r.case.structure == s for r in rs)
        )
        alive = [r for r in rs if r.verdict != "UNSTABLE"]
        finals = [r.final_rms_dedither_m * 100 for r in alive]
        med = f"{np.median(finals):.1f} ({_rng(finals)})" if finals else "--"
        rows.append(
            f"| {label} | {rate} | {sum(converging(r) for r in rs)}/{len(rs)} ({per}) | "
            f"{sum(r.verdict == 'UNSTABLE' for r in rs)} | {med} | "
            f"{_rng([r.late_rms_dedither_m * 100 for r in alive])} |"
        )
    return "\n".join(rows)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--seeds", nargs="+", type=int, default=[1, 2, 3])
    parser.add_argument("--rungs", nargs="+", type=int, default=[2, 3])
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--workers", type=int, default=2)
    parser.add_argument("--out", type=Path, default=RESULTS)
    parser.add_argument("--structures", nargs="+", choices=tuple(STRUCTURES), default=list(STRUCTURES))
    args = parser.parse_args()

    all_jobs = jobs(args.seeds, args.rungs, args.duration, tuple(args.structures))
    started = time.time()
    results = []
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        futures = [pool.submit(_run, job) for job in all_jobs]
        for done, future in enumerate(as_completed(futures), start=1):
            label, result = future.result()
            results.append((label, result))
            print(
                f"[{done}/{len(all_jobs)} {(time.time() - started) / 60:.1f} min] {label} | "
                f"{result.case.structure} rung {result.case.rung} seed {result.case.seed}: "
                f"{result.verdict}, {result.final_rms_dedither_m * 100:.1f} cm",
                flush=True,
            )
    elapsed = time.time() - started

    text = "\n".join(
        [
            "# WP3 step 1: swarm loop on the frame-level ranging protocol",
            "",
            f"Formations: {', '.join(args.structures)}. "
            "Configuration: WP2 step-6 recommendation (swarm EKF, dither 2 cm at 0.25 + 0.02k Hz, "
            "OC updates, 5 deg rotation cap, Gauss-Markov tilt states, k_p/k_v/k_i = 4/4/2, mean tilt "
            "feedforward, speed limit relative to the formation), physical tilt 0.5 deg, "
            f"rungs {', '.join(map(str, args.rungs))}, seeds {', '.join(map(str, args.seeds))}, "
            f"{args.duration:g} s. Converging: final formation RMS (dither removed) <= "
            f"{CONVERGED_RMS_M * 100:g} cm. Ranges are applied when their REPORT arrives "
            "(no time tags; review item R4).",
            "",
            table(results),
            "",
            f"{len(results)} runs, {elapsed / 60:.1f} min wall time.",
            "",
        ]
    )
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(text, encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
