"""WP2 step 3: robustness of the swarm EKF with dither + OC.

Runs the EKF ladder (``ekf_ladder_diagnostic``: 3 formations, rungs 1-4,
2 seeds, 60 s, swarm mode, ``imu_dither_oc``) under groups of
configurations and prints one summary row per configuration:

* ``tilt``   -- attitude-estimate error 0.5 / 1 deg (Gauss-Markov, tau 20 s,
  shows up as false horizontal acceleration g * tilt), with the step-2 filter
  tuning unchanged and with the bias Q matched to the tilt process.
* ``tiltphys`` -- 1 deg, tuned, plus the matching physical thrust tilt.
* ``dither`` -- amplitude 1/2/3 cm x frequency set low/mid/high, no tilt.
* ``dither_tilt`` -- tilt 0.5 / 1 deg (tuned bias Q, 5 deg rotation cap) x
  amplitude 3/5/8 cm x frequency set low/mid.
* ``stop``   -- dither switched off at 30 s, OC with and without the
  rotation-variance cap (``SwarmEKFConfig.rotation_std_cap_deg``).
* ``stop_long`` -- dither off at 30 s, 150 s runs, rungs 2 and 4, no cap / 5 deg cap.
* ``dither_cap`` -- the smaller / slower dithers (1-2 cm mid, 2-3 cm low) with the 5 deg cap.
* ``cap_on`` -- the cap with the dither on all the time (must not hurt).

WP2 step 4 (physical tilt on, tilt-matched bias, 5 deg cap, rungs 1-3 only;
``--integral-gain`` = guidance k_i, ``--tilts`` / ``--amplitudes`` /
``--freqs`` narrow the grid, ``--position-gain`` / ``--velocity-gain`` set k_p / k_v):

* ``tilt_integral`` -- tilt 0.5 / 1 deg x dither 2/3/4 cm x low/mid, integral
  action on, tilt bias as Gauss-Markov states.
* ``tilt_no_integral`` -- the same grid without integral action (steady offset).
* ``tilt_integral_rw`` -- integral on, tilt bias as the step-3 random walk
  (isolates the Gauss-Markov change).

WP2 step 5 (Gauss-Markov tilt bias is now the default; the step-3 groups
above pin the random walk so they still reproduce step 3):

* ``tilt_feedforward`` -- the step-4 grid with tilt feedforward
  (``--feedforward drone1|mean``, runtime.guidance_tilt_feedforward); gains
  from ``--position-gain`` / ``--velocity-gain`` / ``--integral-gain``.
  Prints a second table with the common-mode drift and the residual
  (after-feedforward) disturbance.
* ``tilt_feedforward_checks`` -- why the drone-1 feedforward under-delivers:
  for k_p/k_v/k_i = 1/1/0, 1/1/0.2, 4/4/2 at 3 cm mid and 2 cm low, (i) the
  mean-referenced feedforward (same shape correction, no extra common mode)
  and (ii) the drone-1 feedforward with the 4 m/s speed clamp removed.

WP2 step 6 (scope: only the formation's shape is evaluated; common motion of
the whole swarm is ignored):

* ``tilt_step6`` -- the step-4 grid with the default mean-referenced tilt
  feedforward and the speed limit applied to the velocity relative to the
  formation's mean velocity (runtime.speed_limit_reference='formation');
  gains from ``--position-gain`` / ``--velocity-gain`` / ``--integral-gain``.

Run from the repository root:

    python -m simulator.experiments.swarm_robustness_diagnostic --groups tilt dither ... --workers 12 --out <file stem>
"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np

from simulator.experiments.ekf_ladder_diagnostic import (
    RUNGS,
    Case,
    CaseResult,
    _fmt,
    format_rotation_table,
    run_case,
)

CONVERGED_RMS_M = 0.05
STRUCTURE_NAMES = ("hexagon_2d", "hexagram_2d", "pyramid_3d")
# Frequency sets: base + k * step [Hz] for drone k.
FREQUENCY_SETS = {"low": (0.25, 0.02), "mid": (0.5, 0.04), "high": (1.0, 0.08)}
AMPLITUDES_M = (0.01, 0.02, 0.03)
TILT_AMPLITUDES_M = (0.03, 0.05, 0.08)
DITHER_TILT_CAP_DEG = 5.0
STOP_TIME_S = 30.0
CAPS_DEG = (5.0, 15.0)
# WP2 step 4 grid (overridable from the command line).
STEP4 = dict(
    integral_gain=0.2,
    position_gain=1.0,
    velocity_gain=1.0,
    tilts=(0.5, 1.0),
    amplitudes=(0.02, 0.03, 0.04),
    freqs=("mid", "low"),
    feedforward="drone1",
)


def ladder(label: str, rungs=tuple(RUNGS), **overrides) -> list[tuple[str, Case]]:
    """All formations x rungs x seeds of one configuration."""
    out = []
    for structure in STRUCTURE_NAMES:
        for rung in rungs:
            for seed in (1, 2):
                base = Case(structure, rung, "swarm", seed=seed, variant="imu_dither_oc")
                out.append((label, replace(base, **overrides)))
    return out


def dither_grid(
    prefix: str, amplitudes=AMPLITUDES_M, frequency_sets=tuple(FREQUENCY_SETS), **extra
) -> list[tuple[str, Case]]:
    jobs = []
    for amplitude in amplitudes:
        for name in frequency_sets:
            base_hz, step_hz = FREQUENCY_SETS[name]
            jobs += ladder(
                f"{prefix}A={amplitude * 100:g} cm, {name} ({base_hz:g}+{step_hz:g}k Hz)",
                dither_amplitude_m=amplitude,
                dither_base_hz=base_hz,
                dither_step_hz=step_hz,
                **extra,
            )
    return jobs


def group_jobs(group: str) -> list[tuple[str, Case]]:
    if group == "tilt":
        jobs = []
        for tilt in (0.5, 1.0):
            jobs += ladder(f"tilt {tilt:g} deg, step-2 tuning", tilt_deg=tilt)
            jobs += ladder(
                f"tilt {tilt:g} deg, tuned bias Q", tilt_deg=tilt, tilt_tuned=True, tilt_gauss_markov=False
            )
        return jobs
    if group == "tiltphys":
        return ladder(
            "tilt 1 deg, tuned, + physical thrust tilt",
            tilt_deg=1.0,
            tilt_tuned=True,
            tilt_physical=True,
            tilt_gauss_markov=False,
        )
    if group == "dither":
        return dither_grid("")
    if group == "dither_tilt":
        # High frequencies cost 3-9 m/s^2 RMS (probe), so only low/mid here;
        # larger amplitudes because 3 cm is not enough at 1 deg.
        jobs = []
        for tilt in (0.5, 1.0):
            jobs += dither_grid(
                f"tilt {tilt:g} deg tuned + cap {DITHER_TILT_CAP_DEG:g} deg, ",
                amplitudes=TILT_AMPLITUDES_M,
                frequency_sets=("low", "mid"),
                tilt_deg=tilt,
                tilt_tuned=True,
                tilt_gauss_markov=False,
                rotation_cap_deg=DITHER_TILT_CAP_DEG,
            )
        return jobs
    if group == "stop":
        jobs = ladder(f"dither off @{STOP_TIME_S:g} s, no cap", dither_stop_s=STOP_TIME_S)
        for cap in CAPS_DEG:
            jobs += ladder(
                f"dither off @{STOP_TIME_S:g} s, cap {cap:g} deg",
                dither_stop_s=STOP_TIME_S,
                rotation_cap_deg=cap,
            )
        return jobs
    if group == "stop_long":
        jobs = []
        for cap in (0.0, DITHER_TILT_CAP_DEG):
            jobs += [
                j
                for j in ladder(
                    f"dither off @{STOP_TIME_S:g} s, 150 s, " + (f"cap {cap:g} deg" if cap else "no cap"),
                    dither_stop_s=STOP_TIME_S,
                    rotation_cap_deg=cap,
                    duration_s=150.0,
                )
                if j[1].rung in (2, 4)
            ]
        return jobs
    if group == "dither_cap":
        # Does the cap rescue the smaller/slower dithers (no tilt)?
        return [
            j
            for amplitude, freq in ((0.01, "mid"), (0.02, "mid"), (0.02, "low"), (0.03, "low"))
            for j in dither_grid(
                f"cap {DITHER_TILT_CAP_DEG:g} deg, ",
                amplitudes=(amplitude,),
                frequency_sets=(freq,),
                rotation_cap_deg=DITHER_TILT_CAP_DEG,
            )
        ]
    if group in ("tilt_integral", "tilt_no_integral", "tilt_integral_rw", "tilt_feedforward", "tilt_step6"):
        ki = 0.0 if group == "tilt_no_integral" else float(STEP4["integral_gain"])
        gm = group != "tilt_integral_rw"
        ff = {"tilt_feedforward": STEP4["feedforward"], "tilt_step6": "mean"}.get(group, "off")
        speed_reference = "formation" if group == "tilt_step6" else "absolute"
        kp, kv = float(STEP4["position_gain"]), float(STEP4["velocity_gain"])
        tag = f"k_p/k_v/k_i {kp:g}/{kv:g}/{ki:g}, " + ("GM bias" if gm else "RW bias")
        if ff != "off":
            tag += f", FF {ff}"
        if speed_reference == "formation":
            tag += ", speed limit rel. to formation"
        jobs = []
        for tilt in STEP4["tilts"]:
            for amplitude in STEP4["amplitudes"]:
                for name in STEP4["freqs"]:
                    base_hz, step_hz = FREQUENCY_SETS[name]
                    jobs += ladder(
                        f"tilt {tilt:g} deg phys, {tag}, A={amplitude * 100:g} cm, {name}",
                        rungs=(1, 2, 3),
                        tilt_deg=tilt,
                        tilt_tuned=True,
                        tilt_physical=True,
                        tilt_gauss_markov=gm,
                        integral_gain=ki,
                        tilt_feedforward=ff,
                        speed_limit_reference=speed_reference,
                        position_gain=kp,
                        velocity_gain=kv,
                        rotation_cap_deg=DITHER_TILT_CAP_DEG,
                        dither_amplitude_m=amplitude,
                        dither_base_hz=base_hz,
                        dither_step_hz=step_hz,
                    )
        return jobs
    if group == "tilt_feedforward_checks":
        jobs = []
        for kp, kv, ki in ((1.0, 1.0, 0.0), (1.0, 1.0, 0.2), (4.0, 4.0, 2.0)):
            for ff, vmax in (("mean", 4.0), ("drone1", 1000.0)):
                for tilt in (0.5, 1.0):
                    for amplitude, name in ((0.03, "mid"), (0.02, "low")):
                        base_hz, step_hz = FREQUENCY_SETS[name]
                        clamp = "no speed clamp" if vmax > 100 else f"clamp {vmax:g} m/s"
                        jobs += ladder(
                            f"tilt {tilt:g} deg phys, k_p/k_v/k_i {kp:g}/{kv:g}/{ki:g}, GM bias, "
                            f"FF {ff}, {clamp}, A={amplitude * 100:g} cm, {name}",
                            rungs=(1, 2, 3),
                            tilt_deg=tilt,
                            tilt_tuned=True,
                            tilt_physical=True,
                            integral_gain=ki,
                            tilt_feedforward=ff,
                            max_speed_mps=vmax,
                            position_gain=kp,
                            velocity_gain=kv,
                            rotation_cap_deg=DITHER_TILT_CAP_DEG,
                            dither_amplitude_m=amplitude,
                            dither_base_hz=base_hz,
                            dither_step_hz=step_hz,
                        )
        return jobs
    if group == "cap_on":
        return [j for cap in CAPS_DEG for j in ladder(f"dither on, cap {cap:g} deg", rotation_cap_deg=cap)]
    raise ValueError(group)


GROUPS = (
    "tilt",
    "tiltphys",
    "dither",
    "dither_tilt",
    "dither_cap",
    "stop",
    "stop_long",
    "cap_on",
    "tilt_integral",
    "tilt_no_integral",
    "tilt_integral_rw",
    "tilt_feedforward",
    "tilt_feedforward_checks",
    "tilt_step6",
)


def converging(r: CaseResult) -> bool:
    return r.verdict != "UNSTABLE" and r.final_rms_dedither_m <= CONVERGED_RMS_M


def _range(values, spec=".3g") -> str:
    v = np.asarray([x for x in values if x is not None and np.isfinite(x)], float)
    if v.size == 0:
        return "-"
    return f"{_fmt(float(v.min()), spec)}-{_fmt(float(v.max()), spec)}"


def summarize(label: str, results: list[CaseResult]) -> str:
    ok = [converging(r) for r in results]
    mid = [o for o, r in zip(ok, results) if r.case.rung in (2, 3)]
    r4 = [o for o, r in zip(ok, results) if r.case.rung == 4]
    good = [r for o, r in zip(ok, results) if o]
    rot_max = [max((x for x in (r.rotation_deg_at or [])[1:] if np.isfinite(x)), default=np.nan) for r in results]
    rot_std_end = [(r.rotation_std_deg_at or [np.nan])[-1] for r in results]
    nees_late_123 = [r.late_swarm_nees_per_dof for r in results if r.case.rung != 4]
    return (
        f"| {label} | {sum(ok)}/{len(ok)} / {sum(mid)}/{len(mid)} / {sum(r4)}/{len(r4)} | "
        f"{_range([r.final_rms_dedither_m for r in good])} | {_range([r.final_rms_m for r in good])} | "
        f"{_range(rot_max, '.1f')} | {_range(rot_std_end, '.2g')} | "
        f"{_range([r.early_swarm_nees_per_dof for r in results if r.case.rung != 4], '.2g')} / "
        f"{_range(nees_late_123, '.2g')} | "
        f"{_range([r.early_nees_curvature_free_per_dof for r in results if r.case.rung != 4], '.2g')} / "
        f"{_range([r.late_nees_curvature_free_per_dof for r in results if r.case.rung != 4], '.2g')} | "
        f"{_range([r.late_bias_err_rms_mps2 for r in results], '.2g')} "
        f"({_range([r.late_true_bias_rms_mps2 for r in results], '.2g')}) | "
        f"{_range([r.late_bias_nees_per_dof for r in results], '.2g')} | "
        f"{_range([r.dither_accel_rms_mps2 for r in results], '.2g')} | "
        f"{max(r.rotation_cap_activations for r in results)} | "
        f"{_range([r.late_rms_dedither_m for r in results if r.verdict != 'UNSTABLE'])} |"
    )


def _per_structure(results: list[CaseResult]) -> str:
    return " / ".join(
        f"{sum(converging(r) for r in results if r.case.structure == s)}" for s in STRUCTURE_NAMES
    )


def drift_row(label: str, results: list[CaseResult]) -> str:
    """WP2 step 5 row: convergence per structure, offset, cost, common-mode drift."""
    ok = [r for r in results if converging(r)]
    alive = [r for r in results if r.verdict != "UNSTABLE"]
    return (
        f"| {label} | {sum(converging(r) for r in results)}/{len(results)} ({_per_structure(results)}) | "
        f"{sum(r.verdict == 'UNSTABLE' for r in results)} | "
        f"{_range([r.late_rms_dedither_m * 100 for r in alive])} | "
        f"{_range([r.final_rms_dedither_m * 100 for r in ok])} / {_range([r.final_rms_m * 100 for r in ok])} | "
        f"{_range([r.dither_accel_rms_mps2 for r in results], '.2g')} | "
        f"{_range([r.late_diff_disturbance_rms_mps2 for r in alive], '.2g')} "
        f"({_range([r.late_raw_diff_disturbance_rms_mps2 for r in alive], '.2g')}) | "
        f"{_range([r.late_common_disturbance_rms_mps2 for r in alive], '.2g')} "
        f"({_range([r.late_raw_common_disturbance_rms_mps2 for r in alive], '.2g')}) | "
        f"{_range([r.centroid_drift_m for r in alive])} | "
        f"{_range([r.centroid_speed_max_mps for r in alive], '.2g')} | "
        f"{_range([r.speed_saturated_fraction * 100 for r in alive], '.2g')} |"
    )


DRIFT_HEAD = (
    "| configuration | converging (hexagon / hexagram / pyramid) | diverged | "
    "steady offset, last 30 s [cm] | formation RMS @60 s, converging, dither removed / raw [cm] | "
    "extra dither accel RMS [m/s^2] | differential disturbance left, last 30 s (raw) [m/s^2] | "
    "common-mode disturbance left, last 30 s (raw) [m/s^2] | centroid drift @60 s [m] | "
    "max centroid speed [m/s] | drone-steps at speed clamp [%] |\n"
    + "|" + "---|" * 11
)


SUMMARY_HEAD = (
    "| configuration | converging (all / rungs 2-3 / rung 4) | formation RMS @60 s, converging, dither removed [m] | "
    "same, raw [m] | max rotation error 10-60 s [deg] | filter rotation std @60 s [deg] | "
    "NEES/dof rungs 1-3, 10-20 s / last 30 s | curvature-free NEES/dof rungs 1-3, 10-20 s / last 30 s | "
    "horizontal rel. bias error RMS, last 30 s (true RMS) [m/s^2] | "
    "bias NEES/dof, last 30 s | extra dither accel RMS [m/s^2] | max cap activations | "
    "steady offset (RMS last 30 s, dither removed, non-diverged) [m] |\n"
    + "|" + "---|" * 13
)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--groups", nargs="+", choices=GROUPS, required=True)
    parser.add_argument("--workers", type=int, default=12)
    parser.add_argument("--out", type=Path, default=None)
    parser.add_argument("--integral-gain", type=float, default=STEP4["integral_gain"])
    parser.add_argument("--position-gain", type=float, default=STEP4["position_gain"])
    parser.add_argument("--velocity-gain", type=float, default=STEP4["velocity_gain"])
    parser.add_argument("--tilts", type=float, nargs="+", default=STEP4["tilts"])
    parser.add_argument("--amplitudes", type=float, nargs="+", default=STEP4["amplitudes"])
    parser.add_argument("--freqs", nargs="+", choices=tuple(FREQUENCY_SETS), default=STEP4["freqs"])
    parser.add_argument("--feedforward", choices=("drone1", "mean"), default=STEP4["feedforward"])
    args = parser.parse_args()
    STEP4.update(
        integral_gain=args.integral_gain,
        position_gain=args.position_gain,
        velocity_gain=args.velocity_gain,
        tilts=tuple(args.tilts),
        amplitudes=tuple(args.amplitudes),
        freqs=tuple(args.freqs),
        feedforward=args.feedforward,
    )

    jobs = [j for g in args.groups for j in group_jobs(g)]
    cases = [c for _, c in jobs]
    # Longest (hexagram) cases first so the pool stays busy.
    order = sorted(range(len(cases)), key=lambda i: cases[i].structure != "hexagram_2d")
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        done = dict(zip(order, pool.map(run_case, [cases[i] for i in order])))
    results = [done[i] for i in range(len(cases))]

    labels = list(dict.fromkeys(label for label, _ in jobs))
    rows = [summarize(lb, [r for (l2, _), r in zip(jobs, results) if l2 == lb]) for lb in labels]
    text = "\n".join([SUMMARY_HEAD] + rows)
    if any(c.tilt_physical for c in cases):
        drift = [drift_row(lb, [r for (l2, _), r in zip(jobs, results) if l2 == lb]) for lb in labels]
        text += "\n\n" + "\n".join([DRIFT_HEAD] + drift)
    detail = []
    for lb in labels:
        detail.append(f"\n### {lb}\n")
        detail.append(format_rotation_table([r for (l2, _), r in zip(jobs, results) if l2 == lb]))
    print(text)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.with_suffix(".md").write_text(text + "\n" + "\n".join(detail) + "\n", encoding="utf-8")
        args.out.with_suffix(".json").write_text(
            json.dumps(
                [{"label": lb, **asdict(r), "case": asdict(r.case)} for (lb, _), r in zip(jobs, results)],
                indent=1,
                default=lambda x: None if x == float("inf") else x,
            ),
            encoding="utf-8",
        )


if __name__ == "__main__":
    main()
