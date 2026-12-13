"""Phase D sweep: nominal campaign runs with vehicle / sharing / dither overrides.

One call = one configuration x structure x scenario over a list of seeds; one
JSON row per run is appended to --out. Overrides are campaign Case fields,
e.g. imu_sharing=report acceleration_lag_tau_s=0.07 max_acceleration_mps2=3.6
true_acceleration_bias_std=0.115 dither_amplitude_m=0.05.

    python -m simulator.experiments.vehicle_sweep --tag cf_d5 --structure ring:6 \
        --scenario shrink --seeds 1-10 --out results.jsonl imu_sharing=report ...
"""
from __future__ import annotations

import argparse
import json
import time

from simulator.experiments import campaign

KEYS = ("final_rms_m", "converged", "diverged", "collisions", "min_separation_m", "settle_time_s",
        "estimate_error_max_m", "structure_lost_s", "failure", "time_to_failure_s",
        "true_spin_max_dps", "frame_angle_max_deg", "vehicle_events", "attitude_resets")


def parse_value(v: str):
    if v in ("True", "False"):
        return v == "True"
    if v == "None":
        return None
    try:
        return float(v)
    except ValueError:
        return v


def seeds_of(text: str) -> list[int]:
    out: list[int] = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            out.extend(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--structure", default="ring:6")
    ap.add_argument("--scenario", default="hold")
    ap.add_argument("--seeds", default="1-10")
    ap.add_argument("--duration", type=float, default=40.0)
    ap.add_argument("--switch", type=float, default=20.0)
    ap.add_argument("--param", type=float, default=0.5)
    ap.add_argument("--spacing", type=float, default=3.0)
    ap.add_argument("--ramp", type=float, default=0.0, help="gradual formation change over this many s (0 = jump)")
    ap.add_argument("--lateral", type=float, default=0.25, help="lateral offset of slot changers at mid-path")
    ap.add_argument("--out", required=True)
    ap.add_argument("--preset", default=None, help="campaign.PRESETS key, e.g. paper")
    ap.add_argument("overrides", nargs="*")
    args = ap.parse_args()
    overrides = {k: parse_value(v) for k, v in (kv.split("=", 1) for kv in args.overrides)}
    for seed in seeds_of(args.seeds):
        t0 = time.time()
        case = campaign.make_case(args.structure, seed, args.duration, spacing_m=args.spacing,
                                  preset=args.preset, **overrides)
        spec = campaign.RunSpec("vehicle_sweep", args.tag, case, args.scenario,
                                switch_time_s=args.switch, scenario_param=args.param,
                                target_ramp_s=args.ramp, target_lateral=args.lateral)
        try:
            r = campaign.run_spec(spec)
            row = {k: r.get(k) for k in KEYS}
        except Exception as exc:  # keep the sweep going
            row = {"failure": f"{type(exc).__name__}: {exc}"[:200]}
        row.update(tag=args.tag, structure=args.structure, scenario=args.scenario, seed=seed,
                   duration_s=args.duration, spacing_m=args.spacing, preset=args.preset,
                   overrides=overrides, ramp_s=args.ramp, lateral=args.lateral,
                   wall_s=round(time.time() - t0, 1))
        with open(args.out, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(row, default=str) + "\n")
        print(json.dumps(row, default=str), flush=True)


if __name__ == "__main__":
    main()
