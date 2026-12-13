"""Closed loop: Murmur's estimator + controller fed by Murmur's protocol vs by SRv2.

Runs Murmur's random_start experiment (fixed start = formation hold from the
commanded layout) with
  murmur        Murmur paper preset (interleaved TDMA, cycle-synchronous copies, REPORT sharing)
  srv2-local    SRv2 in the shared medium, each copy gets only its own distances
  srv2-shared   SRv2 + piggybacked sharing of the sender's new distances
  4z-<o2m|pairwise>-<local|shared>  IEEE 802.15.4z scheduled ranging rounds (srbaseline.ieee4z)
(SRv2 / 4z variants: per-step estimator updates, ideal IMU sharing.)

argv: out.jsonl seeds variants(comma) structures(comma) [duration_s] [spacing_m]
"""
import json
import sys
import time

from srbaseline.closed_loop import IEEE4zProtocol, SRv2Protocol  # sets up the Murmur import path
from srbaseline.medium import MediumConfig

from simulator.experiments import campaign
from simulator.experiments import random_start as R

SRV2_LIB = "build/srv2-p40-ext1024/libswarm_ranging.so"
def make_protocol(variant, n, seed):
    cfg = MediumConfig(seed=seed, capture_probability=0.7)
    if variant.startswith("4z-"):
        _, sch, sh = variant.split("-")
        return IEEE4zProtocol(n, schedule=sch, sharing=sh, cfg=cfg)
    return SRv2Protocol(SRV2_LIB, n, variant=variant.split("-")[1], cfg=cfg)


KEEP = ("converged", "diverged", "final_rms_m", "final_frame_angle_deg", "min_sep_post_m",
        "collisions", "failure", "relpos_err_m", "final_relpos_err_m")


def run_one(variant, structure, seed, duration, spacing, scenario="hold"):
    if scenario != "hold":
        return run_moving(variant, structure, seed, duration, spacing, scenario)
    overrides = {}
    if variant != "murmur":
        overrides = dict(swarm_update_mode="immediate", imu_sharing="ideal")
    case = campaign.make_case(structure, seed, duration, spacing_m=spacing, preset="paper",
                              guidance_start_s=0.0, **overrides)
    protocol = {}
    original = R.build_runner

    def build_with_srv2(c):
        runner, engine = original(c)
        if variant != "murmur":
            p = make_protocol(variant, len(engine.points), seed)
            engine.ranging_protocol = p
            protocol["p"] = p
        return runner, engine

    R.build_runner = build_with_srv2
    t0 = time.perf_counter()
    try:
        row = R.run(case, R.StartSpec(random_start=False), label=variant)
    finally:
        R.build_runner = original
        if "p" in protocol:
            protocol["p"].close()
    out = dict(variant=variant, structure=structure, seed=seed, spacing_m=spacing, duration_s=duration,
               wall_s=round(time.perf_counter() - t0, 1))
    out.update({k: row.get(k) for k in KEEP if k in row})
    if "p" in protocol:
        out["ranges_delivered_per_drone_s"] = float(protocol["p"].delivered.mean() / duration)
    return out


MOVING_KEEP = ("converged", "diverged", "final_rms_m", "max_rms_after_10s_m", "settle_time_s", "collisions",
               "near_misses", "min_separation_m", "time_below_safety_s", "copy_divergence_max_m",
               "frame_angle_max_deg", "failure", "time_to_failure_s")


def run_moving(variant, structure, seed, duration, spacing, scenario):
    """Murmur's campaign scenarios: swap (drones 1 and 2 exchange places) or
    shrink (formation to half size), switched at 20 s."""
    overrides = {} if variant == "murmur" else dict(swarm_update_mode="immediate", imu_sharing="ideal")
    case = campaign.make_case(structure, seed, duration, spacing_m=spacing, preset="paper",
                              guidance_start_s=0.0, **overrides)
    spec = campaign.RunSpec(experiment="srv-compare", label=variant, case=case, scenario=scenario,
                            switch_time_s=20.0, scenario_param=0.5)
    protocol = {}
    original = campaign.build_runner

    def build_with_srv2(c):
        runner, engine = original(c)
        if variant != "murmur":
            p = make_protocol(variant, len(engine.points), seed)
            engine.ranging_protocol = p
            protocol["p"] = p
        return runner, engine

    campaign.build_runner = build_with_srv2
    t0 = time.perf_counter()
    try:
        row = campaign.run_spec(spec)
    finally:
        campaign.build_runner = original
        if "p" in protocol:
            protocol["p"].close()
    out = dict(variant=variant, structure=structure, scenario=scenario, seed=seed, spacing_m=spacing,
               duration_s=duration, wall_s=round(time.perf_counter() - t0, 1))
    out.update({k: row.get(k) for k in MOVING_KEEP})
    return out


if __name__ == "__main__":
    path, seeds = sys.argv[1], int(sys.argv[2])
    variants, structures = sys.argv[3].split(","), sys.argv[4].split(",")
    duration = float(sys.argv[5]) if len(sys.argv) > 5 else 60.0
    spacing = float(sys.argv[6]) if len(sys.argv) > 6 else 3.0
    with open(path, "a") as f:
        for st in structures:
            for v in variants:
                for s in range(1, seeds + 1):
                    f.write(json.dumps(run_one(v, st, s, duration, spacing)) + "\n")
                    f.flush()
