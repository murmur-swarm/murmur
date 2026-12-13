"""Second-round comparison campaign: Murmur vs IEEE 802.15.4z scheduled ranging.

Closed loop (Murmur's estimator + guidance, 3-m ring, known start):
  A  base hold, 60 s, N = 6, 8, 10, 12
  B  frame loss 2/5/10/20 %, hold 60 s, N = 6, 8, 10
  C  drone 1 (controller / timing reference) lands at 40 s of 120 s, member timeout 1 s, N = 6, 8, 10
  D  swap / shrink at 20 s of 100 s, N = 6, 8, 10
  C2 as C, but drone 3 is the 4z controller / murmur-host beacon sender and drone 3 lands (C loses
     drone 1, which is also the estimator's reference frame, so every variant fails there)
  E  Murmur with ideal (free) inertial sharing, hold 60 s, N = 6, 8, 10
Protocol level (P): frame loss 0/5/10/20 %, N = 5, 10, 15, 1 m/s, 3 seeds, 20 s.

Variants
  murmur           Murmur's own protocol model, paper preset (physical link model, cycle estimator,
                   inertial data in the reports)
  murmur-imuideal  same with ideal inertial sharing (E)
  murmur-host      Murmur's schedule (balanced blocks, one beacon per cycle, holdover, reports) in the
                   4z engine / srv medium: same medium, estimator mode and ideal inertial sharing as 4z
  4z-o2m-shared, 4z-pairwise-shared, 4z-o2m-local   srbaseline.ieee4z (controller RCM per round)
  4z-o2m-shared-ho controller hand-over to the lowest live drone after 0.1 s without RCMs (C)

usage: python3 experiments/campaign_4z.py OUTDIR [--jobs N] [--seeds 10] [--only A,B,...] [--dry]
Resumable: finished (experiment, variant, structure, scenario, loss, seed) rows are skipped.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from multiprocessing import Pool

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

HO_S = 0.1
CORE = ("murmur", "murmur-host", "4z-o2m-shared", "4z-pairwise-shared")


def jobs(seeds: int, only: set[str]):
    J = []

    def add(exp, variants, structures, scenario="hold", duration=60.0, losses=(0.0,), dropout=False, nseeds=seeds):
        for st in structures:
            for loss in losses:
                for v in variants:
                    for s in range(1, nseeds + 1):
                        J.append(dict(exp=exp, variant=v, structure=st, scenario=scenario, duration=duration,
                                      loss=loss, dropout=dropout, seed=s))
    R = lambda *ns: [f"ring:{n}" for n in ns]
    if "A" in only:
        add("A", CORE, R(6, 8, 10, 12))
        add("A", ("4z-o2m-local",), R(6, 8))
    if "B" in only:
        add("B", CORE, R(6, 8, 10), losses=(0.02, 0.05, 0.10, 0.20))
    if "C" in only:
        add("C", ("murmur", "murmur-host", "4z-o2m-shared", "4z-o2m-shared-ho"), R(6, 8, 10),
            duration=120.0, dropout=True)
    if "C2" in only:
        add("C2", ("murmur-host", "4z-o2m-shared", "4z-o2m-shared-ho"), R(6, 8, 10), duration=120.0, dropout=True)
    if "D" in only:
        for sc in ("swap", "shrink"):
            add("D", CORE, R(6, 8, 10), scenario=sc, duration=100.0)
    if "E" in only:
        add("E", ("murmur-imuideal",), R(6, 8, 10))
    if "P" in only:
        for n in (5, 10, 15):
            for loss in (0.0, 0.05, 0.10, 0.20):
                for p in ("murmur", "4z-o2m-shared", "4z-pairwise-shared"):
                    for s in range(1, 4):
                        J.append(dict(exp="P", variant=p, structure=f"n:{n}", scenario="move1", duration=20.0,
                                      loss=loss, dropout=False, seed=s))
    return J


def key(j):
    return (j["exp"], j["variant"], j["structure"], j["scenario"], float(j["loss"]), int(j["seed"]))


# --------------------------------------------------------------------- runs
def make_protocol(variant, n, seed, loss, controller=0):
    from srbaseline.closed_loop import IEEE4zProtocol
    from srbaseline.medium import MediumConfig
    cfg = MediumConfig(seed=seed, capture_probability=0.7, link_per=loss)
    if variant == "murmur-host":
        return IEEE4zProtocol(n, schedule="balanced", control="beacon", sharing="shared", cfg=cfg,
                              controller=controller)
    parts = variant.split("-")
    return IEEE4zProtocol(n, schedule=parts[1], sharing=parts[2], cfg=cfg,
                          handover_s=HO_S if variant.endswith("-ho") else None, controller=controller)


def run_closed(j):
    import srbaseline.closed_loop  # noqa: F401  (puts Murmur on sys.path)
    from simulator.experiments import campaign
    from simulator.experiments import random_start as R
    v, st, seed, dur = j["variant"], j["structure"], j["seed"], j["duration"]
    own = v.startswith("murmur") and v != "murmur-host"
    ov = {}
    if not own:
        ov.update(swarm_update_mode="immediate", imu_sharing="ideal")
    if v == "murmur-imuideal":
        ov.update(imu_sharing="ideal")
    if own and j["loss"] > 0:
        ov.update(ranging_frame_loss=j["loss"])
    if j["dropout"]:
        ov.update(member_timeout_s=1.0)
    drop = 2 if j["exp"] == "C2" else 0
    case = campaign.make_case(st, seed, dur, spacing_m=3.0, preset="paper", guidance_start_s=0.0, **ov)
    holder = {}

    def patch(original):
        def build(c):
            runner, engine = original(c)
            if not own:
                holder["p"] = make_protocol(v, len(engine.points), seed, j["loss"], controller=drop)
                engine.ranging_protocol = holder["p"]
            return runner, engine
        return build

    t0 = time.perf_counter()
    if j["scenario"] == "hold":
        orig = R.build_runner
        R.build_runner = patch(orig)
        try:
            spec = R.StartSpec(random_start=False)
            if j["dropout"]:
                spec = R.StartSpec(random_start=False, dropout_drone=drop, dropout_time_s=40.0, dropout_mode="lands")
            row = R.run(case, spec, label=v)
        finally:
            R.build_runner = orig
    else:
        orig = campaign.build_runner
        campaign.build_runner = patch(orig)
        try:
            spec = campaign.RunSpec(experiment="4z", label=v, case=case, scenario=j["scenario"],
                                    switch_time_s=20.0, scenario_param=0.5)
            row = campaign.run_spec(spec)
        finally:
            campaign.build_runner = orig
    out = dict(j)
    out["wall_s"] = round(time.perf_counter() - t0, 1)
    for k, val in row.items():
        if isinstance(val, (int, float, str, bool)) or val is None:
            out[k] = val
    if "p" in holder:
        p = holder["p"]
        out["ranges_delivered_per_drone_s"] = float(p.delivered.mean() / dur)
        out["handovers"] = int(p.medium.handovers)
    return out


def run_protocol(j):
    from experiments.compare_protocols import run_murmur
    from srbaseline.medium import MediumConfig
    n = int(j["structure"].split(":")[1])
    cfg = MediumConfig(seed=j["seed"], capture_probability=0.7, link_per=j["loss"])
    row = run_murmur(n, j["seed"], 1.0, j["duration"], cfg, protocol=j["variant"])
    out = dict(j)
    out.update(row)
    out["variant"] = j["variant"]
    return out


def run(j):
    try:
        return run_protocol(j) if j["exp"] == "P" else run_closed(j)
    except Exception as exc:  # keep the campaign going; the row records the error
        out = dict(j)
        out["error"] = f"{type(exc).__name__}: {exc}"[:300]
        return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--only", default="A,B,C,D,E,P")
    ap.add_argument("--dry", action="store_true")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, "campaign_4z.jsonl")
    done = set()
    if os.path.exists(path):
        for line in open(path):
            try:
                r = json.loads(line)
                if "error" not in r:
                    done.add(key(r))
            except ValueError:
                pass
    todo = [j for j in jobs(a.seeds, set(a.only.split(","))) if key(j) not in done]
    # longest first (N, duration, Murmur's own model is slowest) so the tail is short
    weight = lambda j: (j["duration"] * (int(j["structure"].split(":")[1]) ** 1.5)
                        * (2.0 if j["variant"].startswith("murmur") and j["variant"] != "murmur-host" else 1.0))
    todo.sort(key=weight, reverse=True)
    print(f"{len(todo)} runs to do ({len(done)} done), {a.jobs} parallel", flush=True)
    if a.dry:
        return
    t0 = time.time()
    with open(path, "a") as f, Pool(a.jobs, maxtasksperchild=4) as pool:
        for k, r in enumerate(pool.imap_unordered(run, todo), 1):
            f.write(json.dumps(r) + "\n")
            f.flush()
            if k % 10 == 0 or k == len(todo):
                el = time.time() - t0
                print(f"{k}/{len(todo)} done, {el / 60:.1f} min, ~{el / k * (len(todo) - k) / 60:.0f} min left"
                      + (f"  [error: {r['error'][:80]}]" if "error" in r else ""), flush=True)


if __name__ == "__main__":
    os.environ.setdefault("MURMUR_PATH", os.path.dirname(os.path.dirname(ROOT)))   # the Murmur repository
    for v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        os.environ.setdefault(v, "1")
    main()
