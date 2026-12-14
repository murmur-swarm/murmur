"""Follow-the-leader: drone 1 flies a GNSS path, the others follow from UWB + IMU only.

Drone 1 (index 0; already the timing reference and the estimator's state origin)
replaces its formation command by a GNSS path tracker; it keeps its known
excitation (dither feed-forward), tilt disturbance, and command hold, which the
harness adds after guidance. The followers run the unchanged guidance on their
swarm-EKF copy. GNSS error: Gauss-Markov position error (std GNSS_POS_STD_M per
horizontal axis, time constant GNSS_TAU_S) and white velocity noise.

Path (horizontal): hover until T_MOVE_S, then STRAIGHT_M straight along +x,
a 90-degree left turn of radius TURN_R_M, STRAIGHT_M straight, stop
(longitudinal acceleration PATH_ACC_MPS2), and hold for HOLD_AFTER_S.
Speed 0 = control: the leader holds its GNSS position for the same duration.

usage: python -m simulator.experiments.leader_follow OUT.jsonl [--structures ring:6,ring:8,ring:10]
        [--speeds 0,0.5,1.0] [--seeds 1-5] [--jobs N] [--no-control]
Leader modes: "add" (default; GNSS tracker added to drone 1's formation command) and
"replace" (tracker only); "none" = no leader (control run, reports the swarm's drift).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import time
from multiprocessing import Pool

import numpy as np

from simulator.experiments import campaign
from simulator.experiments import random_start as R

T_MOVE_S = 30.0
HOLD_AFTER_S = 40.0
STRAIGHT_M = 20.0
TURN_R_M = 6.0
PATH_ACC_MPS2 = 0.5
GNSS_POS_STD_M = 0.5
GNSS_TAU_S = 20.0
GNSS_VEL_STD_MPS = 0.05
KP, KV, A_MAX = 1.0, 2.0, 3.0
LEADER = 0
# "replace": the leader's command is the GNSS tracker only; "add": the leader keeps
# its formation (pair) terms and adds the GNSS tracker on top
LEADER_MODE = "add"


def reference_path(speed: float, dt: float):
    """Times, positions, velocities, accelerations (2-D, relative to the start) of the leader path."""
    total = 2 * STRAIGHT_M + TURN_R_M * math.pi / 2
    if speed <= 0.0:
        dur = T_MOVE_S + 60.0 + HOLD_AFTER_S
        n = int(round(dur / dt)) + 1
        z = np.zeros((n, 2))
        return np.arange(n) * dt, z, z.copy(), z.copy(), (T_MOVE_S, T_MOVE_S + 60.0)
    t, s, d, psi = 0.0, 0.0, 0.0, 0.0
    T, P, V = [], [], []
    pos = np.zeros(2)
    moving = True
    t_end = None
    while True:
        if t >= T_MOVE_S and moving:
            remaining = total - d
            if remaining <= s * s / (2 * PATH_ACC_MPS2) + 1e-9:
                s = max(0.0, s - PATH_ACC_MPS2 * dt)
            else:
                s = min(speed, s + PATH_ACC_MPS2 * dt)
            if s <= 0.0 and d > 0.5 * total:
                moving, t_end = False, t
            step = s * dt
            if STRAIGHT_M <= d < STRAIGHT_M + TURN_R_M * math.pi / 2:
                psi = min(math.pi / 2, psi + step / TURN_R_M)
            d += step
            pos = pos + step * np.array([math.cos(psi), math.sin(psi)])
        vel = s * np.array([math.cos(psi), math.sin(psi)]) if moving and t >= T_MOVE_S else np.zeros(2)
        T.append(t)
        P.append(pos.copy())
        V.append(vel)
        if t_end is not None and t >= t_end + HOLD_AFTER_S:
            break
        t += dt
    T, P, V = np.asarray(T), np.asarray(P), np.asarray(V)
    A = np.gradient(V, dt, axis=0)
    return T, P, V, A, (T_MOVE_S, t_end)


def run(job: dict) -> dict:
    started = time.perf_counter()
    st, seed, speed = job["structure"], int(job["seed"]), float(job["speed"])
    mode = job.get("mode", LEADER_MODE)          # add | replace | none (no leader: plain hold)
    case0 = campaign.make_case(st, seed, 10.0, spacing_m=3.0, preset="paper", guidance_start_s=0.0)
    dt = 0.01
    T, P, V, A, (t_move, t_stop) = reference_path(speed, dt)
    duration = float(T[-1])
    case = campaign.make_case(st, seed, duration, spacing_m=3.0, preset="paper", guidance_start_s=0.0)
    runner, engine = R.build_runner(case)
    assert abs(float(engine.cfg.runtime.dt) - dt) < 1e-12
    n = len(engine.points)
    axes = engine.cfg.spatial_dimension.axis_count
    three_d = axes == 3
    rng = np.random.default_rng(70_000 + seed)
    p0 = np.asarray(engine.points[LEADER].position, float)[:2].copy()

    gnss = {"e": rng.normal(0.0, GNSS_POS_STD_M, 2), "t": 0.0}
    phi = math.exp(-dt / GNSS_TAU_S)
    step_idx = {"k": 0}
    strategy = engine.control_strategy
    original = strategy.compute_desired_acceleration

    def leader_command(point_index, point):
        out = original(point_index, point)
        if point_index != LEADER:
            return out
        k = min(step_idx["k"], len(T) - 1)
        pos = np.asarray(point.position, float)[:2] + gnss["e"]
        vel = np.asarray(point.velocity, float)[:2] + rng.normal(0.0, GNSS_VEL_STD_MPS, 2)
        a = A[k] + KP * (p0 + P[k] - pos) + KV * (V[k] - vel)
        norm = float(np.linalg.norm(a))
        if norm > A_MAX:
            a = a * (A_MAX / norm)
        cmd = np.zeros(axes) if out is None else np.asarray(out, float).copy()
        if mode == "add":
            cmd[:2] = cmd[:2] + a
        else:
            cmd[:2] = a
        return cmd

    if mode != "none":
        strategy.compute_desired_acceleration = leader_command

    targets = runner.simulation_inputs.targets
    base_d = np.asarray(targets.desired_distances, float)
    base_h = np.asarray(targets.desired_relative_altitudes, float)
    iu, ju = np.triu_indices(n, k=1)
    every = max(1, int(round(0.1 / dt)))
    steps = int(round(duration / dt))
    times, rms, angle_true, ang_est = [], [], [], []
    init_true = None
    lead_err = []
    failure, diverged = "", False
    for k_step in range(steps):
        step_idx["k"] = k_step
        gnss["e"] = phi * gnss["e"] + math.sqrt(1 - phi * phi) * rng.normal(0.0, GNSS_POS_STD_M, 2)
        try:
            points = engine.step()
        except Exception as exc:  # noqa: BLE001
            failure, diverged = f"{type(exc).__name__} @ {k_step * dt:.2f}s: {exc}"[:200], True
            break
        if k_step % every:
            continue
        tt = (k_step + 1) * dt
        pos = np.asarray([p.position for p in points], float)
        if not np.all(np.isfinite(pos)):
            failure, diverged = "non-finite state", True
            break
        if not three_d:
            pos[:, 2] = 0.0
        kk = min(k_step + 1, len(T) - 1)
        lead_err.append(float(np.linalg.norm(pos[LEADER, :2] - (p0 + P[kk]))))
        dither = engine._dither
        pc = pos.copy()
        if dither is not None:
            offs = np.asarray([dither.derivatives(i, tt)[0] for i in range(n)])
            pc[:, : offs.shape[1]] -= offs
        rel = pc[ju] - pc[iu]
        err = np.linalg.norm(rel, axis=1) - base_d[iu, ju]
        sq = err ** 2
        if three_d:
            sq = np.concatenate([sq, (rel[:, 2] - base_h[iu, ju]) ** 2])
        value = float(np.sqrt(sq.mean()))
        times.append(tt)
        rms.append(value)
        # orientation of the true formation (best-fit rotation about the vertical vs its start)
        cur = pc[:, :2] - pc[:, :2].mean(axis=0)
        if init_true is None and tt >= t_move - 0.05:
            init_true = cur.copy()
        if init_true is not None:
            h = init_true.T @ cur
            angle_true.append(math.degrees(math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])))
        try:
            est = np.vstack([engine.swarm_filters[0].position_of(i) for i in range(n)])[:, :2]
            er, tr = est[1:] - est[0], pc[1:, :2] - pc[0, :2]
            a_, _ = R._rotation_and_shape(er, tr)
            ang_est.append(float(abs(a_)))
        except Exception:  # noqa: BLE001
            ang_est.append(180.0)
        if value > 100.0:
            failure, diverged = "formation error > 100 m", True
            break

    t_arr, r_arr = np.asarray(times), np.asarray(rms)
    pre = r_arr[(t_arr >= t_move - 10.0) & (t_arr < t_move)]
    mov = r_arr[(t_arr >= t_move) & (t_arr < t_stop)]
    tail = r_arr[t_arr >= t_stop + HOLD_AFTER_S - 20.0]
    final = float(np.median(tail)) if tail.size else float("inf")
    diverged = diverged or final > campaign.DIVERGED_RMS_M
    ae = np.asarray(ang_est) if ang_est else np.asarray([np.nan])
    at = np.asarray(angle_true) if angle_true else np.asarray([np.nan])
    safety = engine.safety_monitor.report
    tmask = (t_arr >= t_move) & (t_arr < t_stop)
    return dict(
        structure=st, seed=seed, speed=speed, leader_mode=mode, n=n, duration_s=duration, move_s=(t_stop - t_move),
        converged=bool((not diverged) and final <= campaign.CONVERGED_RMS_M), diverged=bool(diverged),
        pre_rms_m=float(np.median(pre)) if pre.size else None,
        move_median_rms_m=float(np.median(mov)) if mov.size else None,
        move_p95_rms_m=float(np.percentile(mov, 95)) if mov.size else None,
        move_max_rms_m=float(np.max(mov)) if mov.size else None,
        final_rms_m=final,
        est_rot_move_max_deg=float(np.nanmax(ae[: len(t_arr)][tmask[: len(ae)]])) if tmask.any() else None,
        est_rot_final_deg=float(np.nanmedian(ae[-200:])),
        true_formation_turn_deg=float(at[-1]) if at.size else None,
        # mode none: drift of drone 1 from its start position (P = 0 at speed 0)
        leader_path_err_median_m=float(np.median(lead_err)) if lead_err else None,
        leader_path_err_max_m=float(np.max(lead_err)) if lead_err else None,
        collisions=int(safety.collisions), min_separation_m=float(safety.min_separation_m),
        failure=failure, wall_s=round(time.perf_counter() - started, 1),
    )


def _safe(job):
    try:
        return run(job)
    except Exception as exc:  # noqa: BLE001
        return dict(job, error=f"{type(exc).__name__}: {exc}"[:300])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--structures", default="ring:6,ring:8,ring:10")
    ap.add_argument("--speeds", default="0,0.5,1.0")
    ap.add_argument("--seeds", default="1-5")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--no-control", dest="control", action="store_false",
                    help="skip the no-leader control (plain hold, measures the swarm's drift)")
    a = ap.parse_args()
    lo, _, hi = a.seeds.partition("-")
    seeds = range(int(lo), int(hi or lo) + 1)
    done = set()
    if os.path.exists(a.out):
        for line in open(a.out):
            r = json.loads(line)
            if "error" not in r:
                done.add((r["structure"], r.get("leader_mode", "add"), float(r["speed"]), int(r["seed"])))
    variants = [("add", float(v)) for v in a.speeds.split(",")] + ([("none", 0.0)] if a.control else [])
    jobs = [dict(structure=st, speed=v, seed=s, mode=m) for st in a.structures.split(",")
            for m, v in variants for s in seeds if (st, m, v, s) not in done]
    jobs.sort(key=lambda j: -int(j["structure"].split(":")[1]) * (1.5 if 0 < j["speed"] < 1 else 1.0))
    print(f"{len(jobs)} runs, {a.jobs} parallel", flush=True)
    t0 = time.time()
    with open(a.out, "a") as f, Pool(a.jobs, maxtasksperchild=2) as pool:
        for k, r in enumerate(pool.imap_unordered(_safe, jobs), 1):
            f.write(json.dumps(r) + "\n")
            f.flush()
            el = time.time() - t0
            print(f"{k}/{len(jobs)} {r.get('structure')} {r.get('leader_mode')} v={r.get('speed')} s={r.get('seed')} "
                  f"final={r.get('final_rms_m', float('nan')):.3f} move_med={r.get('move_median_rms_m')} "
                  f"{r.get('error', '')} | {el / 60:.1f} min, ~{el / k * (len(jobs) - k) / 60:.0f} min left", flush=True)


if __name__ == "__main__":
    for v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ.setdefault(v, "1")
    main()
