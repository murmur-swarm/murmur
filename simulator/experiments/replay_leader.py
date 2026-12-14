"""Record a follow-the-leader run (simulator/experiments/leader_follow.py) for the
English 3-D replay page (templates/replay_template_en.html).

Drone 1 flies a GNSS path (hover, 20 m straight, 90-degree turn of radius 6 m,
20 m straight, stop, hold) with its GNSS tracker added to its formation command;
the other drones have no GNSS and follow through the formation controller, using
UWB and IMU only. ``--mode none`` is the control: no leader, the formation holds
its shape and drifts as a whole.

Recorded every --frame-dt seconds, as replay_export.py: true positions, drone 1's
estimate, the target fitted to the swarm, ranges that reached drone 1's filter,
formation RMS (dither removed), safety counters, ranging ratio, copy divergence;
plus the leader's path (meta.path), its current reference point (frame.ref) and,
in frame.x, the leader's distance from its path (or, with no leader, drone 1's
distance from its start).

Example:
    python -m simulator.experiments.replay_leader --structure ring:6 --speed 1.0 --seed 1 \\
        --out leader.html --title "..." --story "0|..."
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

from simulator.experiments import campaign
from simulator.experiments import leader_follow as L
from simulator.experiments import random_start as R
from simulator.experiments.replay_export import TEMPLATES, _fit_yaw


def record(args) -> dict:
    st, seed, speed, mode = args.structure, int(args.seed), float(args.speed), args.mode
    dt = 0.01
    T, P, V, A, (t_move, t_stop) = L.reference_path(speed, dt)
    duration = float(T[-1])
    case = campaign.make_case(st, seed, duration, spacing_m=3.0, preset="paper", guidance_start_s=0.0)
    runner, engine = R.build_runner(case)
    n = len(engine.points)
    axes = engine.cfg.spatial_dimension.axis_count
    three_d = axes == 3
    rng = np.random.default_rng(70_000 + seed)
    p0 = np.asarray(engine.points[L.LEADER].position, float)[:2].copy()
    start_centre = np.asarray([p.position for p in engine.points], float)[:, :2].mean(axis=0)
    gnss = {"e": rng.normal(0.0, L.GNSS_POS_STD_M, 2)}
    phi = math.exp(-dt / L.GNSS_TAU_S)
    step_idx = {"k": 0}
    strategy = engine.control_strategy
    original = strategy.compute_desired_acceleration

    def leader_command(point_index, point):          # as leader_follow.run, mode "add"
        out = original(point_index, point)
        if point_index != L.LEADER:
            return out
        k = min(step_idx["k"], len(T) - 1)
        pos = np.asarray(point.position, float)[:2] + gnss["e"]
        vel = np.asarray(point.velocity, float)[:2] + rng.normal(0.0, L.GNSS_VEL_STD_MPS, 2)
        a = A[k] + L.KP * (p0 + P[k] - pos) + L.KV * (V[k] - vel)
        norm = float(np.linalg.norm(a))
        if norm > L.A_MAX:
            a = a * (L.A_MAX / norm)
        cmd = np.zeros(axes) if out is None else np.asarray(out, float).copy()
        cmd[:2] = cmd[:2] + a
        return cmd

    if mode != "none":
        strategy.compute_desired_acceleration = leader_command

    targets = runner.simulation_inputs.targets
    base_points = np.asarray(targets.desired_points, float)
    if base_points.shape[1] == 2:
        base_points = np.column_stack([base_points, np.zeros(n)])
    base_d = np.asarray(targets.desired_distances, float)
    base_h = np.asarray(targets.desired_relative_altitudes, float)
    cfg = engine.cfg
    d_s = float(cfg.runtime.collision_safety_distance_m)
    iu, ju = np.triu_indices(n, k=1)
    every = max(1, int(round(args.frame_dt / dt)))
    steps = int(round(duration / dt))
    frames, links = [], set()
    turn_a = t_move + (L.STRAIGHT_M / speed if speed > 0 else 0)
    r2 = lambda a: np.round(a, 3).tolist()
    for k in range(steps):
        step_idx["k"] = k
        gnss["e"] = phi * gnss["e"] + math.sqrt(1 - phi * phi) * rng.normal(0.0, L.GNSS_POS_STD_M, 2)
        points = engine.step()
        deliveries = engine.last_range_deliveries
        if deliveries:
            links |= set(deliveries[0].ranges)
        if (k + 1) % every:
            continue
        t_now = (k + 1) * dt
        pos = np.asarray([p.position for p in points], float)
        if pos.shape[1] == 2:
            pos = np.column_stack([pos, np.zeros(n)])
        if not three_d:
            pos[:, 2] = 0.0
        clean = pos.copy()
        dither = engine._dither
        if dither is not None:
            off = np.asarray([dither.derivatives(i, t_now)[0] for i in range(n)])
            clean[:, : off.shape[1]] -= off
        rel = clean[ju] - clean[iu]
        sq = (np.linalg.norm(rel, axis=1) - base_d[iu, ju]) ** 2
        if three_d:
            sq = np.concatenate([sq, (rel[:, 2] - base_h[iu, ju]) ** 2])
        dist = np.linalg.norm(pos[ju] - pos[iu], axis=1)
        own = engine.swarm_filters[0]
        est = np.zeros((n, 3))
        for j in range(n):
            e = own.position_of(j)
            est[j, : e.shape[0]] = e
        est += pos[0]
        kk = min(k + 1, len(T) - 1)
        ref = np.array([p0[0] + P[kk, 0], p0[1] + P[kk, 1], pos[L.LEADER, 2]])
        if mode == "none":
            label = "no leader: holding shape"
            x = float(np.linalg.norm(clean[:, :2].mean(axis=0) - start_centre))
        else:
            x = float(np.linalg.norm(pos[L.LEADER, :2] - ref[:2]))
            if speed <= 0 or t_now < t_move:
                label = "leader hovering"
            elif t_now < t_stop:
                moving = float(np.linalg.norm(V[kk])) > 1e-3
                label = ("leader turning" if turn_a <= t_now < turn_a + L.TURN_R_M * math.pi / 2 / speed
                         else "leader moving") if moving else "leader stopping"
            else:
                label = "leader stopped"
        safety = engine.safety_monitor.report
        stats = engine.ranging_protocol.stats if engine.ranging_protocol is not None else None
        frames.append(dict(
            t=round(t_now, 2), pos=r2(pos), est=r2(est), tgt=r2(_fit_yaw(base_points, pos)),
            links=sorted([int(a), int(b)] for a, b in links),
            close=[[int(iu[m]), int(ju[m])] for m in np.flatnonzero(dist < d_s)],
            rms=round(float(np.sqrt(sq.mean())), 4), col=int(safety.collisions), near=int(safety.near_misses),
            rr=round(float(stats.ranging_ratio), 3) if stats is not None else None,
            div=round(float(engine.copy_divergence_max_m), 3), ev=label, x=round(x, 3),
            ref=r2(ref) if mode != "none" else None))
        links = set()
        if len(frames) % 200 == 0:
            print(f"  t = {t_now:.0f} s, formation RMS {frames[-1]['rms'] * 100:.1f} cm", flush=True)

    safety = engine.safety_monitor.report
    protocol = engine.ranging_protocol
    events = []
    if mode != "none" and speed > 0:
        events = [dict(t=t_move, kind="leader starts"), dict(t=round(t_stop, 1), kind="leader stops")]
    path = None
    if mode != "none" and speed > 0:
        idx = np.linspace(0, len(P) - 1, 120).astype(int)
        path = [[round(float(p0[0] + P[i, 0]), 3), round(float(p0[1] + P[i, 1]), 3)] for i in idx]
    return dict(
        meta=dict(
            n=n, sim="python", title=args.title, structure=st, three_d=three_d, seed=seed,
            duration=duration, spacing=3.0, d_s=d_s, d_min=float(cfg.runtime.collision_min_distance_m),
            body_r=float(cfg.runtime.drone_radius_m), body_h=float(cfg.runtime.drone_half_height_m),
            avoidance=bool(cfg.runtime.collision_avoidance), timing=case.ranging_timing,
            cycle_ms=round(protocol.timing.cycle_s * 1000, 1) if protocol is not None else None,
            frame_loss=case.ranging_frame_loss, alt=args.display_altitude, events=events,
            collisions=int(safety.collisions), near_misses=int(safety.near_misses),
            min_sep=round(float(safety.min_separation_m), 3), preset="paper",
            leader=None if mode == "none" else L.LEADER, path=path,
            origin=[round(float(start_centre[0]), 3), round(float(start_centre[1]), 3)] if mode == "none" else None,
            extra_label="Formation drift from start" if mode == "none" else "Leader off its path",
            story=[dict(t=float(s.split("|", 1)[0]), text=s.split("|", 1)[1]) for s in args.story],
            show=list(args.show)),
        frames=frames)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--structure", default="ring:6")
    ap.add_argument("--speed", type=float, default=1.0, help="leader speed [m/s], 0 = hovering leader")
    ap.add_argument("--mode", default="add", choices=["add", "none"])
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--frame-dt", type=float, default=0.1)
    ap.add_argument("--display-altitude", type=float, default=3.0)
    ap.add_argument("--title", default="")
    ap.add_argument("--story", action="append", default=[], metavar="T|TEXT")
    ap.add_argument("--show", nargs="*", default=[])
    ap.add_argument("--lang", default="en", choices=["en"])
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args()
    data = record(args)
    page = TEMPLATES["en"].read_text(encoding="utf-8").replace(
        "/*DATA*/null", json.dumps(data, separators=(",", ":"), ensure_ascii=False))
    args.out.write_text(page, encoding="utf-8")
    m = data["meta"]
    print(f"wrote {args.out}: {len(data['frames'])} frames, collisions {m['collisions']}, "
          f"min separation {m['min_sep']:.2f} m")


if __name__ == "__main__":
    main()
