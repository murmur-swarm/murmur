"""Record one simulation run for the 3-D replay page (simulator/experiments/templates/replay_template.html).

Runs one campaign case (simulator/experiments/campaign.py: protocol, cycle-
synchronous filter, collision avoidance, step-6 control) with a schedule of
target changes and writes a self-contained HTML replay: the template with the
recorded data embedded as ``const DATA = {...};``.

Recorded every ``--frame-dt`` seconds:
* true positions; drone 1's estimate of the formation (its filter copy's
  relative positions, placed at drone 1's true position, so the offset of a
  ghost from its drone is drone 1's estimation error, including the formation's
  unobservable common rotation);
* the target formation, rigidly fitted to the current positions (rotation
  about the vertical and translation), so the page can show where each drone
  should be;
* pairs whose ranges reached drone 1's copy during the frame (UWB links);
* formation RMS (dither removed), closest pair, pairs inside the safety
  distance, collision and near-miss counts, ranging ratio, copy divergence.

The simulation models relative motion only; the page lifts the formation by
``--display-altitude`` metres so it is drawn above the ground grid.

Example (the showcase replay):
    python -m simulator.experiments.replay_export --structure layers:8 --duration 70 \\
        --events 20:swap 40:shrink:0.5 --out replay_showcase.html
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

from simulator.experiments.campaign import make_case
from simulator.experiments.ekf_ladder_diagnostic import build_runner

TEMPLATE = Path(__file__).resolve().parent / "templates" / "replay_template.html"
EVENT_HE = {"swap": "החלפת מקומות", "shrink": "כיווץ", "squeeze": "דחיסה"}


def parse_event(text: str) -> dict:
    """"20:swap", "40:shrink:0.5", "30:swap:3,4" (drones numbered from 1)."""
    parts = text.split(":")
    event = {"t": float(parts[0]), "kind": parts[1]}
    if event["kind"] == "shrink":
        event["factor"] = float(parts[2]) if len(parts) > 2 else 0.5
    elif event["kind"] == "swap":
        a, b = (parts[2].split(",") if len(parts) > 2 else ("1", "2"))
        event["pair"] = (int(a) - 1, int(b) - 1)
    elif event["kind"] == "squeeze":
        event["spacing"] = float(parts[2]) if len(parts) > 2 else 0.9
    else:
        raise ValueError(f"unknown event {text!r}")
    return event


def _fit_yaw(target: np.ndarray, actual: np.ndarray) -> np.ndarray:
    """Target points rotated about z and translated onto ``actual`` (least squares)."""
    tc, ac = target.mean(axis=0), actual.mean(axis=0)
    a, b = target[:, :2] - tc[:2], actual[:, :2] - ac[:2]
    angle = np.arctan2(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]), np.sum(a * b))
    c, s = np.cos(angle), np.sin(angle)
    out = target - tc
    out[:, :2] = out[:, :2] @ np.array([[c, s], [-s, c]])
    return out + ac


def record(args) -> dict:
    overrides = {}
    if args.no_avoidance:
        overrides["collision_avoidance"] = False
    if args.frame_loss:
        overrides["ranging_frame_loss"] = args.frame_loss
    case = make_case(args.structure, args.seed, args.duration, spacing_m=args.spacing, **overrides)
    runner, engine = build_runner(case)
    cfg = engine.cfg
    dt = float(cfg.runtime.dt)
    n = len(engine.points)
    three_d = cfg.spatial_dimension.axis_count == 3
    targets = runner.simulation_inputs.targets
    base_points = np.asarray(targets.desired_points, dtype=float)
    if base_points.shape[1] == 2:
        base_points = np.column_stack([base_points, np.zeros(n)])
    base_d = np.asarray(targets.desired_distances, dtype=float)
    base_h = np.asarray(targets.desired_relative_altitudes, dtype=float)
    events = sorted((parse_event(e) for e in args.events), key=lambda e: e["t"])

    # Targets in force: drone k goes to base point perm[k], scaled by ``scale``.
    state = {"perm": np.arange(n), "scale": 1.0, "d": base_d, "h": base_h, "changed": False}

    def apply(event):
        perm = state["perm"].copy()
        if event["kind"] == "swap":
            a, b = event["pair"]
            perm[[a, b]] = perm[[b, a]]
        elif event["kind"] == "shrink":
            state["scale"] *= event["factor"]
        elif event["kind"] == "squeeze":
            iu = np.triu_indices(n, k=1)
            state["scale"] = event["spacing"] / float(base_d[iu].min())
        state["perm"] = perm
        state["d"] = base_d[np.ix_(perm, perm)] * state["scale"]
        state["h"] = base_h[np.ix_(perm, perm)] * state["scale"]
        state["changed"] = True

    original_goal = engine._update_point_goal

    def goal(point_index, point):
        original_goal(point_index, point)
        if state["changed"]:
            point.desired_distances = state["d"][point_index].copy()
            point.desired_relative_altitudes = state["h"][point_index].copy()
            if engine._uses_native_guidance_runtime:
                engine.controllers[point_index].configure_native_runtime(
                    point.desired_distances, point.desired_relative_altitudes
                )

    engine._update_point_goal = goal

    avoid = cfg.runtime
    d_s = float(avoid.collision_safety_distance_m)
    iu, ju = np.triu_indices(n, k=1)
    steps = int(round(args.duration / dt))
    every = max(1, int(round(args.frame_dt / dt)))
    frames, links = [], set()
    pending = list(events)
    label = "התכנסות"
    started = time.perf_counter()
    for k in range(steps):
        t = k * dt
        while pending and t >= pending[0]["t"]:
            event = pending.pop(0)
            apply(event)
            label = EVENT_HE[event["kind"]]
            if event["kind"] == "swap":
                label += f" {event['pair'][0] + 1}↔{event['pair'][1] + 1}"
            elif event["kind"] == "shrink":
                label += f" ×{event['factor']:g}"
        points = engine.step()
        deliveries = engine.last_range_deliveries
        if deliveries:
            links |= set(deliveries[0].ranges)
        if (k + 1) % every:
            continue
        t_now = (k + 1) * dt
        pos = np.asarray([p.position for p in points], dtype=float)
        if pos.shape[1] == 2:
            pos = np.column_stack([pos, np.zeros(n)])
        clean = pos.copy()
        dither = engine._dither
        if dither is not None:
            off = np.asarray([dither.derivatives(i, t_now)[0] for i in range(n)])
            clean[:, : off.shape[1]] -= off
        rel = clean[ju] - clean[iu]
        err = np.linalg.norm(rel, axis=1) - state["d"][iu, ju]
        sq = err**2
        if three_d:
            sq = np.concatenate([sq, (rel[:, 2] - state["h"][iu, ju]) ** 2])
        dist = np.linalg.norm(pos[ju] - pos[iu], axis=1)
        own = engine.swarm_filters[0]
        est = np.zeros((n, 3))
        for j in range(n):
            e = own.position_of(j)
            est[j, : e.shape[0]] = e
        est += pos[0]
        target = _fit_yaw(base_points[state["perm"]] * state["scale"], pos)
        safety = engine.safety_monitor.report
        stats = engine.ranging_protocol.stats if engine.ranging_protocol is not None else None
        r2 = lambda a: np.round(a, 3).tolist()
        frames.append(
            dict(
                t=round(t_now, 2),
                pos=r2(pos),
                est=r2(est),
                tgt=r2(target),
                links=sorted([int(a), int(b)] for a, b in links),
                close=[[int(iu[m]), int(ju[m])] for m in np.flatnonzero(dist < d_s)],
                rms=round(float(np.sqrt(sq.mean())), 4),
                col=int(safety.collisions),
                near=int(safety.near_misses),
                rr=round(float(stats.ranging_ratio), 3) if stats is not None else None,
                div=round(float(engine.copy_divergence_max_m), 3),
                ev=label,
            )
        )
        links = set()
        if len(frames) % 50 == 0:
            print(f"  t = {t_now:.0f} s, formation RMS {frames[-1]['rms'] * 100:.1f} cm, "
                  f"{time.perf_counter() - started:.0f} s wall", flush=True)

    safety = engine.safety_monitor.report
    protocol = engine.ranging_protocol
    return dict(
        meta=dict(
            n=n,
            structure=args.structure,
            three_d=three_d,
            seed=args.seed,
            duration=args.duration,
            spacing=args.spacing,
            d_s=d_s,
            d_min=float(avoid.collision_min_distance_m),
            body_r=float(avoid.drone_radius_m),
            body_h=float(avoid.drone_half_height_m),
            avoidance=bool(avoid.collision_avoidance),
            timing=case.ranging_timing,
            cycle_ms=round(protocol.timing.cycle_s * 1000, 1) if protocol is not None else None,
            frame_loss=case.ranging_frame_loss,
            alt=args.display_altitude,
            events=[dict(t=e["t"], kind=e["kind"]) for e in events],
            collisions=int(safety.collisions),
            near_misses=int(safety.near_misses),
            min_sep=round(float(safety.min_separation_m), 3),
        ),
        frames=frames,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--structure", default="layers:8")
    parser.add_argument("--spacing", type=float, default=3.0)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--duration", type=float, default=70.0)
    parser.add_argument("--events", nargs="*", default=["20:swap", "40:shrink:0.5"])
    parser.add_argument("--no-avoidance", action="store_true")
    parser.add_argument("--frame-loss", type=float, default=0.0)
    parser.add_argument("--frame-dt", type=float, default=0.1)
    parser.add_argument("--display-altitude", type=float, default=6.0)
    parser.add_argument("--out", type=Path, default=Path("replay.html"))
    args = parser.parse_args()

    data = record(args)
    page = TEMPLATE.read_text(encoding="utf-8").replace(
        "/*DATA*/null", json.dumps(data, separators=(",", ":"), ensure_ascii=False)
    )
    args.out.write_text(page, encoding="utf-8")
    m = data["meta"]
    print(f"wrote {args.out}: {len(data['frames'])} frames, collisions {m['collisions']}, "
          f"near misses {m['near_misses']}, min separation {m['min_sep']:.2f} m")


if __name__ == "__main__":
    main()
