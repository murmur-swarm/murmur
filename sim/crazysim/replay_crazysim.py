#!/usr/bin/env python3
"""Turn a run_swarm.py run (CrazySim + real Crazyflie firmware) into the same
self-contained 3-D replay page as the Python simulator
(simulator/experiments/templates/replay_template_en.html).

Recorded every --frame-dt seconds of swarm time (from the run's traj.csv at 50 Hz
and the firmware logs):
* true positions (the drones really take off from the ground and fly at --z);
* drone 1's estimate of the formation (its swarm-EKF copy, MS EST lines every
  0.5 s), placed at drone 1's true position; 2-D runs estimate x/y only, so the
  estimate is drawn at each drone's true height;
* the current target formation fitted to the swarm (rotation about z and
  translation), the formation RMS as run_swarm.py scores it (dither removed);
* pairs inside the firmware's safety distance (0.6 m), body contacts and near misses.

Usage: run the flight with run_swarm.py, then pass the SAME scenario arguments:
    python3 run_swarm.py --n 10 --spacing 3 --seconds 100 --scenario swap --switch 30 --out /tmp/cs
    python3 replay_crazysim.py /tmp/cs/n10_swap_s3_realistic_seed1 --n 10 --spacing 3 \
        --scenario swap --switch 30 --out swap.html --title "..." --story "0|..." ...
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, HERE)
import run_swarm as rs  # noqa: E402

TEMPLATE = os.path.join(ROOT, 'simulator', 'experiments', 'templates', 'replay_template_en.html')
D_S, D_MIN = 0.6, 0.3            # firmware/murmur_app/murmur_app.c: avoidance safety / min distance
BODY_R, BODY_H = 0.06, 0.03      # Crazyflie 2.1 (92 mm motor to motor), for contact detection


def fit_yaw(target: np.ndarray, actual: np.ndarray, three_d: bool) -> np.ndarray:
    tc, ac = target.mean(axis=0), actual.mean(axis=0)
    a, b = target[:, :2] - tc[:2], actual[:, :2] - ac[:2]
    ang = math.atan2(float(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])), float(np.sum(a * b)))
    c, s = math.cos(ang), math.sin(ang)
    out = target - tc
    out[:, :2] = out[:, :2] @ np.array([[c, s], [-s, c]])
    out = out + ac
    if not three_d:
        out[:, 2] = actual[:, 2]
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('run_dir')
    ap.add_argument('--n', type=int, required=True)
    ap.add_argument('--structure', default='ring', choices=['ring', 'layers'])
    ap.add_argument('--spacing', type=float, default=1.5)
    ap.add_argument('--scenario', default='hold')
    ap.add_argument('--param', type=float, default=0.5)
    ap.add_argument('--switch', type=float, default=20.0)
    ap.add_argument('--start', type=float, default=6.0)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--loss', type=float, default=0.0)
    ap.add_argument('--dither', type=float, default=0.05)
    ap.add_argument('--dither-hz', type=float, default=0.25)
    ap.add_argument('--frame-dt', type=float, default=0.1)
    ap.add_argument('--title', default='')
    ap.add_argument('--story', action='append', default=[], metavar='T|TEXT')
    ap.add_argument('--show', nargs='*', default=[])
    ap.add_argument('--out', required=True)
    ap.add_argument('--json', default='')
    args = ap.parse_args()

    n, run_dir = args.n, args.run_dir
    targets, three_d = rs.structure_targets(args.structure, n, args.spacing)
    targets2 = rs.targets_after(args.scenario, targets, args.param)

    # firmware logs: swarm time origin, drone 1's estimate, cycle period
    t0_ms, est, cyc = None, [], []
    for i in range(n):
        for line in open(os.path.join(run_dir, str(i), 'out.log')):
            m = rs.LINE.match(line.strip())
            if not m:
                continue
            kind, sub, body, t_ms = m[1], m[2], m[3], int(m[4])
            if kind == 'MU' and sub == 'CYC' and ' id=0 ' in f' {body} ':
                if i == 0:
                    cyc.append(t_ms)
                    if t0_ms is None:
                        t0_ms = t_ms
            if i == 0 and kind == 'MS' and sub == 'EST':
                r = rs.EST_R.search(body)
                if r:
                    try:
                        e = np.array([[float(v) for v in p.split(',')] for p in r[2].split(';')])
                    except ValueError:
                        continue
                    if e.shape == (n - 1, 3) and np.isfinite(e).all():
                        est.append((t_ms / 1000.0, e))
    cycle_ms = round(float(np.median(np.diff(cyc))), 1) if len(cyc) > 2 else None

    data = np.genfromtxt(os.path.join(run_dir, 'traj.csv'), delimiter=',', names=True)
    times = np.unique(data['t'])
    pos = np.full((times.size, n, 3), np.nan)
    idx = np.searchsorted(times, data['t'])
    ag = data['agent'].astype(int)
    pos[idx, ag, 0], pos[idx, ag, 1], pos[idx, ag, 2] = data['x'], data['y'], data['z']
    ok = ~np.isnan(pos).any(axis=(1, 2))
    times, pos = times[ok], pos[ok]
    t_sw0 = (t0_ms or 500) / 1000.0
    tau = times - t_sw0

    clean = pos.copy()                     # dither removed (known offsets), as run_swarm scores
    if args.dither > 0:
        k = np.arange(n, dtype=float)
        w = 2.0 * np.pi * (args.dither_hz + 0.02 * k)
        phi = 2.0 * np.pi * k / n
        td = np.clip(tau - args.start, 0.0, None)[:, None]
        clean[:, :, 0] -= args.dither * (np.cos(w * td + phi) - np.cos(phi))
        clean[:, :, 1] -= args.dither * (np.sin(w * td + phi) - np.sin(phi))
    rms, _ = rs.formation_errors(clean, targets, three_d)
    if targets2 is not None:
        rms2, _ = rs.formation_errors(clean, targets2, three_d)
        rms = np.where(tau >= args.switch, rms2, rms)

    iu, ju = np.triu_indices(n, k=1)
    all_pairs = [[int(a), int(b)] for a, b in zip(iu, ju)]
    frames, contact, near = [], set(), set()
    collisions = near_misses = 0
    min_sep = math.inf
    e_k = -1
    step = max(1, int(round(args.frame_dt / float(np.median(np.diff(times))))))
    for k in range(0, times.size, step):
        t, p = float(tau[k]), pos[k]
        if t < 0:
            continue
        d = np.linalg.norm(p[ju] - p[iu], axis=1)
        flying = t >= args.start
        if flying:
            min_sep = min(min_sep, float(d.min()))
        hor = np.linalg.norm((p[ju] - p[iu])[:, :2], axis=1)
        vert = np.abs(p[ju, 2] - p[iu, 2])
        touching = {m for m in range(d.size) if hor[m] < 2 * BODY_R and vert[m] < 2 * BODY_H}
        collisions += len(touching - contact)
        contact = touching
        inside = {m for m in range(d.size) if d[m] < D_MIN} if flying else set()
        near_misses += len(inside - near)
        near = inside
        while e_k + 1 < len(est) and est[e_k + 1][0] <= times[k]:
            e_k += 1
        e = np.array(p, dtype=float)
        if e_k >= 0:
            rel = est[e_k][1]
            e[1:, :2] = p[0, :2] + rel[:, :2]
            if three_d:
                e[1:, 2] = p[0, 2] + rel[:, 2]
        switched = targets2 is not None and t >= args.switch
        tgt = fit_yaw(targets2 if switched else targets, clean[k], three_d)
        if not flying:
            label = 'take-off'
        elif switched:
            label = ('swap 1↔2' if args.scenario == 'swap' else f'shrink ×{args.param:g}')
        else:
            label = 'formation control'
        r3 = lambda a: np.round(a, 3).tolist()
        frames.append(dict(
            t=round(t, 2), pos=r3(p), est=r3(e), tgt=r3(tgt),
            links=all_pairs if flying else [],
            close=[all_pairs[m] for m in np.flatnonzero(d < D_S)] if flying else [],
            rms=round(float(rms[k]), 4), col=collisions, near=near_misses,
            rr=None, div=None, ev=label))

    events = [dict(t=args.start, kind='start')]
    if targets2 is not None:
        events.append(dict(t=args.switch, kind=args.scenario))
    out = dict(meta=dict(
        n=n, sim='crazysim', title=args.title, structure=f'{args.structure}:{n}', three_d=three_d,
        seed=args.seed, duration=round(float(tau[-1]), 1), spacing=args.spacing, d_s=D_S, d_min=D_MIN,
        body_r=BODY_R, body_h=BODY_H, avoidance=True, timing='anchored', cycle_ms=cycle_ms,
        frame_loss=args.loss, alt=0.0, events=events, collisions=collisions, near_misses=near_misses,
        min_sep=round(min_sep, 3),
        story=[dict(t=float(x.split('|', 1)[0]), text=x.split('|', 1)[1]) for x in args.story],
        show=list(args.show)), frames=frames)
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as fh:
            json.dump(out, fh, separators=(',', ':'))
    page = open(TEMPLATE, encoding='utf-8').read().replace(
        '/*DATA*/null', json.dumps(out, separators=(',', ':'), ensure_ascii=False))
    with open(args.out, 'w', encoding='utf-8') as fh:
        fh.write(page)
    tail = [f['rms'] for f in frames if f['t'] >= frames[-1]['t'] - 0.2 * (frames[-1]['t'] - args.start)]
    print(f'wrote {args.out}: {len(frames)} frames, final RMS {100 * float(np.median(tail)):.1f} cm, '
          f'min separation {min_sep:.2f} m, contacts {collisions}, cycle {cycle_ms} ms')
    return 0


if __name__ == '__main__':
    sys.exit(main())
