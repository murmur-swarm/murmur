#!/usr/bin/env python3
"""Phase D: closed-loop GNSS-denied formation flight in CrazySim.

Every drone runs the real firmware with the Murmur ranging core and the swarm
app (MURMUR_SITL_APP=murmur_swarm): ranges and R2 reports over the virtual
DW1000 / UWB medium -> its own cycle-synchronous swarm EKF copy -> formation
guidance -> roll/pitch setpoints, altitude on the barometric Kalman estimate.
CrazySim sends no pose (--no-pose). The app takes off by itself (auto-arm,
level attitude, altitude ramp on the barometric estimate, no x/y position
control: the high-level take-off would hold x/y on a drifting estimate) and
flies the formation from MURMUR_START_S (swarm time).

Scoring as in simulator/experiments/campaign.py: formation RMS of the pair
distance errors (and relative altitudes in 3-D) from the true trajectories
minus each drone's known dither offset (time origin = guidance start, as in
the app), final RMS = median of the last 20 %, converged <= 5 cm.

Usage: run_swarm.py --n 4 --spacing 1.5 --scenario hold --seconds 30 [--medium realistic]
       [--switch 20] [--param 0.5] [--loss 0.05] [--seed 1] [--out DIR] [--tag NAME]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

LINE = re.compile(r'^(MU|MS) (\w+) (.*) t_ms=(\d+)$')
CONVERGED_RMS_M = 0.05


def ring(n: int, spacing: float) -> np.ndarray:
    r = spacing / (2.0 * math.sin(math.pi / n))
    a = 2.0 * math.pi * np.arange(n) / n
    return np.column_stack([r * np.cos(a), r * np.sin(a), np.zeros(n)])


def structure_targets(structure: str, n: int, spacing: float) -> tuple[np.ndarray, bool]:
    """(targets, three_d). 'ring' = 2-D polygon at side ``spacing``; 'layers' =
    the simulator's 3-D two staggered rings (StructureType.TwoLayer), scaled
    so that the smallest pair distance is ``spacing`` (as campaign.make_case)."""
    if structure == 'ring':
        return ring(n, spacing), False
    if structure == 'layers':
        import sys
        sys.path.insert(0, os.path.abspath(os.path.join(HERE, '..', '..')))
        from simulator.experiments.ekf_ladder_diagnostic import nearest_neighbour_scale, resolve_structure
        from simulator.core.structures import get_structure  # noqa: E402
        st, _ = resolve_structure(f'layers:{n}')
        pts = np.asarray(get_structure(st, scale=nearest_neighbour_scale(st, spacing)), dtype=float)
        pts = pts - pts.mean(axis=0)
        return pts, True
    raise ValueError(structure)


def targets_after(scenario: str, base: np.ndarray, param: float) -> np.ndarray | None:
    if scenario == 'hold':
        return None
    if scenario == 'shrink':
        return base * param
    if scenario == 'swap':
        out = base.copy()
        out[[0, 1]] = out[[1, 0]]
        return out
    raise ValueError(scenario)


def fmt(points: np.ndarray) -> str:
    return ';'.join(f'{p[0]:.6f},{p[1]:.6f},{p[2]:.6f}' for p in points)


def formation_errors(pos: np.ndarray, targets: np.ndarray, three_d: bool):
    n = pos.shape[1]
    iu, ju = np.triu_indices(n, k=1)
    rel = pos[:, ju, :] - pos[:, iu, :]
    dist = np.linalg.norm(rel if three_d else rel[:, :, :2], axis=2)
    trel = targets[ju] - targets[iu]
    dd = np.linalg.norm(trel if three_d else trel[:, :2], axis=1)
    sq = (dist - dd[None, :]) ** 2
    if three_d:
        sq = np.concatenate([sq, (rel[:, :, 2] - trel[None, :, 2]) ** 2], axis=1)
    sep = np.linalg.norm(rel, axis=2).min(axis=1)
    return np.sqrt(sq.mean(axis=1)), sep


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=4)
    ap.add_argument('--structure', default='ring', choices=['ring', 'layers'],
                    help='ring = 2-D polygon; layers = 3-D two staggered rings (MURMUR_D=3)')
    ap.add_argument('--spacing', type=float, default=1.5)
    ap.add_argument('--scenario', default='hold')
    ap.add_argument('--param', type=float, default=0.5)
    ap.add_argument('--switch', type=float, default=20.0, help='swarm time of the target change [s]')
    ap.add_argument('--start', type=float, default=6.0, help='swarm time at which the app takes over')
    ap.add_argument('--seconds', type=float, default=30.0)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--medium', default='realistic', choices=['ideal', 'realistic'])
    ap.add_argument('--loss', type=float, default=0.0)
    ap.add_argument('--z', type=float, default=0.5)
    ap.add_argument('--env', action='append', default=[], help='extra firmware env NAME=VALUE')
    ap.add_argument('--out', default=os.path.join('/tmp', 'murmur_swarm'))
    ap.add_argument('--tag', default='')
    ap.add_argument('--results', default='')
    ap.add_argument('--dither', type=float, default=0.05, help='dither amplitude [m] (0 = off)')
    ap.add_argument('--dither-hz', type=float, default=0.25, help='dither base frequency [Hz] (drone k: + 0.02 k)')
    ap.add_argument('--app', default='murmur_swarm',
                    help='MURMUR_SITL_APP; another app (e.g. srv2_swarm from srv-baseline) feeds the same swarm '
                         'app through its external-source input; its swarm time must start 500 ms after boot')
    ap.add_argument('--analyse-only', action='store_true', help='re-score an existing run directory')
    ap.add_argument('--plugin', default=os.path.join(HERE, 'uwb_medium.py') + ':UwbMedium',
                    help='radio-medium plugin FILE:Class (default: Murmur uwb_medium)')
    ap.add_argument('--uwb-extra', default='',
                    help='JSON file whose keys are merged into the medium config (e.g. an attack block)')
    ap.add_argument('--trace-frames', action='store_true', help='log frame payloads in trace.jsonl')
    args = ap.parse_args()

    tag = args.tag or f'{"layers" if args.structure == "layers" else "n"}{args.n}_{args.scenario}_s{args.spacing:g}_{args.medium}_seed{args.seed}'
    run_dir = os.path.join(args.out, tag)
    os.makedirs(run_dir, exist_ok=True)
    rng = np.random.default_rng(10_000 + args.seed)
    targets, three_d = structure_targets(args.structure, args.n, args.spacing)
    perturb = np.zeros((args.n, 3))
    perturb[:, :2] = rng.normal(0.0, min(0.5, 0.1 * args.spacing), (args.n, 2))
    perturb -= perturb.mean(axis=0)
    spawn = targets + perturb
    targets2 = targets_after(args.scenario, targets, args.param)
    if args.analyse_only:
        return analyse(args, run_dir, targets, targets2, 0.0, tag, three_d)

    uwb = {'clock_ppm': 'uniform:10', 'trace_frames': bool(args.trace_frames),
           'trace_out': os.path.join(run_dir, 'trace.jsonl')}
    if args.medium == 'ideal':
        uwb['ideal'] = True
    if args.loss > 0:
        uwb['frame_loss'] = {k: args.loss for k in ('B', 'P', 'Q', 'G', 'D')}
    if args.uwb_extra:
        with open(args.uwb_extra) as fh:
            uwb.update(json.load(fh))
    cfg_path = os.path.join(run_dir, 'uwb.json')
    with open(cfg_path, 'w') as fh:
        json.dump(uwb, fh)
    # the app holds z = MURMUR_Z + target_me.z - target_0.z: put the lowest
    # target at --z above the ground
    z_hold = args.z + float(targets[0, 2] - targets[:, 2].min())
    env = dict(os.environ, MURMUR_SITL_APP=args.app, MURMUR_N=str(args.n), MURMUR_TIMING='anchored',
               MURMUR_TARGETS=fmt(targets), MURMUR_START_S=str(args.start), MURMUR_Z=f'{z_hold:.4f}',
               MURMUR_D='3' if three_d else '2',
               SPAWN=' '.join(f'{p[0]:.4f},{p[1]:.4f}' for p in spawn), RUN_DIR=run_dir,
               CF2_BIN=os.environ.get('CF2_SWARM_BIN',
                                      os.path.join(HERE, '../../../CrazySim/crazyflie-firmware/sitl_make/build_swarm/cf2')),
               PYTHONUNBUFFERED='1')
    if targets2 is not None:
        env.update(MURMUR_TARGETS2=fmt(targets2), MURMUR_SWITCH_S=str(args.switch))
    env.update(MURMUR_DITHER='1' if args.dither > 0 else '0', MURMUR_DITHER_A=str(args.dither),
               MURMUR_DITHER_HZ=str(args.dither_hz))
    # DW1000 range-bias correction (APS011): on wherever the medium applies the bias
    env['MURMUR_RSL_CORR'] = '1' if args.medium == 'realistic' else '0'
    for kv in args.env:
        k, v = kv.split('=', 1)
        env[k] = v
    traj = os.path.join(run_dir, 'traj.csv')
    cmd = ['bash', os.path.join(HERE, 'run_headless.sh'), str(args.n), '900', '--lockstep', '--fast',
           '--seed', str(args.seed), '--duration', str(args.seconds), '--sensor-noise', '--no-pose',
           '--baro-offset', '100', '--plugin', args.plugin,
           '--plugin-config', cfg_path, '--traj-out', traj, '--traj-rate', '50']
    t0 = time.time()
    subprocess.run(cmd, env=env, check=False, stdout=subprocess.DEVNULL)
    wall = time.time() - t0
    return analyse(args, run_dir, targets, targets2, wall, tag, three_d)


EST_R = re.compile(r'tau=(\S+) .* r=(\S+)$')


def estimate_errors(est, times, pos, n, three_d=False):
    """Per MS EST line (every copy, every 0.5 s): the copy's control estimate of every
    drone relative to drone 1 against the truth at that instant. Returns arrays
    (t, copy, rot_deg, raw_m, shape_m): rot = best-fit rotation about z between the
    estimated and true geometry (x/y), raw = RMS position error as estimated,
    shape = RMS error after removing that rotation. 2-D formations: x/y only (the
    2-D estimate has no heights; the drones' heights differ by up to ~0.3 m)."""
    dims = 3 if three_d else 2
    rows = []
    for i, t_ms, body in est:
        m = EST_R.search(body)
        if not m:
            continue
        try:
            e = np.array([[float(v) for v in p.split(',')] for p in m[2].split(';')])
        except ValueError:
            continue
        if e.shape != (n - 1, 3) or not np.isfinite(e).all():
            continue
        t = t_ms / 1000.0
        if t < times[0] or t > times[-1]:
            continue
        k = min(np.searchsorted(times, t), times.size - 1)
        tr = pos[k, 1:, :] - pos[k, 0, :]
        cross = np.sum(tr[:, 0] * e[:, 1] - tr[:, 1] * e[:, 0])
        dot = np.sum(tr[:, 0] * e[:, 0] + tr[:, 1] * e[:, 1])
        th = math.atan2(cross, dot)
        c, sn = math.cos(-th), math.sin(-th)
        er = e.copy()
        er[:, 0], er[:, 1] = c * e[:, 0] - sn * e[:, 1], sn * e[:, 0] + c * e[:, 1]
        rows.append((t, i, math.degrees(th), float(np.sqrt(np.mean(np.sum((e - tr)[:, :dims] ** 2, axis=1)))),
                     float(np.sqrt(np.mean(np.sum((er - tr)[:, :dims] ** 2, axis=1))))))
    return np.array(rows) if rows else np.zeros((0, 5))


def analyse(args, run_dir, targets, targets2, wall, tag, three_d=False) -> int:
    log = open(os.path.join(run_dir, 'sim.log')).read()
    if 'Traceback' in log:
        print(log[-2000:])
    # swarm time origin: cycle 0 at the reference node
    t0_ms = None
    events, est = [], []
    for i in range(args.n):
        for line in open(os.path.join(run_dir, str(i), 'out.log')):
            m = LINE.match(line.strip())
            if not m:
                continue
            kind, sub, body, t_ms = m[1], m[2], m[3], int(m[4])
            if kind == 'MU' and sub == 'CYC' and i == 0 and t0_ms is None and ' id=0 ' in f' {body} ':
                t0_ms = t_ms
            if kind == 'MS' and sub == 'EVT':
                events.append((i, t_ms, body))
            if kind == 'MS' and sub == 'EST':
                est.append((i, t_ms, body))
    data = np.genfromtxt(os.path.join(run_dir, 'traj.csv'), delimiter=',', names=True)
    n = args.n
    times = np.unique(data['t'])
    pos = np.full((times.size, n, 3), np.nan)
    idx = np.searchsorted(times, data['t'])
    ag = data['agent'].astype(int)
    pos[idx, ag, 0], pos[idx, ag, 1], pos[idx, ag, 2] = data['x'], data['y'], data['z']
    ok_rows = ~np.isnan(pos).any(axis=(1, 2))
    times, pos = times[ok_rows], pos[ok_rows]
    t_sw0 = (t0_ms or 500) / 1000.0           # sim time of swarm time 0 (external sources: 500 ms)
    tau = times - t_sw0
    sep_pos = pos.copy()
    if args.dither > 0 and not any(kv.startswith('MURMUR_TEST_ACC') for kv in args.env):
        k = np.arange(n, dtype=float)
        w = 2.0 * np.pi * (args.dither_hz + 0.02 * k)           # base (app default 0.25 Hz), step 0.02 Hz
        phi = 2.0 * np.pi * k / n
        td = np.clip(tau - args.start, 0.0, None)[:, None]
        pos = pos.copy()
        pos[:, :, 0] -= args.dither * (np.cos(w * td + phi) - np.cos(phi))
        pos[:, :, 1] -= args.dither * (np.sin(w * td + phi) - np.sin(phi))
    rms, _ = formation_errors(pos, targets, three_d)
    _, sep = formation_errors(sep_pos, targets, three_d)
    if targets2 is not None:
        rms2, _ = formation_errors(pos, targets2, three_d)
        rms = np.where(tau >= args.switch, rms2, rms)
    flying = tau >= args.start
    if tau.size == 0:
        result = {'check': f'phase_d/{tag}', 'n': n, 'structure': args.structure, 'failure': 'no trajectory',
                  'seed': args.seed, 'wall_s': round(wall, 1)}
        print(json.dumps(result))
        if args.results:
            with open(args.results, 'a') as fh:
                fh.write(json.dumps(result) + '\n')
        return 1
    tail = flying & (tau >= tau[-1] - 0.2 * (tau[-1] - args.start))
    final_rms = float(np.median(rms[tail])) if tail.any() else float('nan')
    min_sep = float(sep[flying].min()) if flying.any() else float('nan')
    z = pos[:, :, 2]
    result = {
        'check': f'phase_d/{tag}', 'n': n, 'structure': args.structure, 'three_d': three_d,
        'scenario': args.scenario, 'spacing_m': args.spacing,
        'medium': args.medium, 'loss': args.loss, 'seed': args.seed, 'seconds': args.seconds,
        'dither_m': args.dither, 'dither_hz': args.dither_hz,
        'wall_s': round(wall, 1),
        'start_rms_m': round(float(rms[flying][0]), 4) if flying.any() else None,
        'final_rms_m': round(final_rms, 4), 'converged': bool(final_rms <= CONVERGED_RMS_M),
        'max_rms_after_start_m': round(float(rms[flying].max()), 4) if flying.any() else None,
        'min_separation_m': round(min_sep, 3),
        'z_range_m': [round(float(np.nanmin(z[flying])), 3), round(float(np.nanmax(z[flying])), 3)] if flying.any() else None,
        'app_events': [b for _, _, b in events][:12],
        'est_lines': len(est),
    }
    ee = estimate_errors(est, times, sep_pos, n, three_d) if n > 1 else np.zeros((0, 5))
    if ee.size:
        t_sw = ee[:, 0] - t_sw0
        fl = t_sw >= args.start
        tl = t_sw >= tau[-1] - 0.2 * (tau[-1] - args.start)
        if fl.any():
            per_copy_max = [float(np.abs(ee[fl & (ee[:, 1] == c), 2]).max())
                            for c in range(n) if (fl & (ee[:, 1] == c)).any()]
            result.update({
                'est_rot_max_deg': round(float(np.abs(ee[fl, 2]).max()), 2),
                'est_rot_max_median_deg': round(float(np.median(per_copy_max)), 2),
                'est_raw_max_m': round(float(ee[fl, 3].max()), 4),
            })
        if tl.any():
            result.update({
                'est_rot_final_deg': round(float(np.median(np.abs(ee[tl, 2]))), 2),
                'est_raw_final_m': round(float(np.median(ee[tl, 3])), 4),
                'est_shape_final_m': round(float(np.median(ee[tl, 4])), 4),
            })
    if est:
        last = [b for i, _, b in est if i == 0][-1]
        result['last_est_node1'] = last[:200]
    print(json.dumps(result))
    if args.results:
        with open(args.results, 'a') as fh:
            fh.write(json.dumps(result) + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
