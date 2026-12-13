#!/usr/bin/env python3
"""SRv2 inside CrazySim (Stage 1): every drone runs the real Crazyflie firmware with SEU-NetSI's
swarm_ranging.c (SR-optimal3, unmodified) as the only protocol on Murmur's virtual DW1000 /
uwb_medium, and flies its formation point from its true pose (CrazySim sends the external pose,
as Lighthouse in the SRv2 paper). Ranges are only logged and scored against traj.csv.

Metrics (window [--t0, end], firmware ms = sim ms in lockstep):
  reception      received / sent, per directed pair (Fig. 13 definition)
  ranging        ranges / sent; effective = regular + first compensatory of each run (Lemma 1)
  per_pair_hz    effective ranges per second per ordered pair
  comp_share     compensatory share of all ranges
  err_*          range - true distance at the log instant (<= 1 ms after the computation),
                 regular and compensatory separately, effective ranges only
  bias_*         motion runs: mean error while the pair separates (+) / closes (-) faster than
                 --vsplit m/s (Table I of the paper reports GT - range, i.e. the opposite sign)

usage: run_srv2.py --n 6 --spacing 1.0 --seconds 30 [--osc 0.3 --osc-hz 0.5] [--medium ideal|realistic]
                   [--seed 1] [--periods 40:80] [--out DIR] [--results FILE.jsonl] [--analyse-only]
Layout: <swarm>/murmur, <swarm>/CrazySim, this folder at murmur/baselines/srv-baseline (env SWARM, default the parent of murmur/).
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
SWARM = os.path.abspath(os.environ.get('SWARM', os.path.join(HERE, '..', '..', '..', '..')))
MURMUR_SIM = os.path.join(SWARM, 'murmur', 'sim', 'crazysim')
RNG_RE = re.compile(r'^SR RNG peer=(\d+) src=(\d) d_cm=(-?\d+) t_ms=(\d+)$')
RX_RE = re.compile(r'^SR RX peer=(\d+) n=(\d+) t_ms=(\d+)$')
STAT_RE = re.compile(r'^SR STAT tx=(\d+) rx=(\d+) rxerr=(\d+) t_ms=(\d+)$')


def ring(n: int, spacing: float, z: float) -> np.ndarray:
    if n == 1:
        return np.array([[0.0, 0.0, z]])
    r = spacing / (2.0 * math.sin(math.pi / n))
    a = 2.0 * math.pi * np.arange(n) / n
    return np.column_stack([r * np.cos(a), r * np.sin(a), np.full(n, z)])


def fmt(points: np.ndarray) -> str:
    return ';'.join(f'{p[0]:.6f},{p[1]:.6f},{p[2]:.6f}' for p in points)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=6)
    ap.add_argument('--spacing', type=float, default=1.0, help='ring side [m]')
    ap.add_argument('--z', type=float, default=0.5)
    ap.add_argument('--seconds', type=float, default=30.0)
    ap.add_argument('--t0', type=float, default=5.0, help='start of the scoring window [s]')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--periods', default='40:80', help='lo:hi uniform per drone [ms], a,b,... per drone, or one value')
    ap.add_argument('--medium', default='realistic', choices=['ideal', 'realistic'])
    ap.add_argument('--bias', default='corrected', choices=['raw', 'corrected', 'none'],
                    help='APS011 RSL range bias in the realistic medium: raw, residual after an RSL-based '
                         'correction (as Murmur applies in firmware), or none')
    ap.add_argument('--ground', action='store_true', help='no flight (drones stay on the ground)')
    ap.add_argument('--osc', type=float, default=0.0, help='radial oscillation amplitude [m]')
    ap.add_argument('--osc-hz', type=float, default=0.5)
    ap.add_argument('--osc-start', type=float, default=5.0)
    ap.add_argument('--osc-dphi', type=float, default=math.pi, help='phase step per drone [rad]')
    ap.add_argument('--shuttle-id', type=int, default=-1,
                    help='drone that shuttles radially at constant speed (Table I check); -1 = none')
    ap.add_argument('--shuttle-len', type=float, default=2.5)
    ap.add_argument('--shuttle-v', type=float, default=1.0)
    ap.add_argument('--vsplit', type=float, default=0.5, help='|range rate| threshold for the motion bias [m/s]')
    ap.add_argument('--uwb-extra', default='', help='JSON merged into the medium config')
    ap.add_argument('--env', action='append', default=[], help='extra firmware env NAME=VALUE')
    ap.add_argument('--out', default='/tmp/srv2_crazysim')
    ap.add_argument('--tag', default='')
    ap.add_argument('--results', default='')
    ap.add_argument('--analyse-only', action='store_true')
    args = ap.parse_args()

    motion = ('ground' if args.ground else
              f'shuttle{args.shuttle_id}_{args.shuttle_v:g}mps' if args.shuttle_id >= 0 else
              f'osc{args.osc:g}@{args.osc_hz:g}' if args.osc > 0 else 'hover')
    med = args.medium if args.medium == 'ideal' else f'{args.medium}-{args.bias}'
    tag = args.tag or f'srv2_n{args.n}_{motion}_s{args.spacing:g}_{med}_seed{args.seed}'
    run_dir = os.path.join(args.out, tag)
    os.makedirs(run_dir, exist_ok=True)
    rng = np.random.default_rng(20_000 + args.seed)
    if ':' in args.periods:
        lo, hi = (float(x) for x in args.periods.split(':'))
        periods = np.round(rng.uniform(lo, hi, args.n)).astype(int)
    elif ',' in args.periods:
        periods = np.array([int(float(x)) for x in args.periods.split(',')])
        assert periods.size == args.n, '--periods list needs one value per drone'
    else:
        periods = np.full(args.n, int(float(args.periods)))
    targets = ring(args.n, args.spacing, args.z)
    meta = dict(n=args.n, spacing=args.spacing, z=args.z, periods=periods.tolist(), motion=motion,
                osc=args.osc, osc_hz=args.osc_hz, medium=med, seed=args.seed, seconds=args.seconds)
    if args.analyse_only:
        meta.update(json.load(open(os.path.join(run_dir, 'meta.json'))))
        return analyse(args, run_dir, meta, tag, 0.0)

    uwb = {'clock_ppm': 'uniform:10', 'trace_frames': False, 'trace_out': os.path.join(run_dir, 'trace.jsonl')}
    if args.medium == 'ideal':
        uwb['ideal'] = True
    else:
        uwb['link'] = {'rsl_bias': {'raw': 'aps011', 'corrected': 'aps011_corrected', 'none': 'none'}[args.bias]}
    if args.uwb_extra:
        uwb.update(json.load(open(args.uwb_extra)))
    cfg_path = os.path.join(run_dir, 'uwb.json')
    json.dump(uwb, open(cfg_path, 'w'))
    json.dump(meta, open(os.path.join(run_dir, 'meta.json'), 'w'))
    env = dict(os.environ, MURMUR_SITL_APP='srv2', SRV2_N=str(args.n),
               SRV2_PERIODS=','.join(str(p) for p in periods), SRV2_SEED=str(args.seed),
               SPAWN=' '.join(f'{p[0]:.4f},{p[1]:.4f}' for p in targets), RUN_DIR=run_dir,
               CF2_BIN=os.environ.get('CF2_SRV2_BIN', os.path.join(
                   SWARM, 'CrazySim/crazyflie-firmware/sitl_make/build_srv2/cf2')),
               PYTHONUNBUFFERED='1')
    if not args.ground:
        env.update(SRV2_TARGETS=fmt(targets), SRV2_TAKEOFF_S='1', SRV2_TAKEOFF_DUR_S='2')
        if args.shuttle_id >= 0:
            env.update(SRV2_SHUTTLE_ID=str(args.shuttle_id), SRV2_SHUTTLE_L=str(args.shuttle_len),
                       SRV2_SHUTTLE_V=str(args.shuttle_v), SRV2_OSC_START_S=str(args.osc_start))
        elif args.osc > 0:
            env.update(SRV2_OSC_A=str(args.osc), SRV2_OSC_HZ=str(args.osc_hz),
                       SRV2_OSC_START_S=str(args.osc_start), SRV2_OSC_DPHI=str(args.osc_dphi))
    for kv in args.env:
        k, v = kv.split('=', 1)
        env[k] = v
    cmd = ['bash', os.path.join(MURMUR_SIM, 'run_headless.sh'), str(args.n), str(int(60 + 60 * args.seconds)),
           '--lockstep', '--fast', '--seed', str(args.seed), '--duration', str(args.seconds), '--sensor-noise',
           '--plugin', os.path.join(MURMUR_SIM, 'uwb_medium.py') + ':UwbMedium', '--plugin-config', cfg_path,
           '--traj-out', os.path.join(run_dir, 'traj.csv'), '--traj-rate', '100']
    t0 = time.time()
    subprocess.run(cmd, env=env, check=False, stdout=subprocess.DEVNULL)
    return analyse(args, run_dir, meta, tag, time.time() - t0)


def load_traj(path: str, n: int):
    d = np.genfromtxt(path, delimiter=',', names=True)
    times = np.unique(d['t'])
    pos = np.full((times.size, n, 3), np.nan)
    idx = np.searchsorted(times, d['t'])
    ag = d['agent'].astype(int)
    pos[idx, ag, 0], pos[idx, ag, 1], pos[idx, ag, 2] = d['x'], d['y'], d['z']
    ok = ~np.isnan(pos).any(axis=(1, 2))
    return times[ok], pos[ok]


def true_dist(times, pos, i, j, t):
    d = np.linalg.norm(pos[:, i, :] - pos[:, j, :], axis=1)
    return np.interp(t, times, d), np.interp(t, times, np.gradient(d, times))


def stats_cm(e: np.ndarray) -> dict:
    if e.size == 0:
        return {'count': 0}
    return {'count': int(e.size), 'mean_cm': round(float(e.mean() * 100), 2), 'std_cm': round(float(e.std() * 100), 2),
            'rms_cm': round(float(np.sqrt(np.mean(e ** 2)) * 100), 2),
            'p95_abs_cm': round(float(np.percentile(np.abs(e), 95) * 100), 2),
            'max_abs_cm': round(float(np.abs(e).max() * 100), 2),
            'outliers_50cm': int((np.abs(e) > 0.5).sum())}


def analyse(args, run_dir, meta, tag, wall) -> int:
    n = meta['n']
    sim_log = os.path.join(run_dir, 'sim.log')
    log = open(sim_log).read() if os.path.exists(sim_log) else ''
    if 'Traceback' in log:
        print(log[-2000:])
    times, pos = load_traj(os.path.join(run_dir, 'traj.csv'), n)
    t_end = float(times[-1]) if times.size else 0.0
    t0 = args.t0
    rngs, rx = [], np.zeros((n, n))
    tx_win = np.zeros(n)
    for i in range(n):
        stats = []
        for line in open(os.path.join(run_dir, str(i), 'out.log'), errors='replace'):
            line = line.strip()
            if m := RNG_RE.match(line):
                rngs.append((i, int(m[1]) - 1, int(m[2]), int(m[3]) / 100.0, int(m[4]) / 1000.0))
            elif m := RX_RE.match(line):
                t = int(m[3]) / 1000.0
                if t0 <= t <= t_end and 1 <= int(m[1]) <= n:
                    rx[i, int(m[1]) - 1] += int(m[2])
            elif m := STAT_RE.match(line):
                stats.append((int(m[4]) / 1000.0, int(m[1])))
        if stats:
            st = np.array(stats)
            tx_win[i] = np.interp(t_end, st[:, 0], st[:, 1]) - np.interp(t0, st[:, 0], st[:, 1])
    win = max(t_end - t0, 1e-9)
    # effective ranges (Lemma 1): drop a compensatory range that follows a compensatory one
    rngs.sort(key=lambda r: (r[0], r[1], r[4]))
    eff, after_comp = [], {}
    for r in rngs:
        key = (r[0], r[1])
        if r[2] == 2 and after_comp.get(key):
            after_comp[key] = True
            continue
        after_comp[key] = r[2] == 2
        eff.append(r)
    inwin = [r for r in eff if t0 <= r[4] <= t_end and 0 <= r[1] < n and r[1] != r[0]]
    all_in = [r for r in rngs if t0 <= r[4] <= t_end]
    err = {1: [], 2: []}
    split = {1: {'sep': [], 'close': []}, 2: {'sep': [], 'close': []}}
    vsel = {'sep': [], 'close': []}
    for i, j, src, d, t in inwin:
        dt, vr = true_dist(times, pos, i, j, t)
        e = d - dt
        err[src].append(e)
        if vr > args.vsplit:
            split[src]['sep'].append(e)
            vsel['sep'].append(vr)
        elif vr < -args.vsplit:
            split[src]['close'].append(e)
            vsel['close'].append(vr)
    sent = tx_win.sum() * (n - 1)
    pairs = n * (n - 1)
    flying = pos[:, :, 2] > 0.2
    result = {
        'check': f'srv2_crazysim/{tag}', **{k: meta[k] for k in ('n', 'spacing', 'motion', 'medium', 'seed', 'periods')},
        'seconds': round(t_end, 2), 'window_s': round(win, 2), 'wall_s': round(wall, 1),
        'tx_per_drone_hz': round(float(tx_win.mean() / win), 2),
        'reception': round(float(rx.sum() / sent), 4) if sent else None,
        'ranging': round(len(all_in) / sent, 4) if sent else None,
        'ranging_effective': round(len(inwin) / sent, 4) if sent else None,
        'per_pair_hz': round(len(inwin) / (pairs * win), 2),
        'comp_share': round(sum(1 for r in all_in if r[2] == 2) / max(len(all_in), 1), 3),
        'stale_comp_dropped': len(all_in) - len(inwin),
        'err_regular': stats_cm(np.array(err[1])), 'err_comp': stats_cm(np.array(err[2])),
        'airborne_frac_end': round(float(flying[-1].mean()), 2) if times.size else 0.0,
        'z_range_m': [round(float(pos[times >= t0, :, 2].min()), 3), round(float(pos[times >= t0, :, 2].max()), 3)]
        if (times >= t0).any() else None,
    }
    if meta['motion'].startswith(('osc', 'shuttle')):
        for k in ('sep', 'close'):
            result[f'vr_{k}_mean'] = round(float(np.mean(vsel[k])), 3) if vsel[k] else None
        for src, name in ((1, 'regular'), (2, 'comp')):
            for k in ('sep', 'close'):
                v = np.array(split[src][k])
                result[f'bias_{name}_{k}_cm'] = round(float(v.mean() * 100), 2) if v.size else None
                result[f'bias_{name}_{k}_count'] = int(v.size)
    print(json.dumps(result))
    if args.results:
        with open(args.results, 'a') as fh:
            fh.write(json.dumps(result) + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
