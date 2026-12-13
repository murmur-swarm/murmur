#!/usr/bin/env python3
"""CrazySim Stage 2: closed-loop formation flight, Murmur vs SRv2, same firmware app.

Every variant flies Murmur's swarm app (firmware/murmur_app: swarm EKF, guidance,
GNSS-denied flight) in CrazySim with no external pose; only the protocol differs:
  murmur       Murmur's interleaved DS-TWR + REPORTs (build_swarm/cf2)
  srv2-shared  SRv2 (unmodified swarm_ranging.c); every frame carries the sender's
               mean acceleration and its new ranges (crazysim/src/srv2_swarm_glue.c)
  srv2-local   SRv2 as published: own ranges only (frames carry the acceleration)
Runs use Murmur's sim/crazysim/run_swarm.py (scoring unchanged).

Medium: Murmur's uwb_medium.py, realistic. The APS011 range bias is corrected in
Murmur's firmware (MURMUR_RSL_CORR=1); SRv2 has no correction, so its runs get the
residual of such a correction in the medium (rsl_bias aps011_corrected).
SRv2 periods: uniform 40-80 ms per drone, drawn per seed as in run_srv2.py.

Re-scoring (e.g. after run_swarm.py gains metrics): run_stage2.py --rescore FILE.jsonl [--out DIR]
re-analyses every run of FILE from its logs in --out (no flying) into FILE_rescored.jsonl.

usage: run_stage2.py [--seeds 3] [--sizes 6,8] [--scenarios hold,swap,shrink]
                     [--variants murmur,srv2-shared,srv2-local] [--hold-s 60] [--move-s 100]
Layout: <swarm>/murmur, <swarm>/CrazySim, this folder at murmur/baselines/srv-baseline (env SWARM, default the parent of murmur/).
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SWARM = os.path.abspath(os.environ.get('SWARM', os.path.join(HERE, '..', '..', '..', '..')))
RUN_SWARM = os.path.join(SWARM, 'murmur', 'sim', 'crazysim', 'run_swarm.py')
FW = os.path.join(SWARM, 'CrazySim', 'crazyflie-firmware', 'sitl_make')
EXT_RE = re.compile(r'^MS EXT tau=\S+ late_r=(\d+) late_s=(\d+)')
GLUE_RE = re.compile(r'^SR GLUE own=(\d+) shared=(\d+) dropped=(\d+) trailers=(\d+)')


def periods_for(seed: int, n: int) -> list[int]:
    rng = np.random.default_rng(20_000 + seed)
    return np.round(rng.uniform(40, 80, n)).astype(int).tolist()


def tail_stats(run_dir: str, n: int) -> dict:
    late_r = late_s = own = shared = 0
    for i in range(n):
        p = os.path.join(run_dir, str(i), 'out.log')
        if not os.path.exists(p):
            continue
        last_ext = last_glue = None
        for line in open(p, errors='replace'):
            if line.startswith('MS EXT'):
                last_ext = line
            elif line.startswith('SR GLUE'):
                last_glue = line
        if last_ext and (m := EXT_RE.match(last_ext)):
            late_r += int(m[1]); late_s += int(m[2])
        if last_glue and (m := GLUE_RE.match(last_glue)):
            own += int(m[1]); shared += int(m[2])
    total = own + shared
    return {'ranges_own': own, 'ranges_shared': shared, 'late_ranges': late_r, 'late_samples': late_s,
            'late_frac': round(late_r / total, 4) if total else None}


def swarm_cmd(args, var: str, n: int, sc: str, seed: int, tag: str) -> list[str]:
    secs = args.hold_s if sc == 'hold' else args.move_s
    cmd = [sys.executable, RUN_SWARM, '--n', str(n), '--spacing', str(args.spacing),
           '--scenario', sc, '--param', str(args.shrink), '--switch', str(args.switch),
           '--seconds', str(secs), '--seed', str(seed), '--out', args.out, '--tag', tag]
    if var != 'murmur':
        cmd += ['--app', 'srv2_swarm']
    return cmd


def rescore(args) -> int:
    out_path = os.path.splitext(args.rescore)[0] + '_rescored.jsonl'
    done = 0
    with open(out_path, 'w') as fh:
        for line in open(args.rescore):
            rec = json.loads(line)
            var, n, sc, seed = rec['variant'], rec['n'], rec['scenario'], rec['seed']
            tag = f'{var}_n{n}_{sc}_seed{seed}'
            if not os.path.isdir(os.path.join(args.out, tag)):
                print(f'{tag}: no logs in {args.out}, kept as is')
                fh.write(line if line.endswith('\n') else line + '\n')
                continue
            res = subprocess.run(swarm_cmd(args, var, n, sc, seed, tag) + ['--analyse-only'],
                                 capture_output=True, text=True).stdout.strip().splitlines()
            try:
                new = json.loads(res[-1])
            except (IndexError, json.JSONDecodeError):
                print(f'{tag}: re-analysis failed, kept as is')
                fh.write(line if line.endswith('\n') else line + '\n')
                continue
            new.pop('wall_s', None)
            rec.update(new)
            fh.write(json.dumps(rec) + '\n')
            done += 1
    print(f'rescored {done} runs -> {out_path}')
    return 0


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', type=int, default=3)
    ap.add_argument('--seed0', type=int, default=1)
    ap.add_argument('--sizes', default='6,8')
    ap.add_argument('--scenarios', default='hold,swap,shrink')
    ap.add_argument('--variants', default='murmur,srv2-shared,srv2-local')
    ap.add_argument('--spacing', type=float, default=3.0)
    ap.add_argument('--shrink', type=float, default=0.5)
    ap.add_argument('--switch', type=float, default=20.0)
    ap.add_argument('--hold-s', type=float, default=60.0)
    ap.add_argument('--move-s', type=float, default=100.0)
    ap.add_argument('--out', default='/tmp/srv2_stage2')
    ap.add_argument('--results', default='')
    ap.add_argument('--rescore', default='', help='results JSONL to re-analyse from the logs in --out')
    args = ap.parse_args()
    if args.rescore:
        return rescore(args)
    stamp = time.strftime('%Y%m%d-%H%M')
    results = args.results or os.path.join(HERE, '..', 'results', 'crazysim', f'stage2_{stamp}.jsonl')
    os.makedirs(os.path.dirname(os.path.abspath(results)), exist_ok=True)
    corr = os.path.join(args.out, 'uwb_srv2.json')
    os.makedirs(args.out, exist_ok=True)
    json.dump({'link': {'rsl_bias': 'aps011_corrected'}}, open(corr, 'w'))
    sizes = [int(x) for x in args.sizes.split(',')]
    for seed in range(args.seed0, args.seed0 + args.seeds):
        for n in sizes:
            for sc in args.scenarios.split(','):
                for var in args.variants.split(','):
                    tag = f'{var}_n{n}_{sc}_seed{seed}'
                    cmd = swarm_cmd(args, var, n, sc, seed, tag)
                    env = dict(os.environ)
                    periods = None
                    if var == 'murmur':
                        env['CF2_SWARM_BIN'] = os.path.join(FW, 'build_swarm', 'cf2')
                    else:
                        periods = periods_for(seed, n)
                        env['CF2_SWARM_BIN'] = os.path.join(FW, 'build_srv2', 'cf2')
                        cmd += ['--uwb-extra', corr,
                                '--env', 'MURMUR_RSL_CORR=0',
                                '--env', 'SRV2_PERIODS=' + ','.join(map(str, periods)),
                                '--env', f'SRV2_SEED={seed}',
                                '--env', 'SRV2_SHARE=' + ('1' if var == 'srv2-shared' else '0')]
                    out = subprocess.run(cmd, env=env, capture_output=True, text=True).stdout.strip().splitlines()
                    try:
                        r = json.loads(out[-1])
                    except (IndexError, json.JSONDecodeError):
                        r = {'failure': 'no result', 'stdout_tail': out[-3:] if out else []}
                    r.update(variant=var, n=n, scenario=sc, seed=seed, periods=periods)
                    if var != 'murmur':
                        r.update(tail_stats(os.path.join(args.out, tag), n))
                    with open(results, 'a') as fh:
                        fh.write(json.dumps(r) + '\n')
                    print(json.dumps({k: r.get(k) for k in ('variant', 'n', 'scenario', 'seed', 'final_rms_m',
                                                             'converged', 'est_rot_final_deg', 'est_shape_final_m',
                                                             'min_separation_m', 'late_frac', 'wall_s')}), flush=True)
    print('results:', os.path.abspath(results))
    return 0


if __name__ == '__main__':
    sys.exit(main())
