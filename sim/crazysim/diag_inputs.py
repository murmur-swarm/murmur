#!/usr/bin/env python3
"""Check a run_swarm.py run's estimator inputs (MURMUR_DUMP=1) against
CrazySim ground truth, per drone copy:

- ranges: z - true distance at the stamped RESPONSE instant (bias / spread
  per pair and over time);
- R2 accelerations: the pushed window mean (held from the window start)
  vs the true mean world acceleration over [window start, next report];
- barometer: pushed mean altitude - (true z + site offset);
- estimate: the copy's pair distances (MS EST r=, relative to drone 1)
  vs truth (frame-independent).

Usage: diag_inputs.py RUN_DIR --n 6 [--copy 0] [--baro-offset 100] [--bins 5]
"""
from __future__ import annotations

import argparse
import os
import re

import numpy as np

LINE = re.compile(r'^(MU|MS) (\w+) (.*) t_ms=(\d+)$')


def load_truth(run_dir, n):
    d = np.genfromtxt(os.path.join(run_dir, 'traj.csv'), delimiter=',', names=True)
    ts = np.unique(d['t'])
    pos = np.full((ts.size, n, 3), np.nan)
    idx = np.searchsorted(ts, d['t'])
    ag = d['agent'].astype(int)
    for k, c in enumerate('xyz'):
        pos[idx, ag, k] = d[c]
    ok = ~np.isnan(pos).any(axis=(1, 2))
    return ts[ok], pos[ok]


def true_acc(ts, pos):
    """Central second difference of a lightly smoothed trajectory."""
    from numpy.lib.stride_tricks import sliding_window_view as sw
    k = 5
    p = pos.copy()
    if p.shape[0] > k:
        sm = sw(p, k, axis=0).mean(axis=-1)
        p[k // 2:k // 2 + sm.shape[0]] = sm
    dt = np.gradient(ts)
    v = np.gradient(p, ts, axis=0)
    a = np.gradient(v, ts, axis=0)
    return a


def parse(run_dir, copy):
    t0 = None
    push, close, est = [], [], []
    for line in open(os.path.join(run_dir, str(copy), 'out.log')):
        m = LINE.match(line.strip())
        if not m:
            continue
        kind, sub, body, tms = m[1], m[2], m[3], int(m[4])
        if kind == 'MU' and sub == 'CYC' and t0 is None and ' id=0 ' in f' {body} ':
            t0 = tms / 1000.0
        if kind == 'MS' and sub == 'PUSH':
            kv = dict(re.findall(r'(\w+)=(\S*)', body))
            rr = []
            if kv.get('r'):
                for item in kv['r'].split(';'):
                    c, inst, a, b, z = item.split(',')
                    rr.append((int(c), float(inst), int(a), int(b), float(z)))
            push.append(dict(t=float(kv['t']), frm=int(kv['from']), am=int(kv['am']),
                             a=np.array([float(x) for x in kv['a'].split(',')]),
                             bm=int(kv['bm']), b=float(kv['b']), tb=float(kv.get('tb', -1)), r=rr))
        if kind == 'MS' and sub == 'EST':
            kv = dict(re.findall(r'(\w+)=(\S*)', body))
            pts = [np.array([float(x) for x in p.split(',')]) for p in kv['r'].split(';') if p]
            est.append((float(kv['tau']), pts, float(kv.get('rot_deg', 'nan'))))
    return (t0 if t0 is not None else 0.5), push, est


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('--n', type=int, required=True)
    ap.add_argument('--copy', type=int, default=0)
    ap.add_argument('--baro-offset', type=float, default=100.0)
    ap.add_argument('--bins', type=int, default=6)
    ap.add_argument('--tcyc', type=float, default=None, help='cycle [s] (default: from MS INIT)')
    args = ap.parse_args()
    n = args.n
    ts, pos = load_truth(args.run_dir, n)
    acc = true_acc(ts, pos)
    t_sw0, push, est = parse(args.run_dir, args.copy)
    tcyc = args.tcyc
    if tcyc is None:
        for line in open(os.path.join(args.run_dir, str(args.copy), 'out.log')):
            m = re.search(r'MS INIT .*Tcyc=([\d.]+)', line)
            if m:
                tcyc = float(m[1]); break
    def at(tau):
        return min(max(int(np.searchsorted(ts, tau + t_sw0)), 0), ts.size - 1)
    tau_end = ts[-1] - t_sw0
    edges = np.linspace(0, tau_end, args.bins + 1)
    print(f'run {args.run_dir} copy {args.copy} N={n} Tcyc={tcyc} t_sw0={t_sw0:.3f}')

    # ---- ranges
    rows = []
    for p in push:
        for c, inst, a, b, z in p['r']:
            k = at(inst)
            d = np.linalg.norm(pos[k, b] - pos[k, a])
            rows.append((inst, a, b, z - d))
    R = np.array(rows)
    print(f'\nRANGES ({len(R)}): residual z - true  [cm]  mean / std per time bin (all pairs)')
    for i in range(args.bins):
        m = (R[:, 0] >= edges[i]) & (R[:, 0] < edges[i + 1])
        if m.any():
            print(f'  tau {edges[i]:5.1f}-{edges[i+1]:5.1f}: {100*R[m,3].mean():6.2f} / {100*R[m,3].std():5.2f}  max|.| {100*np.abs(R[m,3]).max():6.1f}  n={m.sum()}')
    print('  per pair mean / std [cm]:', '  '.join(
        f'{int(a)+1}-{int(b)+1}:{100*R[(R[:,1]==a)&(R[:,2]==b),3].mean():.1f}/{100*R[(R[:,1]==a)&(R[:,2]==b),3].std():.1f}'
        for a, b in sorted({(int(r[1]), int(r[2])) for r in R})))

    # ---- R2 accelerations
    print('\nR2 ACCELERATION: pushed window mean - true mean over the window  [m/s^2]')
    by = {}
    last = {}
    for p in sorted([p for p in push if p['am']], key=lambda q: q['t']):
        by.setdefault(p['frm'], []).append(p)
    for frm in sorted(by):
        errs = []
        for p in by[frm]:
            w0 = p['t']
            w1 = w0 + tcyc
            k0, k1 = at(w0), at(w1)
            if k1 <= k0:
                continue
            ta = acc[k0:k1, frm - 1].mean(axis=0)
            errs.append((w0, *(p['a'] - ta)))
        E = np.array(errs)
        line = f'  drone {frm}: '
        for i in range(args.bins):
            m = (E[:, 0] >= edges[i]) & (E[:, 0] < edges[i + 1])
            if m.any():
                mu = E[m, 1:].mean(axis=0)
                line += f'[{mu[0]:+.2f},{mu[1]:+.2f},{mu[2]:+.2f}] '
        sd = E[:, 1:].std(axis=0)
        print(line + f' std {sd[0]:.2f},{sd[1]:.2f},{sd[2]:.2f}')

    # ---- barometer
    print('\nBAROMETER: pushed mean - (true z + offset)  [cm]  mean per time bin, std')
    for frm in sorted(by):
        errs = []
        for p in by[frm]:
            if not p['bm']:
                continue
            k = at(p['tb'])
            errs.append((p['tb'], p['b'] - (pos[k, frm - 1, 2] + args.baro_offset)))
        if not errs:
            print(f'  drone {frm}: no barometer'); continue
        E = np.array(errs)
        line = f'  drone {frm}: '
        for i in range(args.bins):
            m = (E[:, 0] >= edges[i]) & (E[:, 0] < edges[i + 1])
            if m.any():
                line += f'{100*E[m,1].mean():+6.1f} '
        print(line + f' std {100*E[:,1].std():.1f}')

    # ---- estimate vs truth (pair distances, frame free)
    print('\nESTIMATE: pair-distance error of the copy (est - true) [cm], rms over pairs, and rotation std')
    for tau, pts, rot in est[::max(1, len(est) // 25)]:
        P = np.vstack([np.zeros(3)] + pts)[:n]
        k = at(tau)
        T = pos[k] - pos[k, 0]
        iu, ju = np.triu_indices(n, 1)
        de = np.linalg.norm(P[ju] - P[iu], axis=1) - np.linalg.norm(T[ju] - T[iu], axis=1)
        dz = (P[ju, 2] - P[iu, 2]) - (T[ju, 2] - T[iu, 2])
        print(f'  tau {tau:6.1f}: dist rms {100*np.sqrt((de**2).mean()):7.1f}  max {100*np.abs(de).max():7.1f}   dz rms {100*np.sqrt((dz**2).mean()):6.1f}   rot_std {rot:.2f} deg')


if __name__ == '__main__':
    main()
