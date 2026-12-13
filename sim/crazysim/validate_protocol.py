"""Phase C validation: the Murmur UWB ranging core (firmware/murmur_uwb) on
simulated Crazyflies, against the paper and against the event-level Python
model (simulator/core/uwb_protocol.py).

Scenarios
  ideal4, ideal6     anchored timing, ideal medium: completeness, schedule
                     (Algorithm 1), range error, cycle period, slot timing of
                     every frame from the radio trace (an ideal sniffer),
                     Lemma 1 margin, clock-rate estimate, no late frames
  firmware6          the same with the committed firmware timing of Table I
  loss6              per-frame-type loss (Table V) incl. beacon loss with
                     holdover: ranging and delivery ratios vs the Python
                     model with the same FrameLoss (Monte Carlo 95% band)
  noholdover6        the same without holdover
  realistic6         default link model of uwb_link.py: range error per pair
  determinism        same seed twice -> identical logs and trace
  motion4            4 flying drones (replayed cflib commands): each range
                     refers to its RESPONSE instant (Proposition 2)

Usage: python3 validate_protocol.py SCENARIO [...] [--out DIR] | all
Env: CF2_UWB_BIN (default: build of build_cf2_uwb.sh).
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import math
import os
import re
import subprocess
import sys
import types
from collections import Counter, defaultdict

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, '..', '..'))
DEFAULT_CF2 = os.path.normpath(os.path.join(
    ROOT, '..', 'CrazySim', 'crazyflie-firmware', 'sitl_make', 'build_murmur', 'cf2'))
C_AIR = 299_702_547.0
TPS = 499.2e6 * 128.0
ANTENNA = np.array([0.0, 0.0, 0.01])
LINE = re.compile(r'^MU (\w+) (.*) t_ms=(\d+)$')
GRID6 = '0,0 2,0 4,0 0,2 2,2 4,2'
SQUARE4 = '0,0 2,0 2,2 0,2'


# ------------------------------------------------------------ Python model
def load_python_model():
    """simulator/core/uwb_protocol.py without importing the simulator package."""
    for name in ('simulator', 'simulator.core'):
        if name not in sys.modules:
            mod = types.ModuleType(name)
            mod.__path__ = []
            sys.modules[name] = mod
    mods = {}
    for name in ('uwb_link', 'uwb_protocol'):
        full = f'simulator.core.{name}'
        if full not in sys.modules:
            spec = importlib.util.spec_from_file_location(
                full, os.path.join(ROOT, 'simulator', 'core', f'{name}.py'))
            mod = importlib.util.module_from_spec(spec)
            sys.modules[full] = mod
            spec.loader.exec_module(mod)
        mods[name] = sys.modules[full]
    return mods['uwb_protocol']


def responder_of(schedule):
    """pair (a, b) 1-based -> responder address."""
    out = {}
    for init, resp in schedule:
        for r in resp:
            out[(min(init, r), max(init, r))] = r
    return out


def python_ratios(n, positions, cycles, loss: dict, holdover: bool, seed: int, preset='anchored',
                  responder_without_beacon: bool = False):
    up = load_python_model()
    timing = up.ProtocolTiming.preset(preset, n)
    fl = up.FrameLoss(beacon=loss.get('B', 0.0), poll=loss.get('P', 0.0), response=loss.get('Q', 0.0),
                      final=loss.get('G', 0.0), report=loss.get('D', 0.0))
    proto = up.InterleavedRangingProtocol(n, timing, fl, np.random.default_rng(seed),
                                          lambda i, j, d: d, holdover=holdover,
                                          responder_without_beacon=responder_without_beacon)
    resp = responder_of(up.balanced_schedule(n))
    pos = np.asarray(positions, dtype=float)
    t_end = cycles * timing.cycle_s
    other = 0
    t = 0.0
    while t <= t_end + timing.cycle_s:
        for m, d in enumerate(proto.advance(t, pos)):
            for (a, b), cyc in d.cycles.items():
                if cyc < cycles and resp[(a + 1, b + 1)] != m + 1:
                    other += 1
        t += 0.005                      # deliveries are counted by cycle index
    st = proto.stats
    sched = cycles * n * (n - 1) // 2
    # measured_ranges counts every closed block; restrict to the first `cycles`
    return {'rho': st.measured_ranges / st.scheduled_ranges, 'delta': other / (sched * (n - 1)),
            'partial': st.partial_finals / st.blocks_run, 'abandoned': st.blocks_abandoned / st.blocks_run}


# ------------------------------------------------------------ runs
def run(name, out, n, spawn, duration, cfg, seed=1, env=None, timing='anchored', extra=None):
    run_dir = os.path.join(out, name)
    os.makedirs(run_dir, exist_ok=True)
    cfg = dict(cfg, trace_out=os.path.join(run_dir, 'trace.jsonl'), trace_frames=False)
    cfg_path = os.path.join(run_dir, 'uwb.json')
    with open(cfg_path, 'w') as fh:
        json.dump(cfg, fh)
    e = dict(os.environ, MURMUR_SITL_APP='murmur_node', MURMUR_N=str(n), MURMUR_TIMING=timing,
             SPAWN=spawn, RUN_DIR=run_dir, CF2_BIN=os.environ.get('CF2_UWB_BIN', DEFAULT_CF2),
             PYTHONUNBUFFERED='1')
    e.update(env or {})
    cmd = ['bash', os.path.join(HERE, 'run_headless.sh'), str(n), '900', '--lockstep', '--fast',
           '--seed', str(seed), '--duration', str(duration),
           '--plugin', os.path.join(HERE, 'uwb_medium.py') + ':UwbMedium', '--plugin-config', cfg_path]
    cmd += extra or []
    subprocess.run(cmd, env=e, check=False, stdout=subprocess.DEVNULL)
    log = open(os.path.join(run_dir, 'sim.log')).read()
    if 'Traceback' in log:
        print(log[-3000:])
    nodes = []
    for i in range(n):
        recs = []
        for line in open(os.path.join(run_dir, str(i), 'out.log')):
            m = LINE.match(line.strip())
            if m:
                kv = dict(x.split('=', 1) for x in m[2].split() if '=' in x)
                kv['_kind'] = m[1]
                kv['_t'] = int(m[3])
                recs.append(kv)
        nodes.append(recs)
    trace = [json.loads(l) for l in open(cfg['trace_out'])]
    init = next(r for r in trace if r['ev'] == 'init')
    stats = next((r for r in trace if r['ev'] == 'stats'), {})
    pos = np.array([[float(v) for v in p.split(',')] + [0.0] for p in spawn.split()])
    return {'nodes': nodes, 'trace': trace, 'init': init, 'stats': stats, 'dir': run_dir, 'n': n,
            'pos': pos, 'timing': timing}


def check(res, name, ok, detail):
    res.append({'check': name, 'pass': bool(ok), 'detail': detail})
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")


def window(r):
    """Complete cycles: reference cycles 1..K-1 and their t_ms span."""
    ref = [x for x in r['nodes'][0] if x['_kind'] == 'CYC']
    ids = [int(x['id']) for x in ref]
    t = {int(x['id']): x['_t'] for x in ref}
    first, last = 1, max(ids) - 1
    return list(range(first, last)), t[first], t[last]


def nominal_offsets_us(n, timing):
    """RMARKER offsets relative to the beacon RMARKER (reference clock)."""
    up = load_python_model()
    pt = up.ProtocolTiming.preset(timing, n)
    sched = up.balanced_schedule(n)
    off = {}
    blk = 1e6 * (pt.slot_s + pt.guard_s)
    for s, (init, resp) in enumerate(sched):
        p = 1e6 * pt.beacon_s + s * blk
        off[('P', init)] = p
        for k, j in enumerate(resp):
            off[('Q', j, init)] = p + k * 1e6 * pt.phase_s + 1e6 * pt.response_offset_s
        off[('G', init)] = p + pt.cap * 1e6 * pt.phase_s + 1e6 * pt.final_offset_s
    for j in range(1, n + 1):
        off[('D', j)] = 1e6 * (pt.beacon_s + (n - 1) * (pt.slot_s + pt.guard_s) + (j - 1) * pt.report_s)
    return off, 1e6 * pt.cycle_s, pt, sched


# ------------------------------------------------------------ checks
def check_static(r, res, name):
    n = r['n']
    ids, t0, t1 = window(r)
    pairs = n * (n - 1) // 2
    up = load_python_model()
    sched = up.balanced_schedule(n)
    resp_of = responder_of(sched)
    blk_of = {}
    for s, (init, resp) in enumerate(sched):
        for j in resp:
            blk_of[(init, j)] = s + 1
    rng = [x for node in r['nodes'] for x in node if x['_kind'] == 'RNG' and t0 <= x['_t'] < t1]
    per_cycle = Counter(int(x['id']) for x in rng)
    complete = sum(1 for c in ids if per_cycle.get(c, 0) == pairs)
    check(res, f'{name}: every pair measured every cycle', complete == len(ids),
          f'{complete}/{len(ids)} cycles with all {pairs} pairs ({len(rng)} ranges)')
    wrong = [x for x in rng if resp_of[(min(int(x['i']), int(x['j'])), max(int(x['i']), int(x['j'])))] != int(x['j'])
             or blk_of.get((int(x['i']), int(x['j']))) != int(x['blk'])]
    check(res, f'{name}: initiator/responder/block as Algorithm 1 (Python balanced_schedule)', not wrong,
          f'{len(wrong)} mismatches')
    # copies: every node holds every range of every cycle (own row + N-1 reports)
    full = 0
    for m, node in enumerate(r['nodes']):
        reps = [x for x in node if x['_kind'] == 'REP' and t0 <= x['_t'] < t1]
        got = Counter(int(x['id']) for x in reps)
        full += sum(1 for c in ids if got.get(c, 0) == n)
    check(res, f'{name}: every copy got all N reports every cycle', full == n * len(ids),
          f'{full}/{n * len(ids)} (copy, cycle)')
    # range error vs true antenna distance at the RESPONSE (Q) of that exchange
    d_true = {}
    for e in r['trace']:
        if e['ev'] == 'rx' and e.get('type') == 'Q':
            d_true[(e['node'] + 1, e['src'] + 1)] = e['d']
    err = np.array([float(x['d_mm']) / 1000.0 - d_true[(int(x['i']), int(x['j']))] for x in rng])
    cm_err = np.array([int(x['cm']) / 100.0 - float(x['d_mm']) / 1000.0 for x in rng])
    check(res, f'{name}: range error (ideal medium)', abs(err.mean()) < 0.0025 and np.abs(err).max() < 0.008,
          f'mean {1e3 * err.mean():+.2f} mm, std {1e3 * err.std():.2f} mm, max |err| {1e3 * np.abs(err).max():.2f} mm')
    check(res, f'{name}: shared cm value rounds the range', np.abs(cm_err).max() <= 0.005 + 1e-9,
          f'max |cm - d| = {1e3 * np.abs(cm_err).max():.2f} mm')
    return rng


def check_timing(r, res, name):
    """Radio trace as ideal sniffer: every frame's true RMARKER vs Eq. (4)."""
    n = r['n']
    off, tcyc_us, pt, sched = nominal_offsets_us(n, r['timing'])
    e_ref = r['init']['nodes'][0]['ppm'] * 1e-6
    tx = [e for e in r['trace'] if e['ev'] == 'tx']
    beacons = [e for e in tx if e['type'] == 'B']
    tb = np.array([b['t'] for b in beacons])
    period = np.diff(tb) * (1.0 + e_ref) * 1e6
    check(res, f'{name}: beacon period = T_cyc (reference clock)', np.abs(period - tcyc_us).max() < 0.01,
          f'T_cyc {tcyc_us:.1f} us, measured {period.mean():.4f} us (max dev {np.abs(period - tcyc_us).max() * 1e3:.2f} ns)')
    dev = defaultdict(list)
    for e in tx:
        if e['type'] == 'B':
            continue
        k = np.searchsorted(tb, e['t'], side='right') - 1
        if k < 2:                               # eta needs two beacons
            continue
        node = e['node'] + 1
        if e['type'] in ('P', 'G', 'D'):
            key = (e['type'], node)
        elif e['type'] == 'Q':
            dst = int(e.get('dst', 0))
            key = None
            for s, (init, resp) in enumerate(sched):
                if node in resp and abs((e['t'] - tb[k]) * 1e6 - off[('Q', node, init)]) < 500:
                    key = ('Q', node, init)
            if key is None:
                continue
        else:
            continue
        rel = (e['t'] - tb[k]) * (1.0 + e_ref) * 1e6
        dev[e['type']].append(rel - off[key])
    parts = []
    eps = 0.0
    for ty in ('P', 'Q', 'G', 'D'):
        a = np.abs(np.array(dev[ty]))
        parts.append(f'{ty} {a.max() * 1e3:.1f} ns' if len(a) else f'{ty} -')
        if ty == 'P' and len(a):
            eps = a.max()
    worst = max(np.abs(np.array(v)).max() for v in dev.values())
    check(res, f'{name}: frame times vs Eq. (4), cycles >= 2 (sniffer)', worst < 0.1,
          'max |deviation| ' + ', '.join(parts))
    # Lemma 1: gap at every receiver between consecutive blocks
    by_rx = defaultdict(list)
    for e in tx:
        by_rx[e['node']].append(e)
    gaps = []
    for e in tx:
        pass
    tstart = sorted((e['t_start'], e['t_end'], e['type']) for e in tx)
    for (s0, e0, t0), (s1, e1, t1) in zip(tstart, tstart[1:]):
        if t0 == 'G' and t1 == 'P':
            gaps.append((s1 - e0) * 1e6)
    gaps = np.array(gaps)
    t_p = 6.0 / C_AIR * 1e6                              # 6 m max propagation, us
    need = 2 * eps + t_p + 16.0                           # t_on ~16 us (DW1000 RX turn-on)
    check(res, f'{name}: Lemma 1 (guard {1e6 * pt.guard_s:.0f} us >= 2 eps + t_p + t_on)',
          1e6 * pt.guard_s >= need and gaps.min() > 0,
          f'eps {eps * 1e3:.1f} ns -> need {need:.1f} us; silent gap between blocks min {gaps.min():.1f} us')
    # clock-rate estimate vs truth
    errs = []
    ppm = {nd['idx'] + 1: nd['ppm'] for nd in r['init']['nodes']}
    for m, node in enumerate(r['nodes'][1:], start=2):
        for x in node:
            if x['_kind'] == 'CYC' and x['src'] == 'B' and int(x['id']) >= 2:
                truth = ((1 + ppm[m] * 1e-6) / (1 + ppm[1] * 1e-6) - 1) * 1e6
                errs.append(float(x['eta_ppm']) - truth)
    errs = np.abs(np.array(errs))
    check(res, f'{name}: clock-rate estimate eta vs truth', errs.max() < 0.05,
          f'max |eta - truth| {errs.max() * 1e3:.2f} ppb')
    st = r['stats']
    ev = Counter(x['ev'] for node in r['nodes'] for x in node if x['_kind'] == 'EVT')
    check(res, f'{name}: no late frame, partial FINAL, collision', not ev and st.get('collisions', 1) == 0
          and st.get('tx_late_medium', 1) == 0, f'events {dict(ev)}, collisions {st.get("collisions")}')


def fw_ratios(r):
    n = r['n']
    ids, t0, t1 = window(r)
    sched_ranges = len(ids) * n * (n - 1) // 2
    own = other = 0
    for m, node in enumerate(r['nodes'], start=1):
        for x in node:
            if x['_kind'] != 'REP' or not (t0 <= x['_t'] < t1):
                continue
            if int(x['from']) == m:
                own += int(x['n'])
            else:
                other += int(x['n'])
    ev = Counter(x['ev'] for node in r['nodes'] for x in node
                 if x['_kind'] == 'EVT' and t0 <= x['_t'] < t1)
    blocks = len(ids) * (n - 1)
    return {'rho': own / sched_ranges, 'delta': other / (sched_ranges * (n - 1)),
            'partial': ev.get('partial_g', 0) / blocks, 'abandoned': ev.get('empty_window', 0) / blocks,
            'cycles': len(ids), 'events': dict(ev)}


def firmware_block_expectation(n, loss, holdover):
    """Partial-FINAL and abandoned-block rates for the firmware semantics: a
    responder answers every POLL it hears, beacon or not (the RESPONSE is
    anchored to the POLL); an initiator polls only with a known cycle."""
    up = load_python_model()
    p_bit = (1.0 - loss.get('P', 0.0)) * (1.0 - loss.get('Q', 0.0))
    partial = abandoned = 0.0
    sched = up.balanced_schedule(n)
    for init, resp in sched:
        active = 1.0 if (holdover or init == 1) else 1.0 - loss.get('B', 0.0)
        c = len(resp)
        partial += active * (1.0 - p_bit ** c - (1.0 - p_bit) ** c)
        abandoned += active * (1.0 - p_bit) ** c
    return partial / len(sched), abandoned / len(sched)


def binom_band(p, trials):
    sd = math.sqrt(max(p * (1.0 - p), 1e-12) / trials)
    return p - 2.0 * sd - 1.0 / trials, p + 2.0 * sd + 1.0 / trials


def compare_python(r, res, name, loss, holdover, seeds=40):
    fw = fw_ratios(r)
    py = [python_ratios(r['n'], r['pos'], fw['cycles'], loss, holdover, 100 + s) for s in range(seeds)]
    for key, label in (('rho', 'ranging ratio rho (measured & reported)'),
                       ('delta', 'delivery ratio to the other copies')):
        vals = np.array([p[key] for p in py])
        lo, hi = np.percentile(vals, [2.5, 97.5])
        check(res, f'{name}: {label}', lo - 1e-9 <= fw[key] <= hi + 1e-9,
              f'firmware {fw[key]:.4f}, Python model 95% band [{lo:.4f}, {hi:.4f}] ({fw["cycles"]} cycles)')
    exp_partial, exp_abandoned = firmware_block_expectation(r['n'], loss, holdover)
    blocks = fw['cycles'] * (r['n'] - 1)
    for key, label, exp in (('partial', 'partial FINALs per block', exp_partial),
                            ('abandoned', 'abandoned blocks per block', exp_abandoned)):
        vals = np.array([p[key] for p in py])
        lo, hi = binom_band(exp, blocks)
        check(res, f'{name}: {label} (firmware semantics)', lo <= fw[key] <= hi,
              f'firmware {fw[key]:.4f}, expected {exp:.4f} [{max(lo, 0):.4f}, {hi:.4f}]; '
              f'Python model {vals.mean():.4f} (silent responder without beacon)')
    # Python model with the firmware semantics (responder_without_beacon=True)
    pyf = [python_ratios(r['n'], r['pos'], fw['cycles'], loss, holdover, 300 + s,
                         responder_without_beacon=True) for s in range(seeds)]
    for key, label in (('partial', 'partial FINALs per block'), ('abandoned', 'abandoned blocks per block')):
        vals = np.array([p[key] for p in pyf])
        lo, hi = np.percentile(vals, [2.5, 97.5])
        slack = 2.0 / blocks
        check(res, f'{name}: {label}, Python model with firmware semantics',
              lo - slack <= fw[key] <= hi + slack,
              f'firmware {fw[key]:.4f}, Python (responder_without_beacon) 95% band [{lo:.4f}, {hi:.4f}]')
    return fw


# ------------------------------------------------------------ scenarios
def sc_ideal(out, res, n=4, name=None, timing='anchored', duration=3.0):
    name = name or f'ideal{n}'
    spawn = SQUARE4 if n == 4 else GRID6
    print(f'{name}: {n} drones on the ground ({spawn}), ideal medium, {timing} timing, clocks +-10 ppm')
    r = run(name, out, n, spawn, duration, {'ideal': True, 'clock_ppm': 'uniform:10'}, timing=timing)
    check_static(r, res, name)
    check_timing(r, res, name)
    return r


def sc_loss(out, res, holdover=True, duration=20.0):
    name = 'loss6' if holdover else 'noholdover6'
    loss = {'B': 0.2, 'P': 0.05, 'Q': 0.05, 'G': 0.05, 'D': 0.05}
    print(f'{name}: 6 drones, ideal link + frame loss {loss}, holdover {"on" if holdover else "off"}, {duration:.0f} s')
    r = run(name, out, 6, GRID6, duration, {'ideal': True, 'clock_ppm': 'uniform:10', 'frame_loss': loss},
            env={'MURMUR_HOLDOVER': '1' if holdover else '0'})
    fw = compare_python(r, res, name, loss, holdover)
    print(f'    firmware events: {fw["events"]}')


def sc_realistic(out, res, duration=15.0):
    print(f'realistic6: 6 drones, default uwb_link model, {duration:.0f} s')
    r = run('realistic6', out, 6, GRID6, duration, {'clock_ppm': 'uniform:10'})
    ids, t0, t1 = window(r)
    rng = [x for node in r['nodes'] for x in node if x['_kind'] == 'RNG' and t0 <= x['_t'] < t1]
    d_true = defaultdict(list)
    for e in r['trace']:
        if e['ev'] == 'rx' and e.get('type') == 'Q':
            d_true[(e['node'] + 1, e['src'] + 1)].append(e['d'])
    err = defaultdict(list)
    for x in rng:
        key = (int(x['i']), int(x['j']))
        err[key].append(float(x['d_mm']) / 1000.0 - np.mean(d_true[key]))
    fw = fw_ratios(r)
    worst_std = max(np.std(v) for v in err.values())
    mean_by_d = sorted((np.mean(d_true[k]), np.mean(v)) for k, v in err.items())
    check(res, 'realistic6: ranging ratio and per-pair error', fw['rho'] > 0.95 and worst_std < 0.06,
          f"rho {fw['rho']:.4f}, delta {fw['delta']:.4f}, per-pair std <= {1e3 * worst_std:.1f} mm, "
          f"mean error {1e3 * mean_by_d[0][1]:+.0f} mm at {mean_by_d[0][0]:.1f} m .. "
          f"{1e3 * mean_by_d[-1][1]:+.0f} mm at {mean_by_d[-1][0]:.1f} m")


def sc_determinism(out, res):
    print('determinism: loss scenario (6 drones, 3 s) twice with the same seed, once with another')
    cfg = {'clock_ppm': 'uniform:10', 'frame_loss': {'B': 0.2, 'P': 0.05, 'Q': 0.05, 'G': 0.05, 'D': 0.05}}

    def digest(r):
        h = hashlib.sha256()
        for i in range(r['n']):
            h.update(open(os.path.join(r['dir'], str(i), 'out.log'), 'rb').read())
        h.update(b''.join(l.encode() for l in open(os.path.join(r['dir'], 'trace.jsonl')) if '"init"' not in l))
        return h.hexdigest()
    a = digest(run('det_a', out, 6, GRID6, 3.0, cfg, seed=5))
    b = digest(run('det_b', out, 6, GRID6, 3.0, cfg, seed=5))
    c = digest(run('det_c', out, 6, GRID6, 3.0, cfg, seed=6))
    check(res, 'determinism: same seed -> identical firmware logs and radio trace', a == b and a != c,
          f'seed 5: {a[:12]} / {b[:12]}, seed 6: {c[:12]}')


# ------------------------------------------------------------ motion (Prop. 2)
def motion_commands(path, moves, land_at=10.0, base=os.path.join(HERE, 'fixtures', 'takeoff_hover_land_1cf.jsonl')):
    """Recorded take-off for every drone, then GO_TO commands, land, stop.
    moves: list of (t, agent, dx, dy, dz, duration) relative moves."""
    import struct as st
    rows = [json.loads(l) for l in open(base) if l.strip()]
    n = 1 + max(a for _, a, *_ in moves)
    out = []
    for r in rows:
        if r['pkt'].startswith('8c08') or r['pkt'].startswith('8c03') or r['t'] > land_at + 2.5:
            continue                                   # recorded land / stop / tail
        for a in range(n):
            out.append({**r, 'agent': a})
    hl = 0x8C                                          # high-level commander port
    for t, a, dx, dy, dz, dur in moves:                # COMMAND_GO_TO (4), relative
        out.append({'t': t, 'agent': a, 'pkt': (bytes([hl]) + st.pack('<BBBfffff', 4, 0, 1, dx, dy, dz, 0.0, dur)).hex()})
    for a in range(n):
        out.append({'t': land_at, 'agent': a, 'pkt': (bytes([hl]) + st.pack('<BBff?f', 8, 0, 0.0, 0.0, True, 2.0)).hex()})
        out.append({'t': land_at + 2.5, 'agent': a, 'pkt': (bytes([hl]) + st.pack('<BB', 3, 0)).hex()})
    out.sort(key=lambda e: e['t'])
    with open(path, 'w') as fh:
        for e in out:
            fh.write(json.dumps(e) + '\n')


def sc_motion(out, res):
    print('motion4: 4 drones fly back and forth (~1 m/s each, controller limit), firmware timing, ideal medium')
    os.makedirs(os.path.join(out, 'motion4'), exist_ok=True)
    cmds = os.path.join(out, 'motion4', 'cmds.jsonl')
    dirs = {0: (-1.5, 0.0, 0.0), 1: (1.5, 0.0, 0.0), 2: (0.0, 1.5, 0.3), 3: (-1.0, 1.0, 0.0)}
    moves = []
    for k, t in enumerate((5.5, 7.0, 8.5, 10.0, 11.5, 13.0)):
        sign = 1.0 if k % 2 == 0 else -1.0
        for a, (dx, dy, dz) in dirs.items():
            moves.append((t, a, sign * dx, sign * dy, sign * dz, 1.2))
    motion_commands(cmds, moves, land_at=14.5)
    traj = os.path.join(out, 'motion4', 'traj.csv')
    r = run('motion4', out, 4, SQUARE4, 16.0, {'ideal': True, 'clock_ppm': 'uniform:10'}, timing='firmware',
            extra=['--replay', cmds, '--traj-out', traj, '--traj-rate', '1000'])
    tr = r['trace']
    q_by_stamp = {(e['node'] + 1, e['tx_stamp']): e for e in tr if e['ev'] == 'tx' and e['type'] == 'Q'}
    polls = sorted((e['t'], e['node'] + 1) for e in tr if e['ev'] == 'tx' and e['type'] == 'P')
    a = np.genfromtxt(traj, delimiter=',', names=True)
    pos = {}
    for k in range(4):
        m = a['agent'] == k
        w, qx, qy, qz = a['qw'][m], a['qx'][m], a['qy'][m], a['qz'][m]
        # antenna = body origin + R(q) @ ANTENNA (the medium rotates the offset with the body)
        zax = np.column_stack([2 * (qx * qz + qy * w), 2 * (qy * qz - qx * w), 1 - 2 * (qx * qx + qy * qy)])
        pos[k + 1] = (a['t'][m], np.column_stack([a['x'][m], a['y'][m], a['z'][m]]) + ANTENNA[2] * zax)

    def dist(i, j, t):
        pi = np.array([np.interp(t, pos[i][0], pos[i][1][:, c]) for c in range(3)])
        pj = np.array([np.interp(t, pos[j][0], pos[j][1][:, c]) for c in range(3)])
        return float(np.linalg.norm(pi - pj))
    import bisect
    pt = [p[0] for p in polls]
    rows = []
    for node in r['nodes']:
        for x in node:
            if x['_kind'] != 'RNG':
                continue
            i, j = int(x['i']), int(x['j'])
            q = q_by_stamp.get((j, int(x['tq'], 16)))
            if q is None:
                continue
            k = bisect.bisect_right(pt, q['t']) - 1
            t_q, t_p = q['t'], pt[k]
            z = float(x['d_mm']) / 1000.0
            ddot = (dist(i, j, t_q + 0.002) - dist(i, j, t_q - 0.002)) / 0.004
            rows.append((z - dist(i, j, t_q), z - dist(i, j, t_p), ddot * (t_q - t_p), ddot))
    e = np.array(rows)
    mv = np.abs(e[:, 3]) > 0.5
    lever = e[mv, 2]
    slope_q = np.polyfit(lever, e[mv, 0], 1)[0]
    slope_p = np.polyfit(lever, e[mv, 1], 1)[0]
    rms_q = np.sqrt(np.mean(e[mv, 0] ** 2))
    rms_p = np.sqrt(np.mean(e[mv, 1] ** 2))
    check(res, 'motion4: range refers to the RESPONSE instant (Prop. 2)',
          abs(slope_q) < 0.15 and abs(slope_p - 1.0) < 0.15 and rms_q < 0.003,
          f'{mv.sum()} ranges at |d_dot| > 0.5 m/s (max {np.abs(e[:, 3]).max():.1f} m/s, lever d_dot (t_Q - t_P) '
          f'up to {1e3 * np.abs(lever).max():.1f} mm): vs d(t_Q) slope {slope_q:+.3f}, RMS {1e3 * rms_q:.2f} mm; '
          f'vs d(t_P) slope {slope_p:+.3f}, RMS {1e3 * rms_p:.2f} mm')
    fw = fw_ratios(r)
    check(res, 'motion4: completeness while flying', fw['rho'] == 1.0 and fw['delta'] == 1.0,
          f"rho {fw['rho']:.4f}, delta {fw['delta']:.4f}")

SCENARIOS = {
    'ideal4': lambda o, r: sc_ideal(o, r, 4),
    'ideal6': lambda o, r: sc_ideal(o, r, 6),
    'firmware6': lambda o, r: sc_ideal(o, r, 6, name='firmware6', timing='firmware', duration=4.0),
    'loss6': lambda o, r: sc_loss(o, r, True),
    'noholdover6': lambda o, r: sc_loss(o, r, False),
    'realistic6': sc_realistic,
    'determinism': sc_determinism,
    'motion4': sc_motion,
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scenarios', nargs='+')
    ap.add_argument('--out', default='/tmp/murmur_protocol_validation')
    args = ap.parse_args()
    names = list(SCENARIOS) if args.scenarios == ['all'] else args.scenarios
    os.makedirs(args.out, exist_ok=True)
    res = []
    for nm in names:
        SCENARIOS[nm](args.out, res)
    with open(os.path.join(args.out, 'results.jsonl'), 'a') as fh:
        for x in res:
            fh.write(json.dumps(x) + '\n')
    failed = [x for x in res if not x['pass']]
    print(f"{len(res) - len(failed)}/{len(res)} checks passed")
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
