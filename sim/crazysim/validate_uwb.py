"""Phase B validation: virtual DW1000 + radio medium with the DS-TWR test app.

Each scenario runs simulated Crazyflies (real firmware, lockstep) with the
twr_test app and checks the result against an independent prediction:
clock theory for the ideal medium, simulator/core/uwb_link.py (Monte Carlo)
for noise, bias and loss.

Usage: python3 validate_uwb.py SCENARIO [...] [--out DIR]
       python3 validate_uwb.py all
Scenarios: ideal, wrap, late, realistic, loss, collision, capture, determinism
Env: CF2_UWB_BIN = firmware built by build_cf2_uwb.sh (default: its default build dir).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import uwb_medium  # noqa: E402

C = 299_702_547.0                         # speed in air (medium and firmware)
TPS = 499.2e6 * 128.0
SHR_S = (512 + 8) * 1017.63e-9           # 6.8 Mbps, 512 symbols, 64 MHz PRF
DEFAULT_CF2 = os.path.normpath(os.path.join(
    HERE, '..', '..', '..', 'CrazySim', 'crazyflie-firmware', 'sitl_make', 'build_murmur', 'cf2'))
TWR_LINE = re.compile(r'^TWR init=(\d+) seq=(\d+) ds=([-\d.]+) ss=([-\d.]+) t_ms=(\d+)')


def run(name: str, out: str, n: int, spawn: str, duration: float, cfg: dict, seed: int = 1,
        env: dict | None = None) -> dict:
    run_dir = os.path.join(out, name)
    os.makedirs(run_dir, exist_ok=True)
    cfg = dict(cfg, trace_out=os.path.join(run_dir, 'trace.jsonl'))
    cfg_path = os.path.join(run_dir, 'uwb.json')
    with open(cfg_path, 'w') as fh:
        json.dump(cfg, fh)
    e = dict(os.environ, MURMUR_SITL_APP='twr_test', SPAWN=spawn, RUN_DIR=run_dir,
             CF2_BIN=os.environ.get('CF2_UWB_BIN', DEFAULT_CF2))
    e.update(env or {})
    cmd = ['bash', os.path.join(HERE, 'run_headless.sh'), str(n), '900', '--lockstep', '--fast',
           '--seed', str(seed), '--duration', str(duration),
           '--plugin', os.path.join(HERE, 'uwb_medium.py') + ':UwbMedium', '--plugin-config', cfg_path]
    subprocess.run(cmd, env=e, check=False, stdout=subprocess.DEVNULL)
    twr = []
    with open(os.path.join(run_dir, '1', 'out.log')) as fh:
        for line in fh:
            m = TWR_LINE.match(line)
            if m:
                twr.append({'init': int(m[1]), 'seq': int(m[2]), 'ds': float(m[3]), 'ss': float(m[4]),
                            't_ms': int(m[5])})
    trace = [json.loads(l) for l in open(cfg['trace_out'])]
    stats = next((r for r in trace if r['ev'] == 'stats'), {})
    init = next(r for r in trace if r['ev'] == 'init')
    with open(os.path.join(run_dir, 'sim.log')) as fh:
        sim_log = fh.read()
    if 'Traceback' in sim_log:
        print(sim_log[-2000:])
    return {'twr': twr, 'trace': trace, 'stats': stats, 'init': init, 'dir': run_dir}


def check(results: list, name: str, ok: bool, detail: str) -> None:
    results.append({'check': name, 'pass': bool(ok), 'detail': detail})
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")


def true_distance(trace: list, src: int, dst: int) -> float:
    ds = [r['d'] for r in trace if r['ev'] == 'rx' and r['src'] == src and r['node'] == dst]
    return float(np.mean(ds))


def ss_prediction(init: dict, init_idx: int, final_delay_us: float = 1500.0) -> float:
    """Single-sided range error c Da (e_resp - e_init) / 2, Da in true time."""
    e = {nd['idx']: nd['ppm'] * 1e-6 for nd in init['nodes']}
    da_true = final_delay_us * 1e-6 / (1.0 + e[init_idx])
    return C * da_true * (e[1] - e[init_idx]) / 2.0


# --------------------------------------------------------------- scenarios
def sc_ideal(out, res, name='ideal', cfg_extra=None, duration=5.0):
    print(f'{name}: 2 drones 3 m apart on the ground, ideal medium, clocks +-10 ppm')
    r = run(name, out, 2, '0,0 3,0', duration, dict({'ideal': True, 'clock_ppm': 'uniform:10'}, **(cfg_extra or {})))
    d_true = true_distance(r['trace'], 0, 1)
    ds = np.array([x['ds'] for x in r['twr']])
    ss = np.array([x['ss'] for x in r['twr']])
    expected_n = int((duration - 1.0) / 0.05) - 1
    check(res, f'{name}: exchanges', len(ds) >= expected_n, f'{len(ds)} ranges (>= {expected_n})')
    if len(ds):
        err = ds - d_true
        half_tick_m = 0.5 * C / TPS                  # 2.35 mm: timestamp resolution bound
        check(res, f'{name}: DS-TWR error', abs(err.mean()) < half_tick_m and err.std() < 0.004,
              f'mean {1e3 * err.mean():+.2f} mm, std {1e3 * err.std():.2f} mm, '
              f'max |err| {1e3 * np.abs(err).max():.2f} mm (true {d_true:.4f} m)')
        pred = ss_prediction(r['init'], 0)
        ss_err = ss - d_true
        check(res, f'{name}: SS-TWR drift error vs theory', abs(ss_err.mean() - pred) < 0.003,
              f'measured {ss_err.mean():+.4f} m, theory c*Da*(e_r-e_i)/2 = {pred:+.4f} m')
    s = r['stats']
    check(res, f'{name}: medium/chip agree on late TX', s.get('tx_late_medium', 1) == 0,
          f"late TX detected only by the medium: {s.get('tx_late_medium')}")
    return r


def sc_wrap(out, res):
    # Offsets chosen so that both DW1000 clocks pass 2^40 after 2.0 s and 2.5 s.
    offs = [int((1 << 40) - 2.0 * TPS), int((1 << 40) - 2.5 * TPS)]
    r = sc_ideal(out, res, name='wrap', cfg_extra={'clock_ppm': [3.0, -4.0], 'clock_offset': offs})
    stamps = [x['rx_stamp'] for x in r['trace'] if x['ev'] == 'rx' and x['node'] == 1]
    wrapped = any(b < a for a, b in zip(stamps, stamps[1:]))
    check(res, 'wrap: 40-bit wrap-around happened during the run', wrapped,
          'responder RX stamps decrease once' if wrapped else 'no wrap seen')


def sc_late(out, res):
    # The responder learns of the POLL at the end of the frame (RXFCG), so the
    # earliest reply RMARKER is POLL airtime (12 bytes) + SHR of the reply -
    # SHR ... i.e. reply delay (from the POLL RMARKER) >= POLL airtime - SHR
    # + SHR + 10 us power-up = POLL airtime + 10 us.
    rc = uwb_medium.RadioConfig(prf=uwb_medium.DWT_PRF_64M, plen=512, rate=uwb_medium.DWT_BR_6M8)
    bound_us = 1e6 * rc.airtime_s(12) + 10.0
    print(f'late: reply delay just below / above POLL airtime + 10 us = {bound_us:.2f} us')
    lo, hi = int(math.floor(bound_us - 2)), int(math.ceil(bound_us + 2))
    r_lo = run('late_lo', out, 2, '0,0 3,0', 3.0, {'ideal': True}, env={'TWR_RESP_DELAY_US': str(lo)})
    r_hi = run('late_hi', out, 2, '0,0 3,0', 3.0, {'ideal': True}, env={'TWR_RESP_DELAY_US': str(hi)})
    resp_lo = sum(1 for x in r_lo['trace'] if x['ev'] == 'tx' and x['node'] == 1)
    check(res, f'late: reply delay {lo} us refused by the chip', len(r_lo['twr']) == 0 and resp_lo == 0,
          f"{len(r_lo['twr'])} ranges, {resp_lo} responses on air, initiator RX timeouts "
          f"{r_lo['stats'].get('rx_timeouts')}")
    check(res, f'late: reply delay {hi} us accepted', len(r_hi['twr']) >= 35,
          f"{len(r_hi['twr'])} ranges")


def mc_range_errors(d: float, duration: float, seeds: int, overrides: dict) -> tuple[np.ndarray, np.ndarray]:
    ul = uwb_medium.load_uwb_link()
    model = ul.LinkModel(radio=ul.RADIO_SETTINGS['6m8_p512'], **overrides)
    means, stds = [], []
    times = np.arange(1.0, duration, 0.05)
    for s in range(seeds):
        ch = ul.LinkChannel(model=model, rng=np.random.default_rng(1000 + s))
        e = np.array([ch.range_error_m(0, 1, d, t) for t in times])
        means.append(e.mean())
        stds.append(e.std())
    return np.array(means), np.array(stds)


def sc_realistic(out, res, duration=60.0):
    print(f'realistic: 3 m, default link model (uwb_link.py), {duration:.0f} s')
    r = run('realistic', out, 2, '0,0 3,0', duration, {'clock_ppm': 'uniform:10'})
    d_true = true_distance(r['trace'], 0, 1)
    err = np.array([x['ds'] for x in r['twr']]) - d_true
    means, stds = mc_range_errors(d_true, duration, 40, {})
    lo_m, hi_m = np.percentile(means, [2.5, 97.5])
    lo_s, hi_s = np.percentile(stds, [2.5, 97.5])
    check(res, 'realistic: mean range error within uwb_link 95% band',
          lo_m - 0.002 <= err.mean() <= hi_m + 0.002,
          f'sim {1e3 * err.mean():+.1f} mm, uwb_link band [{1e3 * lo_m:+.1f}, {1e3 * hi_m:+.1f}] mm')
    check(res, 'realistic: range error std within uwb_link 95% band',
          lo_s * 0.9 <= err.std() <= hi_s * 1.1,
          f'sim {1e3 * err.std():.1f} mm, uwb_link band [{1e3 * lo_s:.1f}, {1e3 * hi_s:.1f}] mm '
          f'({len(err)} ranges)')
    return r


def sc_loss(out, res, duration=60.0, d=45.0):
    print(f'loss: {d:.0f} m (margin near 0 dB), shadowing off, {duration:.0f} s')
    over = {'shadowing_std_db': 0.0}
    r = run('loss', out, 2, f'0,0 {d},0', duration, {'clock_ppm': 'uniform:10', 'link': over})
    s = r['stats']
    arrived = s['rx_ok'] + s['lost_link'] + s['collisions'] + s['filtered']
    ratio = s['lost_link'] / max(arrived, 1)
    ul = uwb_medium.load_uwb_link()
    model = ul.LinkModel(radio=ul.RADIO_SETTINGS['6m8_p512'], **over)
    ratios = []
    for k in range(40):
        ch = ul.LinkChannel(model=model, rng=np.random.default_rng(2000 + k))
        ok = [ch.frame_ok(0, 1, d, 0.0) for _ in range(arrived)]
        ratios.append(1.0 - np.mean(ok))
    lo, hi = np.percentile(ratios, [2.5, 97.5])
    check(res, 'loss: frame loss ratio within uwb_link 95% band', lo <= ratio <= hi,
          f'sim {100 * ratio:.2f}% of {arrived} frames, uwb_link band [{100 * lo:.2f}, {100 * hi:.2f}]%')


def sc_collision(out, res):
    print('collision: drones 0 and 2 poll drone 1 at the same instants, both 3 m away')
    r = run('collision', out, 3, '0,0 3,0 3,3', 3.0, {'ideal': True})
    s = r['stats']
    check(res, 'collision: simultaneous POLLs corrupt each other', s['collisions'] > 30 and len(r['twr']) == 0,
          f"{s['collisions']} collisions, {s['busy']} receptions while busy, {len(r['twr'])} ranges")


def sc_capture(out, res):
    print('capture: same, but drone 2 is 20 m away (14.8 dB weaker than drone 0)')
    r = run('capture', out, 3, '0,0 3,0 3,20', 3.0, {'ideal': True})
    s = r['stats']
    inits = {x['init'] for x in r['twr']}
    check(res, 'capture: the stronger POLL survives', len(r['twr']) >= 35 and inits == {0},
          f"{len(r['twr'])} ranges, all with drone {sorted(inits)}, {s['collisions']} collisions")


def sc_determinism(out, res):
    print('determinism: realistic 3 m run twice with the same seed')
    a = run('det_a', out, 2, '0,0 3,0', 5.0, {'clock_ppm': 'uniform:10'}, seed=5)
    b = run('det_b', out, 2, '0,0 3,0', 5.0, {'clock_ppm': 'uniform:10'}, seed=5)
    c = run('det_c', out, 2, '0,0 3,0', 5.0, {'clock_ppm': 'uniform:10'}, seed=6)

    def digest(r):
        lines = [l for l in open(os.path.join(r['dir'], '1', 'out.log')) if l.startswith('TWR')]
        trace = [l for l in open(os.path.join(r['dir'], 'trace.jsonl')) if '"ev": "init"' not in l]
        return hashlib.sha256(''.join(lines + trace).encode()).hexdigest()
    ha, hb, hc = digest(a), digest(b), digest(c)
    check(res, 'determinism: same seed -> identical ranges and radio trace', ha == hb and ha != hc,
          f'seed 5: {ha[:12]} / {hb[:12]}, seed 6: {hc[:12]}')


SCENARIOS = {'ideal': sc_ideal, 'wrap': sc_wrap, 'late': sc_late, 'realistic': sc_realistic,
             'loss': sc_loss, 'collision': sc_collision, 'capture': sc_capture,
             'determinism': sc_determinism}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scenarios', nargs='+')
    ap.add_argument('--out', default='/tmp/murmur_uwb_validation')
    args = ap.parse_args()
    names = list(SCENARIOS) if args.scenarios == ['all'] else args.scenarios
    os.makedirs(args.out, exist_ok=True)
    res: list = []
    for n in names:
        SCENARIOS[n](args.out, res)
    path = os.path.join(args.out, 'results.jsonl')
    with open(path, 'a') as fh:
        for x in res:
            fh.write(json.dumps(x) + '\n')
    failed = [x for x in res if not x['pass']]
    print(f"{len(res) - len(failed)}/{len(res)} checks passed; results appended to {path}")
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
