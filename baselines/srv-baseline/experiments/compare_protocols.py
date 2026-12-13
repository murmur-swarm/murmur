"""Murmur (interleaved TDMA DS-TWR + REPORT sharing) vs SRv2 (random access) in
the same medium: static or moving swarm (every drone 1 m/s, reflecting in a
4 x 4 m box, z = 0), N = 5..25.

Metrics (time averages after a 1 s warm-up):
  own_rate_hz     effective updates per second of d_ij at drone i, mean over ordered (i, j)
  all_pairs_frac  share of the N(N-1)/2 distances a drone ever knows (SRv2 without sharing: 2/N)
  aoi_own_ms      mean age of drone i's latest d_ij (age from the label instant:
                  Murmur = range instant; SRv2 = computation time, i.e. optimistic)
  aoi_all_ms      same over all pairs (Murmur only)
  err_label_cm    RMS(range - true distance at its label instant)
  err_use_cm      RMS(latest range - true distance now), sampled on a 10 ms grid
                  over own pairs: the error an estimator sees if it ignores timing
  airtime_frac    channel occupancy
  bytes_per_s     transmitted frame bytes per second (whole swarm)
"""
import json
import sys

import numpy as np

from srbaseline.medium import MediumConfig, SwarmRangingMedium, airtime_s
from srbaseline.murmur_tdma import MurmurTDMAMedium
from srbaseline.ieee4z import IEEE4zMedium

SRV2_LIB = "build/srv2-p40-ext1024/libswarm_ranging.so"
BOX = 4.0


def make_positions(n, seed, speed):
    rng = np.random.default_rng(5000 + seed)
    p0 = rng.uniform(0, BOX, size=(n, 2))
    ang = rng.uniform(0, 2 * np.pi, size=n)
    v = speed * np.column_stack([np.cos(ang), np.sin(ang)])

    def tri(x):
        x = np.mod(x, 2 * BOX)
        return np.where(x < BOX, x, 2 * BOX - x)

    def positions(t):
        xy = tri(p0 + v * t)
        return np.column_stack([xy, np.zeros(n)])
    return positions


def _aoi_and_use_error(series, positions, t0, t1, dt=0.01):
    """series: {(copy, a, b): (label_times[], known_times[], values[])} (sorted by known).
    Returns mean age [s] and RMS use error [m] over the grid."""
    grid = np.arange(t0, t1, dt)
    P = np.stack([positions(t) for t in grid])          # (T, n, 3)
    ages, errs = [], []
    for (c, a, b), (lab, known, val) in series.items():
        known = np.asarray(known); lab = np.asarray(lab); val = np.asarray(val)
        order = np.argsort(known, kind="stable")
        known, lab, val = known[order], lab[order], val[order]
        # newest label known at each grid time
        k = np.searchsorted(known, grid, side="right") - 1
        ok = k >= 0
        if not ok.any():
            continue
        best_lab = np.maximum.accumulate(lab)            # monotone newest label
        best_idx = np.zeros_like(lab, dtype=int)
        cur = 0
        for q in range(len(lab)):
            if lab[q] >= lab[cur]:
                cur = q
            best_idx[q] = cur
        kk = best_idx[k[ok]]
        ages.append(grid[ok] - lab[kk])
        true_now = np.linalg.norm(P[ok, a - 1] - P[ok, b - 1], axis=1)
        errs.append(val[kk] - true_now)
    ages = np.concatenate(ages) if ages else np.array([np.nan])
    errs = np.concatenate(errs) if errs else np.array([np.nan])
    return float(np.mean(ages)), float(np.sqrt(np.mean(errs ** 2)))


def run_murmur(n, seed, speed, duration, cfg, protocol="murmur"):
    """murmur, or an IEEE 802.15.4z variant '4z-<o2m|pairwise>-<local|shared>'."""
    pos = make_positions(n, seed, speed)
    if protocol == "murmur":
        m = MurmurTDMAMedium(n, pos, cfg)
    else:
        _, sch, sh = protocol.split("-")
        m = IEEE4zMedium(n, pos, cfg, schedule=sch, control="rcm", sharing=sh)
    s = m.run(duration)
    t0, t1 = 1.0 + s.cycle_s * 2, 1.0 + s.duration_s
    own, allp = {}, {}
    for r in s.ranges:
        a, b = sorted((r.responder, r.initiator))
        for c, tk in r.known_at.items():
            key = (c, a, b)
            d = allp.setdefault(key, ([], [], []))
            d[0].append(r.t_instant); d[1].append(tk); d[2].append(r.distance_m)
            if c in (a, b):
                own[key] = d
    aoi_own, err_use = _aoi_and_use_error(own, pos, t0, t1)
    aoi_all, _ = _aoi_and_use_error(allp, pos, t0, t1)
    lab_err = np.array([r.distance_m - r.true_m for r in s.ranges])
    pairs_total = n * (n - 1) / 2
    known_pairs = np.mean([len({(a, b) for (c, a, b) in allp if c == cc}) for cc in range(1, n + 1)])
    own_updates = sum(1 for r in s.ranges for c in r.known_at if c in (r.responder, r.initiator))
    bytes_total = sum(0 for _ in [])  # filled below
    if protocol == "murmur":
        cyc_bytes = sum(f[4] + 2 for f in m._frames_of_cycle(0.0))
    else:
        cyc_bytes = sum(f.nbytes + 2 for f in m.frames_of_cycle(0.0))
    return dict(protocol=protocol, n=n, seed=seed, speed=speed, cycle_ms=s.cycle_s * 1e3,
                own_rate_hz=own_updates / (n * (n - 1) * s.duration_s),
                all_pairs_frac=known_pairs / pairs_total, aoi_own_ms=aoi_own * 1e3, aoi_all_ms=aoi_all * 1e3,
                err_label_cm=float(np.sqrt(np.mean(lab_err ** 2)) * 100), err_use_cm=err_use * 100,
                airtime_frac=s.airtime_s / s.duration_s, bytes_per_s=cyc_bytes / s.cycle_s,
                frame_loss=s.frames_lost / max(s.frames_sent * (n - 1), 1))


def run_srv2(n, seed, speed, duration, cfg):
    pos = make_positions(n, seed, speed)
    m = SwarmRangingMedium(SRV2_LIB, n, pos, cfg)
    s = m.run(duration)
    m.close()
    # effective events only (drop repeated consecutive compensatory distances)
    eff, last_comp = [], {}
    for e in s.events:
        key = (e.node, e.peer)
        if e.source == 2:
            if last_comp.get(key):
                continue
            last_comp[key] = True
        else:
            last_comp[key] = False
        eff.append(e)
    own = {}
    for e in eff:
        a, b = sorted((e.node, e.peer))
        d = own.setdefault((e.node, a, b), ([], [], []))
        d[0].append(e.t); d[1].append(e.t); d[2].append(e.distance_m)
    aoi_own, err_use = _aoi_and_use_error(own, pos, 1.2, 1.0 + duration)
    lab_err = np.array([e.distance_m - e.true_m for e in eff])
    pairs_total = n * (n - 1) / 2
    air = sum(airtime_s(b) for b in s.frame_bytes)
    return dict(protocol="srv2", n=n, seed=seed, speed=speed, cycle_ms=None,
                own_rate_hz=len(eff) / (n * (n - 1) * duration),
                all_pairs_frac=(n - 1) / pairs_total, aoi_own_ms=aoi_own * 1e3, aoi_all_ms=None,
                err_label_cm=float(np.sqrt(np.mean(lab_err ** 2)) * 100), err_use_cm=err_use * 100,
                airtime_frac=air / duration, bytes_per_s=sum(b + 2 for b in s.frame_bytes) / duration,
                frame_loss=1.0 - s.received[1:, 1:].sum() / max(s.sent[1:].sum() * (n - 1), 1))


if __name__ == "__main__":
    # argv: out.jsonl seeds protocols(comma) Ns(comma) speeds(comma) [duration]
    out = open(sys.argv[1], "a")
    seeds = int(sys.argv[2])
    protos = sys.argv[3].split(",")
    ns = [int(x) for x in sys.argv[4].split(",")]
    speeds = [float(x) for x in sys.argv[5].split(",")]
    duration = float(sys.argv[6]) if len(sys.argv) > 6 else 20.0
    cfg_kw = dict(capture_probability=0.7)
    for n in ns:
        for sp in speeds:
            for p in protos:
                for seed in range(1, seeds + 1):
                    cfg = MediumConfig(seed=seed, **cfg_kw)
                    if p == "srv2":
                        row = run_srv2(n, seed, sp, duration, cfg)
                    else:
                        row = run_murmur(n, seed, sp, duration, cfg, protocol=p)
                    out.write(json.dumps(row) + "\n"); out.flush()
