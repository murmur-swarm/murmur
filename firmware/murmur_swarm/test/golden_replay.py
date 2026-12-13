#!/usr/bin/env python3
"""Golden replay: murmur_swarm (C) against the Python reference, step by step.

Drives the Python classes (SwarmEKF, CycleSwarmEstimator, FormationDither,
calculate_relative_pair_acceleration) and the C library (ctypes, double,
built by build_bridge.sh) with identical inputs, and compares the state, the
covariance and every output after EVERY operation. Inputs are either random
(seeded, physically consistent truth) or recorded from a simulator run
(--recorded FILE, see record_inputs.py).

Pass criterion: max |c - py| <= 1e-9 * max(1, max |py|) per compared array.
Only numpy is needed (filterpy is stubbed if missing: the swarm EKF does not
use it).

Usage: golden_replay.py [--lib PATH] [--quick] [--out results.jsonl]
"""
from __future__ import annotations

import argparse
import ctypes as C
import json
import math
import sys
import time
import types
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import vm_stubs  # noqa: E402

vm_stubs.install()

from simulator.control.dither import FormationDither  # noqa: E402
from simulator.control.relative_pair_guidance import (  # noqa: E402
    CollisionAvoidanceParams,
    LocalPairGuidanceInput,
    calculate_relative_pair_acceleration,
)
from simulator.estimation.cycle_swarm_estimator import CycleSwarmEstimator  # noqa: E402
from simulator.estimation.swarm_ekf import SwarmEKF, SwarmEKFConfig  # noqa: E402

TOL = 1e-9
D = C.POINTER(C.c_double)
I = C.POINTER(C.c_int)
U8 = C.POINTER(C.c_ubyte)


def load(path: Path):
    lib = C.CDLL(str(path))
    vp = C.c_void_p
    sig = {
        "msb_max_drones": (C.c_int, []),
        "msb_real_size": (C.c_int, []),
        "msb_ekf_new": (vp, [D, C.c_int, C.c_int, D, D, I]),
        "msb_ekf_clone": (vp, [vp]),
        "msb_free": (None, [vp]),
        "msb_ekf_apply": (C.c_int, [vp, C.c_double, C.c_uint, D, C.c_int, I, I, D, C.c_uint, D, U8]),
        "msb_ekf_predict_mean": (C.c_int, [vp, C.c_double]),
        "msb_ekf_set_acc": (None, [vp, C.c_int, D]),
        "msb_ekf_get": (C.c_int, [vp, D, D, D]),
        "msb_ekf_cap_count": (C.c_int, [vp]),
        "msb_ekf_rotation_std_deg": (C.c_double, [vp]),
        "msb_ekf_tilt_ff": (C.c_int, [vp, C.c_int, C.c_int, D]),
        "msb_ekf_pair": (None, [vp, C.c_int, C.c_int, D, D, D]),
        "msb_ekf_close_counts": (None, [vp, C.c_double, I]),
        "msb_cycle_new": (vp, [vp]),
        "msb_cycle_clone": (vp, [vp]),
        "msb_cycle_push": (C.c_int, [vp, C.c_double, C.c_uint, D, C.c_uint, D, C.c_int, I, D, I, I, D]),
        "msb_cycle_push_ranges": (C.c_int, [vp, C.c_int, I, D, I, I, D]),
        "msb_cycle_info": (C.c_int, [vp, D, C.c_int, D]),
        "msb_cycle_close": (C.c_int, [vp, C.c_int, I, D, U8]),
        "msb_cycle_sync": (C.c_int, [vp]),
        "msb_cycle_shared": (vp, [vp]),
        "msb_cycle_control": (vp, [vp]),
        "msb_dither": (None, [C.c_int, C.c_double, C.c_double, C.c_double, C.c_int, C.c_double,
                              C.c_int, C.c_double, C.c_double, D]),
        "msb_guidance": (C.c_int, [D, C.c_int, C.c_int, C.c_int, D, D, U8, D, D, D, D, U8, D, D, I, U8,
                                   D, D, D]),
    }
    for name, (res, args) in sig.items():
        fn = getattr(lib, name)
        fn.restype = res
        fn.argtypes = args
    return lib


def dp(a):
    if a is None:
        return None
    a = np.ascontiguousarray(a, dtype=np.float64)
    return a.ctypes.data_as(D), a


def ip(a):
    a = np.ascontiguousarray(a, dtype=np.int32)
    return a.ctypes.data_as(I), a


def u8(a):
    if a is None:
        return None, None
    a = np.ascontiguousarray(a, dtype=np.uint8)
    return a.ctypes.data_as(U8), a


def cfg_array(c: SwarmEKFConfig) -> np.ndarray:
    return np.array([
        c.process_acceleration_std, c.acceleration_noise_std, c.acceleration_sample_period_s,
        c.measurement_range_std, c.barometer_noise_std, c.initial_position_std,
        c.initial_velocity_std, c.min_range_for_update, float(c.estimate_acceleration_bias),
        c.acceleration_bias_std, c.acceleration_bias_random_walk, c.horizontal_bias_extra_std,
        c.horizontal_bias_extra_random_walk, c.horizontal_bias_time_constant_s,
        float(c.acceleration_sample_covers_elapsed_interval), float(c.observability_constrained),
        float(c.observability_constrained_transition), c.rotation_std_cap_deg,
    ], dtype=np.float64)


class Report:
    def __init__(self) -> None:
        self.rows: list[dict] = []

    def add(self, name: str, ok: bool, **info) -> None:
        row = {"check": name, "pass": bool(ok), **info}
        self.rows.append(row)
        flag = "PASS" if ok else "FAIL"
        extra = " ".join(f"{k}={v}" for k, v in info.items())
        print(f"[{flag}] {name} {extra}", flush=True)


def rel_err(c: np.ndarray, p: np.ndarray) -> float:
    p = np.asarray(p, dtype=float)
    c = np.asarray(c, dtype=float)
    if p.shape != c.shape:
        return float("inf")
    if p.size == 0:
        return 0.0
    both_nan = np.isnan(p) & np.isnan(c)
    diff = np.where(both_nan, 0.0, np.abs(c - p))
    scale = max(1.0, float(np.nanmax(np.abs(p))) if np.isfinite(p).any() else 1.0)
    return float(np.nanmax(diff) / scale) if not np.isnan(diff).any() else float("inf")


class CEkf:
    """Thin wrapper around one C filter handle."""

    def __init__(self, lib, handle, size_hint: int) -> None:
        self.lib, self.h, self.size_hint = lib, handle, size_hint

    def get(self):
        x = np.zeros(self.size_hint)
        P = np.zeros(self.size_hint * self.size_hint)
        t = np.zeros(1)
        s = self.lib.msb_ekf_get(self.h, dp(x)[0], dp(P)[0], dp(t)[0])
        # msb_ekf_get wrote through the arrays created above only if the
        # pointers belong to them: re-run with persistent buffers instead.
        return s

    def state(self):
        x = np.zeros(self.size_hint)
        P = np.zeros(self.size_hint * self.size_hint)
        t = np.zeros(1)
        s = self.lib.msb_ekf_get(self.h, x.ctypes.data_as(D), P.ctypes.data_as(D), t.ctypes.data_as(D))
        return x[:s], P[: s * s].reshape(s, s), float(t[0])


def compare_filter(py: SwarmEKF, ce: CEkf) -> tuple[float, float]:
    x, P, t = ce.state()
    return rel_err(x, py.x), rel_err(P, py.P)


# ----------------------------------------------------------------------------- configs

def configs() -> dict[str, SwarmEKFConfig]:
    g = 9.80665
    tilt = g * math.radians(0.5)
    paper = SwarmEKFConfig(
        process_acceleration_std=0.0, acceleration_noise_std=0.05, acceleration_sample_period_s=0.01,
        measurement_range_std=0.04, barometer_noise_std=0.08, initial_position_std=1.0,
        initial_velocity_std=0.5, estimate_acceleration_bias=True, acceleration_bias_std=0.05,
        acceleration_bias_random_walk=1e-3, horizontal_bias_extra_std=tilt,
        horizontal_bias_extra_random_walk=0.0, horizontal_bias_time_constant_s=20.0,
        acceleration_sample_covers_elapsed_interval=True, observability_constrained=True,
        observability_constrained_transition=True, rotation_std_cap_deg=5.0,
    )
    from dataclasses import replace
    return {
        "step1": SwarmEKFConfig(process_acceleration_std=0.35, acceleration_noise_std=0.0,
                                measurement_range_std=0.04, barometer_noise_std=0.08),
        "step1_heldnoise": SwarmEKFConfig(),
        "imu_rw": replace(paper, observability_constrained=False, horizontal_bias_time_constant_s=0.0,
                          horizontal_bias_extra_random_walk=math.sqrt(2 * tilt * tilt / 20.0),
                          rotation_std_cap_deg=0.0, acceleration_sample_covers_elapsed_interval=False),
        "imu_rw_oc": replace(paper, horizontal_bias_time_constant_s=0.0,
                             horizontal_bias_extra_random_walk=math.sqrt(2 * tilt * tilt / 20.0)),
        "paper": paper,
        # R2 sharing (as the Crazyflie app): mean acceleration held from window start
        "paper_r2": replace(paper, acceleration_sample_covers_elapsed_interval=False),
        "paper_ocp": replace(paper, observability_constrained_transition=False),
        "paper_nocap": replace(paper, rotation_std_cap_deg=0.0),
        "paper_tightcap": replace(paper, rotation_std_cap_deg=0.5),
    }


# ----------------------------------------------------------------------------- truth

class Truth:
    """Smooth random formation motion (positions, velocities, accelerations)."""

    def __init__(self, rng, n: int, d: int, spacing: float = 2.5) -> None:
        self.n, self.d = n, d
        ang = 2 * np.pi * np.arange(n) / n
        self.p0 = np.zeros((n, 3))
        self.p0[:, 0] = spacing * np.cos(ang) + rng.normal(0, 0.3, n)
        self.p0[:, 1] = spacing * np.sin(ang) + rng.normal(0, 0.3, n)
        if d == 3:
            self.p0[:, 2] = 1.0 + rng.normal(0, 0.4, n)
        self.amp = rng.uniform(0.1, 0.6, (n, 3))
        self.w = rng.uniform(0.3, 2.0, (n, 3))
        self.ph = rng.uniform(0, 2 * np.pi, (n, 3))
        if d == 2:
            self.amp[:, 2] = 0.0

    def at(self, t: float):
        s = np.sin(self.w * t + self.ph)
        c = np.cos(self.w * t + self.ph)
        p = self.p0 + self.amp * s
        v = self.amp * self.w * c
        a = -self.amp * self.w * self.w * s
        return p, v, a


# ----------------------------------------------------------------------------- EKF checks

def run_ekf_case(lib, rep: Report, name: str, cfg: SwarmEKFConfig, n: int, d: int, steps: int, seed: int) -> None:
    rng = np.random.default_rng(seed)
    truth = Truth(rng, n, d)
    p, v, _ = truth.at(0.0)
    p_init = p + rng.normal(0, 0.2, p.shape)
    v_init = v + rng.normal(0, 0.1, v.shape)
    py = SwarmEKF(initial_positions=p_init, initial_velocities=v_init, spatial_dimension=d, cfg=cfg)
    status = C.c_int(0)
    h = lib.msb_ekf_new(dp(cfg_array(cfg))[0], n, d, dp(p_init)[0], dp(v_init)[0], C.byref(status))
    if not h:
        rep.add(f"ekf/{name}/N{n}/{d}D", False, error=f"init status {status.value}")
        return
    ce = CEkf(lib, h, py.x.size)
    worst_x = worst_p = 0.0
    e0 = compare_filter(py, ce)
    worst_x, worst_p = max(worst_x, e0[0]), max(worst_p, e0[1])
    t = 0.0
    fused_mismatch = 0
    mean_checks = 0
    pairs = [(a, b) for a in range(n) for b in range(a + 1, n)]
    bias = rng.normal(0, 0.05, (n, 3))
    bias[:, :2] += rng.normal(0, 0.08, (n, 2))
    for step in range(steps):
        r = rng.random()
        dt = 0.0 if r < 0.03 else (0.0137 if r < 0.1 else 0.01)
        t = t + dt
        p, v, a = truth.at(t)
        acc = {}
        for k in range(n):
            if rng.random() < 0.9:
                acc[k] = (a[k] + bias[k] + rng.normal(0, 0.05, 3))[:d]
        rngs = {}
        for (i, j) in pairs:
            if rng.random() < 0.35:
                z = float(np.linalg.norm(p[j, :d] - p[i, :d]) + rng.normal(0, 0.04))
                if rng.random() < 0.01:
                    z = float("nan")
                rngs[(i, j)] = z
        baro = {}
        if d == 3:
            for k in range(n):
                if rng.random() < 0.3:
                    baro[k] = float(p[k, 2] + rng.normal(0, 0.08)) if rng.random() > 0.02 else float("nan")
        res = py.apply_broadcast(t, accelerations=acc, ranges=rngs, barometers=baro)
        A = np.zeros((n, 3))
        mask = 0
        for k, val in acc.items():
            A[k, :d] = val
            mask |= 1 << k
        keys = list(rngs)
        rng.shuffle(keys)  # C sorts internally
        ra = np.array([k[0] for k in keys], dtype=np.int32)
        rb = np.array([k[1] for k in keys], dtype=np.int32)
        rz = np.array([rngs[k] for k in keys], dtype=np.float64)
        B = np.zeros(n)
        bmask = 0
        for k, val in baro.items():
            B[k] = val
            bmask |= 1 << k
        fused = np.zeros(lib.msb_max_drones() * (lib.msb_max_drones() - 1) // 2, dtype=np.uint8)
        A_ = np.ascontiguousarray(A)
        rc = lib.msb_ekf_apply(h, t, mask, A_.ctypes.data_as(D), len(keys), ra.ctypes.data_as(I),
                               rb.ctypes.data_as(I), rz.ctypes.data_as(D), bmask, B.ctypes.data_as(D),
                               fused.ctypes.data_as(U8))
        if rc != 0:
            rep.add(f"ekf/{name}/N{n}/{d}D", False, error=f"apply rc {rc} at step {step}")
            lib.msb_free(h)
            return
        c_fused = {(i, j) for (i, j) in pairs
                   if fused[i * n - (i * (i + 1)) // 2 + (j - i - 1)]}
        if c_fused != set(res.range_pairs):
            fused_mismatch += 1
        ex, ep = compare_filter(py, ce)
        worst_x, worst_p = max(worst_x, ex), max(worst_p, ep)
        if step % 37 == 5:  # state-only prediction on clones
            pyc = py.copy()
            hc = lib.msb_ekf_clone(h)
            tm = t + 0.0731
            pyc.predict_mean_to(tm)
            lib.msb_ekf_predict_mean(hc, tm)
            ex2, _ = compare_filter(pyc, CEkf(lib, hc, py.x.size))
            worst_x = max(worst_x, ex2)
            lib.msb_free(hc)
            mean_checks += 1
    caps_py = py.rotation_cap_activations
    caps_c = lib.msb_ekf_cap_count(h)
    rot_py = py.rotation_std_deg()
    rot_c = lib.msb_ekf_rotation_std_deg(h)
    rot_err = 0.0 if (math.isnan(rot_py) and math.isnan(rot_c)) else abs(rot_py - rot_c) / max(1.0, abs(rot_py))
    ff_err = 0.0
    if py.has_tilt_states:
        for k in range(n):
            for ref, refname in ((0, "drone1"), (1, "mean")):
                out = np.zeros(2)
                lib.msb_ekf_tilt_ff(h, k, ref, out.ctypes.data_as(D))
                ff_err = max(ff_err, rel_err(out, py.tilt_feedforward(k, refname)))
    pair_err = 0.0
    for (i, j) in pairs:
        r_ = np.zeros(3); v_ = np.zeros(3); cov = np.zeros(9)
        lib.msb_ekf_pair(h, i, j, r_.ctypes.data_as(D), v_.ctypes.data_as(D), cov.ctypes.data_as(D))
        rp, vp_ = py.pair_state(i, j)
        cp = py.pair_covariance(i, j)[:d, :d]
        pair_err = max(pair_err, rel_err(r_[:d], rp), rel_err(v_[:d], vp_),
                       rel_err(cov[: d * d].reshape(d, d), cp))
    worst = max(worst_x, worst_p, rot_err, ff_err, pair_err)
    ok = worst <= TOL and fused_mismatch == 0 and caps_py == caps_c
    rep.add(f"ekf/{name}/N{n}/{d}D", ok, steps=steps, size=py.x.size, err_x=f"{worst_x:.2e}",
            err_P=f"{worst_p:.2e}", err_other=f"{max(rot_err, ff_err, pair_err):.2e}",
            fused_mismatch=fused_mismatch, caps=f"{caps_py}/{caps_c}", mean_checks=mean_checks)
    lib.msb_free(h)


# ----------------------------------------------------------------------------- cycle estimator

def run_cycle_case(lib, rep: Report, name: str, cfg: SwarmEKFConfig, n: int, d: int, steps: int, seed: int,
                   loss: float = 0.1, cycle_s: float = 0.06, report_s: float = 0.02,
                   report: bool = False) -> None:
    """report=True: R2 sharing. Drone k's mean acceleration arrives once per
    cycle at its report instant, stamped with its window start (the previous
    report), so samples reach the buffer out of order; all barometers of a
    cycle share one stamp (merged into one sample); ranges come alone."""
    tag = f"cycle{'-r2' if report else ''}/{name}/N{n}/{d}D"
    rng = np.random.default_rng(seed)
    truth = Truth(rng, n, d)
    p, v, _ = truth.at(0.0)
    p_init = p + rng.normal(0, 0.2, p.shape)
    v_init = v + rng.normal(0, 0.1, v.shape)
    base = SwarmEKF(initial_positions=p_init, initial_velocities=v_init, spatial_dimension=d, cfg=cfg)
    copies = 2
    py = [CycleSwarmEstimator(base.copy()) for _ in range(copies)]
    status = C.c_int(0)
    h0 = lib.msb_ekf_new(dp(cfg_array(cfg))[0], n, d, dp(p_init)[0], dp(v_init)[0], C.byref(status))
    ch = [lib.msb_cycle_new(h0) for _ in range(copies)]
    lib.msb_free(h0)
    size = base.x.size
    pairs = [(a, b) for a in range(n) for b in range(a + 1, n)]
    bias = rng.normal(0, 0.05, (n, 3))
    # schedule: cycle c spans [c*T, (c+1)*T); its pairs respond in blocks of
    # 3 ms spacing inside the first 70 % of the cycle.
    pending: list[tuple[float, int, tuple[int, int]]] = []
    closed_upto = -1
    worst = 0.0
    fused_mismatch = 0
    buffer_mismatch = 0
    r2_next = [0] * n
    r2_last = [0.0] * n
    dt = 0.01
    t = 0.0
    for step in range(1, steps + 1):
        t = round(step * dt, 12)
        c_now = int(math.floor(t / cycle_s))
        # create range events for new cycles
        while len(pending) == 0 or pending[-1][1] < c_now:
            c_new = (pending[-1][1] + 1) if pending else 0
            start = c_new * cycle_s
            for q, key in enumerate(pairs):
                inst = start + 0.002 + 0.003 * q + rng.uniform(0, 0.0015)
                pending.append((inst, c_new, key))
        p, v, a = truth.at(t)
        acc = {k: (a[k] + bias[k] + rng.normal(0, 0.05, 3))[:d] for k in range(n) if rng.random() < 0.95}
        baro = {}
        if d == 3:
            baro = {k: float(p[k, 2] + rng.normal(0, 0.08)) for k in range(n) if rng.random() < 0.3}
        r2_pushes = []
        if report:
            # report instant of drone k in cycle c: c*T + 0.7*T + 3 ms*k
            for k in range(n):
                while True:
                    c_next = r2_next[k]
                    t_rep = round(c_next * cycle_s + 0.7 * cycle_s + 0.003 * k, 12)
                    if t_rep > t:
                        break
                    r2_next[k] += 1
                    w0 = r2_last[k]
                    r2_last[k] = t_rep
                    if rng.random() < 0.1:
                        continue                  # report lost
                    _, _, a_mid = truth.at(0.5 * (w0 + t_rep))
                    acc_k = (a_mid[k] + bias[k] + rng.normal(0, 0.02, 3))[:d]
                    r2_pushes.append((w0, {k: acc_k}, {}, {}, {}, {}))
                    if d == 3:
                        t_baro = round(c_next * cycle_s + 0.35 * cycle_s, 12)
                        pb, _, _ = truth.at(t_baro)
                        r2_pushes.append((t_baro, {}, {k: float(pb[k, 2] + rng.normal(0, 0.08))}, {}, {}, {}))
        due = [e for e in pending if e[0] <= t]
        pending = [e for e in pending if e[0] > t]
        closed = []
        while (closed_upto + 1) * cycle_s + cycle_s + report_s <= t + 1e-12:
            closed_upto += 1
            closed.append((closed_upto, round((closed_upto + 1) * cycle_s, 12)))
        for cp in range(copies):
            ranges, instants, cycles = {}, {}, {}
            for inst, cyc, key in due:
                if rng.random() < loss:
                    continue
                pi_, _, _ = truth.at(inst)
                ranges[key] = float(np.linalg.norm(pi_[key[1], :d] - pi_[key[0], :d]) + rng.normal(0, 0.04))
                instants[key] = inst
                cycles[key] = cyc
            if report:
                pushes = [(None, {}, {}, ranges, instants, cycles)] + list(r2_pushes)
            else:
                pushes = [(t, acc, baro, ranges, instants, cycles)]
            for (pt, pacc, pbaro, pr, pi, pc) in pushes:
                py[cp].push(pt, accelerations=pacc, barometers=pbaro, ranges=pr, instants=pi, cycles=pc)
                keys = list(pr)
                cyc_a = np.array([pc[k] for k in keys], dtype=np.int32)
                ins_a = np.array([pi[k] for k in keys], dtype=np.float64)
                ra = np.array([k[0] for k in keys], dtype=np.int32)
                rb = np.array([k[1] for k in keys], dtype=np.int32)
                rz = np.array([pr[k] for k in keys], dtype=np.float64)
                if pt is None:
                    rc = lib.msb_cycle_push_ranges(ch[cp], len(keys), cyc_a.ctypes.data_as(I),
                                                   ins_a.ctypes.data_as(D), ra.ctypes.data_as(I),
                                                   rb.ctypes.data_as(I), rz.ctypes.data_as(D))
                else:
                    A = np.zeros((n, 3)); mask = 0
                    for k, val in pacc.items():
                        A[k, :d] = val; mask |= 1 << k
                    B = np.zeros(n); bmask = 0
                    for k, val in pbaro.items():
                        B[k] = val; bmask |= 1 << k
                    rc = lib.msb_cycle_push(ch[cp], pt, mask, A.ctypes.data_as(D), bmask, B.ctypes.data_as(D),
                                            len(keys), cyc_a.ctypes.data_as(I), ins_a.ctypes.data_as(D),
                                            ra.ctypes.data_as(I), rb.ctypes.data_as(I), rz.ctypes.data_as(D))
                if rc != 0:
                    rep.add(tag, False, error=f"push rc {rc} step {step}")
                    return
                # buffer must match: same count, same times, same newest time
                last = C.c_double(0.0); ti = C.c_double(0.0)
                cnt = lib.msb_cycle_info(ch[cp], C.byref(last), 0, C.byref(ti))
                py_times = [s_.time_s for s_ in py[cp]._samples]
                if cnt != len(py_times) or (math.isfinite(py[cp].last_sample_time_s)
                                            and last.value != py[cp].last_sample_time_s):
                    buffer_mismatch += 1
                else:
                    for i_, tp in enumerate(py_times):
                        lib.msb_cycle_info(ch[cp], C.byref(last), i_, C.byref(ti))
                        if ti.value != tp:
                            buffer_mismatch += 1
                            break
                    if report and len(set(py_times)) != len(py_times) or py_times != sorted(py_times):
                        buffer_mismatch += 1
            fused_py = py[cp].close_cycles(closed)
            idx = np.array([c[0] for c in closed], dtype=np.int32)
            end = np.array([c[1] for c in closed], dtype=np.float64)
            fused = np.zeros(lib.msb_max_drones() * (lib.msb_max_drones() - 1) // 2, dtype=np.uint8)
            rc = lib.msb_cycle_close(ch[cp], len(closed), idx.ctypes.data_as(I), end.ctypes.data_as(D),
                                     fused.ctypes.data_as(U8))
            if rc != 0:
                rep.add(tag, False, error=f"close rc {rc} step {step}")
                return
            py[cp].sync_control()
            lib.msb_cycle_sync(ch[cp])
            c_fused = {(i, j) for (i, j) in pairs if fused[i * n - (i * (i + 1)) // 2 + (j - i - 1)]}
            if c_fused != set(fused_py):
                fused_mismatch += 1
            for pyf, hh in ((py[cp].shared, lib.msb_cycle_shared(ch[cp])), (py[cp].control, lib.msb_cycle_control(ch[cp]))):
                ex, ep = compare_filter(pyf, CEkf(lib, hh, size))
                _, _, tc = CEkf(lib, hh, size).state()
                worst = max(worst, ex, ep, abs(tc - pyf.filter_time_s))
    ok = worst <= TOL and fused_mismatch == 0 and buffer_mismatch == 0
    rep.add(tag, ok, steps=steps, copies=copies, loss=loss, err=f"{worst:.2e}",
            fused_mismatch=fused_mismatch, buffer_mismatch=buffer_mismatch, fused_cycles=py[0].fused_cycles, fused_ranges=py[0].fused_ranges)
    for hh in ch:
        lib.msb_free(hh)


# ----------------------------------------------------------------------------- dither

def run_dither(lib, rep: Report, seed: int) -> None:
    rng = np.random.default_rng(seed)
    worst = 0.0
    for _ in range(400):
        n = int(rng.integers(2, 12))
        stop = rng.uniform(5, 50) if rng.random() < 0.5 else None
        dz = FormationDither.spread(n, amplitude_m=rng.uniform(0.01, 0.05), base_frequency_hz=rng.uniform(0.1, 0.6),
                                    frequency_step_hz=rng.uniform(0.0, 0.05), stop_time_s=stop)
        k = int(rng.integers(0, n))
        t = rng.uniform(0, 60)
        tau = 0.2
        out = np.zeros(15)
        lib.msb_dither(n, dz.amplitude_m, float(dz.frequencies_hz[0]), float(dz.frequencies_hz[1] - dz.frequencies_hz[0]) if n > 1 else 0.0,
                       stop is not None, stop or 0.0, k, t, tau, out.ctypes.data_as(D))
        pos, vel, acc, jerk = dz.derivatives(k, t)
        ff = dz.feedforward(k, t, tau)
        worst = max(worst, rel_err(out, np.concatenate([pos, vel, acc, jerk, ff])))
    rep.add("dither/random", worst <= TOL, cases=400, err=f"{worst:.2e}")


# ----------------------------------------------------------------------------- guidance

AV_FIELDS = ("min_distance", "safety_distance", "gain", "uncertainty_sigmas", "emergency_distance",
             "max_acceleration", "damping")


def av_array(p: CollisionAvoidanceParams | None):
    if p is None:
        return None
    return np.array([p.min_distance, p.safety_distance, p.gain, p.uncertainty_sigmas, p.emergency_distance,
                     p.max_acceleration, p.damping, float(p.profile == "linear"),
                     float(p.emergency_acceleration is not None), p.emergency_acceleration or 0.0,
                     p.tangential, p.tangential_speed, float(p.share_among_neighbours),
                     p.braking_deceleration, p.braking_latency_s, p.braking_gain, p.braking_max_acceleration,
                     float(p.braking_priority), float(p.freeze_integral), p.max_uncertainty_margin], dtype=np.float64)


def run_guidance(lib, rep: Report, seed: int, cases: int) -> None:
    rng = np.random.default_rng(seed)
    cfgs = configs()
    worst = 0.0
    worst_int = 0.0
    status_mismatch = 0
    n_err_cases = 0
    mags: list[float] = []
    for case in range(cases):
        n = int(rng.integers(2, 8))
        d = 3 if rng.random() < 0.6 else 2
        truth = Truth(rng, n, d, spacing=rng.uniform(0.4, 2.5))
        p, v, _ = truth.at(rng.uniform(0, 10))
        ekf = SwarmEKF(initial_positions=p + rng.normal(0, 0.05, p.shape), initial_velocities=v * rng.uniform(0, 3),
                       spatial_dimension=d, cfg=cfgs["paper"] if rng.random() < 0.5 else cfgs["step1"])
        # some updates for a non-trivial covariance
        for kk in range(3):
            ekf.apply_broadcast(0.01 * (kk + 1), ranges={(0, 1): float(np.linalg.norm(p[1, :d] - p[0, :d]))})
        dz = FormationDither.spread(n, amplitude_m=0.02, base_frequency_hz=0.25, frequency_step_hz=0.02) \
            if rng.random() < 0.5 else None
        tdz = rng.uniform(0, 30)
        me = int(rng.integers(0, n))
        desired = rng.uniform(0.5, 3.0, n)
        desired[me] = 0.0
        alt = rng.normal(0, 0.5, n) if (d == 3 and rng.random() < 0.7) else None
        comm = (rng.random(n) < 0.9) if rng.random() < 0.3 else None
        weights = rng.uniform(0.2, 1.0, n) if rng.random() < 0.3 else None
        av = None
        if rng.random() < 0.8:
            av = CollisionAvoidanceParams(
                min_distance=0.6, safety_distance=rng.uniform(0.9, 1.6), gain=0.15,
                uncertainty_sigmas=rng.choice([0.0, 2.0]), emergency_distance=rng.uniform(0.3, 0.8),
                max_acceleration=3.0, damping=rng.choice([0.0, 3.0]),
                profile=str(rng.choice(["barrier", "linear"])),
                emergency_acceleration=rng.choice([None, 3.0, 5.0]),
                tangential=rng.choice([0.0, 1.5]), tangential_speed=0.5,
                share_among_neighbours=bool(rng.random() < 0.6),
                braking_deceleration=rng.choice([0.0, 1.5]), braking_latency_s=rng.uniform(0.05, 0.2),
                braking_gain=4.0, braking_max_acceleration=3.0, braking_priority=bool(rng.random() < 0.6),
                freeze_integral=bool(rng.random() < 0.6),
                max_uncertainty_margin=float(rng.choice([0.0, 0.05, 0.15])),
            )
        raw = None
        if av is not None and rng.random() < 0.7:
            raw = {}
            for j in range(n):
                if j != me and rng.random() < 0.7:
                    raw[(min(me, j), max(me, j))] = float(rng.uniform(0.2, 3.0))
        counts = None
        if av is not None and av.share_among_neighbours and rng.random() < 0.8:
            counts = rng.integers(0, n, n)
        stale = None
        if rng.random() < 0.3:
            stale = frozenset((min(me, j), max(me, j)) for j in range(n) if j != me and rng.random() < 0.3)
        ki = float(rng.choice([0.0, 2.0]))
        params = dict(speed_coef=float(rng.uniform(0.5, 1.5)), position_gain=4.0, velocity_gain=4.0,
                      integral_gain=ki, relative_altitude_weight=1.0, control_interval_s=0.1,
                      integral_error_band_m=1.0, integral_limit=1.0,
                      formation_max_acceleration=float(rng.choice([0.0, 2.0])),
                      formation_error_saturation_m=float(rng.choice([0.0, 1.0, 0.5])))
        views = {}
        for j in range(n):
            if j == me:
                continue
            key = (min(me, j), max(me, j))
            off = dz.relative(key[0], key[1], tdz, d) if dz is not None else None
            views[key] = ekf.pair_view(*key, reference_offset=off)
        integral_py: dict = {}
        integral_c = np.zeros(2 * n)
        curvel = rng.normal(0, 0.3, 3)
        for call in range(6):
            ready = {k: True for k in views}
            gin = LocalPairGuidanceInput(
                point_index=me, dimension=3, speed_coef=params["speed_coef"], current_velocity=curvel, dt=0.01,
                desired_distances=desired, ekf_filters=views, ekf_ready_by_pair=ready, spatial_dimension=d,
                communication_enabled=comm, pair_weights=None if weights is None else
                {k: float(weights[k[0] if k[1] == me else k[1]]) for k in views},
                desired_relative_altitudes=alt, relative_altitude_weight=params["relative_altitude_weight"],
                position_gain=params["position_gain"], velocity_gain=params["velocity_gain"],
                integral_gain=ki, integral_state=integral_py if ki > 0 else None,
                control_interval_s=params["control_interval_s"], integral_error_band_m=1.0, integral_limit=1.0,
                collision_avoidance=av, raw_ranges=raw, close_counts=counts, stale_pairs=stale,
                formation_max_acceleration=params["formation_max_acceleration"],
                formation_error_saturation_m=params["formation_error_saturation_m"], require_fresh_pairs=False,
            )
            py_err = None
            try:
                active = [j for j in range(n) if j != me and (comm is None or (comm[j] and comm[me]))]
                if not active:
                    out_py = -np.asarray(curvel) / 0.01
                else:
                    out_py = calculate_relative_pair_acceleration(gin)
            except (RuntimeError, ValueError) as exc:
                py_err = exc
                out_py = None
            pr = np.zeros((n, 3)); pv = np.zeros((n, 3)); pc = np.zeros((n, 9)); hc = np.zeros(n, dtype=np.uint8)
            for key, view in views.items():
                j = key[0] if key[1] == me else key[1]
                est = view.estimate
                pr[j, :d] = est.relative_position
                pv[j, :d] = est.relative_velocity
                pc[j, : d * d] = view.covariance[:d, :d].ravel()
                hc[j] = 1
            W = None if weights is None else np.asarray(weights, dtype=np.float64)
            RAW = None
            if raw is not None:
                RAW = np.full(n, np.nan)
                for key, val in raw.items():
                    RAW[key[0] if key[1] == me else key[1]] = val
            ST = None
            if stale is not None:
                ST = np.zeros(n, dtype=np.uint8)
                for key in stale:
                    ST[key[0] if key[1] == me else key[1]] = 1
            s = np.array([0.01, params["speed_coef"], 4.0, 4.0, ki, 1.0, 0.1, 1.0, 1.0,
                          params["formation_max_acceleration"], params["formation_error_saturation_m"],
                          ekf.cfg.min_range_for_update], dtype=np.float64)
            out_c = np.zeros(3)
            avp = av_array(av)
            cnt = None if counts is None else np.ascontiguousarray(counts, dtype=np.int32)
            ALT = None if alt is None else np.ascontiguousarray(alt, dtype=np.float64)
            COMM = None if comm is None else np.ascontiguousarray(comm, dtype=np.uint8)
            rc = lib.msb_guidance(
                s.ctypes.data_as(D), n, me, d, np.ascontiguousarray(desired).ctypes.data_as(D),
                None if ALT is None else ALT.ctypes.data_as(D),
                None if COMM is None else COMM.ctypes.data_as(U8),
                None if W is None else W.ctypes.data_as(D), pr.ctypes.data_as(D), pv.ctypes.data_as(D),
                pc.ctypes.data_as(D), hc.ctypes.data_as(U8), None if avp is None else avp.ctypes.data_as(D),
                None if RAW is None else RAW.ctypes.data_as(D), None if cnt is None else cnt.ctypes.data_as(I),
                None if ST is None else ST.ctypes.data_as(U8), integral_c.ctypes.data_as(D) if ki > 0 else None,
                curvel.ctypes.data_as(D), out_c.ctypes.data_as(D))
            if py_err is not None or rc != 0:
                n_err_cases += 1
                if (py_err is None) != (rc == 0):
                    status_mismatch += 1
                break
            worst = max(worst, rel_err(out_c, out_py))
            mags.append(float(np.linalg.norm(out_py)))
            if ki > 0:
                for key, val in integral_py.items():
                    j = key[0] if key[1] == me else key[1]
                    worst_int = max(worst_int, rel_err(integral_c[2 * j: 2 * j + 2], val))
            # move the estimate a little between calls
            ekf.apply_broadcast(ekf.filter_time_s + 0.1)
    ok = worst <= TOL and worst_int <= TOL and status_mismatch == 0 and np.median(mags) > 0.01
    rep.add("guidance/random", ok, cases=cases, calls=len(mags), median_cmd=f"{np.median(mags):.3g}",
            err=f"{worst:.2e}", err_integral=f"{worst_int:.2e}",
            error_cases=n_err_cases, status_mismatch=status_mismatch)


# ----------------------------------------------------------------------------- main

def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--lib", default=str(Path(__file__).resolve().parent / "build" / "libmurmur_swarm.so"))
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--only", default="", help="comma list: ekf,cycle,dither,guidance")
    ap.add_argument("--out", default="")
    args = ap.parse_args()
    lib = load(Path(args.lib))
    assert lib.msb_real_size() == 8, "golden replay needs the double build"
    rep = Report()
    only = set(filter(None, args.only.split(",")))
    steps = 120 if args.quick else 400
    t0 = time.time()
    cfgs = configs()
    if not only or "ekf" in only:
        seed = 100
        for name in ("step1", "step1_heldnoise", "imu_rw", "imu_rw_oc", "paper", "paper_ocp",
                     "paper_nocap", "paper_tightcap"):
            for n, d in ((3, 2), (4, 3), (6, 3)) if not args.quick else ((4, 3),):
                if name.startswith("step1") or d == 3 or n == 3:
                    seed += 1
                    run_ekf_case(lib, rep, name, cfgs[name], n, d, steps, seed)
        run_ekf_case(lib, rep, "paper", cfgs["paper"], 6, 2, steps, 7)
    if not only or "cycle" in only:
        run_cycle_case(lib, rep, "paper", cfgs["paper"], 4, 3, steps, 200)
        if not args.quick:
            run_cycle_case(lib, rep, "paper", cfgs["paper"], 6, 3, steps, 201, loss=0.2)
            run_cycle_case(lib, rep, "imu_rw", cfgs["imu_rw"], 4, 2, steps, 202)
            run_cycle_case(lib, rep, "step1", cfgs["step1"], 5, 3, steps, 203, loss=0.0)
        # R2 per-cycle reports: out-of-order samples, merged same-time baro batches
        r2cfg = "paper_r2"
        run_cycle_case(lib, rep, r2cfg, cfgs[r2cfg], 4, 3, steps, 210, report=True)
        if not args.quick:
            run_cycle_case(lib, rep, r2cfg, cfgs[r2cfg], 6, 3, steps, 211, loss=0.2, report=True)
            run_cycle_case(lib, rep, r2cfg, cfgs[r2cfg], 5, 2, steps, 212, report=True)
    if not only or "dither" in only:
        run_dither(lib, rep, 300)
    if not only or "guidance" in only:
        run_guidance(lib, rep, 400, 60 if args.quick else 300)
    passed = sum(r["pass"] for r in rep.rows)
    print(f"{passed}/{len(rep.rows)} pass ({time.time() - t0:.1f} s)")
    if args.out:
        with open(args.out, "a", encoding="utf-8") as fh:
            for r in rep.rows:
                fh.write(json.dumps(r) + "\n")
    return 0 if passed == len(rep.rows) else 1


if __name__ == "__main__":
    sys.exit(main())
