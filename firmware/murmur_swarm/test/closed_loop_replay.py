#!/usr/bin/env python3
"""Closed-loop lockstep replay: murmur_swarm (C) inside a nominal campaign run.

Runs a simulator campaign case (STEP6 + NOMINAL: cycle-synchronous swarm EKF
copies, interleaved anchored protocol, dither, tilt, collision avoidance) and
mirrors every estimator call of every drone's copy into the C library:
push / close_cycles / sync_control / rejoin state transfer. After each call
the C shared and control filters are compared with the Python ones; every
guidance call is recomputed by the C chain (C control copy -> C pair
estimates minus C dither -> C guidance law with its own integrators) and
compared, together with the close counts and the tilt feedforward.

The Python run itself is unchanged (C only observes), so the inputs are the
real recorded inputs of that run. Pass: every relative error <= 1e-9.

Usage: closed_loop_replay.py STRUCTURE [--scenario hold|shrink|swap|squeeze]
        [--seconds S] [--seed K] [--silence DRONE] [--loss P] [--out FILE]
"""
from __future__ import annotations

import argparse
import ctypes as C
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(HERE))
import vm_stubs  # noqa: E402

STUBBED = vm_stubs.install()

import golden_replay as gr  # noqa: E402
import simulator.control.relative_pair_guidance as rpg  # noqa: E402
import simulator.estimation.cycle_swarm_estimator as cse  # noqa: E402
import simulator.experiments.campaign as campaign  # noqa: E402
from simulator.core.engine import SimulationEngine  # noqa: E402

D, I, U8 = gr.D, gr.I, gr.U8


class Lockstep:
    def __init__(self, lib) -> None:
        self.lib = lib
        self.lib.msb_ekf_set_state.restype = C.c_int
        self.lib.msb_ekf_set_state.argtypes = [C.c_void_p, D, D, C.c_double, D]
        self.lib.msb_guidance_ekf.restype = C.c_int
        self.lib.msb_guidance_ekf.argtypes = [D, C.c_void_p, C.c_int, D, D, D, U8, D, D, D, I, U8, D, D, D]
        self.handles: dict[int, tuple[object, int]] = {}   # id(est) -> (est, C handle)
        self.integral: dict[int, np.ndarray] = {}           # point -> (n, 2)
        self.engine = None
        self.case = None
        self.err = {"shared": 0.0, "control": 0.0, "guidance": 0.0, "integral": 0.0, "tilt_ff": 0.0}
        self.counts = {"push": 0, "push_ranges_only": 0, "control_at": 0, "close": 0, "closed_cycles": 0, "sync": 0, "guidance": 0, "transfers": 0,
                       "fused_mismatch": 0, "close_count_mismatch": 0, "status_mismatch": 0, "c_errors": 0}

    # -- handles ---------------------------------------------------------------
    def handle(self, est) -> int:
        entry = self.handles.get(id(est))
        if entry is not None and entry[0] is est:
            return entry[1]
        sh = est.shared
        assert sh._oc_pre_update_state is None, "lockstep must start from a pristine filter"
        assert abs(est.time_resolution_s - 0.004) < 1e-15
        n, d = sh.n_points, sh.spatial_dimension
        status = C.c_int(0)
        cfg = gr.cfg_array(sh.cfg)
        zeros = np.zeros((n, 3))
        h = self.lib.msb_ekf_new(cfg.ctypes.data_as(D), n, d, zeros.ctypes.data_as(D), None, C.byref(status))
        assert h, f"C init failed {status.value}"
        acc = np.zeros((n, 3))
        acc[:, :d] = sh.accelerations
        x = np.ascontiguousarray(sh.x)
        P = np.ascontiguousarray(sh.P)
        self.lib.msb_ekf_set_state(h, x.ctypes.data_as(D), P.ctypes.data_as(D), sh.filter_time_s,
                                   acc.ctypes.data_as(D))
        ch = self.lib.msb_cycle_new(h)
        self.lib.msb_free(h)
        self.handles[id(est)] = (est, ch)
        return ch

    def compare(self, est, ch) -> None:
        size = est.shared.x.size
        for name, pyf, hh in (("shared", est.shared, self.lib.msb_cycle_shared(ch)),
                              ("control", est.control, self.lib.msb_cycle_control(ch))):
            x, P, t = gr.CEkf(self.lib, hh, size).state()
            e = max(gr.rel_err(x, pyf.x), gr.rel_err(P, pyf.P), abs(t - pyf.filter_time_s))
            self.err[name] = max(self.err[name], e)

    # -- estimator hooks ------------------------------------------------------------
    def push(self, est, time_s, *, accelerations, barometers, ranges, instants, cycles):
        ch = self.handle(est)
        n, d = est.shared.n_points, est.shared.spatial_dimension
        A = np.zeros((n, 3)); mask = 0
        for k, v in accelerations.items():
            A[int(k), :d] = np.asarray(v, dtype=float)[:d]; mask |= 1 << int(k)
        B = np.zeros(n); bmask = 0
        for k, v in barometers.items():
            B[int(k)] = float(v); bmask |= 1 << int(k)
        keys = list(ranges)
        cyc = np.array([int(cycles[k]) for k in keys], dtype=np.int32)
        ins = np.array([float(instants[k]) for k in keys], dtype=np.float64)
        ra = np.array([int(k[0]) for k in keys], dtype=np.int32)
        rb = np.array([int(k[1]) for k in keys], dtype=np.int32)
        rz = np.array([float(ranges[k]) for k in keys], dtype=np.float64)
        if time_s is None:                    # R2: ranges only
            rc = self.lib.msb_cycle_push_ranges(ch, len(keys), cyc.ctypes.data_as(I), ins.ctypes.data_as(D),
                                                ra.ctypes.data_as(I), rb.ctypes.data_as(I),
                                                rz.ctypes.data_as(D))
            self.counts["push"] += 1
            self.counts["push_ranges_only"] += 1
            if rc != 0:
                self.counts["c_errors"] += 1
            return
        rc = self.lib.msb_cycle_push(ch, float(time_s), mask, A.ctypes.data_as(D), bmask, B.ctypes.data_as(D),
                                     len(keys), cyc.ctypes.data_as(I), ins.ctypes.data_as(D),
                                     ra.ctypes.data_as(I), rb.ctypes.data_as(I), rz.ctypes.data_as(D))
        self.counts["push"] += 1
        if rc != 0:
            self.counts["c_errors"] += 1

    def close(self, est, closed, fused_py):
        ch = self.handle(est)
        n = est.shared.n_points
        idx = np.array([int(c[0]) for c in closed], dtype=np.int32)
        end = np.array([float(c[1]) for c in closed], dtype=np.float64)
        fused = np.zeros(self.lib.msb_max_drones() * (self.lib.msb_max_drones() - 1) // 2, dtype=np.uint8)
        rc = self.lib.msb_cycle_close(ch, len(closed), idx.ctypes.data_as(I), end.ctypes.data_as(D),
                                      fused.ctypes.data_as(U8))
        if rc != 0:
            self.counts["c_errors"] += 1
        c_fused = {(i, j) for i in range(n) for j in range(i + 1, n)
                   if fused[i * n - (i * (i + 1)) // 2 + (j - i - 1)]}
        if c_fused != set(fused_py):
            self.counts["fused_mismatch"] += 1
        self.counts["close"] += 1
        self.counts["closed_cycles"] += len(closed)

    def sync(self, est):
        ch = self.handle(est)
        if self.lib.msb_cycle_sync(ch) != 0:
            self.counts["c_errors"] += 1
        self.counts["sync"] += 1
        self.compare(est, ch)

    def transfer(self, engine, point_index, before_count):
        if engine.rejoin_transfers == before_count or engine.cycle_estimators is None:
            return
        # donor = the estimator object the new one was deep-copied from: find
        # the Python estimator with identical shared state
        new = engine.cycle_estimators[point_index]
        donor = None
        for k, est in enumerate(engine.cycle_estimators):
            if k != point_index and np.array_equal(est.shared.x, new.shared.x) and \
                    np.array_equal(est.shared.P, new.shared.P):
                donor = est
                break
        assert donor is not None, "rejoin donor not found"
        ch = self.lib.msb_cycle_clone(self.handle(donor))
        self.handles[id(new)] = (new, ch)
        self.counts["transfers"] += 1

    # -- guidance -------------------------------------------------------------------
    def guidance(self, gin, out_py, py_exc):
        eng = self.engine
        me = int(gin.point_index)
        est = eng.cycle_estimators[me] if eng.cycle_estimators is not None else None
        if est is None:
            return
        ch = self.handle(est)
        ctl = self.lib.msb_cycle_control(ch)
        view = None
        own = eng.swarm_filters[me]
        if own is not est.control:
            # R2: guidance reads control_at(t), the control copy predicted to now
            view = self.lib.msb_ekf_clone(ctl)
            if self.lib.msb_ekf_predict_mean(view, float(own.filter_time_s)) != 0:
                self.counts["c_errors"] += 1
            ctl = view
            self.counts["control_at"] += 1
        try:
            self._guidance(gin, out_py, py_exc, me, est, ctl, own)
        finally:
            if view is not None:
                self.lib.msb_free(view)

    def _guidance(self, gin, out_py, py_exc, me, est, ctl, own):
        eng = self.engine
        n = len(np.asarray(gin.desired_distances))
        d = int(gin.spatial_dimension)
        dz = None
        if getattr(eng, "_dither", None) is not None:
            dither = eng._dither
            case = self.case
            dz = np.array([case.dither_amplitude_m, case.dither_base_hz, case.dither_step_hz,
                           float(case.dither_stop_s is not None), float(case.dither_stop_s or 0.0),
                           eng._dither_time()], dtype=np.float64)
            assert np.array_equal(dither.frequencies_hz, case.dither_base_hz + case.dither_step_hz * np.arange(n, dtype=float))
            assert dither.amplitude_m == case.dither_amplitude_m
        integ = self.integral.setdefault(me, np.zeros(2 * n))
        ki = float(gin.integral_gain)
        av = gr.av_array(gin.collision_avoidance)
        raw = None
        if gin.raw_ranges is not None:
            raw = np.full(n, np.nan)
            for key, val in gin.raw_ranges.items():
                raw[key[0] if key[1] == me else key[1]] = val
        counts = None
        if gin.close_counts is not None:
            counts = np.zeros(n, dtype=np.int32)
            self.lib.msb_ekf_close_counts(ctl, float(gin.collision_avoidance.safety_distance),
                                          counts.ctypes.data_as(I))
            if not np.array_equal(counts, np.asarray(gin.close_counts)):
                self.counts["close_count_mismatch"] += 1
        stale = None
        if gin.stale_pairs is not None:
            stale = np.zeros(n, dtype=np.uint8)
            for key in gin.stale_pairs:
                stale[key[0] if key[1] == me else key[1]] = 1
        comm = None if gin.communication_enabled is None else np.ascontiguousarray(gin.communication_enabled, np.uint8)
        weights = None
        if gin.pair_weights is not None:
            weights = np.ones(n)
            for key, w in gin.pair_weights.items():
                weights[key[0] if key[1] == me else key[1]] = w
        alt = None if gin.desired_relative_altitudes is None else np.ascontiguousarray(gin.desired_relative_altitudes, np.float64)
        s = np.array([gin.dt, gin.speed_coef, gin.position_gain, gin.velocity_gain, ki, gin.relative_altitude_weight,
                      gin.control_interval_s, gin.integral_error_band_m, gin.integral_limit,
                      gin.formation_max_acceleration, gin.formation_error_saturation_m,
                      est.shared.cfg.min_range_for_update], dtype=np.float64)
        curvel = np.ascontiguousarray(gin.current_velocity, dtype=np.float64)
        out = np.zeros(3)
        desired = np.ascontiguousarray(gin.desired_distances, dtype=np.float64)
        rc = self.lib.msb_guidance_ekf(
            s.ctypes.data_as(D), ctl, me, None if dz is None else dz.ctypes.data_as(D), desired.ctypes.data_as(D),
            None if alt is None else alt.ctypes.data_as(D), None if comm is None else comm.ctypes.data_as(U8),
            None if weights is None else weights.ctypes.data_as(D), None if av is None else av.ctypes.data_as(D),
            None if raw is None else raw.ctypes.data_as(D), None if counts is None else counts.ctypes.data_as(I),
            None if stale is None else stale.ctypes.data_as(U8), integ.ctypes.data_as(D) if ki > 0 else None,
            curvel.ctypes.data_as(D), out.ctypes.data_as(D))
        self.counts["guidance"] += 1
        if (py_exc is None) != (rc == 0):
            self.counts["status_mismatch"] += 1
            return
        if py_exc is not None:
            return
        self.err["guidance"] = max(self.err["guidance"], gr.rel_err(out[:d], np.asarray(out_py)[:d]))
        if ki > 0 and gin.integral_state is not None:
            for key, val in gin.integral_state.items():
                j = key[0] if key[1] == me else key[1]
                self.err["integral"] = max(self.err["integral"], gr.rel_err(integ[2 * j:2 * j + 2], val))
        if own.has_tilt_states:
            ff = np.zeros(2)
            self.lib.msb_ekf_tilt_ff(ctl, me, 1, ff.ctypes.data_as(D))
            self.err["tilt_ff"] = max(self.err["tilt_ff"], gr.rel_err(ff, own.tilt_feedforward(me, "mean")))


def install_hooks(ls: Lockstep) -> None:
    orig_push = cse.CycleSwarmEstimator.push
    orig_close = cse.CycleSwarmEstimator.close_cycles
    orig_sync = cse.CycleSwarmEstimator.sync_control

    def push(self, time_s, **kw):
        ls.push(self, time_s, **kw)          # C first: handle() snapshots the pristine state
        return orig_push(self, time_s, **kw)

    def close_cycles(self, closed):
        fused = orig_close(self, closed)
        ls.close(self, closed, fused)
        return fused

    def sync_control(self):
        out = orig_sync(self)
        ls.sync(self)
        return out

    cse.CycleSwarmEstimator.push = push
    cse.CycleSwarmEstimator.close_cycles = close_cycles
    cse.CycleSwarmEstimator.sync_control = sync_control

    orig_transfer = SimulationEngine._transfer_state_to

    def transfer(self, point_index, timestamp):
        before = self.rejoin_transfers
        orig_transfer(self, point_index, timestamp)
        ls.transfer(self, point_index, before)

    SimulationEngine._transfer_state_to = transfer

    orig_guidance = rpg.calculate_relative_pair_acceleration

    def guidance(gin):
        try:
            out = orig_guidance(gin)
        except (RuntimeError, ValueError) as exc:
            ls.guidance(gin, None, exc)
            raise
        ls.guidance(gin, out, None)
        return out

    rpg.calculate_relative_pair_acceleration = guidance

    orig_build = campaign.build_runner

    def build_runner(case):
        runner, engine = orig_build(case)
        ls.engine = engine
        ls.case = case
        return runner, engine

    campaign.build_runner = build_runner


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("structure")
    ap.add_argument("--scenario", default="hold")
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--switch", type=float, default=10.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--silence", type=int, default=None)
    ap.add_argument("--loss", type=float, default=0.0)
    ap.add_argument("--param", type=float, default=0.5, help="shrink factor / squeeze spacing [m]")
    ap.add_argument("--sharing", default="ideal", choices=("ideal", "report"),
                    help="runtime.swarm_imu_sharing (report = R2 per-cycle state reports)")
    ap.add_argument("--lib", default=str(HERE / "build" / "libmurmur_swarm.so"))
    ap.add_argument("--out", default="")
    args = ap.parse_args()
    ls = Lockstep(gr.load(Path(args.lib)))
    install_hooks(ls)
    overrides = {"ranging_frame_loss": args.loss} if args.loss > 0 else {}
    if args.sharing != "ideal":
        overrides["imu_sharing"] = args.sharing
    case = campaign.make_case(args.structure, args.seed, args.seconds, **overrides)
    extra = {}
    if args.silence is not None:
        extra = dict(silence_drone=args.silence, silence_window_s=(args.switch, args.switch + 5.0))
    spec = campaign.RunSpec("phaseD", "lockstep", case, args.scenario, switch_time_s=args.switch,
                           scenario_param=args.param, **extra)
    t0 = time.time()
    row = campaign.run_spec(spec)
    wall = time.time() - t0
    worst = max(ls.err.values())
    bad = sum(ls.counts[k] for k in ("fused_mismatch", "close_count_mismatch", "status_mismatch", "c_errors"))
    ok = worst <= gr.TOL and bad == 0 and ls.counts["guidance"] > 0 and ls.counts["closed_cycles"] > 0
    name = f"closed_loop/{args.structure}/{args.scenario}" \
        + (f"{args.param:g}" if args.scenario in ("shrink", "squeeze") else "") + (f"/silent{args.silence}" if args.silence is not None else "") \
        + (f"/loss{args.loss:g}" if args.loss else "") + ("/r2" if args.sharing == "report" else "") \
        + f"/seed{args.seed}"
    result = {"check": name, "pass": bool(ok), "seconds": args.seconds, "wall_s": round(wall, 1),
              "err": {k: f"{v:.2e}" for k, v in ls.err.items()}, **ls.counts,
              "run": {k: row.get(k) for k in ("final_rms_m", "collisions", "min_separation_m", "failure",
                                              "rejoin_transfers") if k in row},
              "stubbed": STUBBED}
    print(("[PASS] " if ok else "[FAIL] ") + json.dumps(result))
    if args.out:
        with open(args.out, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(result) + "\n")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
