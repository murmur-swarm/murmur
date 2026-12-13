"""Li-style baseline (Li et al., RA-L 2025): per-pair range EKF + leader-follower.

A reimplementation from the paper (Eqs. 2-6 and 13), not their firmware (the
released firmware is an older token-ring version with a PID instead of
Eq. 13). Used to show in which regime "self-regulated" observability holds.

Model (2-D, as in their simulation): every follower i runs one 3-state EKF
X_ij = [x_ij, y_ij, psi_ij] for the leader j = 0 in its own horizontal frame,
driven by both drones' horizontal velocities and yaw rates and updated with
the range d_ij (Eqs. 2-6). Followers fly the dynamic-inversion law of Eq. 13,
v_i = k_c e_ij + R(psi_ij) v_j - S r_i p_ij, to a fixed slot in the leader's
frame. Vehicles track their velocity command with a first-order lag and an
acceleration limit (Crazyflie-like), yaw rates are commanded to zero.

Shared velocity sources:
* ``flow``: measured velocity + white noise (optical-flow deck), std sigma_v.
* ``inertial``: velocity integrated from the accelerometer (turn-on bias
  std 0.115 m/s^2 per axis, as in the Murmur paper preset, plus the
  attitude-error tilt 0.5 deg as a Gauss-Markov process, tau 20 s) -- what a
  drone without a velocity sensor has.

Leader motion: ``random`` (new random velocity up to 1 m/s every 2 s, their
start-up and formation flights) or ``hover`` (random only during the 20 s
start-up, then hovering: the static, unobservable case).

    python -m simulator.experiments.li_baseline --seeds 1-30 --source flow \
        --leader hover --duration 300 --out li.jsonl
"""
from __future__ import annotations

import argparse
import json
import math
import time

import numpy as np

G = 9.80665


def rot(psi: float) -> np.ndarray:
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[c, -s], [s, c]])


S = np.array([[0.0, -1.0], [1.0, 0.0]])


class LiEKF:
    """Eqs. 2-6 of Li et al. (state in drone i's horizontal frame)."""

    def __init__(self, qv: float, qr: float, rd: float, p0=(10.0, 10.0, 0.1)):
        self.x = np.zeros(3)
        self.P = np.diag(p0).astype(float)
        self.qv, self.qr, self.rd = qv, qr, rd

    def step(self, vi, ri, vj, rj, d, hi, hj, dt):
        x, y, psi = self.x
        R = rot(psi)
        p = np.array([x, y])
        pdot = R @ vj - vi - ri * (S @ p)
        self.x = np.array([x + pdot[0] * dt, y + pdot[1] * dt, psi + (rj - ri) * dt])
        dR = R @ S                      # d R / d psi
        A = np.eye(3)
        A[:2, :2] -= ri * S * dt
        A[:2, 2] = (dR @ vj) * dt
        B = np.zeros((3, 6))            # inputs [vi(2), ri, vj(2), rj]
        B[:2, :2] = -np.eye(2) * dt
        B[:2, 2] = -(S @ p) * dt
        B[:2, 3:5] = R * dt
        B[2, 2] = -dt
        B[2, 5] = dt
        Q = np.diag([self.qv**2, self.qv**2, self.qr**2, self.qv**2, self.qv**2, self.qr**2])
        self.P = A @ self.P @ A.T + B @ Q @ B.T
        x, y, psi = self.x
        z = math.sqrt(x * x + y * y + (hj - hi) ** 2) + 1e-4
        H = np.array([x / z, y / z, 0.0])
        Sinn = float(H @ self.P @ H) + self.rd**2
        K = self.P @ H / Sinn
        self.x = self.x + K * (d - z)
        self.P = (np.eye(3) - np.outer(K, H)) @ self.P
        self.P = 0.5 * (self.P + self.P.T)


def run(seed: int, *, n: int = 5, source: str = "flow", leader: str = "random", duration: float = 300.0,
        sigma_v: float = 0.25, range_std: float = 0.1, kc: float = 1.0, slot_radius: float = 1.5,
        start_s: float = 20.0, rate_hz: float = 16.0, dt: float = 0.01) -> dict:
    rng = np.random.default_rng(70_000 + seed)
    pos = rng.uniform(-2.0, 2.0, size=(n, 2))
    vel = np.zeros((n, 2))
    head = rng.uniform(-math.pi, math.pi, size=n)          # unknown yaw (no compass)
    hgt = 0.5 + 0.05 * rng.normal(size=n)
    bias = rng.normal(0.0, 0.115, size=(n, 2))
    tilt_std, tilt_tau = G * math.radians(0.5), 20.0
    tilt = rng.normal(0.0, tilt_std, size=(n, 2))
    vint = np.zeros((n, 2))                                 # integrated (inertial) velocity, own frame
    slots = np.array([[slot_radius * math.cos(2 * math.pi * k / (n - 1)),
                       slot_radius * math.sin(2 * math.pi * k / (n - 1))] for k in range(n - 1)])
    # Li et al. tuning (their Section VI-A)
    filters = [LiEKF(0.25, 0.4, 0.1) for _ in range(n)]
    lag, amax = 0.1, 3.6
    vcmd = np.zeros((n, 2))
    leader_v = np.zeros(2)
    period = int(round(1.0 / (rate_hz * dt)))
    t_last = np.zeros(n)
    form_err, est_err, times = [], [], []
    for k in range(int(round(duration / dt))):
        t = k * dt
        # leader: random velocity every 2 s (alternating sign, their Eq. 10), or hover
        if leader == "random" or t < start_s:
            if k % int(2.0 / dt) == 0:
                leader_v = rng.uniform(-1.0, 1.0, size=2) * (0.5 if t >= start_s else 1.0)
            if k % int(2.0 / dt) == int(1.0 / dt):
                leader_v = -leader_v
            vcmd[0] = leader_v                                   # in the leader's own frame
        else:
            vcmd[0] = 0.0
        # followers
        for i in range(1, n):
            if t < start_s:
                if k % int(2.0 / dt) == 0:
                    vcmd[i] = rng.uniform(-0.5, 0.5, size=2)
                if k % int(2.0 / dt) == int(1.0 / dt):
                    vcmd[i] = -vcmd[i]
            else:
                f = filters[i]
                p_hat, psi_hat = f.x[:2], f.x[2]
                target = -rot(psi_hat) @ slots[i - 1]        # leader at p_hat; slot = leader + R slot
                # want p_ij (leader rel. to i) = -R(psi) slot  =>  e = p_hat - target
                e = p_hat - target
                vj_own = shared_velocity(0, vel, head, vint, source, sigma_v, rng)
                vcmd[i] = kc * e + rot(psi_hat) @ vj_own
                sp = np.linalg.norm(vcmd[i])
                if sp > 1.5:
                    vcmd[i] *= 1.5 / sp
        # vehicle dynamics: velocity command in own frame -> world
        acc_world = np.zeros((n, 2))
        for i in range(n):
            v_des_w = rot(head[i]) @ vcmd[i]
            a = (v_des_w - vel[i]) / lag
            na = np.linalg.norm(a)
            if na > amax:
                a *= amax / na
            # tilt error: true thrust is off by -g*tilt (unseen by the accelerometer report)
            acc_world[i] = a - rot(head[i]) @ tilt[i]
        vel += acc_world * dt
        pos += vel * dt
        tilt = tilt * math.exp(-dt / tilt_tau) + rng.normal(0.0, tilt_std * math.sqrt(1 - math.exp(-2 * dt / tilt_tau)), size=(n, 2))
        for i in range(n):
            # inertial velocity: own-frame acceleration + bias (the tilt part is not seen)
            a_meas = rot(head[i]).T @ (acc_world[i] + rot(head[i]) @ tilt[i]) + bias[i] + rng.normal(0, 0.05, 2)
            vint[i] += a_meas * dt
        # ranging + EKF (every follower, for the leader)
        if k % period == 0 and k > 0:
            for i in range(1, n):
                dt_e = t - t_last[i]
                t_last[i] = t
                d = math.hypot(*(pos[0] - pos[i]))
                d = math.sqrt(d * d + (hgt[0] - hgt[i]) ** 2) + rng.normal(0.0, range_std)
                vi = shared_velocity(i, vel, head, vint, source, sigma_v, rng)
                vj = shared_velocity(0, vel, head, vint, source, sigma_v, rng)
                ri = rng.normal(0, 0.01)
                rj = rng.normal(0, 0.01)
                filters[i].step(vi, ri, vj, rj, d, hgt[i], hgt[0], dt_e)
        if k % 10 == 0 and t >= start_s + 5.0:
            fe, ee = [], []
            for i in range(1, n):
                p_true = rot(head[i]).T @ (pos[0] - pos[i])         # leader in i's frame
                psi_true = (head[0] - head[i] + math.pi) % (2 * math.pi) - math.pi
                desired_world = pos[0] + rot(head[0]) @ slots[i - 1]
                fe.append(float(np.linalg.norm(pos[i] - desired_world)))
                ee.append(float(np.linalg.norm(filters[i].x[:2] - p_true)))
            form_err.append(float(np.sqrt(np.mean(np.square(fe)))))
            est_err.append(float(np.sqrt(np.mean(np.square(ee)))))
            times.append(t)
            if not np.all(np.isfinite(pos)) or form_err[-1] > 1e3:
                break
    times = np.asarray(times)
    fe = np.asarray(form_err)
    ee = np.asarray(est_err)
    last = times >= times[-1] - 60.0 if times.size else np.array([], bool)

    def at(sec):
        idx = np.flatnonzero(times >= sec)
        return float(fe[idx[0]]) if idx.size else None

    return dict(seed=seed, n=n, source=source, leader=leader, duration_s=duration, sigma_v=sigma_v,
                range_std=range_std, kc=kc,
                formation_err_last60_m=float(np.median(fe[last])) if last.any() else None,
                estimate_err_last60_m=float(np.median(ee[last])) if last.any() else None,
                formation_err_max_m=float(fe.max()) if fe.size else None,
                formation_err_at_60s_m=at(60.0), formation_err_at_120s_m=at(120.0),
                formation_err_at_300s_m=at(299.0))


def shared_velocity(j, vel, head, vint, source, sigma_v, rng):
    """Velocity drone j shares, in its own horizontal frame."""
    if source == "flow":
        return rot(head[j]).T @ vel[j] + rng.normal(0.0, sigma_v, size=2)
    return vint[j].copy()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", default="1-30")
    ap.add_argument("--source", default="flow", choices=["flow", "inertial"])
    ap.add_argument("--leader", default="random", choices=["random", "hover"])
    ap.add_argument("--duration", type=float, default=300.0)
    ap.add_argument("--sigma-v", type=float, default=0.25)
    ap.add_argument("--range-std", type=float, default=0.1)
    ap.add_argument("--n", type=int, default=5)
    ap.add_argument("--tag", default="")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    from simulator.experiments.vehicle_sweep import seeds_of
    for seed in seeds_of(args.seeds):
        t0 = time.time()
        row = run(seed, n=args.n, source=args.source, leader=args.leader, duration=args.duration,
                  sigma_v=args.sigma_v, range_std=args.range_std)
        row.update(tag=args.tag, wall_s=round(time.time() - t0, 1))
        with open(args.out, "a", encoding="utf-8") as fh:
            fh.write(json.dumps(row) + "\n")
        print(json.dumps(row), flush=True)


if __name__ == "__main__":
    main()
