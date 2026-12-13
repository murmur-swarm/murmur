"""Swarm EKF with heading-offset states (review item R3; Python only, Oct 29 2026).

Each drone reports its acceleration in its OWN level frame, whose heading
differs from drone 0's (the common frame) by an unknown offset psi_k (no
compass; every drone's attitude filter starts its yaw at 0 at power-up).
This filter appends psi_1..psi_{N-1} to the state of ``SwarmEKF`` (after the
Gauss-Markov tilt states) and rotates every reported acceleration by its
estimated heading before use:

    relative acceleration of drone k = R(psi_k) a_k - a_0 - beta_k - S gamma_k.

The heading states are random walks (residual gyro-bias drift). Their
Jacobian enters the transition through d/dpsi R(psi) a = R(psi) S a.

Symmetry: a common rotation by eps of positions, velocities and tilt states,
with every psi_k shifted by eps and the IMU-bias states changed by
Omega (a_0 + beta_k), leaves the model unchanged while the accelerations are
constant; ``rotation_generator`` returns this direction, so the OC update
and the rotation cap of the base class keep working. A single drone's
heading is also unobservable while its acceleration is constant (its bias
absorbs the change); the per-drone dither (the murmur) makes it observable.

The base class and its C counterpart are unchanged; this subclass is used
only by ``simulator.experiments.random_start`` (option ``heading_states``).
"""
from __future__ import annotations

import math

import numpy as np

from simulator.estimation.swarm_ekf import SwarmEKF


def _rot(psi: float) -> np.ndarray:
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[c, -s], [s, c]])


class HeadingSwarmEKF(SwarmEKF):
    def __init__(self, *, heading_std_rad: float, heading_walk: float = 0.0,
                 initial_headings: np.ndarray | None = None, **kwargs) -> None:
        super().__init__(**kwargs)
        if not self.estimates_bias:
            raise ValueError("heading states need the bias states (estimate_acceleration_bias)")
        m = self._m
        self._core = self.x.size
        psi0 = np.zeros(m) if initial_headings is None else np.asarray(initial_headings, float)[:m]
        self.x = np.concatenate([self.x, psi0])
        P = np.zeros((self._core + m, self._core + m))
        P[: self._core, : self._core] = self.P
        P[self._core :, self._core :] = (float(heading_std_rad) ** 2) * np.eye(m)
        self.P = P
        self._psi_walk2 = float(heading_walk) ** 2

    # -- headings ----------------------------------------------------------------
    def heading_of(self, k: int) -> float:
        return 0.0 if k == 0 else float(self.x[self._core + k - 1])

    def headings(self, x: np.ndarray | None = None) -> np.ndarray:
        x = self.x if x is None else x
        return np.asarray(x[self._core :], float)

    def _rel_input(self, x: np.ndarray | None = None) -> np.ndarray:
        psi = self.headings(x)
        a = self.accelerations
        out = np.empty((self._m, self.spatial_dimension))
        for k in range(1, self.n_points):
            ak = a[k].copy()
            ak[:2] = _rot(psi[k - 1]) @ ak[:2]
            out[k - 1] = ak - a[0]
        return out.ravel()

    def _psi_jacobian(self, psi: np.ndarray) -> np.ndarray:
        d = self.spatial_dimension
        G = np.zeros((self._half, self._m))
        for k in range(1, self.n_points):
            a = self.accelerations[k][:2]
            rs = _rot(psi[k - 1]) @ np.array([-a[1], a[0]])     # R(psi) S a
            G[(k - 1) * d : (k - 1) * d + 2, k - 1] = rs
        return G

    # -- prediction ----------------------------------------------------------------
    def predict_to(self, timestamp: float) -> None:
        t = float(timestamp)
        if not np.isfinite(t):
            raise ValueError("predict timestamp must be finite")
        dt = t - self.filter_time_s
        if dt < 0.0:
            raise ValueError("predict timestamp must be non-decreasing")
        if dt == 0.0:
            return
        self._predict_with_bias(dt, self._rel_input())
        self.filter_time_s = t

    def _augment(self, F0: np.ndarray, Q0: np.ndarray, dt: float, psi: np.ndarray):
        c, m, h = self._core, self._m, self._half
        F = np.eye(c + m)
        F[:c, :c] = F0
        G = self._psi_jacobian(psi)
        F[:h, c:] = 0.5 * dt * dt * G
        F[h : 2 * h, c:] = dt * G
        Q = np.zeros((c + m, c + m))
        Q[:c, :c] = Q0
        Q[c:, c:] = self._psi_walk2 * dt * np.eye(m)
        return F, Q

    def _predict_with_bias(self, dt: float, u: np.ndarray) -> None:
        c, h = self._core, self._half
        psi = self.x[c:].copy()
        x_prior = self.x.copy()
        pos, vel = self.x[:h], self.x[h : 2 * h]
        if self._gm_size:
            z = self.x[2 * h : c]
            F0, Q0, B, transition_z = self._gm_transition(dt)
            acc = u - B @ z
            core = np.concatenate([pos + dt * vel + 0.5 * dt * dt * acc, vel + dt * acc, transition_z @ z])
        else:
            beta = self.x[2 * h : c]
            F0, Q0 = self._bias_transition(dt)
            acc = u - beta
            core = np.concatenate([pos + dt * vel + 0.5 * dt * dt * acc, vel + dt * acc, beta])
        self.x = np.concatenate([core, psi])
        F, Q = self._augment(F0, Q0, dt, psi)
        self._apply_oc_transition(F, x_prior, Q)

    def predict_mean_to(self, timestamp: float) -> None:
        t = float(timestamp)
        dt = t - self.filter_time_s
        if dt < 0.0:
            raise ValueError("predict timestamp must be non-decreasing")
        if dt == 0.0:
            return
        c, h = self._core, self._half
        u = self._rel_input()
        pos, vel = self.x[:h], self.x[h : 2 * h]
        psi = self.x[c:]
        if self._gm_size:
            _, _, B, transition_z = self._gm_transition(dt)
            z = self.x[2 * h : c]
            acc = u - B @ z
            core = np.concatenate([pos + dt * vel + 0.5 * dt * dt * acc, vel + dt * acc, transition_z @ z])
        else:
            beta = self.x[2 * h : c]
            acc = u - beta
            core = np.concatenate([pos + dt * vel + 0.5 * dt * dt * acc, vel + dt * acc, beta])
        self.x = np.concatenate([core, psi])
        self.filter_time_s = t

    # -- symmetry ----------------------------------------------------------------
    def rotation_generator(self, x: np.ndarray | None = None) -> np.ndarray:
        x = self.x if x is None else np.asarray(x, dtype=float)
        d, h, m, c = self.spatial_dimension, self._half, self._m, self._core

        def omega(block: np.ndarray) -> np.ndarray:
            v = block.reshape(m, d)
            out = np.zeros_like(v)
            out[:, 0] = -v[:, 1]
            out[:, 1] = v[:, 0]
            return out.ravel()

        a0 = np.tile(self.accelerations[0], m)
        parts = [omega(x[:h]), omega(x[h : 2 * h]), omega(a0 + x[2 * h : 3 * h])]
        if self._gm_size:
            gamma = x[3 * h : c].reshape(m, 2)
            parts.append(np.column_stack([-gamma[:, 1], gamma[:, 0]]).ravel())
        parts.append(np.ones(m))
        return np.concatenate(parts)

    # -- base-class helpers that slice the state ----------------------------------
    def _total_bias_map(self) -> np.ndarray:
        h = self._half
        T = np.zeros((h, self.x.size))
        T[:, 2 * h : 3 * h] = np.eye(h)
        if self._gm_size:
            T[:, 3 * h : self._core] = self._gm_select
        return T

    def tilt_feedforward(self, k: int, reference: str = "drone1") -> np.ndarray:
        if not self._gm_size:
            raise ValueError("tilt feedforward needs the Gauss-Markov tilt states")
        own = self.tilt_of(k)
        if reference == "drone1":
            return own
        if reference == "mean":
            mean = self.x[3 * self._half : self._core].reshape(self._m, 2).sum(axis=0) / self.n_points
            return own - mean
        raise ValueError(f"unknown tilt feedforward reference {reference!r}")

    def retune_tilt(self, std: float, time_constant_s: float) -> None:
        if not self._gm_size:
            raise ValueError("retune_tilt needs the Gauss-Markov tilt states")
        new_var = float(std) ** 2
        if new_var > self._gm_var:
            coupling_g = np.kron(np.eye(self._m) + np.ones((self._m, self._m)), np.eye(2))
            base = 3 * self._half
            self.P[base : self._core, base : self._core] += (new_var - self._gm_var) * coupling_g
        self._gm_var = new_var
        self._gm_tau = float(time_constant_s)
        self._transition_cache = {}


def heading_filter_like(template: SwarmEKF, *, initial_positions: np.ndarray, heading_std_rad: float,
                        heading_walk: float, initial_headings: np.ndarray | None = None,
                        cfg=None) -> HeadingSwarmEKF:
    """A HeadingSwarmEKF with the template's tuning, clock and held accelerations."""
    f = HeadingSwarmEKF(initial_positions=initial_positions, spatial_dimension=template.spatial_dimension,
                        cfg=template.cfg if cfg is None else cfg, heading_std_rad=heading_std_rad,
                        heading_walk=heading_walk, initial_headings=initial_headings)
    f.filter_time_s = float(template.filter_time_s)
    f.accelerations = template.accelerations.copy()
    return f
