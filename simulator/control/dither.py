"""Known per-drone dither for rotation observability (WP2 step 2).

Each drone k flies a small horizontal circle on top of its formation slot,

    d_k(t) = A [cos(w_k t + phi_k) - cos(phi_k), sin(w_k t + phi_k) - sin(phi_k), 0],

with its own angular frequency w_k. The signal is a deterministic function of
(k, t), so every drone (every filter copy and guidance law) knows all of them.
The differential accelerations it creates (A w_k^2, tenths of m/s^2) make the
formation's common rotation observable to the swarm EKF even in hover.

The commanded feed-forward compensates the nominal first-order acceleration
lag: a_ff = d'' + tau * d'''.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class FormationDither:
    amplitude_m: float
    frequencies_hz: np.ndarray
    phases_rad: np.ndarray
    # Dither switched off abruptly at this time (failure test); None = never.
    stop_time_s: float | None = None

    @classmethod
    def spread(
        cls,
        n_points: int,
        *,
        amplitude_m: float = 0.03,
        base_frequency_hz: float = 0.5,
        frequency_step_hz: float = 0.04,
        stop_time_s: float | None = None,
    ) -> "FormationDither":
        """Distinct frequency per drone (base + k * step), phases spread evenly."""
        k = np.arange(int(n_points), dtype=float)
        return cls(
            amplitude_m=float(amplitude_m),
            frequencies_hz=base_frequency_hz + frequency_step_hz * k,
            phases_rad=2.0 * np.pi * k / max(int(n_points), 1),
            stop_time_s=stop_time_s,
        )

    def derivatives(self, k: int, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """(offset, velocity, acceleration, jerk) of drone ``k`` at time ``t`` (3-vectors).

        All zero from ``stop_time_s`` on: the feed-forward stops and the
        guidance reference jumps back to the formation slot.
        """
        if self.stop_time_s is not None and t >= self.stop_time_s:
            zero = np.zeros(3)
            return zero, zero.copy(), zero.copy(), zero.copy()
        a = self.amplitude_m
        w = 2.0 * np.pi * float(self.frequencies_hz[k])
        phi = float(self.phases_rad[k])
        c, s = np.cos(w * t + phi), np.sin(w * t + phi)
        pos = a * np.array([c - np.cos(phi), s - np.sin(phi), 0.0])
        vel = a * w * np.array([-s, c, 0.0])
        acc = -a * w * w * np.array([c, s, 0.0])
        jerk = a * w**3 * np.array([s, -c, 0.0])
        return pos, vel, acc, jerk

    def feedforward(self, k: int, t: float, lag_tau_s: float) -> np.ndarray:
        """Commanded acceleration that makes a first-order lag (tau) follow d_k''."""
        _, _, acc, jerk = self.derivatives(k, t)
        return acc + float(lag_tau_s) * jerk

    def relative(self, a: int, b: int, t: float, axes: int) -> tuple[np.ndarray, np.ndarray]:
        """Known (d_b - d_a, d_b' - d_a') on the active axes."""
        pa, va, _, _ = self.derivatives(a, t)
        pb, vb, _, _ = self.derivatives(b, t)
        return (pb - pa)[:axes], (vb - va)[:axes]
