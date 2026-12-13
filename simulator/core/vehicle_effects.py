"""Vehicle effects of a real quadrotor that the point-mass model lacks (Phase D spin study).

CrazySim long holds (Oct 25, 2026) diverged although every estimator input was
clean on average; the triggers were properties of the vehicle, not of the
sensors the swarm EKF sees:

* Per-drone height-estimate error. The Crazyflie flies its OWN Kalman height
  (accelerometer z bias, weak barometer weight), so each drone holds the
  common altitude setpoint with an offset (CrazySim seed 3: one drone 0.45 m
  high). In a 2-D formation the swarm EKF fits the 3-D (slant) UWB ranges as
  horizontal distances, so offsets bias that drone's ranges.
* Abrupt height corrections. The own estimate occasionally snaps back
  (supervisor reset, barometer catch-up); the vehicle follows with an
  underdamped vertical transient (seed 3: +0.5 m / -0.4 m, |a_z| ~ 4 m/s^2).
  During it the thrust f differs from g, which (i) scales the vehicle's
  horizontal acceleration by f/g and (ii) scales the attitude-error term of the
  reported acceleration (f * tilt instead of the g * tilt the filter has learnt
  as a bias); a part of the vertical motion also couples into a horizontal kick.
* Slow attitude bias (the swarm's common drift) is the existing tilt model;
  ``true_tilt_*`` in the harness Case set its truth independently of the
  filter tuning.

Everything is driven by its own generator (seed, drone), so enabling the
effects does not change any other random stream. Only heights are applied in
2-D runs (the vertical axis is otherwise not simulated there); the thrust
ratio and the kick apply in 2-D and 3-D.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

GRAVITY = 9.80665


@dataclass(frozen=True)
class VehicleEffectsConfig:
    height_offset_std_m: float = 0.0     # equilibrium own-height error per drone (truth - setpoint)
    height_rebuild_tau_s: float = 20.0   # time for the offset to rebuild after a correction
    glitch_rate_hz: float = 0.0          # abrupt corrections per drone per second (Poisson)
    glitch_times_s: tuple = ()           # extra deterministic corrections: ((drone, t), ...)
    glitch_natural_hz: float = 0.6       # vertical transient: natural frequency [Hz]
    glitch_damping: float = 0.25         # vertical transient: damping ratio
    glitch_min_step_m: float = 0.0       # a glitch also corrects at least this much (random sign)
    kick_ratio: float = 0.0              # horizontal kick = ratio * |a_z| in a random direction
    thrust_coupling: bool = True         # f/g on horizontal acceleration and tilt reporting

    @property
    def enabled(self) -> bool:
        return (
            self.height_offset_std_m > 0.0
            or self.glitch_rate_hz > 0.0
            or bool(self.glitch_times_s)
            or self.glitch_min_step_m > 0.0
        )


@dataclass
class _Transient:
    t0: float
    step_m: float
    kick_dir: np.ndarray


@dataclass
class VehicleEffects:
    cfg: VehicleEffectsConfig
    n: int
    seed: int
    rng: np.random.Generator = field(init=False)
    equilibrium: np.ndarray = field(init=False)
    offset: np.ndarray = field(init=False)
    transients: list = field(init=False)
    events: list = field(init=False)
    _scheduled: list = field(init=False)
    _t: float = field(init=False, default=0.0)

    def __post_init__(self) -> None:
        self.rng = np.random.default_rng([0x0E41C1E, int(self.seed)])
        self.equilibrium = self.rng.normal(0.0, self.cfg.height_offset_std_m, self.n)
        self.offset = self.equilibrium.copy()  # flown since take-off
        self.transients = [[] for _ in range(self.n)]
        self.events = []
        self._scheduled = sorted((float(t), int(i)) for i, t in self.cfg.glitch_times_s)

    # -- step response of the vertical loop -----------------------------------
    def _shape(self, tau: float) -> tuple[float, float]:
        """(s, s'') of the unit underdamped step response at tau >= 0."""
        wn = 2.0 * np.pi * self.cfg.glitch_natural_hz
        z = min(max(self.cfg.glitch_damping, 1e-3), 0.999)
        wd = wn * np.sqrt(1.0 - z * z)
        e = np.exp(-z * wn * tau)
        s = 1.0 - e * (np.cos(wd * tau) + z / np.sqrt(1.0 - z * z) * np.sin(wd * tau))
        sdd = wn / np.sqrt(1.0 - z * z) * e * (wd * np.cos(wd * tau) - z * wn * np.sin(wd * tau))
        return float(s), float(sdd)

    def _start_glitch(self, i: int, t: float) -> None:
        # The own estimate snaps to the truth: the vehicle moves by -offset
        # (plus at least glitch_min_step_m), then the offset rebuilds.
        step = -self.offset[i]
        m = self.cfg.glitch_min_step_m
        if abs(step) < m:
            step = m * (np.sign(step) if step != 0.0 else self.rng.choice((-1.0, 1.0)))
        angle = self.rng.uniform(0.0, 2.0 * np.pi)
        self.transients[i].append(_Transient(t, float(step), np.array([np.cos(angle), np.sin(angle)])))
        self.events.append((round(t, 3), i, round(float(step), 3)))
        # the commanded part becomes part of the transient; the offset restarts from there
        self.offset[i] += step

    def trigger(self, i: int, t: float) -> None:
        """External correction (attitude-filter reset) of drone i at time t."""
        if 0 <= int(i) < self.n:
            self._start_glitch(int(i), t)

    def advance(self, t: float, dt: float) -> None:
        """Advance to time t (call once per step)."""
        rate = self.cfg.glitch_rate_hz
        for i in range(self.n):
            if rate > 0.0 and self.rng.random() < rate * dt:
                self._start_glitch(i, t)
        while self._scheduled and self._scheduled[0][0] <= t:
            _, i = self._scheduled.pop(0)
            if 0 <= i < self.n:
                self._start_glitch(i, t)
        # offsets rebuild towards their equilibrium (own estimate drifts again)
        tau = self.cfg.height_rebuild_tau_s
        if tau > 0.0:
            self.offset += (self.equilibrium - self.offset) * (1.0 - np.exp(-dt / tau))
        self._t = t

    def state(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(height deviation [m], thrust ratio f/g, horizontal kick [m/s^2] (n, 2)) at the current time."""
        z = self.offset.copy()
        az = np.zeros(self.n)
        kick = np.zeros((self.n, 2))
        for i in range(self.n):
            keep = []
            for tr in self.transients[i]:
                tau = self._t - tr.t0
                s, sdd = self._shape(tau)
                # the step itself is already in offset: show the not-yet-completed part
                z[i] -= tr.step_m * (1.0 - s)
                az[i] += tr.step_m * sdd
                kick[i] += self.cfg.kick_ratio * abs(tr.step_m * sdd) * tr.kick_dir
                if tau < 10.0 / (self.cfg.glitch_damping * 2 * np.pi * self.cfg.glitch_natural_hz):
                    keep.append(tr)
            self.transients[i] = keep
        ratio = 1.0 + az / GRAVITY if self.cfg.thrust_coupling else np.ones(self.n)
        return z, np.clip(ratio, 0.0, 3.0), kick
