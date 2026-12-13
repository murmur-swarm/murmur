"""Swarm-level relative-state EKF (review decision R1).

One filter tracks the whole formation relative to drone 1 (index 0):

    x = [p_1 - p_0, ..., p_{N-1} - p_0, v_1 - v_0, ..., v_{N-1} - v_0]^T

on the 2 or 3 active axes. Every drone runs its own copy; copies stay
identical as long as they are fed the same broadcast values in the same
order (all operations below are deterministic).

Prediction: constant-velocity model driven by the held (zero-order-hold)
relative accelerations ``a_k - a_0`` from each drone's broadcast
accelerometer sample. Process noise is modelled per drone, so every relative
acceleration shares drone 0's error term:

    Q = q * (I + 1 1^T) (x) Q_cv(dt)

with ``q`` chosen such that ONE pair sees the same relative process noise as
the per-pair EKF (``process_acceleration_std``), plus the accelerometer
sample noise.

Updates: sequential scalar range updates ``|p_b - p_a|`` (``p_0 = 0``) and,
in 3-D, barometer altitude differences, whitened so that the common noise of
the reference barometer is handled exactly.

Accelerometer model (WP2 step 2, optional): each drone's accelerometer
reads ``a + b + w`` with white noise ``w`` and a slowly varying bias ``b``
(turn-on value plus random walk). With ``estimate_acceleration_bias`` the
state is augmented with the RELATIVE biases ``b_k - b_0`` and the process
noise comes from the accelerometer model alone (set
``process_acceleration_std`` to 0); the relative accelerations then carry
the information that makes the formation's rotation observable.
``acceleration_sample_covers_elapsed_interval`` gives a sample the meaning
of the R2 report increment: the mean acceleration over the interval that
ENDS at its timestamp (instead of a value held from its timestamp on).

Observability-constrained (OC) variant (``observability_constrained``, needs
the bias states): a common rotation of the formation about the vertical axis,

    n(x) = [Omega r_k ; Omega v_k ; -Omega (u_k - beta_k)],

is an exact symmetry of the filter model while the measured relative
accelerations u are constant (a constant is absorbed by the biases), and
ranges/barometers never see it (H n(x) = 0 at the linearization point).
The plain EKF still gains information along it, because every update moves
the linearization point and so turns the generator. The OC variant removes
exactly that: inside one update batch every Jacobian is projected so that it
annihilates the batch's PRE-update generator n-, and the covariance
transition of the next prediction gets the minimal rank-1 change that maps n-
to where the post-update generator n+ goes (Phi* n- = Phi n+; Hesch et al.,
OC-VINS). Information from CHANGING accelerations (manoeuvres, dither) is
kept: it enters through the input, not through either correction.

Robustness (WP2 step 3): ``horizontal_bias_extra_std`` /
``horizontal_bias_extra_random_walk`` widen the bias model on x/y only for
attitude-estimate (tilt) errors, which reach the reported acceleration as
g * tilt. ``rotation_std_cap_deg`` keeps the common-rotation variance bounded
(zero-innovation pseudo-measurement, see ``cap_rotation_variance``) for
phases without excitation.

Tilt as a Gauss-Markov process (WP2 step 4, ``horizontal_bias_time_constant_s``
> 0): the extra x/y bias gets its own RELATIVE states gamma_k - gamma_0 with
first-order Gauss-Markov dynamics (decay exp(-dt/tau), stationary std
``horizontal_bias_extra_std``) instead of the extra random walk; the IMU part
stays constant + random walk. The reported relative acceleration is then
u = a + beta + gamma. The rotation generator gets gamma -> +Omega gamma (GM
dynamics commute with a rotation), so the OC symmetry stays exact.
Since WP2 step 5 this is the DEFAULT tilt model (tau = 20 s, active as soon as
``horizontal_bias_extra_std`` > 0); ``horizontal_bias_time_constant_s = 0``
selects the step-3 random walk.

Tilt feedforward (WP2 step 5, ``tilt_feedforward``): the physical thrust of
drone k is tilted by the same error, i.e. it gets -gamma_k of horizontal
acceleration. Each copy only knows gamma_k - gamma_0; adding that estimate to
drone k's command leaves -gamma_0 on EVERY drone, a common-mode acceleration
the relative guidance law cannot see (no shape error, centroid drift only).
``reference='mean'`` subtracts the mean over all drones of the estimated
relative tilts instead, which leaves -mean_k gamma_k, the same common mode as
without feedforward.

Not modelled yet (later work-package steps): yaw offsets (R3), barometer
offsets (R6), the per-cycle report (R2) and asynchronous timing (R4).
"""

from __future__ import annotations

import copy
from dataclasses import dataclass
from typing import TYPE_CHECKING, Mapping, Sequence

import numpy as np

from simulator.estimation.relative_range_ekf import RelativeEstimate

if TYPE_CHECKING:
    from simulator.config import SimulationConfig

PairKey = tuple[int, int]


@dataclass(frozen=True, slots=True)
class SwarmEKFConfig:
    """Tuning of the swarm EKF.

    ``process_acceleration_std`` keeps the per-pair meaning (std of one
    RELATIVE acceleration). Initial standard deviations are PER DRONE; the
    relative initial covariance follows from them.
    """

    process_acceleration_std: float = 0.35
    acceleration_noise_std: float = 0.02
    acceleration_sample_period_s: float = 0.025
    measurement_range_std: float = 0.10
    barometer_noise_std: float = 0.08
    initial_position_std: float = 1.0
    initial_velocity_std: float = 0.5
    min_range_for_update: float = 1e-6
    # Accelerometer bias (per drone and axis): turn-on std and random walk.
    estimate_acceleration_bias: bool = False
    acceleration_bias_std: float = 0.0
    acceleration_bias_random_walk: float = 0.0
    # Extra bias on x/y only (tilt-estimate error g * tilt), added in
    # quadrature to the two values above: turn-on std and random walk.
    horizontal_bias_extra_std: float = 0.0
    horizontal_bias_extra_random_walk: float = 0.0
    # > 0 (default since WP2 step 5): the extra x/y bias is a separate
    # first-order Gauss-Markov state (this time constant [s], stationary std
    # horizontal_bias_extra_std; only if that std is > 0), and
    # horizontal_bias_extra_random_walk must be 0. 0 = step-3 random walk.
    horizontal_bias_time_constant_s: float = 20.0
    acceleration_sample_covers_elapsed_interval: bool = False
    # Observability-constrained range updates (see update_range).
    observability_constrained: bool = False
    # OC part 2 (rank-1 transition change across batches); False = projection only.
    observability_constrained_transition: bool = True
    # Safeguard (see cap_rotation_variance): max std of the common rotation
    # angle about the vertical axis [deg]; 0 = off.
    rotation_std_cap_deg: float = 0.0

    @classmethod
    def from_simulation_config(cls, cfg: "SimulationConfig") -> "SwarmEKFConfig":
        """Build the tuning from the shared simulation config."""
        return cls(
            process_acceleration_std=float(cfg.sensors.ekf_process_acceleration_std),
            acceleration_noise_std=float(cfg.sensors.acceleration_sensor_noise_std),
            acceleration_sample_period_s=1.0 / float(cfg.sensors.acceleration_update_rate_hz),
            measurement_range_std=float(cfg.sensors.distance_noise_std),
            barometer_noise_std=float(cfg.sensors.barometer_noise_std),
        )

    @property
    def per_drone_acceleration_psd(self) -> float:
        """Continuous white-acceleration intensity of ONE drone [m^2/s^3].

        Half the per-pair relative intensity (so a pair matches the per-pair
        EKF) plus the held accelerometer sample noise (variance times sample
        period).
        """
        return 0.5 * float(self.process_acceleration_std) ** 2 + (
            float(self.acceleration_noise_std) ** 2 * float(self.acceleration_sample_period_s)
        )


class SwarmPairView:
    """Read-only per-pair view of one swarm EKF copy (guidance interface).

    ``reference_offset`` = known (r, v) to subtract from the estimate, e.g. a
    dither the guidance law should not regulate away.
    """

    __slots__ = ("_ekf", "pair_key", "reference_offset")

    def __init__(
        self,
        ekf: "SwarmEKF",
        pair_key: PairKey,
        reference_offset: tuple[np.ndarray, np.ndarray] | None = None,
    ) -> None:
        self._ekf = ekf
        self.pair_key = pair_key
        self.reference_offset = reference_offset

    @property
    def cfg(self) -> SwarmEKFConfig:
        return self._ekf.cfg

    @property
    def spatial_dimension(self) -> int:
        return self._ekf.spatial_dimension

    @property
    def ready(self) -> bool:
        return True

    @property
    def estimate(self) -> RelativeEstimate:
        r, v = self._ekf.pair_state(*self.pair_key)
        if self.reference_offset is not None:
            r = r - self.reference_offset[0]
            v = v - self.reference_offset[1]
        return RelativeEstimate(
            relative_position=r,
            relative_velocity=v,
            estimated_distance=float(np.linalg.norm(r)),
        )

    @property
    def covariance(self) -> np.ndarray:
        return self._ekf.pair_covariance(*self.pair_key)


@dataclass(frozen=True, slots=True)
class SwarmFeedResult:
    """What one batch of broadcast data refreshed in one copy."""

    acceleration_drones: frozenset[int]
    range_pairs: frozenset[PairKey]
    barometer_drones: frozenset[int]


class SwarmEKF:
    """Relative positions/velocities of drones 1..N-1 w.r.t. drone 0."""

    def __init__(
        self,
        *,
        initial_positions: np.ndarray,
        initial_velocities: np.ndarray | None = None,
        spatial_dimension: int,
        cfg: SwarmEKFConfig | None = None,
        initial_covariance: np.ndarray | None = None,
    ) -> None:
        d = int(spatial_dimension)
        if d not in (2, 3):
            raise ValueError("spatial_dimension must be 2 or 3")
        positions = np.asarray(initial_positions, dtype=float)
        if positions.ndim != 2 or positions.shape[0] < 2 or positions.shape[1] < d:
            raise ValueError("initial_positions must have shape (N >= 2, >= spatial_dimension)")
        positions = positions[:, :d]
        n = positions.shape[0]
        velocities = (
            np.zeros((n, d))
            if initial_velocities is None
            else np.asarray(initial_velocities, dtype=float)[:, :d]
        )
        if velocities.shape != (n, d):
            raise ValueError("initial_velocities must match initial_positions")

        self.cfg = SwarmEKFConfig() if cfg is None else cfg
        self.n_points = n
        self.spatial_dimension = d
        self._m = n - 1
        self._half = self._m * d
        self.estimates_bias = bool(self.cfg.estimate_acceleration_bias)
        blocks = 3 if self.estimates_bias else 2
        # Gauss-Markov tilt states (x/y of drones 1..N-1), see module docstring.
        self._gm_tau = float(self.cfg.horizontal_bias_time_constant_s)
        if self._gm_tau < 0.0 or not np.isfinite(self._gm_tau):
            raise ValueError("horizontal_bias_time_constant_s must be finite and >= 0")
        # GM states only when there is a tilt part to model.
        gauss_markov = self._gm_tau > 0.0 and float(self.cfg.horizontal_bias_extra_std) > 0.0
        if gauss_markov and not self.estimates_bias:
            raise ValueError("a Gauss-Markov tilt bias requires estimate_acceleration_bias")
        if gauss_markov and float(self.cfg.horizontal_bias_extra_random_walk) != 0.0:
            raise ValueError(
                "horizontal_bias_extra_random_walk must be 0 with a Gauss-Markov tilt bias "
                "(set horizontal_bias_time_constant_s = 0 for the random-walk model)"
            )
        self._gm_size = 2 * self._m if gauss_markov else 0
        self._gm_var = float(self.cfg.horizontal_bias_extra_std) ** 2 if gauss_markov else 0.0
        # S maps the GM states onto the x/y entries of the bias block.
        self._gm_select = np.zeros((self._half, self._gm_size))
        if gauss_markov:
            for k in range(self._m):
                for axis in range(2):
                    self._gm_select[k * d + axis, 2 * k + axis] = 1.0
        self.x = np.concatenate(
            [(positions[1:] - positions[0]).ravel(), (velocities[1:] - velocities[0]).ravel()]
            + ([np.zeros(self._half)] if self.estimates_bias else [])
            + [np.zeros(self._gm_size)]
        )
        # Per-axis bias variances (turn-on, random-walk intensity); the extra
        # x/y part goes here only without the Gauss-Markov states.
        horizontal = (np.arange(d) < 2) & (not gauss_markov)
        self._bias_var0 = float(self.cfg.acceleration_bias_std) ** 2 + horizontal * (
            float(self.cfg.horizontal_bias_extra_std) ** 2
        )
        self._bias_walk2 = float(self.cfg.acceleration_bias_random_walk) ** 2 + horizontal * (
            float(self.cfg.horizontal_bias_extra_random_walk) ** 2
        )
        size = blocks * self._half + self._gm_size
        if initial_covariance is None:
            P = self.relative_covariance(
                n,
                d,
                float(self.cfg.initial_position_std),
                float(self.cfg.initial_velocity_std),
                bias_std=np.sqrt(self._bias_var0) if self.estimates_bias else None,
            )
            if gauss_markov:
                gm = self._gm_var * np.kron(np.eye(self._m) + np.ones((self._m, self._m)), np.eye(2))
                P = np.block(
                    [
                        [P, np.zeros((P.shape[0], self._gm_size))],
                        [np.zeros((self._gm_size, P.shape[0])), gm],
                    ]
                )
            self.P = P
        else:
            self.P = np.array(initial_covariance, dtype=float)
            if self.P.shape != (size, size):
                raise ValueError("initial_covariance has the wrong shape")
        # Coupling of the per-drone noise through the reference drone.
        self._coupling = np.kron(np.eye(self._m) + np.ones((self._m, self._m)), np.eye(d))
        # dt -> constant transition matrices (most predictions use the same dt).
        self._transition_cache: dict = {}
        self.accelerations = np.zeros((n, d))
        self.filter_time_s = 0.0
        self.observability_constrained = bool(self.cfg.observability_constrained)
        if self.observability_constrained and not self.estimates_bias:
            raise ValueError("observability_constrained requires estimate_acceleration_bias")
        # OC: state before the last update batch (None = no jump pending).
        self._oc_pre_update_state: np.ndarray | None = None
        self._oc_batch_generator: np.ndarray | None = None
        self.rotation_cap_activations = 0
        # Members declared absent (no data for the member timeout): their
        # relative acceleration input is held at zero and they are excluded
        # from the common-rotation generator (OC projection, rotation cap).
        self.inactive_members: frozenset[int] = frozenset()

    def set_inactive_members(self, members) -> None:
        """Declare which drones are absent (drone 0, the state's origin, cannot be)."""
        self.inactive_members = frozenset(int(k) for k in members if int(k) != 0)

    def _relative_input(self) -> np.ndarray:
        """Held relative accelerations u_k = a_k - a_0; zero for absent members."""
        u = self.accelerations[1:] - self.accelerations[0]
        inactive = getattr(self, "inactive_members", frozenset())
        if inactive:
            u = u.copy()
            for k in inactive:
                u[k - 1] = 0.0
        return u.ravel()

    def _mask_inactive(self, n: np.ndarray) -> np.ndarray:
        """Zero the generator entries of absent members."""
        inactive = getattr(self, "inactive_members", frozenset())
        if not inactive:
            return n
        d, h = self.spatial_dimension, self._half
        blocks = 3 if self.estimates_bias else 2
        for k in inactive:
            i = k - 1
            for b in range(blocks):
                n[b * h + i * d : b * h + (i + 1) * d] = 0.0
            if self._gm_size:
                n[3 * h + 2 * i : 3 * h + 2 * i + 2] = 0.0
        return n

    # -- construction helpers --------------------------------------------------
    @staticmethod
    def relative_covariance(
        n: int,
        d: int,
        position_std: float,
        velocity_std: float,
        bias_std: float | np.ndarray | None = None,
    ) -> np.ndarray:
        """Covariance of the relative state for i.i.d. per-drone errors.

        ``bias_std`` may be per axis (length d).
        """
        drones = np.eye(n - 1) + np.ones((n - 1, n - 1))
        coupling = np.kron(drones, np.eye(d))
        zero = np.zeros_like(coupling)
        if bias_std is None:
            return np.block(
                [[position_std**2 * coupling, zero], [zero, velocity_std**2 * coupling]]
            )
        bias_var = np.broadcast_to(np.asarray(bias_std, dtype=float) ** 2, (d,))
        return np.block(
            [
                [position_std**2 * coupling, zero, zero],
                [zero, velocity_std**2 * coupling, zero],
                [zero, zero, np.kron(drones, np.diag(bias_var))],
            ]
        )

    def copy(self) -> "SwarmEKF":
        """Independent replica (another drone's copy)."""
        return copy.deepcopy(self)

    # -- indexing --------------------------------------------------------------
    def _pos_slice(self, k: int) -> slice:
        start = (k - 1) * self.spatial_dimension
        return slice(start, start + self.spatial_dimension)

    def _vel_slice(self, k: int) -> slice:
        start = self._half + (k - 1) * self.spatial_dimension
        return slice(start, start + self.spatial_dimension)

    def _check_pair(self, a: int, b: int) -> None:
        if not (0 <= a < self.n_points and 0 <= b < self.n_points and a != b):
            raise ValueError(f"invalid pair ({a}, {b})")

    def position_of(self, k: int) -> np.ndarray:
        """Estimated p_k - p_0."""
        if k == 0:
            return np.zeros(self.spatial_dimension)
        return self.x[self._pos_slice(k)].copy()

    def velocity_of(self, k: int) -> np.ndarray:
        """Estimated v_k - v_0."""
        if k == 0:
            return np.zeros(self.spatial_dimension)
        return self.x[self._vel_slice(k)].copy()

    def pair_state(self, a: int, b: int) -> tuple[np.ndarray, np.ndarray]:
        """Estimated (p_b - p_a, v_b - v_a)."""
        self._check_pair(a, b)
        return (
            self.position_of(b) - self.position_of(a),
            self.velocity_of(b) - self.velocity_of(a),
        )

    def pair_selector(self, a: int, b: int) -> np.ndarray:
        """Matrix J with J x = [p_b - p_a, v_b - v_a]."""
        self._check_pair(a, b)
        d = self.spatial_dimension
        J = np.zeros((2 * d, self.x.size))
        eye = np.eye(d)
        for k, sign in ((b, 1.0), (a, -1.0)):
            if k == 0:
                continue
            J[:d, self._pos_slice(k)] += sign * eye
            J[d:, self._vel_slice(k)] += sign * eye
        return J

    def pair_covariance(self, a: int, b: int) -> np.ndarray:
        """Marginal covariance of (p_b - p_a, v_b - v_a)."""
        J = self.pair_selector(a, b)
        return J @ self.P @ J.T

    def pair_view(
        self, a: int, b: int, reference_offset: tuple[np.ndarray, np.ndarray] | None = None
    ) -> SwarmPairView:
        self._check_pair(a, b)
        return SwarmPairView(self, (a, b), reference_offset)

    # -- prediction ------------------------------------------------------------
    def predict_to(self, timestamp: float) -> None:
        """Propagate with the held accelerations up to ``timestamp``."""
        t = float(timestamp)
        if not np.isfinite(t):
            raise ValueError("predict timestamp must be finite")
        dt = t - self.filter_time_s
        if dt < 0.0:
            raise ValueError("predict timestamp must be non-decreasing")
        if dt == 0.0:
            return
        h = self._half
        u = self._relative_input()
        if self.estimates_bias:
            self._predict_with_bias(dt, u)
            self.filter_time_s = t
            return
        pos, vel = self.x[:h], self.x[h:]
        self.x = np.concatenate([pos + dt * vel + 0.5 * dt * dt * u, vel + dt * u])

        P = self.P
        ppp, ppv, pvp, pvv = P[:h, :h], P[:h, h:], P[h:, :h], P[h:, h:]
        new_ppv = ppv + dt * pvv
        new_ppp = ppp + dt * (pvp + ppv) + dt * dt * pvv
        q = self.cfg.per_drone_acceleration_psd * self._coupling
        self.P = np.block(
            [
                [new_ppp + q * (dt**3 / 3.0), new_ppv + q * (dt**2 / 2.0)],
                [new_ppv.T + q * (dt**2 / 2.0), pvv + q * dt],
            ]
        )
        self.filter_time_s = t

    def predict_mean_to(self, timestamp: float) -> None:
        """Propagate the STATE only (no covariance, no OC bookkeeping).

        Used for the control copy of the cycle-synchronous estimator (R4),
        whose covariance stays at the last shared update.
        """
        t = float(timestamp)
        dt = t - self.filter_time_s
        if dt < 0.0:
            raise ValueError("predict timestamp must be non-decreasing")
        if dt == 0.0:
            return
        h = self._half
        u = self._relative_input()
        pos, vel = self.x[:h], self.x[h : 2 * h]
        if not self.estimates_bias:
            self.x = np.concatenate([pos + dt * vel + 0.5 * dt * dt * u, vel + dt * u])
        elif self._gm_size:
            _, _, B, transition_z = self._gm_transition(dt)
            z = self.x[2 * h :]
            acc = u - B @ z
            self.x = np.concatenate([pos + dt * vel + 0.5 * dt * dt * acc, vel + dt * acc, transition_z @ z])
        else:
            beta = self.x[2 * h :]
            acc = u - beta
            self.x = np.concatenate([pos + dt * vel + 0.5 * dt * dt * acc, vel + dt * acc, beta])
        self.filter_time_s = t

    def _predict_with_bias(self, dt: float, u: np.ndarray) -> None:
        """Prediction with relative bias states: true relative acceleration = u - beta."""
        if self._gm_size:
            self._predict_with_gauss_markov_bias(dt, u)
            return
        h = self._half
        pos, vel, beta = self.x[:h], self.x[h : 2 * h], self.x[2 * h :]
        acc = u - beta
        self.x = np.concatenate([pos + dt * vel + 0.5 * dt * dt * acc, vel + dt * acc, beta])
        F, Q = self._bias_transition(dt)
        self._apply_oc_transition(F, np.concatenate([pos, vel, beta]), Q)

    def _cached(self, key, build):
        value = self._transition_cache.get(key)
        if value is None:
            if len(self._transition_cache) > 64:
                self._transition_cache.clear()
            value = build()
            self._transition_cache[key] = value
        return value

    def _bias_transition(self, dt: float):
        return self._cached(("rw", round(dt, 12)), lambda: self._build_bias_transition(dt))

    def _build_bias_transition(self, dt: float):
        h = self._half
        eye = np.eye(h)
        zero = np.zeros((h, h))
        F = np.block(
            [
                [eye, dt * eye, -0.5 * dt * dt * eye],
                [zero, eye, -dt * eye],
                [zero, zero, eye],
            ]
        )
        qa = self.cfg.per_drone_acceleration_psd * self._coupling
        qb = np.kron(
            np.eye(self._m) + np.ones((self._m, self._m)), np.diag(self._bias_walk2)
        )
        # White acceleration on v, random walk on beta (enters v with a minus sign).
        Q = np.block(
            [
                [qa * dt**3 / 3 + qb * dt**5 / 20, qa * dt**2 / 2 + qb * dt**4 / 8, -qb * dt**3 / 6],
                [qa * dt**2 / 2 + qb * dt**4 / 8, qa * dt + qb * dt**3 / 3, -qb * dt**2 / 2],
                [-qb * dt**3 / 6, -qb * dt**2 / 2, qb * dt],
            ]
        )
        return F, Q

    def _apply_oc_transition(self, F: np.ndarray, x_prior: np.ndarray, Q: np.ndarray) -> None:
        """P <- F* P F*^T + Q, with the OC rank-1 change of F if one is pending.

        ``x_prior`` is the state before this prediction (the post-update state).
        """
        if self._oc_pre_update_state is not None:
            # Phi* n- = Phi n+ (minimal rank-1 change); the state itself is
            # propagated with the true Phi.
            n_minus = self.rotation_generator(self._oc_pre_update_state)
            n_plus = self.rotation_generator(x_prior)
            norm2 = float(n_minus @ n_minus)
            if norm2 > 0.0:
                F = F + np.outer(F @ (n_plus - n_minus), n_minus) / norm2
            self._oc_pre_update_state = None
        P = F @ self.P @ F.T + Q
        self.P = 0.5 * (P + P.T)

    def _predict_with_gauss_markov_bias(self, dt: float, u: np.ndarray) -> None:
        """Prediction with bias states z = [beta; gamma]: true relative
        acceleration = u - beta - S gamma, beta constant + random walk, gamma
        first-order Gauss-Markov (decay phi = exp(-dt/tau)).

        Within one step the input u - B z is held (dt << tau); Q integrates
        white noise of intensity q_z through the double integrator, and the
        gamma block uses the exact discrete GM variance sigma^2 (1 - phi^2).
        """
        pos, vel, z = self.x[: self._half], self.x[self._half : 2 * self._half], self.x[2 * self._half :]
        F, Q, B, transition_z = self._gm_transition(dt)
        acc = u - B @ z
        self.x = np.concatenate([pos + dt * vel + 0.5 * dt * dt * acc, vel + dt * acc, transition_z @ z])
        self._apply_oc_transition(F, np.concatenate([pos, vel, z]), Q)

    def _gm_transition(self, dt: float):
        return self._cached(("gm", round(dt, 12)), lambda: self._build_gm_transition(dt))

    def _build_gm_transition(self, dt: float):
        h, g = self._half, self._gm_size
        B = np.hstack([np.eye(h), self._gm_select])  # h x (h + g)
        phi = float(np.exp(-dt / self._gm_tau))
        transition_z = np.diag(np.concatenate([np.ones(h), np.full(g, phi)]))
        eye = np.eye(h)
        zero = np.zeros((h, h))
        F = np.block(
            [
                [eye, dt * eye, -0.5 * dt * dt * B],
                [zero, eye, -dt * B],
                [np.zeros((h + g, h)), np.zeros((h + g, h)), transition_z],
            ]
        )
        coupling_m = np.eye(self._m) + np.ones((self._m, self._m))
        qa = self.cfg.per_drone_acceleration_psd * self._coupling
        qb = np.kron(coupling_m, np.diag(self._bias_walk2))
        coupling_g = np.kron(coupling_m, np.eye(2))
        qg = (2.0 * self._gm_var / self._gm_tau) * coupling_g  # continuous intensity
        qz = np.block([[qb, np.zeros((h, g))], [np.zeros((g, h)), qg]])
        bq = B @ qz
        bqb = bq @ B.T
        qz_discrete = np.block(
            [[qb * dt, np.zeros((h, g))], [np.zeros((g, h)), self._gm_var * (1.0 - phi * phi) * coupling_g]]
        )
        Q = np.block(
            [
                [qa * dt**3 / 3 + bqb * dt**5 / 20, qa * dt**2 / 2 + bqb * dt**4 / 8, -bq * dt**3 / 6],
                [qa * dt**2 / 2 + bqb * dt**4 / 8, qa * dt + bqb * dt**3 / 3, -bq * dt**2 / 2],
                [-bq.T * dt**3 / 6, -bq.T * dt**2 / 2, qz_discrete],
            ]
        )
        return F, Q, B, transition_z

    def rotation_generator(self, x: np.ndarray | None = None) -> np.ndarray:
        """Tangent of a common rotation about the vertical axis at state ``x``.

        Positions and velocities rotate; the relative biases change by
        -Omega (u - beta) so that the held relative accelerations stay
        consistent with the rotated trajectory. Gauss-Markov tilt states
        rotate with the frame (+Omega gamma), which keeps their decay
        consistent; the total bias changes by -Omega (u - beta - gamma).
        """
        x = self.x if x is None else np.asarray(x, dtype=float)
        d = self.spatial_dimension
        h = self._half

        def omega(block: np.ndarray) -> np.ndarray:
            v = block.reshape(self._m, d)
            out = np.zeros_like(v)
            out[:, 0] = -v[:, 1]
            out[:, 1] = v[:, 0]
            return out.ravel()

        parts = [omega(x[:h]), omega(x[h : 2 * h])]
        if self.estimates_bias:
            u = self._relative_input()
            parts.append(-omega(u - x[2 * h : 3 * h]))
        if self._gm_size:
            gamma = x[3 * h :].reshape(self._m, 2)
            parts.append(np.column_stack([-gamma[:, 1], gamma[:, 0]]).ravel())
        return self._mask_inactive(np.concatenate(parts))

    def rotation_angle_row(self) -> np.ndarray | None:
        """Row H with H dx = least-squares common rotation angle [rad] of the
        position error dx (about the vertical axis, around drone 0)."""
        n_p = self.rotation_generator()[: self._half]
        norm2 = float(n_p @ n_p)
        if norm2 <= 0.0:
            return None
        H = np.zeros(self.x.size)
        H[: self._half] = n_p / norm2
        return H

    def rotation_std_deg(self) -> float:
        """Filter's own std of the common rotation angle [deg]."""
        H = self.rotation_angle_row()
        return float("nan") if H is None else float(np.degrees(np.sqrt(max(H @ self.P @ H, 0.0))))

    def cap_rotation_variance(self) -> bool:
        """Safeguard: keep the common-rotation variance at or below the cap.

        Without persistent excitation the rotation about the vertical axis is
        unobservable; its variance grows without bound and (with OC) the
        transition change feeds it into the shape directions. If the angle
        variance s exceeds cap^2, fuse a zero-innovation pseudo-measurement of
        the angle with R = s cap^2 / (s - cap^2), so the posterior variance is
        exactly cap^2. The state does not move (a gauge fix, like a weak heading
        reference saying "the rotation has not changed"), the operation is
        deterministic, and nothing happens while the variance is below the cap.
        Returns True if the cap was applied.
        """
        cap = np.radians(float(self.cfg.rotation_std_cap_deg))
        if cap <= 0.0:
            return False
        H = self.rotation_angle_row()
        if H is None:
            return False
        PHt = self.P @ H
        s = float(H @ PHt)
        cap2 = cap * cap
        if s <= cap2 * (1.0 + 1e-6):  # tolerance: no near-singular R after a cap
            return False
        R = s * cap2 / (s - cap2)
        P = self.P - np.outer(PHt, PHt) / (s + R)
        self.P = 0.5 * (P + P.T)
        self.rotation_cap_activations += 1
        return True

    def retune_tilt(self, std: float, time_constant_s: float) -> None:
        """Change the Gauss-Markov tilt model in flight (std [m/s^2], tau [s]),
        e.g. widen it once the start-up transient has converged. A larger std
        adds the variance difference to the tilt states; a smaller one leaves P."""
        if not self._gm_size:
            raise ValueError("retune_tilt needs the Gauss-Markov tilt states")
        new_var = float(std) ** 2
        if new_var > self._gm_var:
            coupling_g = np.kron(np.eye(self._m) + np.ones((self._m, self._m)), np.eye(2))
            base = 3 * self._half
            self.P[base:, base:] += (new_var - self._gm_var) * coupling_g
        self._gm_var = new_var
        self._gm_tau = float(time_constant_s)
        self._transition_cache = {}

    def inflate_horizontal_bias(self, k: int, std: float) -> None:
        """Add variance std^2 to drone k's horizontal (x/y) bias, e.g. after its
        attitude filter reported a reset (the tilt error jumps). Acts on the
        Gauss-Markov tilt states if present, else on the bias block; drone 0 is
        the reference, so its jump enters every relative state with sign -1."""
        if not self.estimates_bias or std <= 0.0:
            return
        d = self.spatial_dimension
        if self._gm_size:
            base, stride = 3 * self._half, 2
        else:
            base, stride = 2 * self._half, d
        for axis in range(2):
            g = np.zeros(self.P.shape[0])
            if k == 0:
                for j in range(self._m):
                    g[base + j * stride + axis] = -1.0
            else:
                g[base + (k - 1) * stride + axis] = 1.0
            self.P += float(std) ** 2 * np.outer(g, g)

    def bias_of(self, k: int) -> np.ndarray:
        """Estimated total accelerometer bias b_k - b_0 (IMU part + Gauss-Markov
        tilt part; zeros without bias states)."""
        if k == 0 or not self.estimates_bias:
            return np.zeros(self.spatial_dimension)
        d = self.spatial_dimension
        return self.total_bias()[(k - 1) * d : k * d].copy()

    def _total_bias_map(self) -> np.ndarray:
        """Matrix T with T x = stacked total relative biases (length _half)."""
        h = self._half
        T = np.zeros((h, self.x.size))
        T[:, 2 * h : 3 * h] = np.eye(h)
        if self._gm_size:
            T[:, 3 * h :] = self._gm_select
        return T

    def total_bias(self) -> np.ndarray:
        """Stacked total relative biases b_k - b_0, k = 1..N-1."""
        if not self.estimates_bias:
            return np.zeros(self._half)
        return self._total_bias_map() @ self.x

    def total_bias_covariance(self) -> np.ndarray:
        """Covariance of ``total_bias()``."""
        T = self._total_bias_map()
        return T @ self.P @ T.T

    @property
    def has_tilt_states(self) -> bool:
        """True if the filter carries Gauss-Markov tilt states."""
        return self._gm_size > 0

    def tilt_of(self, k: int) -> np.ndarray:
        """Estimated relative tilt acceleration gamma_k - gamma_0 (x/y) [m/s^2]."""
        if k == 0 or not self._gm_size:
            return np.zeros(2)
        start = 3 * self._half + 2 * (k - 1)
        return self.x[start : start + 2].copy()

    def tilt_feedforward(self, k: int, reference: str = "drone1") -> np.ndarray:
        """Horizontal acceleration to ADD to drone ``k``'s command (x/y).

        The physical disturbance of drone k is -gamma_k; adding the estimate
        removes everything except a part common to all drones: -gamma_0 for
        ``reference='drone1'`` (gamma_k - gamma_0 added), -mean_j gamma_j for
        ``reference='mean'`` (the mean over all drones of the estimated
        relative tilts is removed first). Both give the same pairwise
        differences, so the same shape correction.
        """
        if not self._gm_size:
            raise ValueError("tilt feedforward needs the Gauss-Markov tilt states")
        own = self.tilt_of(k)
        if reference == "drone1":
            return own
        if reference == "mean":
            mean = self.x[3 * self._half :].reshape(self._m, 2).sum(axis=0) / self.n_points
            return own - mean
        raise ValueError(f"unknown tilt feedforward reference {reference!r}")

    def set_acceleration(self, k: int, acceleration: np.ndarray) -> None:
        """Hold drone ``k``'s acceleration sample from now on."""
        value = np.asarray(acceleration, dtype=float)[: self.spatial_dimension]
        if value.shape != (self.spatial_dimension,):
            raise ValueError("acceleration must cover the active axes")
        self.accelerations[int(k)] = value

    # -- updates ---------------------------------------------------------------
    def _scalar_update(self, H: np.ndarray, innovation: float, variance: float) -> tuple[float, float]:
        """Joseph-equivalent scalar update; returns (innovation, S)."""
        PHt = self.P @ H
        S = float(H @ PHt) + float(variance)
        K = PHt / S
        self.x = self.x + K * innovation
        P = self.P - np.outer(PHt, PHt) / S
        self.P = 0.5 * (P + P.T)
        return float(innovation), S

    def update_range(self, a: int, b: int, measured_distance: float) -> tuple[float, float] | None:
        """Fuse one range ``|p_b - p_a|``. Returns (innovation, S) or None if skipped."""
        self._check_pair(a, b)
        measured = float(measured_distance)
        if not np.isfinite(measured):
            return None
        r = self.position_of(b) - self.position_of(a)
        dist = float(np.linalg.norm(r))
        if dist <= float(self.cfg.min_range_for_update):
            return None
        u = r / dist
        H = np.zeros(self.x.size)
        if b != 0:
            H[self._pos_slice(b)] += u
        if a != 0:
            H[self._pos_slice(a)] -= u
        n = self._oc_batch_generator
        if n is not None:
            # OC: no information along the batch's pre-update rotation.
            H = H - (float(H @ n) / float(n @ n)) * n
        return self._scalar_update(H, measured - dist, float(self.cfg.measurement_range_std) ** 2)

    def update_barometers(self, altitudes: Mapping[int, float]) -> list[tuple[float, float]]:
        """Fuse one set of barometer altitudes (3-D only).

        The differences ``h_k - h_ref`` (ref = lowest index present) share the
        reference barometer's noise, ``R = s^2 (I + 1 1^T)``; they are whitened
        with its Cholesky factor and fused as sequential scalar updates.
        """
        if self.spatial_dimension != 3:
            return []
        drones = sorted(int(k) for k, h in altitudes.items() if np.isfinite(float(h)))
        if len(drones) < 2:
            return []
        ref, others = drones[0], drones[1:]
        m = len(others)
        # Floor keeps the whitening factor defined for a noise-free config.
        sigma2 = max(float(self.cfg.barometer_noise_std), 1e-4) ** 2
        y = np.asarray([float(altitudes[k]) - float(altitudes[ref]) for k in others])
        H = np.zeros((m, self.x.size))
        for row, k in enumerate(others):
            H[row, self._pos_slice(k).start + 2] += 1.0
            if ref != 0:
                H[row, self._pos_slice(ref).start + 2] -= 1.0
        L = np.linalg.cholesky(sigma2 * (np.eye(m) + np.ones((m, m))))
        y_w = np.linalg.solve(L, y)
        H_w = np.linalg.solve(L, H)
        out = []
        for row in range(m):
            out.append(self._scalar_update(H_w[row], float(y_w[row] - H_w[row] @ self.x), 1.0))
        return out

    # -- one broadcast batch -----------------------------------------------------
    def apply_broadcast(
        self,
        timestamp: float,
        *,
        accelerations: Mapping[int, np.ndarray] | None = None,
        ranges: Mapping[PairKey, float] | None = None,
        barometers: Mapping[int, float] | None = None,
    ) -> SwarmFeedResult:
        """Process one batch of shared data in a fixed, deterministic order.

        Propagate to ``timestamp`` with the previously held accelerations, then
        hold the new samples, then fuse ranges (sorted by pair) and barometers.
        """
        accelerations = accelerations or {}
        if self.cfg.acceleration_sample_covers_elapsed_interval:
            # The sample describes the interval that ends now: hold it first.
            for k in sorted(accelerations):
                self.set_acceleration(k, accelerations[k])
            self.predict_to(timestamp)
        else:
            self.predict_to(timestamp)
            for k in sorted(accelerations):
                self.set_acceleration(k, accelerations[k])
        self.cap_rotation_variance()
        x_before = self.x.copy()
        if self.observability_constrained:
            generator = self.rotation_generator()
            self._oc_batch_generator = generator if float(generator @ generator) > 0.0 else None
        try:
            fused: list[PairKey] = []
            for a, b in sorted(ranges or {}):
                if self.update_range(a, b, ranges[(a, b)]) is not None:
                    fused.append((a, b))
            baro = {} if barometers is None else dict(barometers)
            baro_used = frozenset(baro) if self.update_barometers(baro) else frozenset()
        finally:
            self._oc_batch_generator = None
        if (
            self.observability_constrained
            and self.cfg.observability_constrained_transition
            and (fused or baro_used)
            and self._oc_pre_update_state is None
        ):
            # Keep the earliest pre-update state until a prediction consumes it.
            self._oc_pre_update_state = x_before
        return SwarmFeedResult(
            acceleration_drones=frozenset(int(k) for k in accelerations),
            range_pairs=frozenset(fused),
            barometer_drones=baro_used,
        )

    # -- diagnostics -------------------------------------------------------------
    def true_state_vector(self, positions: np.ndarray, velocities: np.ndarray) -> np.ndarray:
        """True state in this filter's layout (for NEES)."""
        d = self.spatial_dimension
        p = np.asarray(positions, dtype=float)[:, :d]
        v = np.asarray(velocities, dtype=float)[:, :d]
        return np.concatenate([(p[1:] - p[0]).ravel(), (v[1:] - v[0]).ravel()])

    def nees(self, positions: np.ndarray, velocities: np.ndarray) -> float:
        """NEES of the position/velocity part (dof = 2 * (N-1) * d).

        With bias states this uses the marginal position/velocity covariance,
        so the number stays comparable to the filter without biases.
        """
        n = 2 * self._half
        e = self.x[:n] - self.true_state_vector(positions, velocities)
        return float(e @ np.linalg.solve(self.P[:n, :n], e))


def build_replicated_swarm_ekfs(
    copies: int,
    *,
    initial_positions: np.ndarray,
    spatial_dimension: int,
    cfg: SwarmEKFConfig,
    initial_velocities: np.ndarray | None = None,
) -> list[SwarmEKF]:
    """One identical filter copy per drone."""
    base = SwarmEKF(
        initial_positions=initial_positions,
        initial_velocities=initial_velocities,
        spatial_dimension=spatial_dimension,
        cfg=cfg,
    )
    return [base.copy() for _ in range(int(copies))]


def broadcast_from_measurements(
    measurements_by_point: Sequence[object],
    spatial_dimension: int,
) -> tuple[dict[int, np.ndarray], dict[PairKey, float], dict[int, float]]:
    """Shared broadcast values for one step.

    Each drone contributes its OWN accelerometer and barometer sample; a range
    (a, b) is the one measured by the initiator ``a`` (lower index). Every copy
    receives these exact values.
    """
    accelerations: dict[int, np.ndarray] = {}
    ranges: dict[PairKey, float] = {}
    barometers: dict[int, float] = {}
    for k, measurements in enumerate(measurements_by_point):
        for sample in measurements.acceleration_measurements:
            if sample.measurement_id.source_index == k:
                accelerations[k] = np.asarray(sample.value, dtype=float)[:spatial_dimension].copy()
        for sample in measurements.range_measurements:
            a, b = int(sample.measurement_id.source_index), int(sample.measurement_id.target_index)
            ranges[(min(a, b), max(a, b))] = float(sample.value)
        if spatial_dimension == 3:
            for sample in measurements.barometer_measurements:
                if sample.measurement_id.source_index == k:
                    barometers[k] = float(sample.value)
    return accelerations, ranges, barometers
