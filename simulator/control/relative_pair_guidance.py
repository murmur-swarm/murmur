"""Relative-pair guidance helpers for point-runtime simulations."""

from __future__ import annotations

import ctypes
from dataclasses import dataclass, field

import numpy as np

from simulator.config import GuidanceBackend, GuidanceRuntimeBackend
from simulator.estimation.relative_range_ekf import RelativeRangeEKF
from simulator.native.relative_pair_guidance_native import (
    CRelativePairGuidancePairInput,
    MEASUREMENT_ACCELERATION,
    MEASUREMENT_BAROMETER,
    MEASUREMENT_RANGE,
    NativeRelativePairGuidanceRuntime,
    STATUS_INVALID_ARGUMENT,
    STATUS_INVALID_PAIR_DATA,
    STATUS_OK,
    STATUS_UNUSABLE_DIRECTION,
    load_guidance_library,
)
from simulator.native.relative_range_ekf_native import CRelativeRangeEKFEstimate

_GUIDANCE_EPS = 1e-9
# Used only by the native (firmware) guidance paths, which still run the
# legacy velocity-tracking law. The Python law never reads absolute velocity.
USE_POINT_VELOCITY_FOR_GUIDANCE = True

PairKey = tuple[int, int]
# Per-pair integrator state in the canonical (a, b) frame:
# [integral of the range error e_ab, integral of the height error e_h,ab] [m s].
PairIntegralState = dict[PairKey, np.ndarray]


@dataclass(frozen=True, slots=True)
class CollisionAvoidanceParams:
    """Pairwise repulsion (paper Sec. "Collision Avoidance", review item R16).

    Force magnitude along the pair direction, pushing the drones apart:
        f(d) = gain (d_s - d)(d_s + d - 2 d_min) / (d - d_min)^2   for d_min < d < d_s,
    0 for d >= d_s and ``max_acceleration`` for d <= d_min (and as a cap).
    f = -psi'(d) with psi(d) = gain (d_s - d)^2 / (d - d_min), so the term is
    the gradient of a pair potential: equal and opposite, it enters the
    Lyapunov function of the formation law. d is the estimated distance minus
    ``uncertainty_sigmas`` times its standard deviation. Independently of the
    estimate, a fresh raw range below ``emergency_distance`` applies the cap.
    """

    min_distance: float
    safety_distance: float
    gain: float
    uncertainty_sigmas: float
    emergency_distance: float
    max_acceleration: float
    # Radial damping inside d_s [1/s]: c * w(d) * (closing speed) along the pair
    # direction, equal and opposite (dissipative, so it keeps the Lyapunov
    # argument), with w(d) = clip((d_s - d) / (d_s - d_min), 0, 1).
    damping: float = 0.0
    # "barrier": the potential above (unbounded slope at d_min, capped);
    # "linear": f = max_acceleration * w(d), stiffness max_acceleration / (d_s - d_min)
    # everywhere -- bounded, so it can be matched to the control loop's bandwidth.
    profile: str = "barrier"
    # Emergency fallback: acceleration applied when a fresh RAW range of the
    # pair is below ``emergency_distance``, independent of the estimate. It is
    # separate from (and larger than) the barrier cap: the barrier must stay
    # soft for loop stability, the emergency push is a rare last resort.
    # None = use max_acceleration.
    emergency_acceleration: float | None = None
    # Upper bound on the uncertainty margin [m]; 0 = none (legacy). With an
    # unconverged estimate (std ~ 1 m at start) the margin can exceed the
    # spacing and the barrier then pushes every pair apart.
    max_uncertainty_margin: float = 0.0
    # Sideways ("pass on the right") term for head-on encounters [m/s^2]:
    # inside d_s and only while the pair closes in, a = tangential * w(d) *
    # min(1, closing speed / tangential_speed) along the horizontal normal of
    # the pair direction, with opposite signs at the endpoints (the pair turns
    # about its midpoint and the drones pass each other instead of stopping
    # nose to nose). Zero for pairs that hold their distance, so tight
    # formations are not twisted. 0 = off.
    tangential: float = 0.0
    tangential_speed: float = 0.5
    # Share the avoidance among simultaneous conflicts: barrier, damping and
    # sideways terms of pair (a, b) are divided by max(n_a, n_b), the number of
    # drones inside d_s of a and of b (from the drone's own estimate of the
    # whole swarm, so both endpoints compute the same factor when their copies
    # agree). A drone squeezed between two neighbours then feels the stiffness
    # of one pair, which keeps the loop stable, while a lone pair (a swap) gets
    # the full push. The emergency push is never scaled.
    share_among_neighbours: bool = False
    # Braking condition (approach-speed limit, step 3 of the zero-collision
    # plan): the closing speed c of every pair must allow the pair to stop
    # before d_min with relative deceleration ``braking_deceleration`` after a
    # latency ``braking_latency_s`` (estimate age + control period):
    #     c <= c_max(g) = -a tau + sqrt((a tau)^2 + 2 a g),  g = d - margin - d_min.
    # Above it each endpoint gets an equal and opposite push
    # min(braking_gain * (c - c_max) / 2, braking_max_acceleration) along the
    # pair, independent of d_s (it acts as early as the speed requires) and
    # never shared or scaled. Dissipative: it only removes closing speed.
    # 0 = off.
    braking_deceleration: float = 0.0
    braking_latency_s: float = 0.0
    braking_gain: float = 4.0
    braking_max_acceleration: float = 3.0
    # Priority of the braking condition over the formation law: while a pair
    # violates the braking condition, the component of the drone's formation
    # command that points towards the other drone is removed (projection), so
    # the formation law cannot push into the conflict however many pairs pull
    # (its pull grows with N, the avoidance push is capped). Steady tight
    # formations (no closing speed) are unaffected.
    braking_priority: bool = False

    def allowed_closing_speed(self, gap: float) -> float:
        """Largest closing speed [m/s] from which the pair still stops within ``gap``."""
        a = self.braking_deceleration
        if a <= 0.0:
            return float("inf")
        reach = a * self.braking_latency_s
        return float(-reach + np.sqrt(reach * reach + 2.0 * a * max(gap, 0.0)))

    def braking_push(self, distance: float, margin: float, closing_speed: float) -> float:
        """Per-endpoint braking acceleration [m/s^2] for a pair closing at ``closing_speed``."""
        if self.braking_deceleration <= 0.0 or closing_speed <= 0.0:
            return 0.0
        excess = closing_speed - self.allowed_closing_speed(distance - margin - self.min_distance)
        if excess <= 0.0:
            return 0.0
        return float(min(0.5 * self.braking_gain * excess, self.braking_max_acceleration))

    @property
    def emergency_push(self) -> float:
        return self.max_acceleration if self.emergency_acceleration is None else self.emergency_acceleration
    # Hold the pair's integrators while the pair is inside d_s, so integral
    # action cannot wind up against the repulsion.
    freeze_integral: bool = False

    def weight(self, distance: float) -> float:
        span = self.safety_distance - self.min_distance
        return float(np.clip((self.safety_distance - distance) / span, 0.0, 1.0))

    def force(self, distance: float) -> float:
        d_min, d_s = self.min_distance, self.safety_distance
        if distance >= d_s:
            return 0.0
        if self.profile == "linear":
            return self.max_acceleration * self.weight(distance)
        if distance <= d_min:
            return self.max_acceleration
        value = self.gain * (d_s - distance) * (d_s + distance - 2.0 * d_min) / (distance - d_min) ** 2
        return min(value, self.max_acceleration)


@dataclass(slots=True)
class LocalPairGuidanceInput:
    point_index: int
    dimension: int
    speed_coef: float
    current_velocity: np.ndarray
    dt: float
    desired_distances: np.ndarray
    ekf_filters: dict[tuple[int, int], RelativeRangeEKF]
    ekf_ready_by_pair: dict[tuple[int, int], bool]
    spatial_dimension: int = 2
    ekf_acceleration_ready_by_pair: dict[tuple[int, int], bool] | None = None
    ekf_range_ready_by_pair: dict[tuple[int, int], bool] | None = None
    ekf_barometer_ready_by_pair: dict[tuple[int, int], bool] | None = None
    communication_enabled: np.ndarray | None = None
    pair_weights: dict[tuple[int, int], float] | None = None
    desired_relative_altitudes: np.ndarray | None = None
    relative_altitude_weight: float = 1.0
    position_gain: float = 1.0
    velocity_gain: float = 1.0
    # Integral action (k_i, 0 = off): per-pair integrators owned by the
    # controller, advanced by ``control_interval_s`` per call; anti-windup =
    # integrate only while |e| <= ``integral_error_band_m`` and clamp
    # k_i |I| <= ``integral_limit`` (same units as k_p e).
    integral_gain: float = 0.0
    integral_state: PairIntegralState | None = None
    control_interval_s: float = 0.1
    integral_error_band_m: float = 1.0
    integral_limit: float = 1.0
    # Diagnostic oracle: canonical true (r_ab, v_ab) = (p_b - p_a, v_b - v_a)
    # per pair key (a, b). When set, replaces the EKF estimates and readiness.
    oracle_relative_states: dict[PairKey, tuple[np.ndarray, np.ndarray]] | None = None
    # Collision avoidance (None = off) and the latest fresh raw range per pair
    # as received by this point (emergency fallback).
    collision_avoidance: CollisionAvoidanceParams | None = None
    raw_ranges: dict[PairKey, float] | None = None
    # Per drone: number of other drones inside the safety distance, from this
    # drone's estimate (None = no sharing; see CollisionAvoidanceParams).
    close_counts: np.ndarray | None = None
    # Bound on the norm of the formation part of the command [m/s^2] (0 = none).
    # The formation pull is a sum over N - 1 pairs, so it grows with N, while
    # every avoidance term is capped; bounding it below the avoidance authority
    # keeps the safety terms dominant in a conflict (N = 12 swaps chattered
    # head-on at 10-16 m/s^2 and collided without it).
    formation_max_acceleration: float = 0.0
    # Saturation of the range and height errors in the formation law [m]
    # (0 = none): k_p * clip(e, -e_max, e_max). Unlike the per-drone bound
    # above it keeps every pair term equal and opposite (the bound on the sum
    # does not: in S4b it let a 6-drone shrink run away as a whole), and it
    # limits the pull of a large target change (swaps) pair by pair.
    formation_error_saturation_m: float = 0.0
    # Lost-link behaviour: pairs without a fresh range at this drone for the
    # lost-link timeout. A stale pair keeps only its velocity-alignment term
    # (no range/height/integral term: its position estimate is dead-reckoned),
    # plus collision avoidance and braking. A drone whose pairs are all stale
    # (its own radio is out) thus holds its velocity relative to the swarm.
    stale_pairs: frozenset | None = None
    # False: use the current estimate of every pair even if no new range was
    # fused for it since the last call (swarm EKF: the copy always holds a
    # predicted estimate of the whole formation). True (legacy, per-pair
    # filters): every pair must be refreshed, otherwise the call is refused.
    require_fresh_pairs: bool = True


@dataclass(slots=True)
class RelativePairController:
    backend: GuidanceBackend = GuidanceBackend.PYTHON
    runtime_backend: GuidanceRuntimeBackend = GuidanceRuntimeBackend.PYTHON
    # Pair integrators of this point's guidance law (Python law only).
    integral_state: PairIntegralState = field(default_factory=dict)
    _native_runtime: NativeRelativePairGuidanceRuntime | None = field(
        default=None,
        init=False,
        repr=False,
    )

    def step(self, guidance_input: LocalPairGuidanceInput) -> np.ndarray:
        _validate_speed_coef(guidance_input.speed_coef)
        _validate_relative_altitude_weight(
            guidance_input.relative_altitude_weight
        )
        if self.runtime_backend is GuidanceRuntimeBackend.C:
            if self.backend is not GuidanceBackend.C:
                raise ValueError(
                    "native guidance runtime requires the C guidance backend"
                )
            return self._step_with_native_runtime(guidance_input)
        if self.backend is GuidanceBackend.C:
            return _calculate_native_desired_acceleration(guidance_input)
        if self.backend is not GuidanceBackend.PYTHON:
            raise ValueError(f"Unsupported guidance backend: {self.backend}")
        if not _active_guidance_pair_keys(guidance_input):
            # Failsafe only (no peers -> hold): the formation law itself
            # never uses the point's own absolute velocity.
            return _stopping_acceleration(guidance_input)
        return calculate_relative_pair_acceleration(guidance_input)

    @property
    def uses_native_runtime(self) -> bool:
        return self.runtime_backend is GuidanceRuntimeBackend.C

    def initialize_native_runtime(
        self,
        *,
        point_index: int,
        point_count: int,
        spatial_dimension: int = 2,
        desired_distances: np.ndarray,
        desired_relative_altitudes: np.ndarray | None = None,
        communication_enabled: np.ndarray,
    ) -> None:
        if not self.uses_native_runtime:
            return
        self._native_runtime = NativeRelativePairGuidanceRuntime(
            local_point_index=point_index,
            point_count=point_count,
            spatial_dimension=spatial_dimension,
        )
        self.configure_native_runtime(
            desired_distances,
            desired_relative_altitudes,
        )
        self.set_native_runtime_communication(communication_enabled)

    def configure_native_runtime(
        self,
        desired_distances: np.ndarray,
        desired_relative_altitudes: np.ndarray | None = None,
    ) -> None:
        runtime = self._require_native_runtime()
        runtime.configure_targets(
            np.asarray(desired_distances, dtype=float),
            None
            if desired_relative_altitudes is None
            else np.asarray(desired_relative_altitudes, dtype=float),
        )

    def set_native_runtime_communication(
        self,
        communication_enabled: np.ndarray,
    ) -> None:
        runtime = self._require_native_runtime()
        runtime.set_communication_enabled(
            np.asarray(communication_enabled, dtype=bool)
        )

    def publish_native_runtime_estimate(
        self,
        pair_key: tuple[int, int],
        pair_filter: RelativeRangeEKF,
        *,
        measurement_kind: str,
    ) -> None:
        runtime = self._require_native_runtime()
        if measurement_kind == "acceleration":
            measurement_flags = MEASUREMENT_ACCELERATION
        elif measurement_kind == "range":
            measurement_flags = MEASUREMENT_RANGE
        elif measurement_kind == "barometer":
            measurement_flags = MEASUREMENT_BAROMETER
        else:
            raise ValueError(
                f"Unsupported EKF readiness kind: {measurement_kind}"
            )
        native_filter = pair_filter.native_filter_handle
        if native_filter is None:
            runtime.publish_estimate(
                pair_key,
                pair_filter.estimate,
                measurement_flags=measurement_flags,
            )
        else:
            runtime.publish_filter_estimate(
                pair_key,
                native_filter,
                measurement_flags=measurement_flags,
            )

    def native_runtime_is_ready(self) -> bool:
        return self._require_native_runtime().is_ready()

    def clear_native_runtime_pair_readiness(
        self,
        pair_key: tuple[int, int],
    ) -> None:
        """Clear every measurement readiness flag for one native-runtime pair."""
        self._require_native_runtime().clear_peer_readiness(
            pair_key,
            measurement_flags=(
                MEASUREMENT_ACCELERATION | MEASUREMENT_RANGE | MEASUREMENT_BAROMETER
            ),
        )

    def sync_native_runtime_readiness_maps(
        self,
        *,
        ekf_ready_by_pair: dict[tuple[int, int], bool],
        ekf_acceleration_ready_by_pair: dict[tuple[int, int], bool],
        ekf_range_ready_by_pair: dict[tuple[int, int], bool],
        ekf_barometer_ready_by_pair: dict[tuple[int, int], bool],
    ) -> None:
        snapshot = self._require_native_runtime().readiness_snapshot()
        for pair_key, readiness in snapshot.items():
            if len(readiness) == 3:
                acceleration_ready, range_ready, combined_ready = readiness
                barometer_ready = False
            else:
                acceleration_ready, range_ready, barometer_ready, combined_ready = readiness
            ekf_acceleration_ready_by_pair[pair_key] = acceleration_ready
            ekf_range_ready_by_pair[pair_key] = range_ready
            ekf_barometer_ready_by_pair[pair_key] = barometer_ready
            ekf_ready_by_pair[pair_key] = combined_ready

    def _step_with_native_runtime(
        self,
        guidance_input: LocalPairGuidanceInput,
    ) -> np.ndarray:
        runtime = self._require_native_runtime()
        runtime.set_pair_weights(guidance_input.pair_weights)
        dimension = int(guidance_input.dimension)
        if dimension != 3:
            raise ValueError(
                "native guidance requires three-dimensional motion vectors"
            )
        if USE_POINT_VELOCITY_FOR_GUIDANCE:
            current_velocity = np.asarray(
                guidance_input.current_velocity,
                dtype=float,
            )
        else:
            active_estimates = runtime.active_pair_estimates()
            if not active_estimates:
                current_velocity = np.asarray(
                    guidance_input.current_velocity,
                    dtype=float,
                )
            else:
                relative_velocities = np.asarray(
                    [
                        sign
                        * np.asarray(
                            estimate.relative_velocity[: runtime.spatial_dimension],
                            dtype=float,
                        )
                        for sign, estimate in active_estimates
                    ],
                    dtype=float,
                )
                current_velocity = np.zeros(3, dtype=float)
                current_velocity[: runtime.spatial_dimension] = np.mean(
                    relative_velocities,
                    axis=0,
                )

        desired_acceleration = runtime.compute(
            control_dt=float(guidance_input.dt),
            speed_coef=float(guidance_input.speed_coef),
            relative_altitude_weight=float(
                guidance_input.relative_altitude_weight
            ),
            current_velocity=current_velocity,
        )
        return np.asarray(desired_acceleration, dtype=float)

    def _require_native_runtime(
        self,
    ) -> NativeRelativePairGuidanceRuntime:
        if self._native_runtime is None:
            raise RuntimeError("Native guidance runtime is not initialized")
        return self._native_runtime


def _iter_guidance_pairs(
    guidance_input: LocalPairGuidanceInput,
) -> tuple[
    int,
    int,
    list[tuple[tuple[int, int], float, float, float, np.ndarray, np.ndarray]],
]:
    """Validate local guidance inputs and return the usable EKF pair data."""

    point_index = int(guidance_input.point_index)
    dimension = int(guidance_input.dimension)
    spatial_dimension = int(guidance_input.spatial_dimension)
    ekf_filters = guidance_input.ekf_filters
    ekf_ready_by_pair = guidance_input.ekf_ready_by_pair

    if dimension < 2:
        raise ValueError("points must use motion vectors with at least x/y coordinates")
    if spatial_dimension not in (2, 3) or spatial_dimension > dimension:
        raise ValueError("spatial_dimension must be 2 or 3 and fit the motion vector")

    desired_distances = np.asarray(guidance_input.desired_distances, dtype=float)
    if desired_distances.ndim != 1:
        raise ValueError("Point.desired_distances must be a 1D vector with one entry per point")
    n_points = desired_distances.shape[0]
    desired_relative_altitudes = (
        np.zeros(n_points, dtype=float)
        if guidance_input.desired_relative_altitudes is None
        else np.asarray(guidance_input.desired_relative_altitudes, dtype=float)
    )
    if desired_relative_altitudes.shape != (n_points,):
        raise ValueError(
            "desired_relative_altitudes must contain one entry per point"
        )
    if not np.all(np.isfinite(desired_relative_altitudes)):
        raise ValueError("desired_relative_altitudes must be finite")
    _validate_relative_altitude_weight(guidance_input.relative_altitude_weight)
    if point_index >= n_points:
        raise ValueError("point_index must reference an existing point")
    if n_points < 2:
        raise ValueError("guidance requires at least two points")

    current_velocity = np.asarray(guidance_input.current_velocity, dtype=float)
    if current_velocity.shape != (dimension,):
        raise ValueError("current_velocity must match point motion-vector shape")
    if not np.all(np.isfinite(current_velocity)):
        raise ValueError("current_velocity must contain only finite values")

    dt = float(guidance_input.dt)
    if not np.isfinite(dt) or dt <= 0.0:
        raise ValueError("dt must be finite and > 0")

    pair_data: list[
        tuple[tuple[int, int], float, float, float, np.ndarray, np.ndarray]
    ] = []
    for pair_key in _active_guidance_pair_keys(guidance_input):
        other_idx = pair_key[1] if pair_key[0] == point_index else pair_key[0]
        desired_ij = float(desired_distances[other_idx])
        if not np.isfinite(desired_ij):
            raise ValueError(
                f"desired distance for active pair {pair_key} must be finite"
            )
        orientation = 1.0 if pair_key[0] == point_index else -1.0
        desired_relative_altitude_ij = (
            0.0
            if spatial_dimension == 2
            else orientation * float(desired_relative_altitudes[other_idx])
        )
        weight = (
            1.0
            if guidance_input.pair_weights is None
            else float(guidance_input.pair_weights.get(pair_key, 1.0))
        )
        if not np.isfinite(weight) or weight <= 0.0 or weight > 1.0:
            raise ValueError(
                f"guidance weight for pair {pair_key} must be in (0, 1]"
            )
        if guidance_input.oracle_relative_states is not None:
            relative_position, relative_velocity = _oracle_pair_state(
                guidance_input.oracle_relative_states,
                pair_key,
                spatial_dimension,
            )
            pair_data.append(
                (
                    pair_key,
                    desired_ij,
                    desired_relative_altitude_ij,
                    weight,
                    relative_position,
                    relative_velocity,
                )
            )
            continue
        pair_filter = ekf_filters.get(pair_key)
        if pair_filter is None:
            raise RuntimeError(f"Missing EKF filter for pair {pair_key}")
        if pair_key not in ekf_ready_by_pair:
            raise RuntimeError(f"Missing readiness entry for pair {pair_key}")
        if guidance_input.require_fresh_pairs and not bool(ekf_ready_by_pair[pair_key]):
            raise RuntimeError(f"EKF filter for pair {pair_key} is not ready")

        estimate = pair_filter.estimate
        d_hat = float(estimate.estimated_distance)
        if (not np.isfinite(d_hat)) or d_hat <= float(pair_filter.cfg.min_range_for_update):
            raise RuntimeError(f"EKF filter for pair {pair_key} produced an unusable estimated distance")

        relative_position = np.asarray(estimate.relative_position, dtype=float)
        if relative_position.shape != (spatial_dimension,) or not np.all(np.isfinite(relative_position)):
            raise RuntimeError(f"EKF filter for pair {pair_key} produced an invalid relative position estimate")
        relative_velocity = np.asarray(estimate.relative_velocity, dtype=float)
        if relative_velocity.shape != (spatial_dimension,) or not np.all(np.isfinite(relative_velocity)):
            raise RuntimeError(f"EKF filter for pair {pair_key} produced an invalid relative velocity estimate")

        pair_data.append(
            (
                pair_key,
                desired_ij,
                desired_relative_altitude_ij,
                weight,
                relative_position,
                relative_velocity,
            )
        )

    return dimension, spatial_dimension, pair_data


def _oracle_pair_state(
    oracle_relative_states: dict[PairKey, tuple[np.ndarray, np.ndarray]],
    pair_key: PairKey,
    spatial_dimension: int,
) -> tuple[np.ndarray, np.ndarray]:
    state = oracle_relative_states.get(pair_key)
    if state is None:
        raise RuntimeError(f"Missing oracle relative state for pair {pair_key}")
    relative_position = np.asarray(state[0], dtype=float)[:spatial_dimension]
    relative_velocity = np.asarray(state[1], dtype=float)[:spatial_dimension]
    if relative_position.shape != (spatial_dimension,) or not np.all(
        np.isfinite(relative_position)
    ):
        raise RuntimeError(f"Invalid oracle relative position for pair {pair_key}")
    if relative_velocity.shape != (spatial_dimension,) or not np.all(
        np.isfinite(relative_velocity)
    ):
        raise RuntimeError(f"Invalid oracle relative velocity for pair {pair_key}")
    if float(np.linalg.norm(relative_position)) <= _GUIDANCE_EPS:
        raise RuntimeError(f"Oracle pair {pair_key} has coincident points")
    return relative_position, relative_velocity


def _active_guidance_pair_keys(
    guidance_input: LocalPairGuidanceInput,
) -> tuple[tuple[int, int], ...]:
    """Return pair keys whose two endpoints currently communicate."""
    desired_distances = np.asarray(guidance_input.desired_distances, dtype=float)
    if desired_distances.ndim != 1:
        raise ValueError("Point.desired_distances must be a 1D vector with one entry per point")
    n_points = int(desired_distances.shape[0])
    point_index = int(guidance_input.point_index)
    if point_index < 0 or point_index >= n_points:
        raise ValueError("point_index must reference an existing point")
    if n_points < 2:
        raise ValueError("guidance requires at least two points")

    if guidance_input.communication_enabled is None:
        communication_enabled = np.ones(n_points, dtype=bool)
    else:
        communication_enabled = np.asarray(
            guidance_input.communication_enabled,
            dtype=bool,
        )
        if communication_enabled.shape != (n_points,):
            raise ValueError("communication_enabled must have shape (n_points,)")

    if not bool(communication_enabled[point_index]):
        return ()
    return tuple(
        (min(point_index, other_idx), max(point_index, other_idx))
        for other_idx in range(n_points)
        if other_idx != point_index and bool(communication_enabled[other_idx])
    )


def _stopping_acceleration(
    guidance_input: LocalPairGuidanceInput,
) -> np.ndarray:
    """Return the acceleration that requests zero velocity."""
    dimension = int(guidance_input.dimension)
    current_velocity = np.asarray(guidance_input.current_velocity, dtype=float)
    if current_velocity.shape != (dimension,):
        raise ValueError("current_velocity must match point motion-vector shape")
    dt = float(guidance_input.dt)
    if not np.isfinite(dt) or dt <= 0.0:
        raise ValueError("dt must be finite and > 0")
    return -current_velocity / dt


def _validate_speed_coef(speed_coef: float) -> float:
    validated_speed_coef = float(speed_coef)
    if not np.isfinite(validated_speed_coef):
        raise ValueError("speed_coef must be finite")
    return validated_speed_coef


def _validate_relative_altitude_weight(relative_altitude_weight: float) -> float:
    validated_weight = float(relative_altitude_weight)
    if not np.isfinite(validated_weight) or validated_weight < 0.0:
        raise ValueError("relative_altitude_weight must be finite and >= 0")
    return validated_weight


def calculate_relative_pair_acceleration(
    guidance_input: LocalPairGuidanceInput,
) -> np.ndarray:
    """Return the desired acceleration of one point from relative states only.

    a_i = sum_j w_ij * s * ((k_p e_ij + k_i I_ij) r_ij/|r_ij|
                            + lambda (k_p e_h,ij + k_i I_h,ij) e_z + k_v v_ij)

    with r_ij = p_j - p_i, v_ij = v_j - v_i, e_ij = |r_ij| - d*_ij and
    e_h,ij = r_ij,z - h*_ij. Each pair term is computed once in the pair's
    canonical orientation (a, b) = sorted(i, j) and applied with sign +1 at
    a and -1 at b, so both endpoints receive exactly opposite commands
    (given equal w_ab and shared estimates). The point's own absolute
    velocity is not used.

    Integral action (k_i > 0): I_ab and I_h,ab integrate e_ab and e_h,ab in
    the canonical frame, once per call (``control_interval_s``), in the
    controller-owned ``integral_state``. Both endpoints integrate the same
    error from identical estimates, so the integral terms are also exactly
    opposite. Anti-windup: no integration while |e| > the error band, and
    k_i |I| is clamped to ``integral_limit``.
    """

    speed_coef = _validate_speed_coef(guidance_input.speed_coef)
    position_gain = _validate_gain(guidance_input.position_gain, "position_gain")
    velocity_gain = _validate_gain(guidance_input.velocity_gain, "velocity_gain")
    relative_altitude_weight = _validate_relative_altitude_weight(
        guidance_input.relative_altitude_weight
    )
    integral_gain = _validate_gain(guidance_input.integral_gain, "integral_gain")
    integral_state = guidance_input.integral_state if integral_gain > 0.0 else None
    point_index = int(guidance_input.point_index)
    dimension, spatial_dimension, pair_data = _iter_guidance_pairs(guidance_input)

    spatial_acceleration = np.zeros(spatial_dimension, dtype=float)   # safety terms
    formation_acceleration = np.zeros(spatial_dimension, dtype=float)
    conflicts: list[np.ndarray] = []   # unit vectors towards drones in a braking conflict
    for (
        pair_key,
        desired_distance,
        canonical_altitude_target,
        weight,
        relative_position,
        relative_velocity,
    ) in pair_data:
        # relative_position/velocity and canonical_altitude_target are all in
        # the canonical (a, b) frame: p_b - p_a, v_b - v_a, h*_b - h*_a.
        orientation = 1.0 if pair_key[0] == point_index else -1.0
        distance = float(np.linalg.norm(relative_position))
        if (not np.isfinite(distance)) or distance <= _GUIDANCE_EPS:
            raise RuntimeError(
                f"Relative state for pair {pair_key} has an unusable distance"
            )
        range_error = distance - desired_distance
        height_error = (
            float(relative_position[2]) - canonical_altitude_target
            if spatial_dimension == 3
            else 0.0
        )
        avoidance = guidance_input.collision_avoidance
        direction = relative_position / distance
        stale = guidance_input.stale_pairs is not None and pair_key in guidance_input.stale_pairs
        inside = (
            avoidance is not None
            and distance - _avoidance_margin(guidance_input, avoidance, pair_key, direction)
            < avoidance.safety_distance
        )
        range_integral, height_integral = (
            (0.0, 0.0)
            if integral_state is None or stale
            else _advance_pair_integral(
                integral_state,
                pair_key,
                range_error,
                height_error,
                guidance_input,
                integral_gain,
                frozen=inside and avoidance.freeze_integral,
            )
        )
        if stale:
            # Lost link: dead-reckoned position -> velocity alignment only.
            formation_acceleration += orientation * weight * speed_coef * velocity_gain * relative_velocity
            pair_term = None
        else:
            e_max = float(guidance_input.formation_error_saturation_m)
            range_term = range_error if e_max <= 0.0 else float(np.clip(range_error, -e_max, e_max))
            pair_term = (
                (position_gain * range_term + integral_gain * range_integral)
                * (relative_position / distance)
                + velocity_gain * relative_velocity
            )
        if pair_term is not None and spatial_dimension == 3:
            e_max = float(guidance_input.formation_error_saturation_m)
            height_term = height_error if e_max <= 0.0 else float(np.clip(height_error, -e_max, e_max))
            pair_term[2] += relative_altitude_weight * (
                position_gain * height_term + integral_gain * height_integral
            )
        if pair_term is not None:
            formation_acceleration += orientation * weight * speed_coef * pair_term
        if avoidance is not None and avoidance.braking_deceleration > 0.0:
            push = avoidance.braking_push(
                distance,
                _avoidance_margin(guidance_input, avoidance, pair_key, direction),
                -float(relative_velocity @ direction),
            )
            if push > 0.0:
                spatial_acceleration -= orientation * push * direction
                conflicts.append(orientation * direction)
        if inside:
            share = 1.0
            counts = guidance_input.close_counts
            if avoidance.share_among_neighbours and counts is not None:
                share = 1.0 / max(1.0, float(counts[pair_key[0]]), float(counts[pair_key[1]]))
            spatial_acceleration -= orientation * _repulsion(
                guidance_input, avoidance, pair_key, distance, direction, share
            ) * direction
            margin = _avoidance_margin(guidance_input, avoidance, pair_key, direction)
            closing = float(relative_velocity @ direction)
            if avoidance.damping > 0.0:
                spatial_acceleration += (
                    orientation * share * avoidance.damping * avoidance.weight(distance - margin)
                    * closing * direction
                )
            if avoidance.tangential > 0.0 and closing < 0.0:
                normal = np.zeros_like(direction)
                normal[0], normal[1] = -direction[1], direction[0]
                length = float(np.linalg.norm(normal))
                if length > 1e-6:
                    scale = min(1.0, -closing / avoidance.tangential_speed)
                    spatial_acceleration += (
                        orientation * share * avoidance.tangential * avoidance.weight(distance - margin)
                        * scale * normal / length
                    )
        elif avoidance is not None and guidance_input.raw_ranges is not None:
            raw = guidance_input.raw_ranges.get(pair_key)
            if raw is not None and np.isfinite(raw) and raw < avoidance.emergency_distance:
                spatial_acceleration -= orientation * avoidance.emergency_push * direction

    for pair_key, *_ in pair_data:
        _consume_pair_readiness(guidance_input, pair_key)

    acceleration = np.zeros(dimension, dtype=float)
    limit = float(guidance_input.formation_max_acceleration)
    if limit > 0.0:
        norm = float(np.linalg.norm(formation_acceleration))
        if norm > limit:
            formation_acceleration = formation_acceleration * (limit / norm)
    params = guidance_input.collision_avoidance
    if conflicts and params is not None and params.braking_priority:
        for _ in range(2):                      # sequential projections, twice
            for towards in conflicts:
                inward = float(formation_acceleration @ towards)
                if inward > 0.0:
                    formation_acceleration = formation_acceleration - inward * towards
    acceleration[:spatial_dimension] = spatial_acceleration + formation_acceleration
    return acceleration


def _pair_distance_std(guidance_input: LocalPairGuidanceInput, pair_key: PairKey, direction: np.ndarray) -> float:
    """Std of the estimated pair distance from the filter covariance (0 if unknown)."""
    if guidance_input.oracle_relative_states is not None:
        return 0.0
    pair_filter = guidance_input.ekf_filters.get(pair_key)
    covariance = getattr(pair_filter, "covariance", None)
    if covariance is None:
        return 0.0
    d = direction.shape[0]
    block = np.asarray(covariance, dtype=float)[:d, :d]
    variance = float(direction @ block @ direction)
    return float(np.sqrt(variance)) if variance > 0.0 and np.isfinite(variance) else 0.0


def _avoidance_margin(
    guidance_input: LocalPairGuidanceInput,
    params: CollisionAvoidanceParams,
    pair_key: PairKey,
    direction: np.ndarray,
) -> float:
    """k_sigma * std of the estimated pair distance (0 without uncertainty margin)."""
    if params.uncertainty_sigmas <= 0.0:
        return 0.0
    margin = params.uncertainty_sigmas * _pair_distance_std(guidance_input, pair_key, direction)
    if params.max_uncertainty_margin > 0.0:
        margin = min(margin, params.max_uncertainty_margin)
    return margin


def _repulsion(
    guidance_input: LocalPairGuidanceInput,
    params: CollisionAvoidanceParams,
    pair_key: PairKey,
    distance: float,
    direction: np.ndarray,
    share: float = 1.0,
) -> float:
    """Repulsive acceleration magnitude of one pair (same value at both endpoints)."""
    margin = _avoidance_margin(guidance_input, params, pair_key, direction)
    force = share * params.force(distance - margin)
    if guidance_input.raw_ranges is not None:
        raw = guidance_input.raw_ranges.get(pair_key)
        if raw is not None and np.isfinite(raw) and raw < params.emergency_distance:
            force = max(force, params.emergency_push)
    return force


def _advance_pair_integral(
    integral_state: PairIntegralState,
    pair_key: PairKey,
    range_error: float,
    height_error: float,
    guidance_input: LocalPairGuidanceInput,
    integral_gain: float,
    frozen: bool = False,
) -> tuple[float, float]:
    """Advance one pair's integrators by one control interval (anti-windup).

    Integrates each error only while it lies inside the error band, then
    clamps k_i |I| to the limit. ``frozen`` holds the state (pair inside the
    collision-avoidance safety distance). Returns the updated (I_range, I_height).
    """
    dt = float(guidance_input.control_interval_s)
    band = float(guidance_input.integral_error_band_m)
    limit = float(guidance_input.integral_limit)
    if not np.isfinite(dt) or dt <= 0.0:
        raise ValueError("control_interval_s must be finite and > 0")
    if not np.isfinite(band) or band <= 0.0:
        raise ValueError("integral_error_band_m must be finite and > 0")
    if not np.isfinite(limit) or limit < 0.0:
        raise ValueError("integral_limit must be finite and >= 0")
    state = integral_state.get(pair_key)
    if state is None:
        state = np.zeros(2, dtype=float)
        integral_state[pair_key] = state
    bound = limit / integral_gain
    if frozen:
        return float(state[0]), float(state[1])
    for axis, error in enumerate((range_error, height_error)):
        if abs(error) <= band:
            state[axis] = float(np.clip(state[axis] + error * dt, -bound, bound))
    return float(state[0]), float(state[1])


def _validate_gain(gain: float, name: str) -> float:
    validated_gain = float(gain)
    if not np.isfinite(validated_gain) or validated_gain < 0.0:
        raise ValueError(f"{name} must be finite and >= 0")
    return validated_gain


def _calculate_native_desired_acceleration(
    guidance_input: LocalPairGuidanceInput,
) -> np.ndarray:
    active_pair_keys = _active_guidance_pair_keys(guidance_input)
    if not active_pair_keys:
        pair_data: list[
            tuple[tuple[int, int], float, float, float, np.ndarray, np.ndarray]
        ] = []
        dimension = int(guidance_input.dimension)
        current_velocity = np.asarray(guidance_input.current_velocity, dtype=float)
        dt = float(guidance_input.dt)
        if current_velocity.shape != (dimension,):
            raise ValueError("current_velocity must match point motion-vector shape")
        if not np.all(np.isfinite(current_velocity)):
            raise ValueError("current_velocity must contain only finite values")
        if not np.isfinite(dt) or dt <= 0.0:
            raise ValueError("dt must be finite and > 0")
    else:
        dimension, spatial_dimension, pair_data = _iter_guidance_pairs(guidance_input)

    if dimension != 3:
        raise ValueError("native guidance requires three-dimensional motion vectors")

    pair_array = (CRelativePairGuidancePairInput * len(pair_data))()
    point_index = int(guidance_input.point_index)
    for pair_index, (
        pair_key,
        desired_distance,
        desired_relative_altitude,
        weight,
        relative_position,
        relative_velocity,
    ) in enumerate(pair_data):
        estimate = guidance_input.ekf_filters[pair_key].estimate
        pair_array[pair_index] = CRelativePairGuidancePairInput(
            active=1,
            direction_sign=1 if pair_key[0] == point_index else -1,
            desired_distance=desired_distance,
            desired_relative_altitude=desired_relative_altitude,
            weight=weight,
            estimate=CRelativeRangeEKFEstimate(
                relative_position_xy=tuple(relative_position),
                relative_velocity_xy=tuple(relative_velocity),
                estimated_distance=float(estimate.estimated_distance),
                spatial_dimension=spatial_dimension,
            ),
        )

    current_velocity = (
        np.asarray(guidance_input.current_velocity, dtype=float)
        if not pair_data
        else _estimate_current_velocity(guidance_input)
    )
    current_velocity_c = (ctypes.c_float * 3)(*current_velocity)
    desired_acceleration_c = (ctypes.c_float * 3)()
    library = load_guidance_library()
    status = int(
        library.RelativePairGuidance_Compute(
            pair_array if pair_data else None,
            len(pair_data),
            float(guidance_input.dt),
            float(guidance_input.speed_coef),
            float(guidance_input.relative_altitude_weight),
            current_velocity_c,
            desired_acceleration_c,
        )
    )
    if status == STATUS_UNUSABLE_DIRECTION:
        raise RuntimeError("Unable to compute a usable EKF guidance direction")
    if status == STATUS_INVALID_PAIR_DATA:
        raise RuntimeError("Native guidance received unusable EKF pair data")
    if status == STATUS_INVALID_ARGUMENT:
        raise ValueError("Native guidance received invalid controller input")
    if status != STATUS_OK:
        raise RuntimeError(f"Native guidance failed with status {status}")

    for pair_key in active_pair_keys:
        _consume_pair_readiness(guidance_input, pair_key)
    return np.asarray(desired_acceleration_c, dtype=float)


def _consume_pair_readiness(
    guidance_input: LocalPairGuidanceInput,
    pair_key: tuple[int, int],
) -> None:
    guidance_input.ekf_ready_by_pair[pair_key] = False
    if guidance_input.ekf_acceleration_ready_by_pair is not None:
        guidance_input.ekf_acceleration_ready_by_pair[pair_key] = False
    if guidance_input.ekf_range_ready_by_pair is not None:
        guidance_input.ekf_range_ready_by_pair[pair_key] = False
    if guidance_input.ekf_barometer_ready_by_pair is not None:
        guidance_input.ekf_barometer_ready_by_pair[pair_key] = False


def _estimate_current_velocity(guidance_input: LocalPairGuidanceInput) -> np.ndarray:
    if USE_POINT_VELOCITY_FOR_GUIDANCE:
        return _estimate_current_velocity_from_point_velocity(guidance_input)
    return _estimate_current_velocity_from_ekf_relative_velocity(guidance_input)


def _estimate_current_velocity_from_point_velocity(
    guidance_input: LocalPairGuidanceInput,
) -> np.ndarray:
    return np.asarray(guidance_input.current_velocity, dtype=float).copy()


def _estimate_current_velocity_from_ekf_relative_velocity(
    guidance_input: LocalPairGuidanceInput,
) -> np.ndarray:
    point_index = int(guidance_input.point_index)
    dimension, spatial_dimension, pair_data = _iter_guidance_pairs(guidance_input)
    if not pair_data:
        raise RuntimeError("Unable to estimate current velocity without relevant EKF pairs")

    relative_velocities: list[np.ndarray] = []
    for pair_key, _, _, _, _, relative_velocity in pair_data:
        signed_relative_velocity = (
            relative_velocity
            if pair_key[0] == point_index
            else -relative_velocity
        )
        relative_velocities.append(np.asarray(signed_relative_velocity, dtype=float))

    mean_relative_velocity = np.mean(np.stack(relative_velocities, axis=0), axis=0)
    current_velocity = np.zeros(dimension, dtype=float)
    current_velocity[:spatial_dimension] = np.asarray(mean_relative_velocity, dtype=float)
    return current_velocity
