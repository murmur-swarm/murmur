"""Pairwise relative-state EKF for range and relative-altitude measurements.

The filter tracks the relative state between two points in two or three axes:

    z = [r_0, ..., r_d, v_0, ..., v_d]^T

where ``r = p_j - p_i`` and ``v = v_j - v_i``.

Dynamics use a discrete constant-acceleration model with relative acceleration
control input ``u = a_j - a_i``. Measurements are scalar ranges:

    y = ||r||
"""

from __future__ import annotations

import ctypes
from collections import deque
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, cast

import numpy as np

from filterpy.kalman import ExtendedKalmanFilter

if TYPE_CHECKING:
    from simulator.config import SimulationConfig

RANGE_DIAGNOSTICS_HISTORY_MAXLEN = 512


def _set_control_matrix(ekf: ExtendedKalmanFilter, matrix: np.ndarray) -> None:
    """Assign FilterPy's control matrix while sidestepping incomplete type stubs."""
    cast(Any, ekf).B = np.asarray(matrix, dtype=float)


def _predict_with_control(ekf: ExtendedKalmanFilter, control: np.ndarray) -> None:
    """Run FilterPy predict with vector control while sidestepping incomplete type stubs."""
    cast(Any, ekf).predict(u=np.asarray(control, dtype=float))


@dataclass(frozen=True, slots=True)
class RelativeRangeEKFConfig:
    """Tuning parameters for the dimension-aware relative-range EKF."""

    process_acceleration_std: float = 0.35
    measurement_range_std: float = 0.10
    measurement_relative_altitude_std: float = 0.16
    initial_position_std: float = 1.0
    initial_velocity_std: float = 0.5
    min_range_for_update: float = 1e-6

    @classmethod
    def from_simulation_config(cls, cfg: "SimulationConfig") -> "RelativeRangeEKFConfig":
        """Build EKF tuning from the shared simulation config."""
        return cls(
            process_acceleration_std=float(cfg.sensors.ekf_process_acceleration_std),
            measurement_range_std=float(cfg.sensors.distance_noise_std),
            measurement_relative_altitude_std=(
                np.sqrt(2.0) * float(cfg.sensors.barometer_noise_std)
            ),
        )

    @property
    def process_accel_std(self) -> float:
        """Backward-compatible alias for the process acceleration parameter."""
        return float(self.process_acceleration_std)


@dataclass(frozen=True, slots=True, init=False)
class RelativeEstimate:
    """Snapshot of the current EKF estimate for one pair."""

    relative_position: np.ndarray
    relative_velocity: np.ndarray
    estimated_distance: float

    def __init__(
        self,
        relative_position: np.ndarray | None = None,
        relative_velocity: np.ndarray | None = None,
        estimated_distance: float = 0.0,
        *,
        relative_position_xy: np.ndarray | None = None,
        relative_velocity_xy: np.ndarray | None = None,
    ) -> None:
        if relative_position is not None and relative_position_xy is not None:
            raise ValueError("relative position aliases cannot both be provided")
        if relative_velocity is not None and relative_velocity_xy is not None:
            raise ValueError("relative velocity aliases cannot both be provided")
        resolved_position = relative_position if relative_position is not None else relative_position_xy
        resolved_velocity = relative_velocity if relative_velocity is not None else relative_velocity_xy
        if resolved_position is None or resolved_velocity is None:
            raise ValueError("relative position and velocity are required")
        position = np.asarray(resolved_position, dtype=float)
        velocity = np.asarray(resolved_velocity, dtype=float)
        if position.shape not in ((2,), (3,)) or velocity.shape != position.shape:
            raise ValueError("relative position and velocity must share shape (2,) or (3,)")
        object.__setattr__(self, "relative_position", position.copy())
        object.__setattr__(self, "relative_velocity", velocity.copy())
        object.__setattr__(self, "estimated_distance", float(estimated_distance))

    @property
    def relative_position_xy(self) -> np.ndarray:
        """Backward-compatible view of the first two position axes."""
        return np.asarray(self.relative_position[:2], dtype=float).copy()

    @property
    def relative_velocity_xy(self) -> np.ndarray:
        """Backward-compatible view of the first two velocity axes."""
        return np.asarray(self.relative_velocity[:2], dtype=float).copy()


@dataclass(frozen=True, slots=True)
class RangeUpdateDiagnostics:
    """Scalar range-update diagnostics captured without changing EKF math."""

    timestamp: float | None
    innovation: float
    innovation_variance: float
    nis: float
    predicted_range: float
    measured_range: float
    measurement_variance: float
    trace_prior_covariance: float
    trace_posterior_covariance: float


def transition_matrix(dt: float, spatial_dimension: int = 2) -> np.ndarray:
    """Return the constant-velocity transition matrix."""
    dimension = _validate_spatial_dimension(spatial_dimension)
    matrix = np.eye(2 * dimension, dtype=float)
    matrix[:dimension, dimension:] = np.eye(dimension, dtype=float) * float(dt)
    return matrix


def control_matrix(dt: float, spatial_dimension: int = 2) -> np.ndarray:
    """Return control-input matrix for relative acceleration."""
    dimension = _validate_spatial_dimension(spatial_dimension)
    dt2 = dt * dt
    matrix = np.zeros((2 * dimension, dimension), dtype=float)
    matrix[:dimension] = np.eye(dimension, dtype=float) * (0.5 * dt2)
    matrix[dimension:] = np.eye(dimension, dtype=float) * float(dt)
    return matrix


def process_covariance(
    dt: float,
    cfg: RelativeRangeEKFConfig,
    spatial_dimension: int = 2,
) -> np.ndarray:
    """Return discrete covariance for continuous white acceleration noise.

    The relative dynamics are the constant-velocity model driven by
    continuous-time white acceleration noise with scalar intensity
    ``process_acceleration_std**2`` on each axis.
    """
    dimension = _validate_spatial_dimension(spatial_dimension)
    q = float(cfg.process_acceleration_std) ** 2
    dt2 = dt * dt
    dt3 = dt2 * dt
    identity = np.eye(dimension, dtype=float)
    return q * np.block(
        [
            [identity * (dt3 / 3.0), identity * (dt2 / 2.0)],
            [identity * (dt2 / 2.0), identity * dt],
        ]
    )


def measurement_covariance(cfg: RelativeRangeEKFConfig) -> np.ndarray:
    """Return scalar range measurement covariance matrix in ``m^2``."""
    variance = float(cfg.measurement_range_std) ** 2
    return np.asarray([[variance]], dtype=float)


def normalized_innovation_squared(innovation: float, innovation_variance: float) -> float:
    """Return scalar NIS = innovation^2 / S for one range update."""
    return float((float(innovation) ** 2) / float(innovation_variance))


def measurement_function(state_vector: np.ndarray) -> np.ndarray:
    """Range measurement model ``h(x) = ||r||``."""
    state = np.asarray(state_vector, dtype=float)
    dimension = _state_spatial_dimension(state)
    return np.asarray([float(np.linalg.norm(state[:dimension]))], dtype=float)


def measurement_jacobian(
    state_vector: np.ndarray,
    *,
    min_range_for_update: float,
) -> np.ndarray:
    """Return Jacobian of range measurement function.

    If the estimated distance is too small, callers should skip update to avoid
    the singular Jacobian at the origin.
    """
    state = np.asarray(state_vector, dtype=float)
    dimension = _state_spatial_dimension(state)
    relative_position = state[:dimension]
    distance = float(np.linalg.norm(relative_position))
    if distance <= float(min_range_for_update):
        raise ValueError("range singularity: estimated distance below update threshold")

    jacobian = np.zeros((1, 2 * dimension), dtype=float)
    jacobian[0, :dimension] = relative_position / distance
    return jacobian


def _validate_spatial_dimension(spatial_dimension: int) -> int:
    dimension = int(spatial_dimension)
    if dimension not in (2, 3):
        raise ValueError("spatial_dimension must be 2 or 3")
    return dimension


def _state_spatial_dimension(state_vector: np.ndarray) -> int:
    state = np.asarray(state_vector, dtype=float)
    if state.ndim != 1 or state.size not in (4, 6):
        raise ValueError("relative EKF state must have length 4 or 6")
    return state.size // 2


@dataclass(slots=True)
class _PythonRelativeRangeEKF:
    """FilterPy-backed EKF for one canonical pair ``(i, j)`` with ``i < j``."""

    initial_relative_position: np.ndarray
    initial_relative_velocity: np.ndarray | None = None
    spatial_dimension: int = 2
    cfg: RelativeRangeEKFConfig = field(default_factory=RelativeRangeEKFConfig)
    collect_diagnostics: bool = True
    ready: bool = field(init=False, default=False)
    filter_time_s: float = field(init=False, default=0.0)
    last_predict: float | None = field(init=False, default=None)
    last_update: float | None = field(init=False, default=None)
    last_range_update_diagnostics: RangeUpdateDiagnostics | None = field(init=False, default=None)
    range_update_diagnostics_history: deque[RangeUpdateDiagnostics] = field(
        init=False,
        default_factory=lambda: deque(maxlen=RANGE_DIAGNOSTICS_HISTORY_MAXLEN),
        repr=False,
    )
    active_relative_acceleration: np.ndarray = field(init=False, repr=False)
    _ekf: ExtendedKalmanFilter = field(init=False, repr=False)

    def __post_init__(self) -> None:
        dimension = _validate_spatial_dimension(self.spatial_dimension)
        initial_position = np.asarray(self.initial_relative_position, dtype=float)
        if initial_position.shape != (dimension,):
            raise ValueError(
                f"initial_relative_position must have shape ({dimension},)"
            )
        state_vector = np.zeros(2 * dimension, dtype=float)
        state_vector[:dimension] = initial_position

        if self.initial_relative_velocity is not None:
            initial_velocity = np.asarray(self.initial_relative_velocity, dtype=float)
            if initial_velocity.shape != (dimension,):
                raise ValueError(
                    f"initial_relative_velocity must have shape ({dimension},)"
                )
            state_vector[dimension:] = initial_velocity
        ekf = ExtendedKalmanFilter(dim_x=2 * dimension, dim_z=1)
        ekf.x = state_vector
        ekf.P = np.diag(
            [float(self.cfg.initial_position_std) ** 2] * dimension
            + [float(self.cfg.initial_velocity_std) ** 2] * dimension
        )
        ekf.F = np.eye(2 * dimension, dtype=float)
        _set_control_matrix(
            ekf,
            np.zeros((2 * dimension, dimension), dtype=float),
        )
        ekf.Q = np.eye(2 * dimension, dtype=float) * 1e-6
        ekf.R = measurement_covariance(self.cfg)

        self._ekf = ekf
        self.spatial_dimension = dimension
        self.active_relative_acceleration = np.zeros(dimension, dtype=float)

    def _propagate(self, *, dt: float, control_relative_acceleration: np.ndarray) -> None:
        """Run one discrete propagation interval with held relative acceleration."""
        if dt < 0.0:
            raise ValueError("propagation dt must be non-negative")
        if dt == 0.0:
            return

        control = np.asarray(control_relative_acceleration, dtype=float)
        if control.shape != (self.spatial_dimension,):
            raise ValueError(
                "control_relative_acceleration must match the spatial dimension"
            )
        self._ekf.F = transition_matrix(dt, self.spatial_dimension)
        _set_control_matrix(self._ekf, control_matrix(dt, self.spatial_dimension))
        self._ekf.Q = process_covariance(dt, self.cfg, self.spatial_dimension)
        _predict_with_control(self._ekf, control)
        self.ready = True

    def predict_to(self, timestamp: float) -> None:
        """Propagate the filter to one event timestamp using zero-order-held acceleration."""
        timestamp_value = float(timestamp)
        if not np.isfinite(timestamp_value):
            raise ValueError("predict timestamp must be finite")
        if timestamp_value < float(self.filter_time_s):
            raise ValueError("predict timestamp must be non-decreasing")

        dt_value = timestamp_value - float(self.filter_time_s)
        self._propagate(
            dt=dt_value,
            control_relative_acceleration=self.active_relative_acceleration,
        )
        self.filter_time_s = timestamp_value
        self.last_predict = timestamp_value

    def set_active_relative_acceleration(
        self,
        control_relative_acceleration: np.ndarray,
    ) -> None:
        """Replace the held relative acceleration used for future propagation."""
        acceleration = np.asarray(control_relative_acceleration, dtype=float)
        if acceleration.shape != (self.spatial_dimension,):
            raise ValueError(
                "control_relative_acceleration must match the spatial dimension"
            )
        self.active_relative_acceleration = acceleration.copy()

    def predict(self, *, timestamp: float, control_relative_acceleration: np.ndarray) -> None:
        """Process one acceleration event at ``timestamp``.

        Propagation to the event time uses the previously active acceleration.
        The provided acceleration becomes active only from ``timestamp`` onward.
        """
        self.predict_to(timestamp)
        self.set_active_relative_acceleration(control_relative_acceleration)
        self.ready = True

    def update(self, *, measured_distance: float, timestamp: float | None = None) -> bool:
        """Run EKF update step from scalar range measurement.

        Returns ``True`` if the update is applied and ``False`` when update is
        skipped due to singular geometry.
        """
        if timestamp is not None:
            timestamp_value = float(timestamp)
            if not np.isfinite(timestamp_value):
                return False
            self.predict_to(timestamp_value)
        else:
            timestamp_value = None

        measured = float(measured_distance)
        self.ready = True

        if not np.isfinite(measured):
            return False

        distance = float(
            np.linalg.norm(
                np.asarray(self._ekf.x[: self.spatial_dimension], dtype=float)
            )
        )
        if distance <= float(self.cfg.min_range_for_update):
            return False

        measurement_noise_covariance = measurement_covariance(self.cfg)
        if self.collect_diagnostics:
            prior_state = np.asarray(self._ekf.x, dtype=float).copy()
            prior_covariance = np.asarray(self._ekf.P, dtype=float).copy()
            measurement_jacobian_matrix = measurement_jacobian(
                prior_state,
                min_range_for_update=float(self.cfg.min_range_for_update),
            )
            predicted_measurement = measurement_function(prior_state)
            innovation = measured - float(predicted_measurement[0])
            innovation_covariance = (
                measurement_jacobian_matrix
                @ prior_covariance
                @ measurement_jacobian_matrix.T
                + measurement_noise_covariance
            )
            innovation_variance = float(innovation_covariance[0, 0])

        self._ekf.update(
            np.asarray([measured], dtype=float),
            HJacobian=lambda x: measurement_jacobian(
                x,
                min_range_for_update=float(self.cfg.min_range_for_update),
            ),
            Hx=measurement_function,
            R=measurement_noise_covariance,
        )
        if self.collect_diagnostics:
            diagnostics = RangeUpdateDiagnostics(
                timestamp=timestamp_value,
                innovation=innovation,
                innovation_variance=innovation_variance,
                nis=normalized_innovation_squared(innovation, innovation_variance),
                predicted_range=float(predicted_measurement[0]),
                measured_range=measured,
                measurement_variance=float(measurement_noise_covariance[0, 0]),
                trace_prior_covariance=float(np.trace(prior_covariance)),
                trace_posterior_covariance=float(
                    np.trace(np.asarray(self._ekf.P, dtype=float))
                ),
            )
            self.last_range_update_diagnostics = diagnostics
            self.range_update_diagnostics_history.append(diagnostics)
        if timestamp_value is not None:
            self.last_update = timestamp_value
        return True

    def update_relative_altitude(
        self,
        *,
        measured_relative_altitude: float,
        timestamp: float | None = None,
    ) -> bool:
        """Fuse one barometer-derived ``z_j - z_i`` measurement."""
        if self.spatial_dimension != 3:
            return False
        if timestamp is not None:
            timestamp_value = float(timestamp)
            if not np.isfinite(timestamp_value):
                return False
            self.predict_to(timestamp_value)
        measured = float(measured_relative_altitude)
        if not np.isfinite(measured):
            return False
        measurement_variance = float(
            self.cfg.measurement_relative_altitude_std
        ) ** 2
        altitude_jacobian = np.zeros((1, 6), dtype=float)
        altitude_jacobian[0, 2] = 1.0
        self._ekf.update(
            np.asarray([measured], dtype=float),
            HJacobian=lambda _x: altitude_jacobian,
            Hx=lambda x: np.asarray([float(x[2])], dtype=float),
            R=np.asarray([[measurement_variance]], dtype=float),
        )
        self.ready = True
        if timestamp is not None:
            self.last_update = timestamp_value
        return True

    def step(
        self,
        *,
        timestamp: float,
        control_relative_acceleration: np.ndarray,
        measured_distance: float,
    ) -> bool:
        """Run predict+update cycle for one time step."""
        self.predict(
            timestamp=timestamp,
            control_relative_acceleration=control_relative_acceleration,
        )
        return self.update(timestamp=timestamp, measured_distance=measured_distance)

    @property
    def estimate(self) -> RelativeEstimate:
        """Return current relative position/velocity estimate."""
        state_vector = np.asarray(self._ekf.x, dtype=float)
        r_hat = np.asarray(state_vector[: self.spatial_dimension], dtype=float)
        v_hat = np.asarray(state_vector[self.spatial_dimension :], dtype=float)
        distance = float(np.linalg.norm(r_hat))
        return RelativeEstimate(
            relative_position=r_hat,
            relative_velocity=v_hat,
            estimated_distance=distance,
        )

    @property
    def active_relative_acceleration_xy(self) -> np.ndarray:
        """Backward-compatible view of the first two acceleration axes."""
        return np.asarray(self.active_relative_acceleration[:2], dtype=float).copy()

    @active_relative_acceleration_xy.setter
    def active_relative_acceleration_xy(self, value: np.ndarray) -> None:
        acceleration = np.asarray(value, dtype=float)
        if acceleration.shape != (2,):
            raise ValueError("control_relative_acceleration_xy must have shape (2,)")
        active = np.asarray(self.active_relative_acceleration, dtype=float)
        active[:2] = acceleration
        self.active_relative_acceleration = active


class _CRelativeRangeEKF:
    """Firmware C implementation of one relative-range EKF."""

    def __init__(
        self,
        *,
        initial_relative_position: np.ndarray,
        initial_relative_velocity: np.ndarray | None = None,
        spatial_dimension: int,
        cfg: RelativeRangeEKFConfig,
        collect_diagnostics: bool = True,
    ) -> None:
        from simulator.native.relative_range_ekf_native import (
            CRelativeRangeEKFConfig,
            CRelativeRangeEKFFilter,
            load_native_library,
        )

        self.cfg = cfg
        self.spatial_dimension = _validate_spatial_dimension(spatial_dimension)
        self.collect_diagnostics = bool(collect_diagnostics)
        self.last_range_update_diagnostics: RangeUpdateDiagnostics | None = None
        self.range_update_diagnostics_history: deque[RangeUpdateDiagnostics] = deque(
            maxlen=RANGE_DIAGNOSTICS_HISTORY_MAXLEN
        )
        self._library = load_native_library()
        self._filter = CRelativeRangeEKFFilter()

        initial_position = np.asarray(initial_relative_position, dtype=np.float32)
        if initial_position.shape != (self.spatial_dimension,):
            raise ValueError("initial_relative_position must match the spatial dimension")
        position_buffer = (ctypes.c_float * 3)(
            *map(float, initial_position),
            *([0.0] * (3 - self.spatial_dimension)),
        )

        velocity_pointer: ctypes.POINTER(ctypes.c_float) | None = None
        velocity_buffer = None
        if initial_relative_velocity is not None:
            initial_velocity = np.asarray(initial_relative_velocity, dtype=np.float32)
            if initial_velocity.shape != (self.spatial_dimension,):
                raise ValueError("initial_relative_velocity must match the spatial dimension")
            velocity_buffer = (ctypes.c_float * 3)(
                *map(float, initial_velocity),
                *([0.0] * (3 - self.spatial_dimension)),
            )
            velocity_pointer = ctypes.cast(velocity_buffer, ctypes.POINTER(ctypes.c_float))

        native_config = CRelativeRangeEKFConfig(
            process_accel_std=float(cfg.process_acceleration_std),
            measurement_range_std=float(cfg.measurement_range_std),
            measurement_relative_altitude_std=float(
                cfg.measurement_relative_altitude_std
            ),
            initial_position_std=float(cfg.initial_position_std),
            initial_velocity_std=float(cfg.initial_velocity_std),
            min_range_for_update=float(cfg.min_range_for_update),
            spatial_dimension=self.spatial_dimension,
        )
        init_status = int(self._library.RelativeRangeEKF_Init(
            ctypes.byref(self._filter),
            position_buffer,
            velocity_pointer,
            ctypes.byref(native_config),
        ))
        if init_status != 0:
            raise ValueError("Native relative-range EKF initialization failed")

    @property
    def ready(self) -> bool:
        return bool(self._filter.ready)

    @ready.setter
    def ready(self, value: bool) -> None:
        self._filter.ready = int(bool(value))

    @property
    def filter_time_s(self) -> float:
        return float(self._filter.filter_time)

    @property
    def last_predict(self) -> float | None:
        return float(self._filter.last_predict) if self._filter.has_last_predict else None

    @property
    def last_update(self) -> float | None:
        return float(self._filter.last_update) if self._filter.has_last_update else None

    @property
    def active_relative_acceleration_xy(self) -> np.ndarray:
        return self.active_relative_acceleration[:2].copy()

    @active_relative_acceleration_xy.setter
    def active_relative_acceleration_xy(self, value: np.ndarray) -> None:
        acceleration = np.asarray(value, dtype=np.float32)
        if acceleration.shape != (2,):
            raise ValueError("control_relative_acceleration_xy must have shape (2,)")
        active = self.active_relative_acceleration
        active[:2] = acceleration
        self.active_relative_acceleration = active

    @property
    def active_relative_acceleration(self) -> np.ndarray:
        return np.ctypeslib.as_array(
            self._filter.active_relative_acceleration_xy
        )[: self.spatial_dimension].astype(float, copy=True)

    @active_relative_acceleration.setter
    def active_relative_acceleration(self, value: np.ndarray) -> None:
        acceleration = np.asarray(value, dtype=np.float32)
        if acceleration.shape != (self.spatial_dimension,):
            raise ValueError("control_relative_acceleration must match the spatial dimension")
        for axis in range(self.spatial_dimension):
            self._filter.active_relative_acceleration_xy[axis] = float(acceleration[axis])

    def _state_vector(self) -> np.ndarray:
        return np.ctypeslib.as_array(self._filter.x)[: 2 * self.spatial_dimension].astype(float, copy=True)

    def _covariance(self) -> np.ndarray:
        state_dimension = 2 * self.spatial_dimension
        return np.ctypeslib.as_array(self._filter.P)[: state_dimension**2].astype(
            float, copy=True
        ).reshape(state_dimension, state_dimension)

    @staticmethod
    def _raise_predict_status(status: int) -> None:
        from simulator.native.relative_range_ekf_native import (
            STATUS_INVALID_TIMESTAMP,
            STATUS_OK,
            STATUS_PREDICT_TIMESTAMP_DECREASING,
        )

        if status == STATUS_OK:
            return
        if status == STATUS_INVALID_TIMESTAMP:
            raise ValueError("predict timestamp must be finite")
        if status == STATUS_PREDICT_TIMESTAMP_DECREASING:
            raise ValueError("predict timestamp must be non-decreasing")
        raise RuntimeError(f"Native relative-range EKF predict failed with status {status}")

    def predict_to(self, timestamp: float) -> None:
        status = int(
            self._library.RelativeRangeEKF_PredictTo(
                ctypes.byref(self._filter),
                ctypes.c_float(float(timestamp)),
            )
        )
        self._raise_predict_status(status)

    def set_active_relative_acceleration(
        self,
        control_relative_acceleration: np.ndarray,
    ) -> None:
        self.active_relative_acceleration = control_relative_acceleration

    def predict(self, *, timestamp: float, control_relative_acceleration: np.ndarray) -> None:
        acceleration = np.asarray(control_relative_acceleration, dtype=np.float32)
        if acceleration.shape != (self.spatial_dimension,):
            raise ValueError("control_relative_acceleration must match the spatial dimension")
        acceleration_buffer = (ctypes.c_float * 3)(
            *map(float, acceleration),
            *([0.0] * (3 - self.spatial_dimension)),
        )
        status = int(
            self._library.RelativeRangeEKF_Predict(
                ctypes.byref(self._filter),
                ctypes.c_float(float(timestamp)),
                acceleration_buffer,
            )
        )
        self._raise_predict_status(status)

    def update(self, *, measured_distance: float, timestamp: float | None = None) -> bool:
        from simulator.native.relative_range_ekf_native import (
            STATUS_OK,
            STATUS_SKIPPED_NONFINITE_MEASUREMENT,
            STATUS_SKIPPED_SINGULAR_RANGE,
        )

        timestamp_value: float | None
        if timestamp is None:
            timestamp_value = None
        else:
            timestamp_value = float(timestamp)
            if not np.isfinite(timestamp_value):
                return False
            self.predict_to(timestamp_value)

        measured = float(measured_distance)
        if self.collect_diagnostics:
            prior_state = self._state_vector()
            prior_covariance = self._covariance()
            predicted_range = float(
                np.linalg.norm(prior_state[: self.spatial_dimension])
            )
        status = int(
            self._library.RelativeRangeEKF_Update(
                ctypes.byref(self._filter),
                ctypes.c_float(measured),
                ctypes.c_uint8(timestamp_value is not None),
                ctypes.c_float(0.0 if timestamp_value is None else timestamp_value),
            )
        )
        if status in (STATUS_SKIPPED_NONFINITE_MEASUREMENT, STATUS_SKIPPED_SINGULAR_RANGE):
            return False
        if status != STATUS_OK:
            raise RuntimeError(f"Native relative-range EKF update failed with status {status}")

        if self.collect_diagnostics:
            jacobian = measurement_jacobian(
                prior_state,
                min_range_for_update=float(self.cfg.min_range_for_update),
            )
            measurement_variance = float(self.cfg.measurement_range_std) ** 2
            innovation = measured - predicted_range
            innovation_variance = float(
                (jacobian @ prior_covariance @ jacobian.T)[0, 0]
                + measurement_variance
            )
            diagnostics = RangeUpdateDiagnostics(
                timestamp=timestamp_value,
                innovation=innovation,
                innovation_variance=innovation_variance,
                nis=normalized_innovation_squared(innovation, innovation_variance),
                predicted_range=predicted_range,
                measured_range=measured,
                measurement_variance=measurement_variance,
                trace_prior_covariance=float(np.trace(prior_covariance)),
                trace_posterior_covariance=float(np.trace(self._covariance())),
            )
            self.last_range_update_diagnostics = diagnostics
            self.range_update_diagnostics_history.append(diagnostics)
        return True

    def update_relative_altitude(
        self,
        *,
        measured_relative_altitude: float,
        timestamp: float | None = None,
    ) -> bool:
        from simulator.native.relative_range_ekf_native import (
            STATUS_OK,
            STATUS_SKIPPED_NONFINITE_MEASUREMENT,
        )

        if self.spatial_dimension != 3:
            return False
        timestamp_value = None if timestamp is None else float(timestamp)
        if timestamp_value is not None and not np.isfinite(timestamp_value):
            return False
        status = int(
            self._library.RelativeRangeEKF_UpdateRelativeAltitude(
                ctypes.byref(self._filter),
                ctypes.c_float(float(measured_relative_altitude)),
                ctypes.c_uint8(timestamp_value is not None),
                ctypes.c_float(0.0 if timestamp_value is None else timestamp_value),
            )
        )
        if status == STATUS_SKIPPED_NONFINITE_MEASUREMENT:
            return False
        if status != STATUS_OK:
            raise RuntimeError(
                f"Native relative-altitude update failed with status {status}"
            )
        return True

    def step(
        self,
        *,
        timestamp: float,
        control_relative_acceleration: np.ndarray,
        measured_distance: float,
    ) -> bool:
        self.predict(
            timestamp=timestamp,
            control_relative_acceleration=control_relative_acceleration,
        )
        return self.update(timestamp=timestamp, measured_distance=measured_distance)

    @property
    def estimate(self) -> RelativeEstimate:
        from simulator.native.relative_range_ekf_native import CRelativeRangeEKFEstimate

        native_estimate = CRelativeRangeEKFEstimate()
        status = int(self._library.RelativeRangeEKF_GetEstimate(
            ctypes.byref(self._filter),
            ctypes.byref(native_estimate),
        ))
        if status != 0:
            raise RuntimeError("Native relative-range EKF estimate export failed")
        return RelativeEstimate(
            relative_position=np.ctypeslib.as_array(
                native_estimate.relative_position_xy
            )[: self.spatial_dimension].astype(float, copy=True),
            relative_velocity=np.ctypeslib.as_array(
                native_estimate.relative_velocity_xy
            )[: self.spatial_dimension].astype(float, copy=True),
            estimated_distance=float(native_estimate.estimated_distance),
        )


class RelativeRangeEKF:
    """Stable EKF facade selecting either the Python or firmware C backend."""

    __slots__ = ("_implementation", "backend", "spatial_dimension")

    def __init__(
        self,
        initial_relative_position: np.ndarray | None = None,
        initial_relative_velocity: np.ndarray | None = None,
        cfg: RelativeRangeEKFConfig | None = None,
        backend: object = "python",
        collect_diagnostics: bool = True,
        *,
        initial_relative_position_xy: np.ndarray | None = None,
        initial_relative_velocity_xy: np.ndarray | None = None,
        spatial_dimension: int | None = None,
    ) -> None:
        if initial_relative_position is not None and initial_relative_position_xy is not None:
            raise ValueError(
                "initial_relative_position and initial_relative_position_xy cannot both be provided"
            )
        resolved_position = (
            initial_relative_position
            if initial_relative_position is not None
            else initial_relative_position_xy
        )
        if resolved_position is None:
            raise ValueError("initial_relative_position is required")
        if initial_relative_velocity is not None and initial_relative_velocity_xy is not None:
            raise ValueError(
                "initial_relative_velocity and initial_relative_velocity_xy cannot both be provided"
            )
        resolved_velocity = (
            initial_relative_velocity
            if initial_relative_velocity is not None
            else initial_relative_velocity_xy
        )
        position_array = np.asarray(resolved_position, dtype=float)
        dimension = _validate_spatial_dimension(
            position_array.size if spatial_dimension is None else spatial_dimension
        )
        if position_array.shape != (dimension,):
            raise ValueError(
                f"initial_relative_position must have shape ({dimension},)"
            )
        resolved_cfg = RelativeRangeEKFConfig() if cfg is None else cfg
        backend_value = str(getattr(backend, "value", backend)).lower()
        if backend_value == "python":
            implementation: object = _PythonRelativeRangeEKF(
                initial_relative_position=position_array,
                initial_relative_velocity=resolved_velocity,
                spatial_dimension=dimension,
                cfg=resolved_cfg,
                collect_diagnostics=bool(collect_diagnostics),
            )
        elif backend_value == "c":
            implementation = _CRelativeRangeEKF(
                initial_relative_position=position_array,
                initial_relative_velocity=resolved_velocity,
                spatial_dimension=dimension,
                cfg=resolved_cfg,
                collect_diagnostics=bool(collect_diagnostics),
            )
        else:
            raise ValueError(f"Unsupported relative-range EKF backend: {backend_value}")
        object.__setattr__(self, "_implementation", implementation)
        object.__setattr__(self, "backend", backend_value)
        object.__setattr__(self, "spatial_dimension", dimension)

    def __getattr__(self, name: str) -> Any:
        return getattr(self._implementation, name)

    def __setattr__(self, name: str, value: Any) -> None:
        if name in self.__slots__:
            object.__setattr__(self, name, value)
            return
        setattr(self._implementation, name, value)

    def predict_to(self, timestamp: float) -> None:
        self._implementation.predict_to(timestamp)

    def set_active_relative_acceleration(
        self,
        control_relative_acceleration: np.ndarray | None = None,
        *,
        control_relative_acceleration_xy: np.ndarray | None = None,
    ) -> None:
        resolved = (
            control_relative_acceleration
            if control_relative_acceleration is not None
            else control_relative_acceleration_xy
        )
        if resolved is None:
            raise ValueError("control_relative_acceleration is required")
        self._implementation.set_active_relative_acceleration(
            resolved
        )

    def predict(
        self,
        *,
        timestamp: float,
        control_relative_acceleration: np.ndarray | None = None,
        control_relative_acceleration_xy: np.ndarray | None = None,
    ) -> None:
        resolved = (
            control_relative_acceleration
            if control_relative_acceleration is not None
            else control_relative_acceleration_xy
        )
        if resolved is None:
            raise ValueError("control_relative_acceleration is required")
        self._implementation.predict(
            timestamp=timestamp,
            control_relative_acceleration=resolved,
        )

    def update(self, *, measured_distance: float, timestamp: float | None = None) -> bool:
        return bool(
            self._implementation.update(
                measured_distance=measured_distance,
                timestamp=timestamp,
            )
        )

    def update_relative_altitude(
        self,
        *,
        measured_relative_altitude: float,
        timestamp: float | None = None,
    ) -> bool:
        return bool(
            self._implementation.update_relative_altitude(
                measured_relative_altitude=measured_relative_altitude,
                timestamp=timestamp,
            )
        )

    def step(
        self,
        *,
        timestamp: float,
        measured_distance: float,
        control_relative_acceleration: np.ndarray | None = None,
        control_relative_acceleration_xy: np.ndarray | None = None,
    ) -> bool:
        resolved = (
            control_relative_acceleration
            if control_relative_acceleration is not None
            else control_relative_acceleration_xy
        )
        if resolved is None:
            raise ValueError("control_relative_acceleration is required")
        return bool(
            self._implementation.step(
                timestamp=timestamp,
                control_relative_acceleration=resolved,
                measured_distance=measured_distance,
            )
        )

    @property
    def estimate(self) -> RelativeEstimate:
        return self._implementation.estimate

    @property
    def native_filter_handle(self) -> object | None:
        """Return the internal C filter for native-to-native integration."""
        if self.backend != "c":
            return None
        return self._implementation._filter

