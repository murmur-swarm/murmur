from __future__ import annotations

from copy import copy, deepcopy
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, TypeAlias

import numpy as np

from simulator.estimation.relative_range_ekf import RelativeRangeEKF

if TYPE_CHECKING:
    from simulator.core.sensors import SensorEmulator


@dataclass(frozen=True, slots=True)
class MeasurementId:
    kind: str
    source_index: int
    target_index: int | None = None


MeasurementValue: TypeAlias = float | np.ndarray


@dataclass(frozen=True, slots=True)
class MeasurementSample:
    measurement_id: MeasurementId
    value: MeasurementValue
    timestamp: float

    def __post_init__(self) -> None:
        if isinstance(self.value, np.ndarray):
            object.__setattr__(self, "value", np.asarray(self.value, dtype=float).copy())


@dataclass(frozen=True, slots=True)
class SimulationResult:
    positions_history: np.ndarray
    loss_history: np.ndarray
    communication_history: np.ndarray | None = None
    evaluation_histories: dict[str, np.ndarray] | None = None
    point_error_histories: dict[str, np.ndarray] | None = None
    point_error_stddev_history: np.ndarray | None = None
    spatial_dimension: str = "2d"

    def __post_init__(self) -> None:
        spatial_dimension = str(
            getattr(self.spatial_dimension, "value", self.spatial_dimension)
        ).lower()
        if spatial_dimension not in {"2d", "3d"}:
            raise ValueError("SimulationResult.spatial_dimension must be '2d' or '3d'")
        object.__setattr__(self, "spatial_dimension", spatial_dimension)
        object.__setattr__(
            self,
            "positions_history",
            np.asarray(self.positions_history, dtype=float).copy(),
        )
        object.__setattr__(
            self,
            "loss_history",
            np.asarray(self.loss_history, dtype=float).copy(),
        )
        if self.communication_history is None:
            communication_history = np.ones(
                (
                    int(self.positions_history.shape[1]),
                    int(self.positions_history.shape[0]),
                ),
                dtype=bool,
            )
        else:
            communication_history = np.asarray(
                self.communication_history,
                dtype=bool,
            )
            expected_shape = (
                int(self.positions_history.shape[1]),
                int(self.positions_history.shape[0]),
            )
            if communication_history.shape != expected_shape:
                raise ValueError(
                    "SimulationResult.communication_history must have shape "
                    "(frame_count, point_count)"
                )
        object.__setattr__(
            self,
            "communication_history",
            communication_history.copy(),
        )
        evaluation_histories = (
            {}
            if self.evaluation_histories is None
            else {
                str(name): np.asarray(history, dtype=float).copy()
                for name, history in self.evaluation_histories.items()
            }
        )
        for name, history in evaluation_histories.items():
            if history.shape != self.loss_history.shape:
                raise ValueError(
                    f"SimulationResult.evaluation_histories['{name}'] must "
                    "match loss_history shape"
                )
        point_error_histories = (
            {}
            if self.point_error_histories is None
            else {
                str(name): np.asarray(history, dtype=float).copy()
                for name, history in self.point_error_histories.items()
            }
        )
        frame_count = int(self.loss_history.shape[0])
        for name, history in point_error_histories.items():
            if history.ndim != 2 or history.shape[0] != frame_count:
                raise ValueError(
                    f"SimulationResult.point_error_histories['{name}'] must "
                    "have shape (frame_count, point_count)"
                )
        point_error_stddev_history = (
            np.empty((frame_count, 0), dtype=float)
            if self.point_error_stddev_history is None
            else np.asarray(self.point_error_stddev_history, dtype=float).copy()
        )
        if point_error_stddev_history.size == 0:
            point_error_stddev_history = np.empty((frame_count, 0), dtype=float)
        if point_error_stddev_history.ndim != 2 or point_error_stddev_history.shape[0] != frame_count:
            raise ValueError(
                "SimulationResult.point_error_stddev_history must have shape "
                "(frame_count, point_count)"
            )
        object.__setattr__(self, "evaluation_histories", evaluation_histories)
        object.__setattr__(self, "point_error_histories", point_error_histories)
        object.__setattr__(self, "point_error_stddev_history", point_error_stddev_history)


@dataclass(frozen=True, slots=True)
class PointMeasurements:
    range_measurements: list[MeasurementSample]
    acceleration_measurements: list[MeasurementSample]
    barometer_measurement: MeasurementSample | None = None
    barometer_measurements: list[MeasurementSample] = field(default_factory=list)

    def __post_init__(self) -> None:
        samples = list(self.barometer_measurements)
        if self.barometer_measurement is not None and not samples:
            samples = [self.barometer_measurement]
        if self.barometer_measurement is None and samples:
            object.__setattr__(self, "barometer_measurement", samples[0])
        object.__setattr__(self, "barometer_measurements", samples)


PairKey: TypeAlias = tuple[int, int]
EKFFilterMap = dict[PairKey, RelativeRangeEKF]
EKFReadyMap = dict[PairKey, bool]


@dataclass(slots=True)
class Point:
    """Runtime model for a single simulated point."""

    index: int
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    desired_acceleration: np.ndarray
    desired_distances: np.ndarray
    desired_relative_altitudes: np.ndarray | None = None
    ekf_filters: EKFFilterMap = field(default_factory=dict)
    ekf_ready_by_pair: EKFReadyMap = field(default_factory=dict)
    ekf_acceleration_ready_by_pair: EKFReadyMap = field(default_factory=dict)
    ekf_range_ready_by_pair: EKFReadyMap = field(default_factory=dict)
    ekf_barometer_ready_by_pair: EKFReadyMap = field(default_factory=dict)
    sensor_emulator: "SensorEmulator | None" = None

    def __post_init__(self) -> None:
        self.position = self._as_motion_vector(self.position, field_name="position")
        self.velocity = self._as_motion_vector(
            self.velocity,
            field_name="velocity",
            expected_shape=self.position.shape,
        )
        self.acceleration = self._as_motion_vector(
            self.acceleration,
            field_name="acceleration",
            expected_shape=self.position.shape,
        )
        self.desired_acceleration = self._as_motion_vector(
            self.desired_acceleration,
            field_name="desired_acceleration",
            expected_shape=self.position.shape,
        )
        self.desired_distances = np.asarray(self.desired_distances, dtype=float)
        if self.desired_distances.ndim != 1:
            raise ValueError("Point.desired_distances must be a 1D vector")
        if self.desired_relative_altitudes is None:
            self.desired_relative_altitudes = np.zeros_like(
                self.desired_distances,
                dtype=float,
            )
        else:
            self.desired_relative_altitudes = np.asarray(
                self.desired_relative_altitudes,
                dtype=float,
            )
        if self.desired_relative_altitudes.shape != self.desired_distances.shape:
            raise ValueError(
                "Point.desired_relative_altitudes must match desired_distances shape"
            )
        if not np.all(np.isfinite(self.desired_relative_altitudes)):
            raise ValueError("Point.desired_relative_altitudes must be finite")
        normalized_filters: EKFFilterMap = {}
        for key, value in dict(self.ekf_filters).items():
            if not isinstance(key, tuple) or len(key) != 2:
                raise ValueError("Point.ekf_filters keys must be pair keys of shape (i, j)")
            normalized_filters[(int(key[0]), int(key[1]))] = value
        self.ekf_filters = normalized_filters

        self.ekf_ready_by_pair = self._normalize_ready_map(
            self.ekf_ready_by_pair,
            field_name="ekf_ready_by_pair",
        )
        self.ekf_acceleration_ready_by_pair = self._normalize_ready_map(
            self.ekf_acceleration_ready_by_pair,
            field_name="ekf_acceleration_ready_by_pair",
        )
        self.ekf_range_ready_by_pair = self._normalize_ready_map(
            self.ekf_range_ready_by_pair,
            field_name="ekf_range_ready_by_pair",
        )
        self.ekf_barometer_ready_by_pair = self._normalize_ready_map(
            self.ekf_barometer_ready_by_pair,
            field_name="ekf_barometer_ready_by_pair",
        )

    @staticmethod
    def _normalize_ready_map(
        value: EKFReadyMap,
        *,
        field_name: str,
    ) -> EKFReadyMap:
        normalized_ready_map: EKFReadyMap = {}
        for key, ready in dict(value).items():
            if not isinstance(key, tuple) or len(key) != 2:
                raise ValueError(
                    f"Point.{field_name} keys must be pair keys of shape (i, j)"
                )
            pair_key = (min(int(key[0]), int(key[1])), max(int(key[0]), int(key[1])))
            normalized_ready_map[pair_key] = bool(ready)
        return normalized_ready_map

    @staticmethod
    def _as_motion_vector(
        value: np.ndarray,
        *,
        field_name: str,
        expected_shape: tuple[int, ...] | None = None,
    ) -> np.ndarray:
        vector = np.asarray(value, dtype=float)
        if vector.ndim != 1:
            raise ValueError(f"Point.{field_name} must be a 1D vector")
        if expected_shape is not None and vector.shape != expected_shape:
            raise ValueError(f"Point.{field_name} must match position shape")
        return vector

    def clone(self) -> "Point":
        return Point(
            index=self.index,
            position=np.asarray(self.position, dtype=float).copy(),
            velocity=np.asarray(self.velocity, dtype=float).copy(),
            acceleration=np.asarray(self.acceleration, dtype=float).copy(),
            desired_acceleration=np.asarray(self.desired_acceleration, dtype=float).copy(),
            desired_distances=np.asarray(self.desired_distances, dtype=float).copy(),
            desired_relative_altitudes=np.asarray(
                self.desired_relative_altitudes,
                dtype=float,
            ).copy(),
            ekf_filters={tuple(map(int, k)): deepcopy(v) for k, v in self.ekf_filters.items()},
            ekf_ready_by_pair={tuple(map(int, k)): bool(v) for k, v in self.ekf_ready_by_pair.items()},
            ekf_acceleration_ready_by_pair={
                tuple(map(int, k)): bool(v)
                for k, v in self.ekf_acceleration_ready_by_pair.items()
            },
            ekf_range_ready_by_pair={
                tuple(map(int, k)): bool(v)
                for k, v in self.ekf_range_ready_by_pair.items()
            },
            ekf_barometer_ready_by_pair={
                tuple(map(int, k)): bool(v)
                for k, v in self.ekf_barometer_ready_by_pair.items()
            },
            sensor_emulator=self.sensor_emulator,
        )

    def clone_for_step(self) -> "Point":
        """Copy point state while retaining ownership of its live EKF objects.

        The engine only needs an isolated physical-state snapshot for a step.
        EKF filters are owned by one point and advance in place, so deep-copying
        their growing diagnostics history here would add quadratic runtime.
        """
        cloned = copy(self)
        cloned.position = np.asarray(self.position, dtype=float).copy()
        cloned.velocity = np.asarray(self.velocity, dtype=float).copy()
        cloned.acceleration = np.asarray(self.acceleration, dtype=float).copy()
        cloned.desired_acceleration = np.asarray(
            self.desired_acceleration,
            dtype=float,
        ).copy()
        cloned.desired_distances = np.asarray(
            self.desired_distances,
            dtype=float,
        ).copy()
        cloned.desired_relative_altitudes = np.asarray(
            self.desired_relative_altitudes,
            dtype=float,
        ).copy()
        cloned.ekf_filters = dict(self.ekf_filters)
        cloned.ekf_ready_by_pair = dict(self.ekf_ready_by_pair)
        cloned.ekf_acceleration_ready_by_pair = dict(
            self.ekf_acceleration_ready_by_pair
        )
        cloned.ekf_range_ready_by_pair = dict(self.ekf_range_ready_by_pair)
        cloned.ekf_barometer_ready_by_pair = dict(
            self.ekf_barometer_ready_by_pair
        )
        return cloned

def clone_points_for_step(points: list[Point]) -> list[Point]:
    return [point.clone_for_step() for point in points]


def points_positions(points: list[Point]) -> np.ndarray:
    return np.stack([np.asarray(point.position, dtype=float) for point in points], axis=0)


def points_velocities(points: list[Point]) -> np.ndarray:
    return np.stack([np.asarray(point.velocity, dtype=float) for point in points], axis=0)


def points_accelerations(points: list[Point]) -> np.ndarray:
    return np.stack([np.asarray(point.acceleration, dtype=float) for point in points], axis=0)


def points_desired_accelerations(points: list[Point]) -> np.ndarray:
    return np.stack([np.asarray(point.desired_acceleration, dtype=float) for point in points], axis=0)


def desired_distance_matrix_from_points(points: list[Point]) -> np.ndarray:
    desired = np.stack([np.asarray(point.desired_distances, dtype=float) for point in points], axis=0)
    desired = 0.5 * (desired + desired.T)
    np.fill_diagonal(desired, 0.0)
    return np.asarray(desired, dtype=float)
