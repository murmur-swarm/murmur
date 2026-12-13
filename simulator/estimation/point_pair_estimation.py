from __future__ import annotations

from time import perf_counter_ns
from typing import TYPE_CHECKING, Callable

import numpy as np

from simulator.core.models import MeasurementSample, PairKey

if TYPE_CHECKING:
    from simulator.core.models import Point


def predict_point_pair_filters(
    point: "Point",
    measurements: list[MeasurementSample],
    backend_call_observer: Callable[[int], None] | None = None,
) -> list[PairKey]:
    if not measurements:
        return []
    ordered_measurements = sorted(
        measurements,
        key=lambda measurement: (
            float(measurement.timestamp),
            0 if measurement.measurement_id.source_index == point.index else 1,
            int(measurement.measurement_id.source_index),
        ),
    )
    self_acceleration_measurement = next(
        (
            measurement
            for measurement in ordered_measurements
            if measurement.measurement_id.source_index == point.index
        ),
        None,
    )
    if self_acceleration_measurement is None:
        raise ValueError("Expected one self acceleration measurement for the current point")

    if not isinstance(self_acceleration_measurement.value, np.ndarray):
        raise ValueError("Acceleration measurements must carry vector values")

    updated_pairs: list[PairKey] = []
    for measurement in ordered_measurements:
        if measurement is self_acceleration_measurement:
            continue
        measurement_id = measurement.measurement_id
        if not isinstance(measurement.value, np.ndarray):
            raise ValueError("Acceleration measurements must carry vector values")

        source_index = measurement_id.source_index
        filter_key = (point.index, source_index)

        ekf_filter = point.ekf_filters[filter_key]
        dimension = int(ekf_filter.spatial_dimension)
        relative_acceleration = (
            measurement.value[:dimension]
            - self_acceleration_measurement.value[:dimension]
        )

        if backend_call_observer is None:
            ekf_filter.predict(
                timestamp=float(measurement.timestamp),
                control_relative_acceleration=relative_acceleration,
            )
        else:
            started_at = perf_counter_ns()
            try:
                ekf_filter.predict(
                    timestamp=float(measurement.timestamp),
                    control_relative_acceleration=relative_acceleration,
                )
            finally:
                backend_call_observer(perf_counter_ns() - started_at)
        updated_pairs.append(filter_key)

    return updated_pairs


def update_point_pair_filters(
    point: "Point",
    measurements: list[MeasurementSample],
    backend_call_observer: Callable[[int], None] | None = None,
) -> list[PairKey]:
    updated_pairs: list[PairKey] = []
    for measurement in sorted(
        measurements,
        key=lambda sample: (
            float(sample.timestamp),
            int(sample.measurement_id.source_index),
            -1 if sample.measurement_id.target_index is None else int(sample.measurement_id.target_index),
        ),
    ):
        measurement_id = measurement.measurement_id

        source_index = measurement_id.source_index
        target_index = measurement_id.target_index
        if target_index is None:
            raise ValueError("Range measurements must include a target_index")
        filter_key = (source_index, target_index)

        ekf_filter = point.ekf_filters[filter_key]

        if backend_call_observer is None:
            ekf_filter.update(
                timestamp=float(measurement.timestamp),
                measured_distance=float(measurement.value),
            )
        else:
            started_at = perf_counter_ns()
            try:
                ekf_filter.update(
                    timestamp=float(measurement.timestamp),
                    measured_distance=float(measurement.value),
                )
            finally:
                backend_call_observer(perf_counter_ns() - started_at)
        updated_pairs.append(filter_key)

    return updated_pairs


def update_point_pair_altitudes(
    point: "Point",
    measurements: list[MeasurementSample],
    backend_call_observer: Callable[[int], None] | None = None,
) -> list[PairKey]:
    """Fuse peer-minus-self barometer measurements into owned 3D filters."""
    if not measurements:
        return []
    ordered = sorted(
        measurements,
        key=lambda sample: (
            float(sample.timestamp),
            int(sample.measurement_id.source_index),
        ),
    )
    self_measurement = next(
        (
            sample
            for sample in ordered
            if sample.measurement_id.source_index == point.index
        ),
        None,
    )
    if self_measurement is None:
        raise ValueError("Expected one self barometer measurement for the current point")

    updated_pairs: list[PairKey] = []
    for measurement in ordered:
        source_index = int(measurement.measurement_id.source_index)
        if source_index == point.index:
            continue
        pair_key = (int(point.index), source_index)
        pair_filter = point.ekf_filters[pair_key]
        relative_altitude = float(measurement.value) - float(self_measurement.value)
        if backend_call_observer is None:
            pair_filter.update_relative_altitude(
                measured_relative_altitude=relative_altitude,
                timestamp=float(measurement.timestamp),
            )
        else:
            started_at = perf_counter_ns()
            try:
                pair_filter.update_relative_altitude(
                    measured_relative_altitude=relative_altitude,
                    timestamp=float(measurement.timestamp),
                )
            finally:
                backend_call_observer(perf_counter_ns() - started_at)
        updated_pairs.append(pair_key)
    return updated_pairs
