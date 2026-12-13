from __future__ import annotations

import unittest

import numpy as np

from simulator.estimation import RelativeRangeEKF
from simulator.estimation.point_pair_estimation import (
    predict_point_pair_filters,
    update_point_pair_altitudes,
    update_point_pair_filters,
)
from simulator.core.models import MeasurementId, MeasurementSample, Point


class PointPairEstimationTests(unittest.TestCase):
    def test_relative_barometer_sample_updates_owned_3d_filter(self) -> None:
        pair_filter = RelativeRangeEKF(
            initial_relative_position=np.asarray([1.0, 0.0, 0.0], dtype=float),
            spatial_dimension=3,
        )
        point = Point(
            index=0,
            position=np.zeros(3, dtype=float),
            velocity=np.zeros(3, dtype=float),
            acceleration=np.zeros(3, dtype=float),
            desired_acceleration=np.zeros(3, dtype=float),
            desired_distances=np.asarray([0.0, 1.0], dtype=float),
            ekf_filters={(0, 1): pair_filter},
        )
        measurements = [
            MeasurementSample(
                measurement_id=MeasurementId(kind="barometer", source_index=0),
                value=10.0,
                timestamp=0.5,
            ),
            MeasurementSample(
                measurement_id=MeasurementId(kind="barometer", source_index=1),
                value=12.0,
                timestamp=0.5,
            ),
        ]

        updated_pairs = update_point_pair_altitudes(point, measurements)

        self.assertEqual(updated_pairs, [(0, 1)])
        self.assertGreater(float(pair_filter.estimate.relative_position[2]), 0.0)
        self.assertEqual(pair_filter.filter_time_s, 0.5)

    def test_range_updates_propagate_to_each_measurement_timestamp(self) -> None:
        pair_filter = RelativeRangeEKF(initial_relative_position_xy=np.asarray([0.0, 1.0], dtype=float))
        point = Point(
            index=0,
            position=np.zeros(3, dtype=float),
            velocity=np.zeros(3, dtype=float),
            acceleration=np.zeros(3, dtype=float),
            desired_acceleration=np.zeros(3, dtype=float),
            desired_distances=np.asarray([0.0, 1.0], dtype=float),
            ekf_filters={(0, 1): pair_filter},
        )

        acceleration_measurements = [
            MeasurementSample(
                measurement_id=MeasurementId(kind="acceleration", source_index=0),
                value=np.asarray([0.0, 0.0, 0.0], dtype=float),
                timestamp=0.0,
            ),
            MeasurementSample(
                measurement_id=MeasurementId(kind="acceleration", source_index=1),
                value=np.asarray([2.0, 0.0, 0.0], dtype=float),
                timestamp=0.0,
            ),
        ]
        predict_point_pair_filters(point, acceleration_measurements)

        range_measurements = [
            MeasurementSample(
                measurement_id=MeasurementId(kind="range", source_index=0, target_index=1),
                value=float(np.hypot(0.01, 1.0)),
                timestamp=0.1,
            ),
            MeasurementSample(
                measurement_id=MeasurementId(kind="range", source_index=0, target_index=1),
                value=float(np.hypot(0.04, 1.0)),
                timestamp=0.2,
            ),
            MeasurementSample(
                measurement_id=MeasurementId(kind="range", source_index=0, target_index=1),
                value=float(np.hypot(0.09, 1.0)),
                timestamp=0.3,
            ),
        ]
        updated_pairs = update_point_pair_filters(point, range_measurements)

        self.assertEqual(updated_pairs, [(0, 1), (0, 1), (0, 1)])
        self.assertEqual(pair_filter.filter_time_s, 0.3)
        self.assertEqual(pair_filter.last_update, 0.3)
        self.assertAlmostEqual(float(pair_filter.estimate.relative_position_xy[0]), 0.09, places=12)
        self.assertAlmostEqual(float(pair_filter.estimate.relative_velocity_xy[0]), 0.6, places=12)

    def test_new_acceleration_is_applied_only_from_its_timestamp_forward(self) -> None:
        pair_filter = RelativeRangeEKF(initial_relative_position_xy=np.asarray([0.0, 1.0], dtype=float))
        point = Point(
            index=0,
            position=np.zeros(3, dtype=float),
            velocity=np.zeros(3, dtype=float),
            acceleration=np.zeros(3, dtype=float),
            desired_acceleration=np.zeros(3, dtype=float),
            desired_distances=np.asarray([0.0, 1.0], dtype=float),
            ekf_filters={(0, 1): pair_filter},
        )

        first_acceleration_batch = [
            MeasurementSample(
                measurement_id=MeasurementId(kind="acceleration", source_index=0),
                value=np.asarray([0.0, 0.0, 0.0], dtype=float),
                timestamp=0.0,
            ),
            MeasurementSample(
                measurement_id=MeasurementId(kind="acceleration", source_index=1),
                value=np.asarray([1.0, 0.0, 0.0], dtype=float),
                timestamp=0.0,
            ),
        ]
        predict_point_pair_filters(point, first_acceleration_batch)

        second_acceleration_batch = [
            MeasurementSample(
                measurement_id=MeasurementId(kind="acceleration", source_index=0),
                value=np.asarray([0.0, 0.0, 0.0], dtype=float),
                timestamp=1.0,
            ),
            MeasurementSample(
                measurement_id=MeasurementId(kind="acceleration", source_index=1),
                value=np.asarray([10.0, 0.0, 0.0], dtype=float),
                timestamp=1.0,
            ),
        ]
        predict_point_pair_filters(point, second_acceleration_batch)

        np.testing.assert_allclose(pair_filter.estimate.relative_position_xy, np.asarray([0.5, 1.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(pair_filter.estimate.relative_velocity_xy, np.asarray([1.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(pair_filter.active_relative_acceleration_xy, np.asarray([10.0, 0.0], dtype=float), atol=1e-12)
        self.assertEqual(pair_filter.filter_time_s, 1.0)


if __name__ == "__main__":
    unittest.main()
