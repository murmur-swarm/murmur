from __future__ import annotations

import unittest

import numpy as np

from simulator.core.models import Point


class PointModelTests(unittest.TestCase):
    def test_point_accepts_full_runtime_state_and_normalizes_arrays(self) -> None:
        point = Point(
            index=None,
            position=[1, 2, 3],
            velocity=(0, 0, 0),
            acceleration=[0.1, 0.2, 0.3],
            desired_acceleration=[0.0, 0.0, 1.0],
            desired_distances=[0.0, 4.0, 7.5],
            ekf_filters={(0, 1): {"estimate": 1.5}},
            ekf_ready_by_pair={(1, 0): 1},
            sensor_emulator=object(),
        )

        self.assertIsNone(point.index)
        self.assertEqual(point.position.shape, (3,))
        self.assertEqual(point.velocity.shape, (3,))
        self.assertEqual(point.acceleration.shape, (3,))
        self.assertEqual(point.desired_acceleration.shape, (3,))
        self.assertEqual(point.desired_distances.shape, (3,))
        np.testing.assert_allclose(point.desired_relative_altitudes, np.zeros(3))
        self.assertEqual(point.position.dtype, float)
        self.assertEqual(point.ekf_filters, {(0, 1): {"estimate": 1.5}})
        self.assertEqual(point.ekf_ready_by_pair, {(0, 1): True})

    def test_point_accepts_and_clones_relative_altitude_targets(self) -> None:
        point = Point(
            index=0,
            position=np.zeros(3),
            velocity=np.zeros(3),
            acceleration=np.zeros(3),
            desired_acceleration=np.zeros(3),
            desired_distances=np.asarray([0.0, 2.0]),
            desired_relative_altitudes=np.asarray([0.0, -1.5]),
        )

        clone = point.clone_for_step()
        clone.desired_relative_altitudes[1] = 4.0

        np.testing.assert_allclose(point.desired_relative_altitudes, [0.0, -1.5])
        self.assertIsNot(
            clone.desired_relative_altitudes,
            point.desired_relative_altitudes,
        )

    def test_point_rejects_non_vector_desired_distances(self) -> None:
        with self.assertRaisesRegex(ValueError, "desired_distances"):
            Point(
                index=0,
                position=np.zeros(3, dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.zeros((2, 2), dtype=float),
            )

    def test_point_rejects_motion_vectors_that_do_not_match_position_shape(self) -> None:
        with self.assertRaisesRegex(ValueError, "velocity"):
            Point(
                index=0,
                position=np.zeros(3, dtype=float),
                velocity=np.zeros(2, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.zeros(2, dtype=float),
            )

    def test_clone_copies_arrays_and_ekf_filters(self) -> None:
        point = Point(
            index=7,
            position=np.array([1.0, 2.0, 3.0], dtype=float),
            velocity=np.array([4.0, 5.0, 6.0], dtype=float),
            acceleration=np.array([7.0, 8.0, 9.0], dtype=float),
            desired_acceleration=np.array([0.5, 0.0, -0.5], dtype=float),
            desired_distances=np.array([0.0, 1.0, 2.0], dtype=float),
            ekf_filters={(1, 7): {"state": [1, 2]}},
            ekf_ready_by_pair={(7, 1): True},
            sensor_emulator=object(),
        )

        clone = point.clone()
        clone.position[0] = -1.0
        clone.ekf_filters[(1, 7)]["state"].append(3)

        self.assertIsNot(clone, point)
        self.assertIsNot(clone.position, point.position)
        self.assertIsNot(clone.velocity, point.velocity)
        self.assertIsNot(clone.acceleration, point.acceleration)
        self.assertIsNot(clone.desired_acceleration, point.desired_acceleration)
        self.assertIsNot(clone.desired_distances, point.desired_distances)
        self.assertIsNot(clone.ekf_filters, point.ekf_filters)
        self.assertIs(clone.sensor_emulator, point.sensor_emulator)
        self.assertIsNot(clone.ekf_ready_by_pair, point.ekf_ready_by_pair)
        self.assertEqual(point.position[0], 1.0)
        self.assertEqual(point.ekf_filters[(1, 7)]["state"], [1, 2])
        self.assertEqual(point.ekf_ready_by_pair[(1, 7)], True)

    def test_clone_for_step_copies_motion_state_but_shares_live_filters(self) -> None:
        live_filter = {"state": [1, 2]}
        point = Point(
            index=0,
            position=np.asarray([1.0, 2.0, 3.0], dtype=float),
            velocity=np.zeros(3, dtype=float),
            acceleration=np.zeros(3, dtype=float),
            desired_acceleration=np.zeros(3, dtype=float),
            desired_distances=np.asarray([0.0, 1.0], dtype=float),
            ekf_filters={(0, 1): live_filter},
            ekf_ready_by_pair={(0, 1): True},
        )

        clone = point.clone_for_step()
        clone.position[0] = -1.0
        clone.ekf_ready_by_pair[(0, 1)] = False

        self.assertIsNot(clone, point)
        self.assertIsNot(clone.position, point.position)
        self.assertIsNot(clone.velocity, point.velocity)
        self.assertIsNot(clone.acceleration, point.acceleration)
        self.assertIsNot(clone.desired_acceleration, point.desired_acceleration)
        self.assertIsNot(clone.desired_distances, point.desired_distances)
        self.assertIsNot(clone.ekf_filters, point.ekf_filters)
        self.assertIs(clone.ekf_filters[(0, 1)], live_filter)
        self.assertIsNot(clone.ekf_ready_by_pair, point.ekf_ready_by_pair)
        self.assertTrue(point.ekf_ready_by_pair[(0, 1)])
        self.assertEqual(point.position[0], 1.0)


if __name__ == "__main__":
    unittest.main()

