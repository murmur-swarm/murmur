from __future__ import annotations

import unittest

import numpy as np

from simulator.config import SimulationConfig
from simulator.estimation.relative_range_ekf import (
    RANGE_DIAGNOSTICS_HISTORY_MAXLEN,
    RelativeRangeEKF,
    RelativeRangeEKFConfig,
    measurement_covariance,
    measurement_function,
    measurement_jacobian,
    normalized_innovation_squared,
    process_covariance,
    transition_matrix,
)
from simulator.core.models import Point
from simulator.core.sensors import SensorEmulator


class RelativeRangeEKFTests(unittest.TestCase):
    def test_three_dimensional_predict_range_and_altitude_updates(self) -> None:
        ekf = RelativeRangeEKF(
            initial_relative_position=np.asarray([3.0, 4.0, 2.0], dtype=float),
            initial_relative_velocity=np.zeros(3, dtype=float),
            spatial_dimension=3,
            cfg=RelativeRangeEKFConfig(
                measurement_range_std=0.1,
                measurement_relative_altitude_std=0.2,
            ),
        )

        ekf.predict(
            timestamp=0.0,
            control_relative_acceleration=np.asarray([0.0, 0.0, 1.0], dtype=float),
        )
        ekf.predict(
            timestamp=1.0,
            control_relative_acceleration=np.zeros(3, dtype=float),
        )
        self.assertTrue(
            ekf.update(
                timestamp=1.0,
                measured_distance=float(np.linalg.norm([3.0, 4.0, 2.5])),
            )
        )
        altitude_variance_before = float(ekf._ekf.P[2, 2])
        self.assertTrue(
            ekf.update_relative_altitude(
                timestamp=1.0,
                measured_relative_altitude=2.25,
            )
        )

        self.assertEqual(ekf.estimate.relative_position.shape, (3,))
        self.assertEqual(ekf.estimate.relative_velocity.shape, (3,))
        self.assertLess(float(ekf._ekf.P[2, 2]), altitude_variance_before)
        np.testing.assert_allclose(
            ekf.estimate.relative_position_xy,
            ekf.estimate.relative_position[:2],
            atol=1e-12,
        )

    def test_three_dimensional_matrices_have_six_state_rows(self) -> None:
        cfg = RelativeRangeEKFConfig(process_acceleration_std=0.5)
        self.assertEqual(transition_matrix(0.2, 3).shape, (6, 6))
        self.assertEqual(process_covariance(0.2, cfg, 3).shape, (6, 6))
        jacobian = measurement_jacobian(
            np.asarray([1.0, 2.0, 2.0, 0.0, 0.0, 0.0], dtype=float),
            min_range_for_update=1e-6,
        )
        np.testing.assert_allclose(
            jacobian,
            np.asarray([[1.0 / 3.0, 2.0 / 3.0, 2.0 / 3.0, 0.0, 0.0, 0.0]]),
            atol=1e-12,
        )

    def test_predict_updates_active_acceleration_without_retrospective_use(self) -> None:
        ekf = RelativeRangeEKF(initial_relative_position_xy=np.asarray([0.0, 0.0], dtype=float))

        ekf.predict(timestamp=0.0, control_relative_acceleration_xy=np.asarray([1.0, 0.0], dtype=float))
        np.testing.assert_allclose(ekf.estimate.relative_position_xy, np.asarray([0.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(ekf.estimate.relative_velocity_xy, np.asarray([0.0, 0.0], dtype=float), atol=1e-12)

        ekf.predict(timestamp=1.0, control_relative_acceleration_xy=np.asarray([10.0, 0.0], dtype=float))
        np.testing.assert_allclose(ekf.estimate.relative_position_xy, np.asarray([0.5, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(ekf.estimate.relative_velocity_xy, np.asarray([1.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(ekf.active_relative_acceleration_xy, np.asarray([10.0, 0.0], dtype=float), atol=1e-12)
        self.assertEqual(ekf.filter_time_s, 1.0)
        self.assertEqual(ekf.last_predict, 1.0)

    def test_predict_to_uses_zero_order_hold_across_multiple_range_events(self) -> None:
        ekf = RelativeRangeEKF(initial_relative_position_xy=np.asarray([0.0, 1.0], dtype=float))
        ekf.predict(timestamp=0.0, control_relative_acceleration_xy=np.asarray([2.0, 0.0], dtype=float))

        self.assertTrue(ekf.update(timestamp=0.1, measured_distance=float(np.hypot(0.01, 1.0))))
        self.assertEqual(ekf.filter_time_s, 0.1)

        self.assertTrue(ekf.update(timestamp=0.2, measured_distance=float(np.hypot(0.04, 1.0))))
        self.assertEqual(ekf.filter_time_s, 0.2)

        self.assertTrue(ekf.update(timestamp=0.3, measured_distance=float(np.hypot(0.09, 1.0))))
        self.assertEqual(ekf.filter_time_s, 0.3)

        self.assertAlmostEqual(float(ekf.estimate.relative_position_xy[0]), 0.09, places=12)
        self.assertAlmostEqual(float(ekf.estimate.relative_velocity_xy[0]), 0.6, places=12)

    def test_one_second_of_propagation_preserves_constant_acceleration_kinematics(self) -> None:
        ekf = RelativeRangeEKF(initial_relative_position_xy=np.asarray([0.0, 1.0], dtype=float))
        ekf.predict(timestamp=0.0, control_relative_acceleration_xy=np.asarray([2.0, 0.0], dtype=float))

        for timestamp in (0.25, 0.5, 0.75, 1.0):
            x_position = float(timestamp * timestamp)
            self.assertTrue(ekf.update(timestamp=timestamp, measured_distance=float(np.hypot(x_position, 1.0))))

        self.assertAlmostEqual(float(ekf.estimate.relative_position_xy[0]), 1.0, places=12)
        self.assertAlmostEqual(float(ekf.estimate.relative_velocity_xy[0]), 2.0, places=12)
        self.assertEqual(ekf.filter_time_s, 1.0)

    def test_update_advances_filter_to_measurement_time(self) -> None:
        ekf = RelativeRangeEKF(initial_relative_position_xy=np.asarray([1.0, 0.0], dtype=float))
        ekf.predict(timestamp=0.0, control_relative_acceleration_xy=np.zeros(2, dtype=float))

        updated = ekf.update(timestamp=2.0, measured_distance=1.0)

        self.assertTrue(updated)
        self.assertEqual(ekf.filter_time_s, 2.0)
        self.assertEqual(ekf.last_predict, 2.0)
        self.assertEqual(ekf.last_update, 2.0)

    def test_first_range_before_first_acceleration_uses_zero_relative_acceleration(self) -> None:
        ekf = RelativeRangeEKF(initial_relative_position_xy=np.asarray([2.0, 0.0], dtype=float))

        updated = ekf.update(timestamp=0.5, measured_distance=2.0)

        self.assertTrue(updated)
        np.testing.assert_allclose(ekf.active_relative_acceleration_xy, np.zeros(2, dtype=float), atol=1e-12)
        np.testing.assert_allclose(ekf.estimate.relative_position_xy, np.asarray([2.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(ekf.estimate.relative_velocity_xy, np.asarray([0.0, 0.0], dtype=float), atol=1e-12)
        self.assertEqual(ekf.filter_time_s, 0.5)

    def test_same_timestamp_acceleration_and_range_do_not_double_propagate(self) -> None:
        ekf = RelativeRangeEKF(initial_relative_position_xy=np.asarray([0.0, 1.0], dtype=float))
        ekf.predict(timestamp=0.0, control_relative_acceleration_xy=np.asarray([2.0, 0.0], dtype=float))
        ekf.predict(timestamp=1.0, control_relative_acceleration_xy=np.asarray([3.0, 0.0], dtype=float))

        position_before = np.asarray(ekf.estimate.relative_position_xy, dtype=float).copy()
        velocity_before = np.asarray(ekf.estimate.relative_velocity_xy, dtype=float).copy()

        self.assertTrue(ekf.update(timestamp=1.0, measured_distance=float(np.hypot(1.0, 1.0))))

        np.testing.assert_allclose(ekf.estimate.relative_position_xy, position_before, atol=1e-12)
        np.testing.assert_allclose(ekf.estimate.relative_velocity_xy, velocity_before, atol=1e-12)
        self.assertEqual(ekf.filter_time_s, 1.0)

    def test_non_monotonic_timestamp_raises_explicit_error(self) -> None:
        ekf = RelativeRangeEKF(initial_relative_position_xy=np.asarray([1.0, 0.0], dtype=float))
        ekf.predict(timestamp=1.0, control_relative_acceleration_xy=np.zeros(2, dtype=float))

        with self.assertRaisesRegex(ValueError, "predict timestamp"):
            ekf.update(timestamp=0.5, measured_distance=1.0)

    def test_update_with_non_finite_timestamp_returns_false(self) -> None:
        ekf = RelativeRangeEKF(initial_relative_position_xy=np.asarray([1.0, 0.0], dtype=float))

        updated = ekf.update(timestamp=float("nan"), measured_distance=1.0)

        self.assertFalse(updated)
        self.assertEqual(ekf.filter_time_s, 0.0)
        self.assertIsNone(ekf.last_update)
        self.assertFalse(ekf.ready)

    def test_measurement_covariance_is_range_variance_only(self) -> None:
        cfg = RelativeRangeEKFConfig(
            measurement_range_std=0.42,
            process_acceleration_std=7.5,
        )

        covariance = measurement_covariance(cfg)

        np.testing.assert_allclose(covariance, np.asarray([[0.42 ** 2]], dtype=float), atol=1e-12)

    def test_simulation_config_separates_sensor_and_process_acceleration_noise(self) -> None:
        cfg = SimulationConfig()
        cfg.sensors.distance_noise_std = 0.42
        cfg.sensors.acceleration_sensor_noise_std = 1.25
        cfg.sensors.ekf_process_acceleration_std = 0.33

        ekf_cfg = RelativeRangeEKFConfig.from_simulation_config(cfg)

        self.assertEqual(ekf_cfg.measurement_range_std, 0.42)
        self.assertEqual(ekf_cfg.process_acceleration_std, 0.33)
        self.assertEqual(cfg.sensors.acceleration_noise_std, 1.25)

    def test_process_covariance_is_independent_of_measurement_range_std(self) -> None:
        low_range_cfg = RelativeRangeEKFConfig(
            process_acceleration_std=0.33,
            measurement_range_std=0.1,
        )
        high_range_cfg = RelativeRangeEKFConfig(
            process_acceleration_std=0.33,
            measurement_range_std=9.0,
        )

        np.testing.assert_allclose(
            process_covariance(0.2, low_range_cfg),
            process_covariance(0.2, high_range_cfg),
            atol=1e-12,
        )

    def test_process_covariance_matches_continuous_white_noise_model(self) -> None:
        cfg = RelativeRangeEKFConfig(process_acceleration_std=0.5)

        covariance = process_covariance(0.2, cfg)

        q = 0.5 ** 2
        expected = q * np.asarray(
            [
                [0.2 ** 3 / 3.0, 0.0, 0.2 ** 2 / 2.0, 0.0],
                [0.0, 0.2 ** 3 / 3.0, 0.0, 0.2 ** 2 / 2.0],
                [0.2 ** 2 / 2.0, 0.0, 0.2, 0.0],
                [0.0, 0.2 ** 2 / 2.0, 0.0, 0.2],
            ],
            dtype=float,
        )
        np.testing.assert_allclose(covariance, expected, atol=1e-12)

    def test_process_covariance_is_rate_invariant_over_fixed_horizon(self) -> None:
        cfg = RelativeRangeEKFConfig(process_acceleration_std=0.35)
        horizon_s = 1.0
        step_s = 0.1

        covariance = np.zeros((4, 4), dtype=float)
        for _ in range(int(horizon_s / step_s)):
            transition = transition_matrix(step_s)
            covariance = transition @ covariance @ transition.T + process_covariance(step_s, cfg)

        np.testing.assert_allclose(covariance, process_covariance(horizon_s, cfg), atol=1e-12)

    def test_relative_acceleration_sensor_variance_matches_two_independent_sensors(self) -> None:
        cfg = SimulationConfig(seed=7)
        cfg.sensors.acceleration_sensor_noise_std = 0.7
        emulator = SensorEmulator(
            point_index=0,
            cfg=cfg,
            rng=np.random.default_rng(123),
        )
        points = [
            Point(
                index=0,
                position=np.zeros(3, dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.zeros(2, dtype=float),
            ),
            Point(
                index=1,
                position=np.zeros(3, dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.zeros(2, dtype=float),
            ),
        ]

        relative_x_samples: list[float] = []
        for _ in range(4000):
            measurements = emulator._build_acceleration_measurements(points, timestamp_s=0.0)
            relative_x_samples.append(float(measurements[1].value[0] - measurements[0].value[0]))

        empirical_variance = float(np.var(np.asarray(relative_x_samples, dtype=float)))
        expected_variance = 2.0 * (cfg.sensors.acceleration_sensor_noise_std ** 2)
        self.assertAlmostEqual(empirical_variance, expected_variance, delta=0.08)

    def test_normalized_innovation_squared_matches_scalar_formula(self) -> None:
        self.assertAlmostEqual(normalized_innovation_squared(innovation=3.0, innovation_variance=4.5), 2.0, places=12)

    def test_update_records_range_diagnostics(self) -> None:
        ekf = RelativeRangeEKF(
            initial_relative_position_xy=np.asarray([3.0, 4.0], dtype=float),
            cfg=RelativeRangeEKFConfig(measurement_range_std=0.2),
        )

        updated = ekf.update(timestamp=1.25, measured_distance=5.3)

        self.assertTrue(updated)
        diagnostics = ekf.last_range_update_diagnostics
        assert diagnostics is not None
        self.assertEqual(diagnostics.timestamp, 1.25)
        self.assertAlmostEqual(diagnostics.predicted_range, 5.0, places=12)
        self.assertAlmostEqual(diagnostics.measured_range, 5.3, places=12)
        self.assertAlmostEqual(diagnostics.innovation, 0.3, places=12)
        self.assertAlmostEqual(diagnostics.measurement_variance, 0.04, places=12)
        self.assertAlmostEqual(
            diagnostics.nis,
            normalized_innovation_squared(
                innovation=diagnostics.innovation,
                innovation_variance=diagnostics.innovation_variance,
            ),
            places=12,
        )
        self.assertEqual(len(ekf.range_update_diagnostics_history), 1)

    def test_range_diagnostics_history_discards_oldest_records(self) -> None:
        ekf = RelativeRangeEKF(
            initial_relative_position_xy=np.asarray([3.0, 4.0], dtype=float),
            cfg=RelativeRangeEKFConfig(measurement_range_std=0.2),
        )

        for update_index in range(RANGE_DIAGNOSTICS_HISTORY_MAXLEN + 7):
            self.assertTrue(
                ekf.update(
                    timestamp=float(update_index),
                    measured_distance=5.0 + update_index * 1e-6,
                )
            )

        history = ekf.range_update_diagnostics_history
        self.assertEqual(history.maxlen, RANGE_DIAGNOSTICS_HISTORY_MAXLEN)
        self.assertEqual(len(history), RANGE_DIAGNOSTICS_HISTORY_MAXLEN)
        self.assertEqual(history[0].timestamp, 7.0)
        self.assertIs(history[-1], ekf.last_range_update_diagnostics)

    def test_diagnostics_do_not_change_filter_state_update(self) -> None:
        config = RelativeRangeEKFConfig(measurement_range_std=0.2)
        instrumented = RelativeRangeEKF(
            initial_relative_position_xy=np.asarray([3.0, 4.0], dtype=float),
            cfg=config,
        )
        reference = RelativeRangeEKF(
            initial_relative_position_xy=np.asarray([3.0, 4.0], dtype=float),
            cfg=config,
        )

        updated = instrumented.update(timestamp=0.5, measured_distance=5.3)
        self.assertTrue(updated)

        reference.predict_to(0.5)
        prior_state = np.asarray(reference._ekf.x, dtype=float).copy()
        prior_covariance = np.asarray(reference._ekf.P, dtype=float).copy()
        reference._ekf.update(
            np.asarray([5.3], dtype=float),
            HJacobian=lambda x: measurement_jacobian(
                x,
                min_range_for_update=float(reference.cfg.min_range_for_update),
            ),
            Hx=measurement_function,
            R=measurement_covariance(reference.cfg),
        )

        np.testing.assert_allclose(instrumented._ekf.x, reference._ekf.x, atol=1e-12)
        np.testing.assert_allclose(instrumented._ekf.P, reference._ekf.P, atol=1e-12)
        assert instrumented.last_range_update_diagnostics is not None
        self.assertAlmostEqual(
            instrumented.last_range_update_diagnostics.trace_prior_covariance,
            float(np.trace(prior_covariance)),
            places=12,
        )
        np.testing.assert_allclose(prior_state, np.asarray([3.0, 4.0, 0.0, 0.0], dtype=float), atol=1e-12)


if __name__ == "__main__":
    unittest.main()
