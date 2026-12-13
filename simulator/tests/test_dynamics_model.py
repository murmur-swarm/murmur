from __future__ import annotations

import unittest

import numpy as np

from simulator.config import SimulationConfig
from simulator.core.dynamics import DynamicsModel
from simulator.core.models import Point


class DynamicsModelTests(unittest.TestCase):
    def test_constructor_initializes_zero_lag_taus_when_nominal_tau_is_zero(self) -> None:
        cfg = SimulationConfig(seed=11)
        cfg.runtime.acceleration_lag_tau = 0.0

        model = DynamicsModel(cfg=cfg, rng=np.random.default_rng(11))
        model.initialize_lag_taus(0)

        np.testing.assert_allclose(model.lag_taus, np.zeros(0, dtype=float), atol=1e-12)

    def test_integrate_point_dynamics_uses_point_desired_acceleration(self) -> None:
        cfg = SimulationConfig(seed=12)
        cfg.runtime.dt = 0.1
        cfg.runtime.acceleration_lag_tau = 0.0
        cfg.runtime.max_speed = 100.0
        cfg.runtime.max_acceleration = 100.0
        model = DynamicsModel(cfg=cfg, rng=np.random.default_rng(12))
        model.initialize_lag_taus(1)
        point = Point(
            index=0,
            position=np.asarray([1.0, 2.0, 3.0], dtype=float),
            velocity=np.zeros(3, dtype=float),
            acceleration=np.zeros(3, dtype=float),
            desired_acceleration=np.asarray([2.0, 0.0, 0.0], dtype=float),
            desired_distances=np.asarray([0.0], dtype=float),
        )

        updated = model.integrate_point_dynamics(point=point)

        self.assertIs(updated, point)
        np.testing.assert_allclose(updated.position, np.asarray([1.02, 2.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(updated.velocity, np.asarray([0.2, 0.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(updated.acceleration, np.asarray([2.0, 0.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(updated.desired_acceleration, point.desired_acceleration, atol=1e-12)

    def test_integrate_point_dynamics_clamps_speed_and_acceleration(self) -> None:
        cfg = SimulationConfig(seed=13)
        cfg.runtime.dt = 1.0
        cfg.runtime.acceleration_lag_tau = 0.0
        cfg.runtime.max_speed = 3.0
        cfg.runtime.max_acceleration = 4.0
        model = DynamicsModel(cfg=cfg, rng=np.random.default_rng(13))
        model.initialize_lag_taus(2)
        point = Point(
            index=1,
            position=np.zeros(3, dtype=float),
            velocity=np.zeros(3, dtype=float),
            acceleration=np.zeros(3, dtype=float),
            desired_acceleration=np.asarray([10.0, 0.0, 0.0], dtype=float),
            desired_distances=np.asarray([0.0, 0.0], dtype=float),
        )

        updated = model.integrate_point_dynamics(point=point)

        self.assertIs(updated, point)
        self.assertAlmostEqual(float(np.linalg.norm(updated.acceleration)), 3.0, places=12)
        self.assertAlmostEqual(float(np.linalg.norm(updated.velocity)), 3.0, places=12)

    def test_speed_limit_relative_to_reference_velocity(self) -> None:
        """speed_limit_reference='formation': common motion is never limited."""
        cfg = SimulationConfig(seed=14)
        cfg.runtime.dt = 1.0
        cfg.runtime.acceleration_lag_tau = 0.0
        cfg.runtime.max_speed = 3.0
        cfg.runtime.max_acceleration = 100.0
        model = DynamicsModel(cfg=cfg, rng=np.random.default_rng(14))
        model.initialize_lag_taus(1)

        def point() -> Point:
            return Point(
                index=0,
                position=np.zeros(3, dtype=float),
                velocity=np.asarray([10.0, 0.0, 0.0], dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.asarray([0.0, 5.0, 0.0], dtype=float),
                desired_distances=np.asarray([0.0], dtype=float),
            )

        reference = np.asarray([10.0, 0.0, 0.0])
        updated = model.integrate_point_dynamics(point(), reference)
        np.testing.assert_allclose(updated.velocity, [10.0, 3.0, 0.0], atol=1e-12)
        absolute = model.integrate_point_dynamics(point())
        self.assertAlmostEqual(float(np.linalg.norm(absolute.velocity)), 3.0, places=12)

    def test_integrate_point_dynamics_requires_valid_point_index(self) -> None:
        cfg = SimulationConfig(seed=14)
        model = DynamicsModel(cfg=cfg, rng=np.random.default_rng(14))
        model.initialize_lag_taus(1)
        point = Point(
            index=None,
            position=np.zeros(3, dtype=float),
            velocity=np.zeros(3, dtype=float),
            acceleration=np.zeros(3, dtype=float),
            desired_acceleration=np.zeros(3, dtype=float),
            desired_distances=np.asarray([0.0], dtype=float),
        )

        with self.assertRaisesRegex(ValueError, "Point.index"):
            model.integrate_point_dynamics(point=point)


if __name__ == "__main__":
    unittest.main()

