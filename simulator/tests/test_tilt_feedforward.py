"""WP2 step 5: Gauss-Markov tilt bias as the default, tilt feedforward."""

from __future__ import annotations

import unittest
from dataclasses import replace

import numpy as np

from simulator.config import SimulationConfig
from simulator.config.validation import _validate_simulation_config as validate_simulation_config
from simulator.estimation.swarm_ekf import SwarmEKF, SwarmEKFConfig
from simulator.tests.test_swarm_ekf_rotation import IMU_CFG

POSITIONS = np.array([[0.0, 0.0, 0.0], [5.0, 1.0, 0.5], [2.0, 4.0, 1.0], [-3.0, 2.0, 0.0]])


def _ekf(**extra) -> SwarmEKF:
    cfg = {**IMU_CFG, "observability_constrained": True, **extra}
    return SwarmEKF(initial_positions=POSITIONS, spatial_dimension=3, cfg=SwarmEKFConfig(**cfg))


class GaussMarkovDefaultTests(unittest.TestCase):
    def test_default_is_gauss_markov_once_a_tilt_part_is_configured(self) -> None:
        self.assertEqual(SwarmEKFConfig().horizontal_bias_time_constant_s, 20.0)
        plain = _ekf()
        self.assertFalse(plain.has_tilt_states)  # no tilt std -> no GM states
        self.assertEqual(plain.x.size, 3 * plain._half)
        tilt = _ekf(horizontal_bias_extra_std=0.17)
        self.assertTrue(tilt.has_tilt_states)
        self.assertEqual(tilt.x.size, 3 * tilt._half + 2 * (tilt.n_points - 1))

    def test_random_walk_needs_an_explicit_opt_out(self) -> None:
        with self.assertRaises(ValueError):
            _ekf(horizontal_bias_extra_std=0.17, horizontal_bias_extra_random_walk=0.05)
        rw = _ekf(
            horizontal_bias_extra_std=0.17,
            horizontal_bias_extra_random_walk=0.05,
            horizontal_bias_time_constant_s=0.0,
        )
        self.assertFalse(rw.has_tilt_states)

    def test_no_bias_states_and_no_tilt_is_unchanged(self) -> None:
        f = SwarmEKF(initial_positions=POSITIONS, spatial_dimension=2)
        self.assertEqual(f.x.size, 2 * f._half)


class TiltFeedforwardTests(unittest.TestCase):
    def setUp(self) -> None:
        self.ekf = _ekf(horizontal_bias_extra_std=0.17)
        h = self.ekf._half
        self.gamma = np.array([[0.1, -0.2], [0.3, 0.05], [-0.15, 0.12]])  # gamma_k - gamma_0, k = 1..3
        self.ekf.x[3 * h :] = self.gamma.ravel()

    def test_drone1_reference_returns_own_relative_tilt(self) -> None:
        np.testing.assert_array_equal(self.ekf.tilt_feedforward(0), np.zeros(2))
        for k in range(1, 4):
            np.testing.assert_array_equal(self.ekf.tilt_feedforward(k), self.gamma[k - 1])
            np.testing.assert_array_equal(self.ekf.tilt_of(k), self.gamma[k - 1])

    def test_mean_reference_has_zero_sum_and_the_same_differences(self) -> None:
        drone1 = np.array([self.ekf.tilt_feedforward(k, "drone1") for k in range(4)])
        mean = np.array([self.ekf.tilt_feedforward(k, "mean") for k in range(4)])
        np.testing.assert_allclose(mean.sum(axis=0), 0.0, atol=1e-15)
        np.testing.assert_allclose(mean - mean[0], drone1 - drone1[0], atol=1e-15)

    def test_residual_is_common_mode_for_a_perfect_estimate(self) -> None:
        """Physical -gamma_k plus the feedforward leaves the same value on every drone."""
        rng = np.random.default_rng(5)
        gamma_abs = rng.normal(0.0, 0.17, size=(4, 2))
        self.ekf.x[3 * self.ekf._half :] = (gamma_abs[1:] - gamma_abs[0]).ravel()
        for reference, expected in (("drone1", -gamma_abs[0]), ("mean", -gamma_abs.mean(axis=0))):
            left = np.array([-gamma_abs[k] + self.ekf.tilt_feedforward(k, reference) for k in range(4)])
            np.testing.assert_allclose(left, np.broadcast_to(expected, left.shape), atol=1e-12)

    def test_errors(self) -> None:
        with self.assertRaises(ValueError):
            _ekf().tilt_feedforward(1)  # no GM states
        with self.assertRaises(ValueError):
            self.ekf.tilt_feedforward(1, "centroid")


class EngineFeedforwardTests(unittest.TestCase):
    def test_validation_and_defaults(self) -> None:
        cfg = SimulationConfig()
        self.assertEqual(cfg.runtime.guidance_tilt_feedforward, "mean")  # WP2 step 6 default
        validate_simulation_config(cfg)  # no-op without a swarm tilt model, still valid
        cfg.runtime.guidance_tilt_feedforward = "sideways"
        with self.assertRaises(ValueError):
            validate_simulation_config(cfg)
        cfg = SimulationConfig()
        cfg.runtime.speed_limit_reference = "centroid"
        with self.assertRaises(ValueError):
            validate_simulation_config(cfg)

    def test_mean_default_is_a_no_op_without_tilt_states(self) -> None:
        from simulator.experiments.ekf_ladder_diagnostic import Case, build_runner

        _, engine = build_runner(Case("hexagon_2d", 1, "swarm", variant="imu", duration_s=1.0))
        self.assertEqual(engine.cfg.runtime.guidance_tilt_feedforward, "mean")
        self.assertFalse(engine.swarm_filters[0].has_tilt_states)
        engine.control_strategy.compute_desired_acceleration = lambda i, p: np.zeros(3)
        engine.step()
        np.testing.assert_array_equal(engine.tilt_feedforward_applied, 0.0)

    def test_command_gets_the_own_copy_feedforward(self) -> None:
        from simulator.experiments.ekf_ladder_diagnostic import Case, build_runner

        case = Case(
            "hexagon_2d", 1, "swarm", variant="imu", duration_s=1.0, tilt_deg=1.0, tilt_tuned=True,
            tilt_feedforward="drone1",
        )
        _, engine = build_runner(case)
        self.assertTrue(all(f.has_tilt_states for f in engine.swarm_filters))
        for f in engine.swarm_filters:  # identical copies with a nonzero tilt estimate
            f.x[3 * f._half :] = np.linspace(-0.2, 0.3, 2 * (f.n_points - 1))
        engine.control_strategy.compute_desired_acceleration = lambda i, p: np.zeros(3)
        engine.step()
        for i, point in enumerate(engine.points):
            expected = engine.swarm_filters[i].tilt_feedforward(i, "drone1")
            np.testing.assert_allclose(engine.tilt_feedforward_applied[i], expected)
            np.testing.assert_allclose(np.asarray(point.desired_acceleration)[:2], expected)
        off = replace(case, tilt_feedforward="off")
        _, engine_off = build_runner(off)
        engine_off.control_strategy.compute_desired_acceleration = lambda i, p: np.zeros(3)
        engine_off.step()
        np.testing.assert_array_equal(engine_off.tilt_feedforward_applied, 0.0)


if __name__ == "__main__":
    unittest.main()
