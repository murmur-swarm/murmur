"""WP2 step 4: integral action in the pair guidance law, Gauss-Markov tilt bias."""

from __future__ import annotations

import unittest

import numpy as np

from simulator.control import LocalPairGuidanceInput, calculate_relative_pair_acceleration
from simulator.estimation.swarm_ekf import SwarmEKF, SwarmEKFConfig
from simulator.tests.test_swarm_ekf_rotation import IMU_CFG

POSITIONS = np.array([[0.0, 0.0, 0.0], [5.0, 1.0, 0.5], [2.0, 4.0, 1.0]])
DESIRED = np.array([[0.0, 5.0, 4.0], [5.0, 0.0, 4.5], [4.0, 4.5, 0.0]])
DESIRED_ALT = np.array([[0.0, 0.4, 1.1], [-0.4, 0.0, 0.7], [-1.1, -0.7, 0.0]])


def _states(positions: np.ndarray) -> dict:
    n = positions.shape[0]
    return {
        (a, b): (positions[b] - positions[a], np.zeros(3))
        for a in range(n)
        for b in range(a + 1, n)
    }


def _accel(i: int, positions: np.ndarray, *, gain: float, state: dict | None, **extra) -> np.ndarray:
    gi = LocalPairGuidanceInput(
        point_index=i,
        dimension=3,
        spatial_dimension=3,
        speed_coef=0.25,
        current_velocity=np.zeros(3),
        dt=0.01,
        desired_distances=DESIRED[i],
        desired_relative_altitudes=DESIRED_ALT[i],
        ekf_filters={},
        ekf_ready_by_pair={},
        oracle_relative_states=_states(positions),
        integral_gain=gain,
        integral_state=state,
        control_interval_s=0.1,
        **extra,
    )
    return calculate_relative_pair_acceleration(gi)


class PairIntegralGuidanceTests(unittest.TestCase):
    def test_zero_gain_is_unchanged_and_leaves_state_alone(self) -> None:
        state: dict = {}
        base = _accel(0, POSITIONS, gain=0.0, state=None)
        with_state = _accel(0, POSITIONS, gain=0.0, state=state)
        np.testing.assert_array_equal(base, with_state)
        self.assertEqual(state, {})

    def test_integral_terms_are_equal_and_opposite_and_sum_to_zero(self) -> None:
        states = [{} for _ in range(3)]
        for _ in range(20):
            total = sum(_accel(i, POSITIONS, gain=0.3, state=states[i]) for i in range(3))
            np.testing.assert_allclose(total, np.zeros(3), atol=1e-12)
        # Every endpoint holds the same canonical integrator values.
        np.testing.assert_array_equal(states[0][(0, 1)], states[1][(0, 1)])
        np.testing.assert_array_equal(states[1][(1, 2)], states[2][(1, 2)])
        # The integral part is the difference to the PD law.
        diff = _accel(0, POSITIONS, gain=0.3, state=states[0]) - _accel(0, POSITIONS, gain=0.0, state=None)
        self.assertGreater(float(np.linalg.norm(diff)), 0.0)

    def test_integrates_error_times_interval(self) -> None:
        state: dict = {}
        _accel(0, POSITIONS, gain=0.5, state=state)
        r = POSITIONS[1] - POSITIONS[0]
        e = float(np.linalg.norm(r)) - DESIRED[0, 1]
        e_h = r[2] - DESIRED_ALT[0, 1]
        np.testing.assert_allclose(state[(0, 1)], [0.1 * e, 0.1 * e_h])

    def test_anti_windup_band_and_clamp(self) -> None:
        # Errors outside the band are not integrated.
        state: dict = {}
        _accel(0, POSITIONS, gain=0.5, state=state, integral_error_band_m=1e-3)
        np.testing.assert_array_equal(state[(0, 1)], np.zeros(2))
        # k_i |I| never exceeds the limit.
        state = {}
        for _ in range(500):
            _accel(0, POSITIONS, gain=0.5, state=state, integral_error_band_m=10.0, integral_limit=0.2)
        for value in state.values():
            self.assertTrue(np.all(0.5 * np.abs(value) <= 0.2 + 1e-12))
        self.assertAlmostEqual(float(np.max(0.5 * np.abs(state[(0, 2)]))), 0.2)


def _gm_ekf(**extra) -> SwarmEKF:
    cfg = {
        **IMU_CFG,
        "observability_constrained": True,
        "horizontal_bias_extra_std": 0.17,
        "horizontal_bias_time_constant_s": 20.0,
        **extra,
    }
    return SwarmEKF(initial_positions=POSITIONS, spatial_dimension=3, cfg=SwarmEKFConfig(**cfg))


class GaussMarkovTiltBiasTests(unittest.TestCase):
    def test_layout_and_initial_covariance(self) -> None:
        ekf = _gm_ekf()
        h = ekf._half
        self.assertEqual(ekf.x.size, 3 * h + 2 * (ekf.n_points - 1))
        gm = ekf.P[3 * h :, 3 * h :]
        np.testing.assert_allclose(np.diag(gm), 2 * 0.17**2)  # relative: 2 sigma^2
        # IMU bias block has no tilt part.
        np.testing.assert_allclose(np.diag(ekf.P[2 * h : 3 * h, 2 * h : 3 * h]), 2 * 0.05**2)
        with self.assertRaises(ValueError):
            _gm_ekf(horizontal_bias_extra_random_walk=0.05)

    def test_stationary_variance_and_decay(self) -> None:
        ekf = _gm_ekf()
        h = ekf._half
        ekf.x[3 * h] = 0.3
        for k in range(1, 201):
            ekf.predict_to(0.5 * k)  # 100 s = 5 tau, no updates
        gm = ekf.P[3 * h :, 3 * h :]
        np.testing.assert_allclose(np.diag(gm), 2 * 0.17**2, rtol=1e-9)
        self.assertAlmostEqual(ekf.x[3 * h], 0.3 * np.exp(-100.0 / 20.0), places=12)

    def test_total_bias_adds_tilt_states_on_xy(self) -> None:
        ekf = _gm_ekf()
        h = ekf._half
        ekf.x[2 * h : 3 * h] = np.arange(h) * 0.01
        ekf.x[3 * h :] = [0.1, -0.2, 0.3, 0.4]
        np.testing.assert_allclose(ekf.bias_of(1), [0.1, -0.19, 0.02])
        np.testing.assert_allclose(ekf.bias_of(2), [0.33, 0.44, 0.05])
        T = ekf._total_bias_map()
        np.testing.assert_allclose(ekf.total_bias_covariance(), T @ ekf.P @ T.T)

    def test_rotation_generator_is_a_symmetry_of_the_prediction(self) -> None:
        """Phi n(x) = n(Phi x + input) with held accelerations (exact OC symmetry)."""
        ekf = _gm_ekf()
        rng = np.random.default_rng(3)
        ekf.x = ekf.x + rng.normal(0.0, 0.1, ekf.x.size)
        for k in range(3):
            ekf.set_acceleration(k, rng.normal(0.0, 0.3, 3))
        dt = 0.01
        n_before = ekf.rotation_generator()
        eps = 1e-6
        a, b = ekf.copy(), ekf.copy()
        b.x = b.x + eps * n_before
        a.predict_to(dt)
        b.predict_to(dt)
        np.testing.assert_allclose((b.x - a.x) / eps, a.rotation_generator(), atol=1e-6)

    def test_copies_stay_identical(self) -> None:
        a, b = _gm_ekf(rotation_std_cap_deg=5.0), _gm_ekf(rotation_std_cap_deg=5.0)
        for f in (a, b):
            for k in range(1, 30):
                f.apply_broadcast(
                    0.01 * k,
                    accelerations={1: np.array([0.0, 0.01 * k, 0.0]), 2: np.array([0.02, 0.0, 0.0])},
                    ranges={(0, 1): 5.1, (1, 2): 4.4},
                )
        np.testing.assert_array_equal(a.x, b.x)
        np.testing.assert_array_equal(a.P, b.P)

    def test_without_time_constant_the_random_walk_path_is_unchanged(self) -> None:
        cfg = {
            **IMU_CFG,
            "horizontal_bias_extra_std": 0.17,
            "horizontal_bias_extra_random_walk": 0.05,
            "horizontal_bias_time_constant_s": 0.0,
        }
        f = SwarmEKF(initial_positions=POSITIONS, spatial_dimension=3, cfg=SwarmEKFConfig(**cfg))
        self.assertEqual(f.x.size, 3 * f._half)
        f.set_acceleration(1, np.array([0.1, 0.0, 0.0]))
        f.predict_to(1.0)
        np.testing.assert_array_equal(f.bias_of(1), f.x[2 * f._half : 2 * f._half + 3])


if __name__ == "__main__":
    unittest.main()
