"""WP2 step 3: tilt-error model, horizontal bias tuning, rotation cap, dither stop."""

from __future__ import annotations

import unittest

import numpy as np

from simulator.config import SimulationConfig
from simulator.control.dither import FormationDither
from simulator.core.sensors import GRAVITY_MPS2
from simulator.estimation.swarm_ekf import SwarmEKF, SwarmEKFConfig
from simulator.tests.test_swarm_ekf_rotation import IMU_CFG, _emulators, _points


def _sample(tilt_deg: float, steps: int = 50, n: int = 4):
    cfg = SimulationConfig(seed=7)
    cfg.sensors.acceleration_update_rate_hz = 100.0
    cfg.sensors.attitude_error_std_deg = tilt_deg
    emulators = _emulators(cfg, n)
    points = _points(n)
    ranges, accs = [], {}
    for _ in range(steps):
        for em in emulators:
            m = em.get_measurements(points)
            ranges += [s.value for s in m.range_measurements]
            for s in m.acceleration_measurements:
                accs.setdefault((em.point_index, s.measurement_id.source_index), []).append(s.value)
    return ranges, accs, emulators


class AttitudeErrorModelTests(unittest.TestCase):
    def test_tilt_is_shared_horizontal_and_leaves_other_streams_unchanged(self) -> None:
        r0, a0, _ = _sample(0.0)
        r1, a1, emulators = _sample(1.0)
        self.assertEqual(r0, r1)  # range noise untouched
        for drone in range(4):
            tilts = [em.attitude_error_of(drone) for em in emulators[: drone + 1]]
            for t in tilts[1:]:
                np.testing.assert_array_equal(t, tilts[0])
            # Same drone, same emulator: the difference is exactly g * tilt on x/y.
            diff = np.asarray(a1[(0, drone)][-1]) - np.asarray(a0[(0, drone)][-1])
            np.testing.assert_allclose(diff[:2], GRAVITY_MPS2 * tilts[0], atol=1e-12)
            self.assertEqual(diff[2], 0.0)
        self.assertIsNone(_sample(0.0, steps=1)[2][0].attitude_error_of(0))

    def test_tilt_is_gauss_markov_with_requested_std(self) -> None:
        cfg = SimulationConfig(seed=3)
        cfg.sensors.acceleration_update_rate_hz = 100.0
        cfg.sensors.attitude_error_std_deg = 1.0
        cfg.sensors.attitude_error_time_constant_s = 2.0
        em = _emulators(cfg, 1)[0]
        values = np.asarray([em._attitude_error(0) for _ in range(40_000)])
        std = np.degrees(values.std(axis=0))
        np.testing.assert_allclose(std, 1.0, rtol=0.15)
        lag = 200  # one time constant
        corr = np.mean(values[lag:, 0] * values[:-lag, 0]) / np.mean(values[:, 0] ** 2)
        self.assertAlmostEqual(corr, np.exp(-1.0), delta=0.12)


def _ekf(**extra) -> SwarmEKF:
    return SwarmEKF(
        initial_positions=np.array([[0.0, 0.0, 0.0], [5.0, 1.0, 0.5], [2.0, 4.0, 1.0]]),
        spatial_dimension=3,
        cfg=SwarmEKFConfig(**{**IMU_CFG, "observability_constrained": True, **extra}),
    )


class HorizontalBiasTuningTests(unittest.TestCase):
    def test_zero_extra_is_bit_identical_and_extra_is_horizontal_only(self) -> None:
        base, same, tuned = _ekf(), _ekf(horizontal_bias_extra_std=0.0), _ekf(
            horizontal_bias_extra_std=0.2,
            horizontal_bias_extra_random_walk=0.05,
            horizontal_bias_time_constant_s=0.0,
        )
        for f in (base, same, tuned):
            f.set_acceleration(1, np.array([0.1, 0.0, 0.0]))
            f.predict_to(1.0)
        np.testing.assert_array_equal(base.P, same.P)
        h = base._half
        diag_base, diag_tuned = np.diag(base.P)[2 * h :], np.diag(tuned.P)[2 * h :]
        z = np.arange(diag_base.size) % 3 == 2
        np.testing.assert_allclose(diag_tuned[z], diag_base[z])
        self.assertTrue(np.all(diag_tuned[~z] > diag_base[~z] + 0.04))


class RotationCapTests(unittest.TestCase):
    def test_cap_bounds_rotation_std_without_moving_the_state(self) -> None:
        ekf = _ekf(rotation_std_cap_deg=2.0, initial_position_std=1.0)
        self.assertGreater(_ekf(initial_position_std=1.0).rotation_std_deg(), 2.0)
        x0 = ekf.x.copy()
        self.assertTrue(ekf.cap_rotation_variance())
        np.testing.assert_array_equal(ekf.x, x0)
        self.assertAlmostEqual(ekf.rotation_std_deg(), 2.0, places=9)
        self.assertFalse(ekf.cap_rotation_variance())  # at the cap: no-op
        # Copies stay bit-identical through apply_broadcast with the cap.
        a, b = _ekf(rotation_std_cap_deg=2.0), _ekf(rotation_std_cap_deg=2.0)
        for f in (a, b):
            for k in range(1, 30):
                f.apply_broadcast(0.1 * k, accelerations={1: np.array([0.0, 0.01 * k, 0.0])})
        np.testing.assert_array_equal(a.P, b.P)
        self.assertLessEqual(a.rotation_std_deg(), 2.0 + 1e-9)
        self.assertGreater(a.rotation_cap_activations, 0)

    def test_cap_off_by_default(self) -> None:
        ekf = _ekf(initial_position_std=1.0)
        P0 = ekf.P.copy()
        self.assertFalse(ekf.cap_rotation_variance())
        np.testing.assert_array_equal(ekf.P, P0)


class DitherStopTests(unittest.TestCase):
    def test_dither_is_zero_after_stop(self) -> None:
        dither = FormationDither.spread(4, amplitude_m=0.02, stop_time_s=10.0)
        self.assertGreater(float(np.linalg.norm(dither.derivatives(1, 9.9)[2])), 0.0)
        for part in dither.derivatives(1, 10.0):
            np.testing.assert_array_equal(part, np.zeros(3))
        np.testing.assert_array_equal(dither.feedforward(2, 12.0, 0.2), np.zeros(3))


if __name__ == "__main__":
    unittest.main()
