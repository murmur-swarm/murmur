"""WP2 step 2: accelerometer model, bias states, OC update and dither."""

from __future__ import annotations

import unittest

import numpy as np

from simulator.config import SimulationConfig
from simulator.control.dither import FormationDither
from simulator.core.models import Point
from simulator.core.sensors import SensorEmulator
from simulator.estimation.swarm_ekf import SwarmEKF, SwarmEKFConfig

IMU_CFG = dict(
    process_acceleration_std=0.0,
    acceleration_noise_std=0.05,
    acceleration_sample_period_s=0.01,
    measurement_range_std=0.04,
    barometer_noise_std=0.08,
    initial_position_std=0.1,
    initial_velocity_std=0.2,
    estimate_acceleration_bias=True,
    acceleration_bias_std=0.05,
    acceleration_bias_random_walk=1e-3,
    acceleration_sample_covers_elapsed_interval=True,
)


def _points(n: int) -> list[Point]:
    return [
        Point(
            index=i,
            position=np.array([3.0 * i, 0.0, 0.0]),
            velocity=np.zeros(3),
            acceleration=np.array([0.1 * i, -0.2, 0.0]),
            desired_acceleration=np.zeros(3),
            desired_distances=np.zeros(n),
        )
        for i in range(n)
    ]


def _emulators(cfg: SimulationConfig, n: int) -> list[SensorEmulator]:
    rng = np.random.default_rng(5)
    return [SensorEmulator(point_index=i, cfg=cfg, rng=rng) for i in range(n)]


class AccelerometerBiasModelTests(unittest.TestCase):
    def test_bias_is_shared_across_emulators_and_leaves_noise_stream_unchanged(self) -> None:
        n = 4
        streams = {}
        for bias in (0.0, 0.05):
            cfg = SimulationConfig(seed=7)
            cfg.sensors.acceleration_update_rate_hz = 100.0
            cfg.sensors.acceleration_bias_std = bias
            cfg.sensors.acceleration_bias_random_walk = 1e-3 if bias else 0.0
            emulators = _emulators(cfg, n)
            points = _points(n)
            ranges, accs = [], []
            for _ in range(50):
                for em in emulators:
                    m = em.get_measurements(points)
                    ranges += [s.value for s in m.range_measurements]
                    accs += [(em.point_index, s.measurement_id.source_index, s.value) for s in m.acceleration_measurements]
            streams[bias] = (ranges, accs, emulators)
        self.assertEqual(streams[0.0][0], streams[0.05][0])  # range noise untouched
        emulators = streams[0.05][2]
        for drone in range(n):
            values = [em.acceleration_bias_of(drone) for em in emulators[: drone + 1]]
            for v in values[1:]:
                np.testing.assert_array_equal(v, values[0])
            self.assertGreater(float(np.linalg.norm(values[0])), 0.0)
        # Without bias the emulator reports none.
        self.assertIsNone(streams[0.0][2][0].acceleration_bias_of(0))


def _matched_monte_carlo(extra: dict, runs: int = 30, steps: int = 400, d: int = 2):
    """5 drones, biased noisy accelerometers, persistent random excitation, noisy ranges
    (+ barometers in 3-D). Returns per-run (rotation-direction NEES, rest NEES/dof,
    bias NEES/dof) at the end of the horizon."""
    n, dt = 5, 0.01
    cfg = SwarmEKFConfig(**{**IMU_CFG, **extra})
    nominal = 10.0 * np.asarray(
        [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0.5, 0.5, 0.6]], dtype=float
    )[:, :d]
    out = []
    for run in range(runs):
        rng = np.random.default_rng(300 + run)
        p = nominal + rng.normal(0.0, cfg.initial_position_std, (n, d))
        v = rng.normal(0.0, cfg.initial_velocity_std, (n, d))
        b = rng.normal(0.0, cfg.acceleration_bias_std, (n, d))
        ekf = SwarmEKF(initial_positions=nominal, spatial_dimension=d, cfg=cfg)
        a = np.zeros((n, d))
        for k in range(1, steps + 1):
            if k % 20 == 1:
                a = rng.normal(0.0, 0.5, (n, d))
            p = p + v * dt + 0.5 * a * dt * dt
            v = v + a * dt
            b = b + rng.normal(0.0, cfg.acceleration_bias_random_walk * np.sqrt(dt), (n, d))
            measured = a + b + rng.normal(0.0, cfg.acceleration_noise_std, (n, d))
            ranges = baro = None
            if k % 10 == 0:
                ranges = {
                    (i, j): float(np.linalg.norm(p[j] - p[i]) + rng.normal(0.0, 0.04))
                    for i in range(n)
                    for j in range(i + 1, n)
                }
                if d == 3:
                    baro = {i: float(p[i, 2] + rng.normal(0.0, 0.08)) for i in range(n)}
            ekf.apply_broadcast(
                k * dt, accelerations={i: measured[i] for i in range(n)}, ranges=ranges, barometers=baro
            )
        h = ekf._half
        m = 2 * h
        truth = ekf.true_state_vector(p, v)
        e, P = ekf.x[:m] - truth, ekf.P[:m, :m]
        g = ekf.rotation_generator(np.concatenate([truth, ekf.x[m:]]))[:m]
        g = g / np.linalg.norm(g)
        rot = float((g @ e) ** 2 / (g @ P @ g))
        proj = np.eye(m) - np.outer(g, g)
        rest = float((proj @ e) @ np.linalg.pinv(proj @ P @ proj, rcond=1e-10) @ (proj @ e)) / (m - 1)
        eb, Pb = ekf.x[m:] - (b[1:] - b[0]).ravel(), ekf.P[m:, m:]
        out.append((rot, rest, float(eb @ np.linalg.solve(Pb, eb)) / eb.size))
    return np.asarray(out)


class BiasStateFilterTests(unittest.TestCase):
    def test_bias_states_consistent_except_along_rotation(self) -> None:
        """Matched model, 4 s, persistent excitation: the plain EKF is overconfident
        along the common rotation (range-only linearization; in 2-D this also
        leaks into the biases); the OC variant is consistent in all three parts."""
        for d in (2, 3):
            plain = _matched_monte_carlo({}, d=d).mean(axis=0)
            oc = _matched_monte_carlo({"observability_constrained": True}, d=d).mean(axis=0)
            self.assertLess(plain[1], 1.6, f"{d}-D shape NEES/dof {plain[1]:.2f}")
            self.assertGreater(plain[0], 2.0, f"{d}-D plain rotation NEES {plain[0]:.2f}")
            self.assertLess(abs(oc[0] - 1.0), 0.4, f"{d}-D OC rotation NEES {oc[0]:.2f}")
            self.assertLess(oc[1], 1.6, f"{d}-D OC shape NEES/dof {oc[1]:.2f}")
            self.assertLess(abs(oc[2] - 1.0), 0.25, f"{d}-D OC bias NEES/dof {oc[2]:.2f}")

    def test_without_bias_states_old_layout_is_unchanged(self) -> None:
        ekf = SwarmEKF(initial_positions=np.eye(3) * 5.0, spatial_dimension=2, cfg=SwarmEKFConfig())
        self.assertEqual(ekf.x.size, 2 * 2 * 2)
        np.testing.assert_array_equal(ekf.bias_of(1), np.zeros(2))


class ObservabilityConstrainedTests(unittest.TestCase):
    def test_constant_inputs_keep_rotation_a_symmetry(self) -> None:
        """Phi maps the rotation generator of x to the generator of Phi x (constant u)."""
        ekf = SwarmEKF(
            initial_positions=np.array([[0.0, 0.0], [5.0, 1.0], [2.0, 4.0]]),
            initial_velocities=np.array([[0.0, 0.0], [0.1, 0.2], [-0.3, 0.1]]),
            spatial_dimension=2,
            cfg=SwarmEKFConfig(**{**IMU_CFG, "observability_constrained": True}),
        )
        ekf.x[2 * ekf._half :] = [0.01, -0.02, 0.03, 0.0]
        for k, a in enumerate(([0.0, 0.1], [0.2, -0.1], [0.05, 0.3])):
            ekf.set_acceleration(k, np.asarray(a))
        n0 = ekf.rotation_generator()
        eps = 1e-6
        rotated = ekf.copy()
        rotated.x = ekf.x + eps * n0
        ekf.predict_to(0.5)
        rotated.predict_to(0.5)
        np.testing.assert_allclose((rotated.x - ekf.x) / eps, ekf.rotation_generator(), atol=1e-6)

    def test_range_jacobian_annihilates_generator(self) -> None:
        ekf = SwarmEKF(
            initial_positions=np.array([[0.0, 0.0], [5.0, 1.0], [2.0, 4.0]]),
            initial_velocities=np.array([[0.0, 0.0], [0.1, 0.2], [-0.3, 0.1]]),
            spatial_dimension=2,
            cfg=SwarmEKFConfig(**{**IMU_CFG, "observability_constrained": True}),
        )
        g = ekf.rotation_generator()
        r = ekf.position_of(2) - ekf.position_of(1)
        H = np.zeros(ekf.x.size)
        H[ekf._pos_slice(2)] = r / np.linalg.norm(r)
        H[ekf._pos_slice(1)] = -r / np.linalg.norm(r)
        self.assertAlmostEqual(float(H @ g), 0.0, places=12)

    def test_oc_requires_bias_states(self) -> None:
        with self.assertRaises(ValueError):
            SwarmEKF(
                initial_positions=np.eye(3),
                spatial_dimension=2,
                cfg=SwarmEKFConfig(observability_constrained=True),
            )


class DitherTests(unittest.TestCase):
    def test_derivatives_and_distinct_frequencies(self) -> None:
        dither = FormationDither.spread(6, amplitude_m=0.03)
        self.assertEqual(len(set(np.round(dither.frequencies_hz, 9))), 6)
        h = 1e-5
        for k in range(6):
            p0, v0, a0, j0 = dither.derivatives(k, 1.3)
            p1, v1, a1, _ = dither.derivatives(k, 1.3 + h)
            np.testing.assert_allclose((p1 - p0) / h, v0, atol=1e-5)
            np.testing.assert_allclose((v1 - v0) / h, a0, atol=1e-4)
            np.testing.assert_allclose((a1 - a0) / h, j0, atol=1e-3)
            np.testing.assert_allclose(dither.derivatives(k, 0.0)[0], 0.0, atol=1e-15)
            self.assertLessEqual(float(np.max(np.abs(p0))), 2 * 0.03 + 1e-12)


if __name__ == "__main__":
    unittest.main()
