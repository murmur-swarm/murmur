from __future__ import annotations

import unittest

import numpy as np

from simulator.config import GuidanceRuntimeBackend, SimulationConfig
from simulator.estimation.point_pair_estimation import (
    predict_point_pair_filters,
    update_point_pair_filters,
)
from simulator.estimation import RelativeRangeEKF
import simulator.control.relative_pair_guidance as guidance_mod
from simulator.control import RelativePairController
from simulator.scenarios.adapter import ScenarioAdapter
from simulator.core.engine import SimulationEngine
from simulator.core.models import MeasurementId, MeasurementSample, Point, PointMeasurements


class _ScenarioAdapterStub:
    def desired_distances_matrix(self, state=None) -> np.ndarray:
        del state
        raise AssertionError("desired_distances_matrix should be overridden per test")

    def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
        del point_index
        raise AssertionError("desired_distances_for_point should be overridden per test")

    def requires_algorithm_control(self, i: int) -> bool:
        del i
        return True

    def manual_control_command(
        self,
        i: int,
        *,
        point_i: np.ndarray,
        prev_velocity: np.ndarray,
        cfg: SimulationConfig,
    ):
        del i, point_i, prev_velocity, cfg
        raise AssertionError("manual_control_command should not be used for algorithm-driven points")

    def advance_all(self, iteration: int) -> None:
        del iteration


class _SensorEmulatorStub:
    def __init__(self, measurements: PointMeasurements | None = None) -> None:
        self.measurements = PointMeasurements(
            range_measurements=[],
            acceleration_measurements=[],
            barometer_measurement=None,
        ) if measurements is None else measurements

    def get_measurements(self, points: list[Point]) -> PointMeasurements:
        del points
        return self.measurements


class _RecordingController:
    def __init__(self, expected_acceleration: np.ndarray) -> None:
        self.expected_acceleration = np.asarray(expected_acceleration, dtype=float)
        self.step_calls: list[object] = []

    def step(self, guidance_input: object) -> np.ndarray:
        self.step_calls.append(guidance_input)
        return self.expected_acceleration.copy()


def _build_point(
    *,
    index: int,
    position: np.ndarray,
    desired_distances: np.ndarray,
    velocity: np.ndarray | None = None,
    ekf_filters: dict[tuple[int, int], RelativeRangeEKF] | None = None,
    ekf_ready_by_pair: dict[tuple[int, int], bool] | None = None,
    ekf_acceleration_ready_by_pair: dict[tuple[int, int], bool] | None = None,
    ekf_range_ready_by_pair: dict[tuple[int, int], bool] | None = None,
    sensor_emulator: _SensorEmulatorStub | None = None,
) -> Point:
    velocity_vector = np.zeros_like(position, dtype=float) if velocity is None else np.asarray(velocity, dtype=float)
    return Point(
        index=index,
        position=np.asarray(position, dtype=float),
        velocity=velocity_vector,
        acceleration=np.zeros_like(position, dtype=float),
        desired_acceleration=np.zeros_like(position, dtype=float),
        desired_distances=np.asarray(desired_distances, dtype=float),
        ekf_filters={} if ekf_filters is None else ekf_filters,
        ekf_ready_by_pair={} if ekf_ready_by_pair is None else ekf_ready_by_pair,
        ekf_acceleration_ready_by_pair={}
        if ekf_acceleration_ready_by_pair is None
        else ekf_acceleration_ready_by_pair,
        ekf_range_ready_by_pair={}
        if ekf_range_ready_by_pair is None
        else ekf_range_ready_by_pair,
        sensor_emulator=_SensorEmulatorStub() if sensor_emulator is None else sensor_emulator,
    )


def _ready_filter(relative_position_xy: np.ndarray) -> RelativeRangeEKF:
    ekf = RelativeRangeEKF(initial_relative_position_xy=np.asarray(relative_position_xy, dtype=float))
    ekf.ready = True
    return ekf


class EngineDesiredAccelerationTests(unittest.TestCase):
    def test_step_reads_communication_mask_once(self) -> None:
        cfg = SimulationConfig(seed=31)
        points = [
            _build_point(
                index=index,
                position=np.asarray([float(index), 0.0, 0.0]),
                desired_distances=np.ones(4, dtype=float),
            )
            for index in range(4)
        ]

        class _Adapter(_ScenarioAdapterStub):
            def __init__(self) -> None:
                self.mask_calls = 0

            def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
                return points[point_index].desired_distances

            def communication_enabled_mask(self) -> np.ndarray:
                self.mask_calls += 1
                return np.ones(len(points), dtype=bool)

        adapter = _Adapter()
        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=adapter,
            points=points,
            rng=np.random.default_rng(32),
        )

        self.assertEqual(adapter.mask_calls, 1)

        engine.step()

        self.assertEqual(adapter.mask_calls, 2)

    def test_controller_returns_desired_acceleration_from_engine_guidance_input(self) -> None:
        cfg = SimulationConfig(seed=1)
        cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.PYTHON
        cfg.runtime.speed_coef = 0.25
        cfg.runtime.guidance_velocity_noise_std = 0.0
        points = [
            _build_point(
                index=0,
                position=np.asarray([0.0, 0.0, 0.0], dtype=float),
                desired_distances=np.asarray([0.0, 1.0], dtype=float),
                ekf_filters={(0, 1): _ready_filter(np.asarray([2.0, 0.0], dtype=float))},
                ekf_ready_by_pair={(0, 1): True},
            ),
            _build_point(
                index=1,
                position=np.asarray([2.0, 0.0, 0.0], dtype=float),
                desired_distances=np.asarray([0.0, 1.0], dtype=float),
                velocity=np.asarray([0.0, 0.0, 0.0], dtype=float),
                ekf_ready_by_pair={(0, 1): False},
            ),
        ]
        class _Adapter(_ScenarioAdapterStub):
            def desired_distances_matrix(self, state=None) -> np.ndarray:
                del state
                return np.asarray([[0.0, 1.0], [1.0, 0.0]], dtype=float)

            def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
                return self.desired_distances_matrix()[int(point_index)]

        adapter = _Adapter()
        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=adapter,
            points=points,
            rng=np.random.default_rng(2),
        )

        guidance_input = engine._build_guidance_input(0)
        desired_acceleration = RelativePairController().step(guidance_input)

        self.assertEqual(desired_acceleration.shape, (3,))
        self.assertEqual(guidance_input.speed_coef, 0.25)
        self.assertEqual(guidance_input.relative_altitude_weight, 1.0)
        self.assertEqual(
            guidance_input.position_gain,
            cfg.runtime.guidance_position_gain,
        )
        self.assertEqual(
            guidance_input.velocity_gain,
            cfg.runtime.guidance_velocity_gain,
        )
        self.assertIsNone(guidance_input.oracle_relative_states)
        np.testing.assert_allclose(
            guidance_input.desired_relative_altitudes,
            np.zeros(2, dtype=float),
        )
        self.assertAlmostEqual(guidance_input.dt, cfg.runtime.dt, places=12)
        np.testing.assert_allclose(guidance_input.current_velocity, np.zeros(3, dtype=float), atol=1e-12)
        # s * k_p * e * r/|r| = 0.25 * 1 * (2 - 1) * x_hat
        np.testing.assert_allclose(
            desired_acceleration,
            np.asarray([0.25, 0.0, 0.0], dtype=float),
            atol=1e-12,
        )

    def test_controller_sums_pair_terms_from_engine_guidance_input(self) -> None:
        cfg = SimulationConfig(seed=11)
        cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.PYTHON
        cfg.runtime.speed_coef = 0.25
        cfg.runtime.guidance_velocity_noise_std = 0.0
        points = [
            _build_point(
                index=0,
                position=np.asarray([0.0, 0.0, 0.0], dtype=float),
                desired_distances=np.asarray([0.0, 1.0, 1.0], dtype=float),
                ekf_filters={
                    (0, 1): _ready_filter(np.asarray([2.0, 0.0], dtype=float)),
                    (0, 2): _ready_filter(np.asarray([0.0, 3.0], dtype=float)),
                },
                ekf_ready_by_pair={(0, 1): True, (0, 2): True},
            ),
            _build_point(
                index=1,
                position=np.asarray([2.0, 0.0, 0.0], dtype=float),
                desired_distances=np.asarray([1.0, 0.0, 1.0], dtype=float),
                ekf_ready_by_pair={(0, 1): False, (1, 2): False},
            ),
            _build_point(
                index=2,
                position=np.asarray([0.0, 3.0, 0.0], dtype=float),
                desired_distances=np.asarray([1.0, 1.0, 0.0], dtype=float),
                ekf_ready_by_pair={(0, 2): False, (1, 2): False},
            ),
        ]

        class _Adapter(_ScenarioAdapterStub):
            def desired_distances_matrix(self, state=None) -> np.ndarray:
                del state
                return np.asarray(
                    [
                        [0.0, 1.0, 1.0],
                        [1.0, 0.0, 1.0],
                        [1.0, 1.0, 0.0],
                    ],
                    dtype=float,
                )

            def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
                return self.desired_distances_matrix()[int(point_index)]

        adapter = _Adapter()
        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=adapter,
            points=points,
            rng=np.random.default_rng(12),
        )

        desired_acceleration = RelativePairController().step(engine._build_guidance_input(0))

        np.testing.assert_allclose(
            desired_acceleration,
            0.25 * np.asarray([1.0, 2.0, 0.0], dtype=float),
            atol=1e-12,
        )

    def test_controller_ignores_own_absolute_velocity(self) -> None:
        cfg = SimulationConfig(seed=11)
        cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.PYTHON
        cfg.runtime.speed_coef = 0.25
        cfg.runtime.dt = 0.5
        cfg.runtime.guidance_velocity_noise_std = 0.0
        points = [
            _build_point(
                index=0,
                position=np.asarray([0.0, 0.0, 0.0], dtype=float),
                desired_distances=np.asarray([0.0, 1.0], dtype=float),
                ekf_filters={(0, 1): _ready_filter(np.asarray([2.0, 0.0], dtype=float))},
                ekf_ready_by_pair={(0, 1): True},
            ),
            _build_point(
                index=1,
                position=np.asarray([2.0, 0.0, 0.0], dtype=float),
                desired_distances=np.asarray([1.0, 0.0], dtype=float),
                ekf_ready_by_pair={(0, 1): False},
            ),
        ]
        points[0].velocity = np.asarray([0.1, 0.0, 0.0], dtype=float)

        class _Adapter(_ScenarioAdapterStub):
            def desired_distances_matrix(self, state=None) -> np.ndarray:
                del state
                return np.asarray([[0.0, 1.0], [1.0, 0.0]], dtype=float)

            def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
                return self.desired_distances_matrix()[int(point_index)]

        adapter = _Adapter()
        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=adapter,
            points=points,
            rng=np.random.default_rng(12),
        )

        desired_acceleration = RelativePairController().step(engine._build_guidance_input(0))

        # Own velocity (0.1 m/s) does not enter the law; EKF relative velocity is 0.
        np.testing.assert_allclose(desired_acceleration, np.asarray([0.25, 0.0, 0.0], dtype=float), atol=1e-12)

    def test_controller_damps_with_signed_ekf_relative_velocity(self) -> None:
        cfg = SimulationConfig(seed=21)
        cfg.runtime.speed_coef = 0.25
        cfg.runtime.dt = 0.5
        pair_01 = _ready_filter(np.asarray([2.0, 0.0], dtype=float))
        pair_01._ekf.x[2:] = np.asarray([0.2, 0.4], dtype=float)
        pair_02 = _ready_filter(np.asarray([0.0, 3.0], dtype=float))
        pair_02._ekf.x[2:] = np.asarray([-0.4, 0.2], dtype=float)
        guidance_input = guidance_mod.LocalPairGuidanceInput(
            point_index=0,
            dimension=3,
            speed_coef=cfg.runtime.speed_coef,
            current_velocity=np.asarray([9.0, 9.0, 9.0], dtype=float),
            dt=cfg.runtime.dt,
            desired_distances=np.asarray([0.0, 1.0, 1.0], dtype=float),
            ekf_filters={(0, 1): pair_01, (0, 2): pair_02},
            ekf_ready_by_pair={(0, 1): True, (0, 2): True},
            position_gain=1.0,
            velocity_gain=1.0,
        )

        desired_acceleration = RelativePairController().step(guidance_input)

        np.testing.assert_allclose(
            desired_acceleration,
            0.25 * (
                np.asarray([1.0, 2.0, 0.0], dtype=float)
                + np.asarray([-0.2, 0.6, 0.0], dtype=float)
            ),
            atol=1e-12,
        )


    def test_point_ekfs_ready_checks_only_when_all_pairs_are_true(self) -> None:
        cfg = SimulationConfig(seed=5)
        cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.PYTHON
        points = [
            _build_point(
                index=0,
                position=np.asarray([0.0, 0.0, 0.0], dtype=float),
                desired_distances=np.asarray([0.0, 1.0, 2.0], dtype=float),
                ekf_ready_by_pair={(0, 1): True, (0, 2): False},
            ),
            _build_point(
                index=1,
                position=np.asarray([1.0, 0.0, 0.0], dtype=float),
                desired_distances=np.asarray([1.0, 0.0, 1.0], dtype=float),
                ekf_ready_by_pair={(0, 1): False, (1, 2): False},
            ),
            _build_point(
                index=2,
                position=np.asarray([2.0, 0.0, 0.0], dtype=float),
                desired_distances=np.asarray([2.0, 1.0, 0.0], dtype=float),
                ekf_ready_by_pair={(0, 2): False, (1, 2): False},
            ),
        ]
        class _Adapter(_ScenarioAdapterStub):
            def desired_distances_matrix(self, state=None) -> np.ndarray:
                del state
                return np.asarray(
                    [
                        [0.0, 1.0, 2.0],
                        [1.0, 0.0, 1.0],
                        [2.0, 1.0, 0.0],
                    ],
                    dtype=float,
                )

            def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
                return self.desired_distances_matrix()[int(point_index)]

        adapter = _Adapter()
        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=adapter,
            points=points,
            rng=np.random.default_rng(6),
        )

        self.assertFalse(engine.point_ekfs_ready(0))
        self.assertEqual(engine.points[0].ekf_ready_by_pair, {(0, 1): True, (0, 2): False})

        engine.points[0].ekf_ready_by_pair[(0, 2)] = True

        self.assertTrue(engine.point_ekfs_ready(0))
        self.assertEqual(engine.points[0].ekf_ready_by_pair, {(0, 1): True, (0, 2): True})

    def test_point_ekfs_ready_ignores_disconnected_pairs(self) -> None:
        cfg = SimulationConfig(seed=15)
        cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.PYTHON
        points = [
            _build_point(
                index=0,
                position=np.zeros(3),
                desired_distances=np.asarray([0.0, 1.0, 1.0]),
                ekf_filters={
                    (0, 1): _ready_filter(np.asarray([2.0, 0.0])),
                },
                ekf_ready_by_pair={(0, 1): True, (0, 2): False},
            ),
            _build_point(
                index=1,
                position=np.ones(3),
                desired_distances=np.asarray([1.0, 0.0, 1.0]),
            ),
            _build_point(
                index=2,
                position=np.full(3, 2.0),
                desired_distances=np.asarray([1.0, 1.0, 0.0]),
            ),
        ]

        class _Adapter(_ScenarioAdapterStub):
            def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
                return points[point_index].desired_distances

            def communication_enabled_mask(self) -> np.ndarray:
                return np.asarray([True, True, False], dtype=bool)

        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=_Adapter(),
            points=points,
            rng=np.random.default_rng(16),
        )

        self.assertTrue(engine.point_ekfs_ready(0))
        engine._update_point_control(0, points[0])
        self.assertGreater(float(np.linalg.norm(points[0].desired_acceleration)), 0.0)

    def test_pair_requires_both_acceleration_and_range_measurements(self) -> None:
        cfg = SimulationConfig(seed=17)
        cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.PYTHON
        pair_01 = _ready_filter(np.asarray([2.0, 0.0]))
        points = [
            _build_point(
                index=0,
                position=np.zeros(3),
                desired_distances=np.asarray([0.0, 1.0]),
                ekf_filters={(0, 1): pair_01},
                ekf_ready_by_pair={(0, 1): False},
                ekf_acceleration_ready_by_pair={(0, 1): False},
                ekf_range_ready_by_pair={(0, 1): False},
            ),
            _build_point(
                index=1,
                position=np.ones(3),
                desired_distances=np.asarray([1.0, 0.0]),
                ekf_ready_by_pair={(0, 1): False},
                ekf_acceleration_ready_by_pair={(0, 1): False},
                ekf_range_ready_by_pair={(0, 1): False},
            ),
        ]

        class _Adapter(_ScenarioAdapterStub):
            def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
                return points[point_index].desired_distances

            def communication_enabled_mask(self) -> np.ndarray:
                return np.asarray([True, True], dtype=bool)

        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=_Adapter(),
            points=points,
            rng=np.random.default_rng(18),
        )

        engine._mark_pair_measurement_ready(
            points,
            (0, 1),
            measurement_kind="acceleration",
        )
        self.assertFalse(engine.point_ekfs_ready(0))
        self.assertFalse(engine.point_ekfs_ready(1))

        engine._mark_pair_measurement_ready(
            points,
            (0, 1),
            measurement_kind="range",
        )
        self.assertTrue(engine.point_ekfs_ready(0))
        self.assertTrue(engine.point_ekfs_ready(1))

        guidance_input = engine._build_guidance_input(0, points[0])
        guidance_mod.calculate_relative_pair_acceleration(guidance_input)
        self.assertFalse(points[0].ekf_acceleration_ready_by_pair[(0, 1)])
        self.assertFalse(points[0].ekf_range_ready_by_pair[(0, 1)])
        self.assertTrue(points[1].ekf_acceleration_ready_by_pair[(0, 1)])
        self.assertTrue(points[1].ekf_range_ready_by_pair[(0, 1)])

    def test_communication_changes_reset_both_readiness_types(self) -> None:
        cfg = SimulationConfig(seed=19)
        cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.PYTHON
        communication = np.asarray([True, True], dtype=bool)
        points = [
            _build_point(
                index=0,
                position=np.zeros(3),
                desired_distances=np.asarray([0.0, 1.0]),
                ekf_ready_by_pair={(0, 1): True},
                ekf_acceleration_ready_by_pair={(0, 1): True},
                ekf_range_ready_by_pair={(0, 1): True},
            ),
            _build_point(
                index=1,
                position=np.ones(3),
                desired_distances=np.asarray([1.0, 0.0]),
                ekf_ready_by_pair={(0, 1): True},
                ekf_acceleration_ready_by_pair={(0, 1): True},
                ekf_range_ready_by_pair={(0, 1): True},
            ),
        ]

        class _Adapter(_ScenarioAdapterStub):
            def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
                return points[point_index].desired_distances

            def communication_enabled_mask(self) -> np.ndarray:
                return communication.copy()

        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=_Adapter(),
            points=points,
            rng=np.random.default_rng(20),
        )

        communication[1] = False
        engine._reset_readiness_for_communication_changes()
        for point in points:
            self.assertFalse(point.ekf_ready_by_pair[(0, 1)])
            self.assertFalse(point.ekf_acceleration_ready_by_pair[(0, 1)])
            self.assertFalse(point.ekf_range_ready_by_pair[(0, 1)])

        engine._mark_pair_ready(points, (0, 1))
        communication[1] = True
        engine._reset_readiness_for_communication_changes()
        for point in points:
            self.assertFalse(point.ekf_ready_by_pair[(0, 1)])
            self.assertFalse(point.ekf_acceleration_ready_by_pair[(0, 1)])
            self.assertFalse(point.ekf_range_ready_by_pair[(0, 1)])

    def test_recovered_manual_point_keeps_scripted_control_during_warmup(self) -> None:
        cfg = SimulationConfig(seed=35)
        cfg.runtime.dt = 0.5
        cfg.runtime.reconnect_filter_warmup_s = 0.3
        communication = np.ones(3, dtype=bool)
        manual_command_calls = 0
        pair_keys = ((0, 1), (0, 2), (1, 2))
        points = [
            _build_point(
                index=index,
                position=np.asarray([float(index), 0.0, 0.0]),
                desired_distances=np.ones(3, dtype=float),
                ekf_ready_by_pair={pair_key: True for pair_key in pair_keys},
                ekf_acceleration_ready_by_pair={
                    pair_key: True for pair_key in pair_keys
                },
                ekf_range_ready_by_pair={pair_key: True for pair_key in pair_keys},
            )
            for index in range(3)
        ]
        points[2].velocity = np.asarray([2.0, -1.0, 0.5])
        points[2].desired_acceleration = np.asarray([4.0, 5.0, 6.0])

        class _Adapter(_ScenarioAdapterStub):
            def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
                return points[point_index].desired_distances

            def communication_enabled_mask(self) -> np.ndarray:
                return communication.copy()

            def requires_algorithm_control(self, i: int) -> bool:
                return i != 2

            def manual_control_command(self, i: int, **kwargs):
                nonlocal manual_command_calls
                del i, kwargs
                manual_command_calls += 1
                return type(
                    "Command",
                    (),
                    {
                        "kind": "acceleration",
                        "value": np.asarray([1.0, 2.0, 3.0]),
                    },
                )()

        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=_Adapter(),
            points=points,
            rng=np.random.default_rng(36),
        )

        self.assertFalse(bool(np.any(engine._recovering_points)))
        self.assertEqual(engine._active_pair_keys(0), ((0, 1), (0, 2)))

        communication[2] = False
        engine._reset_readiness_for_communication_changes()
        communication[2] = True
        engine._reset_readiness_for_communication_changes()

        self.assertTrue(bool(engine._recovering_points[2]))
        self.assertEqual(engine._active_pair_keys(0), ((0, 1),))
        self.assertEqual(engine._active_pair_keys(1), ((0, 1),))
        self.assertEqual(engine._active_pair_keys(2), ())

        for _ in range(2):
            engine._record_recovery_filter_updates([(0, 2), (1, 2)])
            engine._update_point_control(2, points[2])

        self.assertTrue(bool(engine._recovering_points[2]))
        self.assertEqual(manual_command_calls, 2)
        np.testing.assert_allclose(
            points[2].desired_acceleration,
            np.asarray([1.0, 2.0, 3.0]),
        )

        engine._record_recovery_filter_updates([(0, 2)])
        self.assertTrue(bool(engine._recovering_points[2]))
        engine._record_recovery_filter_updates([(1, 2)])

        self.assertTrue(bool(engine._recovering_points[2]))
        self.assertTrue(bool(engine._recovery_release_pending[2]))
        self.assertEqual(engine._active_pair_keys(0), ((0, 1),))
        engine._activate_pending_recoveries()

        self.assertFalse(bool(engine._recovering_points[2]))
        self.assertAlmostEqual(
            engine._pair_recovery_weights([(0, 2)])[(0, 2)],
            0.1,
        )
        self.assertEqual(engine._active_pair_keys(0), ((0, 1), (0, 2)))
        engine._update_point_control(2, points[2])
        self.assertEqual(manual_command_calls, 3)
        np.testing.assert_allclose(
            points[2].desired_acceleration,
            np.asarray([1.0, 2.0, 3.0]),
        )

    def test_repeated_reconnection_resets_filter_update_counts(self) -> None:
        cfg = SimulationConfig(seed=37)
        cfg.runtime.reconnect_filter_warmup_s = 0.3
        communication = np.ones(2, dtype=bool)
        pair_key = (0, 1)
        points = [
            _build_point(
                index=index,
                position=np.asarray([float(index), 0.0, 0.0]),
                desired_distances=np.ones(2, dtype=float),
                ekf_ready_by_pair={pair_key: True},
                ekf_acceleration_ready_by_pair={pair_key: True},
                ekf_range_ready_by_pair={pair_key: True},
            )
            for index in range(2)
        ]

        class _Adapter(_ScenarioAdapterStub):
            def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
                return points[point_index].desired_distances

            def communication_enabled_mask(self) -> np.ndarray:
                return communication.copy()

        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=_Adapter(),
            points=points,
            rng=np.random.default_rng(38),
        )

        communication[1] = False
        engine._reset_readiness_for_communication_changes()
        communication[1] = True
        engine._reset_readiness_for_communication_changes()
        for _ in range(2):
            engine._record_recovery_filter_updates([pair_key])
        self.assertEqual(engine._recovery_filter_update_counts[pair_key], 2)

        communication[1] = False
        engine._reset_readiness_for_communication_changes()
        communication[1] = True
        engine._reset_readiness_for_communication_changes()

        self.assertEqual(engine._recovery_filter_update_counts[pair_key], 0)
        for _ in range(2):
            engine._record_recovery_filter_updates([pair_key])
        self.assertTrue(bool(engine._recovering_points[1]))
        engine._record_recovery_filter_updates([pair_key])
        self.assertTrue(bool(engine._recovering_points[1]))
        self.assertTrue(bool(engine._recovery_release_pending[1]))
        engine._activate_pending_recoveries()
        self.assertFalse(bool(engine._recovering_points[1]))

        communication[1] = False
        engine._reset_readiness_for_communication_changes()
        self.assertEqual(engine._recovery_ramp_steps[1], -1)

    def test_step_releases_recovered_point_with_no_connected_peers(self) -> None:
        cfg = SimulationConfig(seed=41)
        communication = np.asarray([True, True, False], dtype=bool)
        points = [
            _build_point(
                index=index,
                position=np.asarray([float(index), 0.0, 0.0]),
                desired_distances=np.ones(3, dtype=float),
            )
            for index in range(3)
        ]

        class _Adapter(_ScenarioAdapterStub):
            def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
                return points[point_index].desired_distances

            def communication_enabled_mask(self) -> np.ndarray:
                return communication.copy()

        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=_Adapter(),
            points=points,
            rng=np.random.default_rng(42),
        )

        communication[:] = np.asarray([False, False, True], dtype=bool)
        engine.step()

        self.assertFalse(bool(engine._recovering_points[2]))
        self.assertTrue(bool(engine._guidance_enabled[2]))
        self.assertEqual(engine._active_pair_keys(2), ())

    def test_recovery_pair_weights_ramp_symmetrically_over_simulation_time(
        self,
    ) -> None:
        cfg = SimulationConfig(seed=39)
        cfg.runtime.dt = 0.5
        points = [
            _build_point(
                index=index,
                position=np.asarray([float(index), 0.0, 0.0]),
                desired_distances=np.ones(3, dtype=float),
            )
            for index in range(3)
        ]

        class _Adapter(_ScenarioAdapterStub):
            def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
                return points[point_index].desired_distances

            def communication_enabled_mask(self) -> np.ndarray:
                return np.ones(3, dtype=bool)

        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=_Adapter(),
            points=points,
            rng=np.random.default_rng(40),
        )
        engine._recovery_ramp_steps[2] = 0
        engine.points[0].ekf_filters[(0, 2)] = _ready_filter(
            np.asarray([2.0, 0.0])
        )

        initial_weights = engine._pair_recovery_weights([(0, 2), (1, 2)])
        self.assertAlmostEqual(initial_weights[(0, 2)], 0.1)
        self.assertAlmostEqual(initial_weights[(1, 2)], 0.1)
        self.assertAlmostEqual(
            engine._build_guidance_input(0).pair_weights[(0, 2)],
            0.1,
        )
        self.assertAlmostEqual(
            engine._build_guidance_input(2).pair_weights[(0, 2)],
            0.1,
        )

        engine._advance_recovery_ramps()
        midpoint_weights = engine._pair_recovery_weights([(0, 2), (1, 2)])
        self.assertAlmostEqual(midpoint_weights[(0, 2)], 0.55)
        self.assertAlmostEqual(midpoint_weights[(1, 2)], 0.55)

        engine._recovery_ramp_steps[0] = 1
        self.assertAlmostEqual(
            engine._pair_recovery_weights([(0, 2)])[(0, 2)],
            0.55,
        )

        engine._advance_recovery_ramps()
        completed_weights = engine._pair_recovery_weights([(0, 2), (1, 2)])
        self.assertAlmostEqual(completed_weights[(0, 2)], 1.0)
        self.assertAlmostEqual(completed_weights[(1, 2)], 1.0)

    def test_algorithm_point_without_active_neighbors_requests_stop(self) -> None:
        cfg = SimulationConfig(seed=21)
        cfg.runtime.dt = 0.5
        points = [
            _build_point(
                index=0,
                position=np.zeros(3),
                velocity=np.asarray([2.0, -1.0, 0.5]),
                desired_distances=np.asarray([0.0, 1.0]),
                ekf_ready_by_pair={(0, 1): False},
            ),
            _build_point(
                index=1,
                position=np.ones(3),
                desired_distances=np.asarray([1.0, 0.0]),
            ),
        ]

        class _Adapter(_ScenarioAdapterStub):
            def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
                return points[point_index].desired_distances

            def communication_enabled_mask(self) -> np.ndarray:
                return np.asarray([True, False], dtype=bool)

        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=_Adapter(),
            points=points,
            rng=np.random.default_rng(22),
        )

        engine._update_point_control(0, points[0])

        np.testing.assert_allclose(
            points[0].desired_acceleration,
            np.asarray([-4.0, 2.0, -1.0]),
        )

    def test_manual_point_keeps_command_while_disconnected(self) -> None:
        cfg = SimulationConfig(seed=23)
        cfg.runtime.dt = 0.5
        cfg.runtime.guidance_velocity_noise_std = 0.0
        point = _build_point(
            index=0,
            position=np.zeros(3),
            velocity=np.asarray([0.5, 0.0, 0.0]),
            desired_distances=np.asarray([0.0, 1.0]),
        )
        other = _build_point(
            index=1,
            position=np.ones(3),
            desired_distances=np.asarray([1.0, 0.0]),
        )

        class _Adapter(_ScenarioAdapterStub):
            def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
                return [point, other][point_index].desired_distances

            def communication_enabled_mask(self) -> np.ndarray:
                return np.asarray([False, True], dtype=bool)

            def requires_algorithm_control(self, i: int) -> bool:
                del i
                return False

            def manual_control_command(self, i: int, **kwargs):
                del i, kwargs
                return type(
                    "Command",
                    (),
                    {
                        "kind": "velocity",
                        "value": np.asarray([1.0, 0.0, 0.0]),
                    },
                )()

        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=_Adapter(),
            points=[point, other],
            rng=np.random.default_rng(24),
        )

        engine._update_point_control(0, point)

        np.testing.assert_allclose(
            point.desired_acceleration,
            np.asarray([1.0, 0.0, 0.0]),
        )

    def test_ekf_update_marks_both_pair_endpoints_ready(self) -> None:
        cfg = SimulationConfig(seed=7)
        cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.PYTHON
        pair_01 = _ready_filter(np.asarray([2.0, 0.0], dtype=float))
        pair_12 = _ready_filter(np.asarray([1.0, 0.0], dtype=float))
        points = [
            _build_point(
                index=0,
                position=np.asarray([0.0, 0.0, 0.0], dtype=float),
                desired_distances=np.asarray([0.0, 1.0, 2.0], dtype=float),
                ekf_filters={(0, 1): pair_01},
                ekf_ready_by_pair={(0, 1): False, (0, 2): False},
            ),
            _build_point(
                index=1,
                position=np.asarray([1.0, 0.0, 0.0], dtype=float),
                desired_distances=np.asarray([1.0, 0.0, 1.0], dtype=float),
                ekf_filters={(1, 2): pair_12},
                ekf_ready_by_pair={(0, 1): False, (1, 2): False},
            ),
            _build_point(
                index=2,
                position=np.asarray([2.0, 0.0, 0.0], dtype=float),
                desired_distances=np.asarray([2.0, 1.0, 0.0], dtype=float),
                ekf_ready_by_pair={(0, 2): False, (1, 2): False},
            ),
        ]
        engine = SimulationEngine(
            cfg=cfg,
            scenario_adapter=ScenarioAdapter(
                (),
                initial_points=np.asarray([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]], dtype=float),
                desired_distances=np.asarray(
                    [
                        [0.0, 1.0, 2.0],
                        [1.0, 0.0, 1.0],
                        [2.0, 1.0, 0.0],
                    ],
                    dtype=float,
                ),
            ),
            points=points,
            rng=np.random.default_rng(8),
        )

        updated_pairs_01 = update_point_pair_filters(
            points[0],
            [
                MeasurementSample(
                    measurement_id=MeasurementId(kind="range", source_index=0, target_index=1),
                    value=2.0,
                    timestamp=0.0,
                )
            ],
        )
        updated_pairs_12 = update_point_pair_filters(
            points[1],
            [
                MeasurementSample(
                    measurement_id=MeasurementId(kind="range", source_index=1, target_index=2),
                    value=1.0,
                    timestamp=0.0,
                )
            ],
        )
        for pair_key in updated_pairs_01 + updated_pairs_12:
            engine._mark_pair_ready(points, pair_key)

        self.assertTrue(points[0].ekf_ready_by_pair[(0, 1)])
        self.assertTrue(points[1].ekf_ready_by_pair[(0, 1)])
        self.assertTrue(points[1].ekf_ready_by_pair[(1, 2)])
        self.assertTrue(points[2].ekf_ready_by_pair[(1, 2)])

    def test_ekf_predict_returns_pair_keys_without_mutating_other_points(self) -> None:
        pair_01 = _ready_filter(np.asarray([2.0, 0.0], dtype=float))
        point = _build_point(
            index=0,
            position=np.asarray([0.0, 0.0, 0.0], dtype=float),
            desired_distances=np.asarray([0.0, 1.0], dtype=float),
            ekf_filters={(0, 1): pair_01},
            ekf_ready_by_pair={(0, 1): False},
        )
        measurement_self = MeasurementSample(
            measurement_id=MeasurementId(kind="acceleration", source_index=0),
            value=np.asarray([1.0, 2.0, 3.0], dtype=float),
            timestamp=0.0,
        )
        measurement_other = MeasurementSample(
            measurement_id=MeasurementId(kind="acceleration", source_index=1),
            value=np.asarray([4.0, 5.0, 6.0], dtype=float),
            timestamp=0.0,
        )

        updated_pairs = predict_point_pair_filters(point, [measurement_self, measurement_other])

        self.assertEqual(updated_pairs, [(0, 1)])
        self.assertEqual(point.ekf_ready_by_pair, {(0, 1): False})


if __name__ == "__main__":
    unittest.main()

