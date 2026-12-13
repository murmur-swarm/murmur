from __future__ import annotations

import unittest
import threading
import time
from typing import Any

import numpy as np

from simulator.config import (
    ControlAlgorithm,
    EkfInitializationMode,
    EvaluationMetric,
    GuidanceBackend,
    GuidanceRuntimeBackend,
    RangeBiasProfile,
    SimulationConfig,
    SpatialDimension,
)
from simulator.core.geometry import formation_loss, point_errors
from simulator.core.structures import StructureType
from simulator.estimation import RelativeRangeEKF
from simulator.control.control_strategies import LocalPairRelativeEkfControlStrategy
from simulator.scenarios.adapter import ScenarioAdapter
from simulator.core.engine import SimulationEngine
from simulator.core.models import Point, SimulationResult, points_positions
from simulator.core.runner import SimulationRunConfiguration, run_simulation
from simulator.core.sensors import SensorEmulator
from simulator.core.simulation_runner import SimulationRunner
from simulator.core.setup import SimulationInputs, StructureTargets
from simulator.scenarios import (
    algorithm_only_flat_scenario,
    ConstantVelocity,
    InitialStateSpec,
    IterationAt,
    LinearAcceleration,
    PointPlan,
    Scenario,
    SetCommunication,
    SetMode,
    TransitionRule,
    UpdateManualMotion,
    compile_scenario,
    prepare_simulation_inputs_for_scenario,
)



class _NoopSensorEmulator:
    def get_measurements(self, points: list[Point]):
        del points
        from simulator.core.models import PointMeasurements

        return PointMeasurements(
            range_measurements=[],
            acceleration_measurements=[],
            barometer_measurement=None,
        )


class _StubController:
    def __init__(self, acceleration: np.ndarray):
        self.acceleration = np.asarray(acceleration, dtype=float)
        self.call_count = 0

    def step(self, guidance_input) -> np.ndarray:
        del guidance_input
        self.call_count += 1
        return np.asarray(self.acceleration, dtype=float)


class _SequenceController:
    def __init__(self, accelerations: list[np.ndarray]):
        self.accelerations = [np.asarray(acceleration, dtype=float) for acceleration in accelerations]
        self.call_count = 0

    def step(self, guidance_input) -> np.ndarray:
        del guidance_input
        index = min(self.call_count, len(self.accelerations) - 1)
        self.call_count += 1
        return self.accelerations[index].copy()


def _build_inputs() -> SimulationInputs:
    cfg = SimulationConfig(seed=101)
    cfg.runtime.dt = 0.1
    cfg.runtime.max_iterations = 3
    cfg.runtime.max_speed = 5.0
    cfg.runtime.max_acceleration = 10.0
    cfg.runtime.acceleration_lag_tau = 0.0
    cfg.runtime.guidance_velocity_noise_std = 0.0
    cfg.sensors.distance_noise_std = 0.0
    cfg.visualization.plot = False

    initial_points = np.asarray(
        [
            [0.0, 0.0, 0.0],
            [1.5, 0.0, 0.0],
        ],
        dtype=float,
    )
    desired_points = np.asarray(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
        ],
        dtype=float,
    )
    desired_distances = np.asarray(
        [
            [0.0, 1.0],
            [1.0, 0.0],
        ],
        dtype=float,
    )
    targets = StructureTargets(
        desired_points=desired_points,
        desired_distances=desired_distances,
        desired_heights=np.asarray(desired_points[:, 2], dtype=float),
    )
    scenario_adapter = ScenarioAdapter(
        (),
        initial_points=initial_points,
        desired_distances=desired_distances,
    )
    return SimulationInputs(
        cfg=cfg,
        initial_points=initial_points,
        targets=targets,
        scenario_adapter=scenario_adapter,
    )


def _build_engine(
    *,
    cfg: SimulationConfig,
    points: list[Point],
    desired_distances: np.ndarray,
    scenario_adapter: Any,
) -> SimulationEngine:
    initial_points = np.stack([np.asarray(point.position, dtype=float) for point in points], axis=0)
    if hasattr(scenario_adapter, "with_runtime_data"):
        scenario_adapter = scenario_adapter.with_runtime_data(
            initial_points=initial_points,
            desired_distances=np.asarray(desired_distances, dtype=float),
        )
    return SimulationEngine(
        cfg,
        scenario_adapter,
        points,
        rng=np.random.default_rng(123),
    )


class PointRuntimeTests(unittest.TestCase):
    @staticmethod
    def _ready_filter(relative_position_xy: np.ndarray) -> RelativeRangeEKF:
        ekf = RelativeRangeEKF(initial_relative_position_xy=np.asarray(relative_position_xy, dtype=float))
        ekf.ready = True
        return ekf

    def _build_two_point_engine(self, *, scenario_adapter) -> tuple[SimulationEngine, list[Point]]:
        cfg = SimulationConfig(seed=11)
        cfg.runtime.dt = 0.1
        cfg.runtime.max_speed = 10.0
        cfg.runtime.max_acceleration = 100.0
        cfg.runtime.acceleration_lag_tau = 0.0
        cfg.runtime.guidance_velocity_noise_std = 0.0
        cfg.runtime.guidance_backend = GuidanceBackend.PYTHON
        cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.PYTHON
        cfg.visualization.plot = False

        desired_distances = np.asarray(
            [
                [0.0, 1.0],
                [1.0, 0.0],
            ],
            dtype=float,
        )
        pair_filter = self._ready_filter(np.asarray([1.5, 0.0], dtype=float))
        points = [
            Point(
                index=0,
                position=np.asarray([0.0, 0.0, 0.0], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=desired_distances[0],
                ekf_filters={(0, 1): pair_filter},
                ekf_ready_by_pair={(0, 1): True},
                sensor_emulator=_NoopSensorEmulator(),
            ),
            Point(
                index=1,
                position=np.asarray([1.5, 0.0, 0.0], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=desired_distances[1],
                ekf_filters={},
                ekf_ready_by_pair={(0, 1): True},
                sensor_emulator=_NoopSensorEmulator(),
            ),
        ]
        return _build_engine(
            cfg=cfg,
            points=points,
            desired_distances=desired_distances,
            scenario_adapter=scenario_adapter,
        ), points

    def test_point_model_validates_shapes(self) -> None:
        point = Point(
            index=0,
            position=np.zeros(3, dtype=float),
            velocity=np.zeros(3, dtype=float),
            acceleration=np.zeros(3, dtype=float),
            desired_acceleration=np.zeros(3, dtype=float),
            desired_distances=np.zeros(2, dtype=float),
        )
        self.assertEqual(point.position.shape, (3,))
        with self.assertRaisesRegex(ValueError, "desired_distances"):
            Point(
                index=0,
                position=np.zeros(3, dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.zeros((2, 2), dtype=float),
            )

    def test_sensor_emulator_returns_timestamped_measurements(self) -> None:
        cfg = SimulationConfig(seed=5)
        cfg.runtime.dt = 1.0
        cfg.sensors.distance_noise_std = 0.0
        cfg.sensors.acceleration_sensor_noise_std = 0.0
        cfg.sensors.barometer_noise_std = 0.0

        points = [
            Point(
                index=0,
                position=np.asarray([0.0, 0.0, 0.0], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.asarray([0.0, 1.0], dtype=float),
                sensor_emulator=SensorEmulator(
                    point_index=0,
                    cfg=cfg,
                    rng=np.random.default_rng(1),
                ),
            ),
            Point(
                index=1,
                position=np.asarray([1.0, 0.0, 0.0], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.asarray([1.0, 0.0], dtype=float),
                sensor_emulator=SensorEmulator(
                    point_index=1,
                    cfg=cfg,
                    rng=np.random.default_rng(2),
                ),
            ),
        ]

        first_samples = points[0].sensor_emulator.get_measurements(points)
        second_samples = points[0].sensor_emulator.get_measurements(points)

        self.assertEqual(len(first_samples.range_measurements), 0)
        self.assertEqual(len(second_samples.range_measurements), 1)
        self.assertEqual(second_samples.range_measurements[0].measurement_id.kind, "range")
        self.assertEqual(second_samples.range_measurements[0].measurement_id.target_index, 1)
        self.assertAlmostEqual(second_samples.range_measurements[0].timestamp, 1.0, places=12)

    def test_sensor_emulator_reuses_sum_of_endpoint_distance_biases(self) -> None:
        cfg = SimulationConfig(seed=6)
        cfg.runtime.dt = 1.0
        cfg.sensors.distance_update_rate_hz = 1.0
        cfg.sensors.distance_noise_std = 0.0
        cfg.sensors.distance_bias_std = 0.2
        biases = np.asarray([0.2, -0.05], dtype=float)
        points = [
            Point(
                index=index,
                position=np.asarray([float(index), 0.0, 0.0], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.asarray([0.0, 1.0], dtype=float),
                sensor_emulator=SensorEmulator(
                    point_index=index,
                    cfg=cfg,
                    rng=np.random.default_rng(index),
                    distance_biases=biases,
                ),
            )
            for index in range(2)
        ]

        points[0].sensor_emulator.get_measurements(points)
        first = points[0].sensor_emulator.get_measurements(points)
        second = points[0].sensor_emulator.get_measurements(points)

        self.assertAlmostEqual(float(first.range_measurements[0].value), 1.15, places=12)
        self.assertAlmostEqual(float(second.range_measurements[0].value), 1.15, places=12)

    def test_sensor_emulator_updates_dynamic_range_bias_as_distance_changes(self) -> None:
        cfg = SimulationConfig(seed=8)
        cfg.runtime.dt = 1.0
        cfg.sensors.distance_update_rate_hz = 1.0
        cfg.sensors.distance_noise_std = 0.0
        cfg.sensors.range_bias_profile = RangeBiasProfile.BP400_EMPIRICAL
        points = [
            Point(
                index=index,
                position=np.asarray([2.0 * index, 0.0, 0.0], dtype=float),
                velocity=np.zeros(3),
                acceleration=np.zeros(3),
                desired_acceleration=np.zeros(3),
                desired_distances=np.asarray([0.0, 2.0]),
                sensor_emulator=SensorEmulator(
                    point_index=index,
                    cfg=cfg,
                    rng=np.random.default_rng(20 + index),
                ),
            )
            for index in range(2)
        ]

        points[0].sensor_emulator.get_measurements(points)
        near = points[0].sensor_emulator.get_measurements(points)
        points[1].position[0] = 4.0
        far = points[0].sensor_emulator.get_measurements(points)

        self.assertAlmostEqual(float(near.range_measurements[0].value), 1.94, places=12)
        self.assertAlmostEqual(float(far.range_measurements[0].value), 4.0, places=12)

    def test_sensor_emulator_timestamps_match_sampled_state_for_range_and_acceleration(self) -> None:
        cfg = SimulationConfig(seed=8)
        cfg.runtime.dt = 0.5
        cfg.sensors.distance_noise_std = 0.0
        cfg.sensors.acceleration_sensor_noise_std = 0.0
        cfg.sensors.distance_update_rate_hz = 2.0
        cfg.sensors.acceleration_update_rate_hz = 2.0

        points = [
            Point(
                index=0,
                position=np.asarray([2.0, 0.0, 0.0], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.asarray([3.0, 0.0, 0.0], dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.asarray([0.0, 5.0], dtype=float),
                sensor_emulator=SensorEmulator(
                    point_index=0,
                    cfg=cfg,
                    rng=np.random.default_rng(10),
                ),
            ),
            Point(
                index=1,
                position=np.asarray([7.0, 0.0, 0.0], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.asarray([11.0, 0.0, 0.0], dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.asarray([5.0, 0.0], dtype=float),
                sensor_emulator=SensorEmulator(
                    point_index=1,
                    cfg=cfg,
                    rng=np.random.default_rng(11),
                ),
            ),
        ]

        _ = points[0].sensor_emulator.get_measurements(points)
        samples = points[0].sensor_emulator.get_measurements(points)

        self.assertEqual(len(samples.range_measurements), 1)
        self.assertAlmostEqual(samples.range_measurements[0].timestamp, 0.5, places=12)
        self.assertAlmostEqual(float(samples.range_measurements[0].value), 5.0, places=12)

        self.assertEqual(len(samples.acceleration_measurements), 2)
        self.assertAlmostEqual(samples.acceleration_measurements[0].timestamp, 0.5, places=12)
        self.assertAlmostEqual(samples.acceleration_measurements[1].timestamp, 0.5, places=12)
        np.testing.assert_allclose(samples.acceleration_measurements[0].value, np.asarray([3.0, 0.0, 0.0], dtype=float))
        np.testing.assert_allclose(samples.acceleration_measurements[1].value, np.asarray([11.0, 0.0, 0.0], dtype=float))

    def test_sensor_emulator_suppresses_all_failed_node_measurements(self) -> None:
        cfg = SimulationConfig(seed=18)
        cfg.runtime.dt = 1.0
        cfg.sensors.distance_update_rate_hz = 1.0
        cfg.sensors.acceleration_update_rate_hz = 1.0
        cfg.sensors.barometer_update_rate_hz = 1.0
        cfg.spatial_dimension = SpatialDimension.THREE_D
        availability = {0: True, 1: False, 2: True}
        points = [
            Point(
                index=index,
                position=np.asarray([float(index), 0.0, float(index)], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.asarray([float(index + 1), 0.0, 0.0], dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.zeros(3, dtype=float),
                sensor_emulator=SensorEmulator(
                    point_index=index,
                    cfg=cfg,
                    rng=np.random.default_rng(index),
                    communication_enabled_for_point=lambda point_index: availability[point_index],
                ),
            )
            for index in range(3)
        ]

        for point in points:
            point.sensor_emulator.get_measurements(points)

        healthy_samples = points[0].sensor_emulator.get_measurements(points)
        self.assertEqual(
            [sample.measurement_id.target_index for sample in healthy_samples.range_measurements],
            [2],
        )
        self.assertEqual(
            [sample.measurement_id.source_index for sample in healthy_samples.acceleration_measurements],
            [0, 2],
        )
        self.assertIsNotNone(healthy_samples.barometer_measurement)
        self.assertEqual(
            [sample.measurement_id.source_index for sample in healthy_samples.barometer_measurements],
            [0, 2],
        )

        failed_samples = points[1].sensor_emulator.get_measurements(points)
        self.assertEqual(failed_samples.range_measurements, [])
        self.assertEqual(failed_samples.acceleration_measurements, [])
        self.assertIsNone(failed_samples.barometer_measurement)

    def test_planar_sensor_emulator_does_not_emit_barometer_samples(self) -> None:
        cfg = SimulationConfig(seed=19)
        cfg.runtime.dt = 1.0
        cfg.sensors.barometer_update_rate_hz = 1.0
        cfg.sensors.distance_update_rate_hz = 0.1
        cfg.sensors.acceleration_update_rate_hz = 0.1
        point = Point(
            index=0,
            position=np.zeros(3, dtype=float),
            velocity=np.zeros(3, dtype=float),
            acceleration=np.zeros(3, dtype=float),
            desired_acceleration=np.zeros(3, dtype=float),
            desired_distances=np.zeros(1, dtype=float),
        )
        emulator = SensorEmulator(
            point_index=0,
            cfg=cfg,
            rng=np.random.default_rng(19),
        )

        emulator.get_measurements([point])
        measurements = emulator.get_measurements([point])

        self.assertIsNone(measurements.barometer_measurement)
        self.assertEqual(measurements.barometer_measurements, [])

    def test_planar_sensor_emulator_preserves_legacy_barometer_rng_draw(self) -> None:
        cfg = SimulationConfig(seed=19)
        cfg.runtime.dt = 1.0
        cfg.sensors.barometer_update_rate_hz = 1.0
        cfg.sensors.distance_update_rate_hz = 0.1
        cfg.sensors.acceleration_update_rate_hz = 0.1
        point = Point(
            index=0,
            position=np.zeros(3, dtype=float),
            velocity=np.zeros(3, dtype=float),
            acceleration=np.zeros(3, dtype=float),
            desired_acceleration=np.zeros(3, dtype=float),
            desired_distances=np.zeros(1, dtype=float),
        )
        rng = np.random.default_rng(19)
        emulator = SensorEmulator(point_index=0, cfg=cfg, rng=rng)
        expected_rng = np.random.default_rng(19)

        emulator.get_measurements([point])
        emulator.get_measurements([point])
        expected_rng.normal(0.0, cfg.sensors.barometer_noise_std)

        self.assertEqual(rng.random(), expected_rng.random())

    def test_engine_step_applies_communication_failure_and_recovery_to_pairs(
        self,
    ) -> None:
        cfg = SimulationConfig(seed=29)
        cfg.runtime.dt = 1.0
        cfg.runtime.max_iterations = 3
        cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
        cfg.sensors.distance_update_rate_hz = 1.0
        cfg.sensors.acceleration_update_rate_hz = 1.0
        cfg.sensors.barometer_update_rate_hz = 1.0
        cfg.sensors.distance_noise_std = 0.0
        cfg.sensors.acceleration_sensor_noise_std = 0.0
        cfg.visualization.plot = False
        scenario = Scenario(
            name="communication_lifecycle",
            structure=StructureType.Line(3),
            initialization=InitialStateSpec(mode="desired"),
            defaults=PointPlan(
                initial_mode="frozen",
                transitions=[
                    TransitionRule(
                        when=IterationAt(0),
                        then=SetCommunication(
                            enabled=False,
                            point_index=1,
                        ),
                    ),
                    TransitionRule(
                        when=IterationAt(1),
                        then=SetCommunication(
                            enabled=True,
                            point_index=1,
                        ),
                    ),
                ],
            ),
        )
        inputs = prepare_simulation_inputs_for_scenario(
            SimulationRunConfiguration(cfg=cfg, scenario=scenario),
        )
        runner = SimulationRunner(inputs)

        class _RecordingSensor:
            def __init__(self, delegate) -> None:
                self.delegate = delegate
                self.history = []

            def get_measurements(self, points: list[Point]):
                measurements = self.delegate.get_measurements(points)
                self.history.append(measurements)
                return measurements

        sensors = []
        for point in runner.engine.points:
            sensor = _RecordingSensor(point.sensor_emulator)
            point.sensor_emulator = sensor
            sensors.append(sensor)
            for readiness in (
                point.ekf_ready_by_pair,
                point.ekf_acceleration_ready_by_pair,
                point.ekf_range_ready_by_pair,
            ):
                readiness.update({pair_key: True for pair_key in readiness})

        readiness_history = []

        def record_readiness(*_args, **_kwargs) -> None:
            readiness_history.append(
                {
                    pair_key: (
                        runner.engine.points[pair_key[0]]
                        .ekf_acceleration_ready_by_pair[pair_key],
                        runner.engine.points[pair_key[0]]
                        .ekf_range_ready_by_pair[pair_key],
                    )
                    for pair_key in ((0, 1), (0, 2), (1, 2))
                }
            )

        runner.state_callback = record_readiness
        result = runner.run()

        np.testing.assert_array_equal(
            result.communication_history,
            np.asarray(
                [
                    [True, True, True],
                    [True, False, True],
                    [True, True, True],
                ],
                dtype=bool,
            ),
        )

        failed_range_pairs = {
            (
                sample.measurement_id.source_index,
                sample.measurement_id.target_index,
            )
            for sensor in sensors
            for sample in sensor.history[1].range_measurements
        }
        failed_acceleration_sources = {
            sample.measurement_id.source_index
            for sensor in sensors
            for sample in sensor.history[1].acceleration_measurements
        }
        self.assertEqual(failed_range_pairs, {(0, 2)})
        self.assertEqual(failed_acceleration_sources, {0, 2})
        self.assertEqual(sensors[1].history[1].range_measurements, [])
        self.assertEqual(sensors[1].history[1].acceleration_measurements, [])

        self.assertEqual(
            readiness_history[1],
            {
                (0, 1): (False, False),
                (0, 2): (True, True),
                (1, 2): (False, False),
            },
        )
        self.assertEqual(
            readiness_history[2],
            {
                (0, 1): (True, True),
                (0, 2): (True, True),
                (1, 2): (True, True),
            },
        )

    def test_three_dimensional_pyramid_runs_with_barometer_ready_pairs(self) -> None:
        cfg = SimulationConfig(seed=31)
        cfg.spatial_dimension = SpatialDimension.THREE_D
        cfg.runtime.dt = 0.1
        cfg.runtime.max_iterations = 4
        cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
        cfg.sensors.distance_update_rate_hz = 10.0
        cfg.sensors.acceleration_update_rate_hz = 10.0
        cfg.sensors.barometer_update_rate_hz = 10.0
        cfg.sensors.distance_noise_std = 0.0
        cfg.sensors.acceleration_sensor_noise_std = 0.0
        cfg.sensors.barometer_noise_std = 0.0
        cfg.visualization.plot = False
        scenario = Scenario(
            name="three_dimensional_pyramid",
            structure=StructureType.Predefined("pyramid"),
            initialization=InitialStateSpec(mode="desired"),
            defaults=PointPlan(initial_mode="frozen"),
        )
        inputs = prepare_simulation_inputs_for_scenario(
            SimulationRunConfiguration(cfg=cfg, scenario=scenario),
        )
        runner = SimulationRunner(inputs)

        result = runner.run()

        self.assertEqual(result.spatial_dimension, "3d")
        self.assertTrue(np.all(np.isfinite(result.positions_history)))
        self.assertGreater(float(np.ptp(result.positions_history[0, :, 2])), 0.0)
        pair_filter = runner.points[0].ekf_filters[(0, 4)]
        self.assertEqual(pair_filter.spatial_dimension, 3)
        self.assertEqual(pair_filter.estimate.relative_position.shape, (3,))
        self.assertTrue(runner.points[0].ekf_barometer_ready_by_pair[(0, 4)])

    def test_three_dimensional_hexagram_converges_to_target_relative_altitudes(
        self,
    ) -> None:
        def relative_altitude_rmse(
            positions: np.ndarray,
            desired_relative_altitudes: np.ndarray,
        ) -> float:
            actual = positions[np.newaxis, :, 2] - positions[:, np.newaxis, 2]
            upper_triangle = np.triu_indices(positions.shape[0], k=1)
            errors = actual[upper_triangle] - desired_relative_altitudes[upper_triangle]
            return float(np.sqrt(np.mean(np.square(errors))))

        for rotation_rpy_deg in ((0.0, 0.0, 0.0), (10.0, 15.0, 20.0)):
            with self.subTest(rotation_rpy_deg=rotation_rpy_deg):
                cfg = SimulationConfig(seed=7)
                cfg.spatial_dimension = SpatialDimension.THREE_D
                cfg.structure.rotation_rpy_deg = rotation_rpy_deg
                cfg.runtime.max_iterations = 1000
                cfg.visualization.plot = False
                cfg.logging.log_level = 40
                inputs = prepare_simulation_inputs_for_scenario(
                    SimulationRunConfiguration(
                        cfg=cfg,
                        scenario=algorithm_only_flat_scenario(),
                    )
                )
                desired_relative_altitudes = np.asarray(
                    inputs.targets.desired_relative_altitudes,
                    dtype=float,
                )
                initial_rmse = relative_altitude_rmse(
                    inputs.initial_points,
                    desired_relative_altitudes,
                )

                result = SimulationRunner(
                    inputs,
                    collect_ekf_diagnostics=False,
                ).run()

                final_rmse = relative_altitude_rmse(
                    result.positions_history[:, -1, :],
                    desired_relative_altitudes,
                )
                # The legacy per-pair EKF controller levels off at 0.27-0.32 m
                # of relative-altitude error for the rotated hexagram (seed 7;
                # 0.309 m after 10 s, 0.27-0.32 m up to 40 s), already in the
                # Oct 22 2026 baseline import; the unrotated case reaches far
                # less. The bound checks a working altitude loop; the 5x
                # improvement below is the stronger check.
                self.assertLess(final_rmse, 0.35)
                if rotation_rpy_deg != (0.0, 0.0, 0.0):
                    self.assertLess(final_rmse, initial_rmse * 0.2)

    def test_simulation_runner_builds_ekf_filters_from_simulation_config(self) -> None:
        inputs = _build_inputs()
        inputs.cfg.sensors.acceleration_sensor_noise_std = 1.25
        inputs.cfg.sensors.ekf_process_acceleration_std = 0.33
        inputs.cfg.sensors.distance_noise_std = 0.42
        inputs.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE

        runner = SimulationRunner(inputs)
        pair_filter = runner.points[0].ekf_filters[(0, 1)]

        self.assertEqual(pair_filter.cfg.process_acceleration_std, 0.33)
        self.assertEqual(pair_filter.cfg.measurement_range_std, 0.42)

    def test_simulation_runner_samples_and_shares_one_distance_bias_vector(self) -> None:
        first_inputs = _build_inputs()
        first_inputs.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
        first_inputs.cfg.sensors.distance_bias_std = 0.2
        second_inputs = _build_inputs()
        second_inputs.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
        second_inputs.cfg.sensors.distance_bias_std = 0.2

        first_runner = SimulationRunner(first_inputs)
        second_runner = SimulationRunner(second_inputs)

        np.testing.assert_allclose(
            first_runner._distance_biases,
            second_runner._distance_biases,
            rtol=0.0,
            atol=0.0,
        )
        self.assertEqual(first_runner._distance_biases.shape, (2,))
        for point in first_runner.points:
            self.assertIs(point.sensor_emulator.distance_biases, first_runner._distance_biases)

    def test_simulation_runner_without_stop_predicate_runs_all_iterations(self) -> None:
        inputs = _build_inputs()
        inputs.cfg.runtime.max_iterations = 4
        inputs.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
        callback_count = 0

        def callback(points: np.ndarray, loss: float) -> None:
            nonlocal callback_count
            self.assertEqual(points.shape, inputs.initial_points.shape)
            self.assertGreaterEqual(loss, 0.0)
            callback_count += 1

        result = SimulationRunner(inputs, callback=callback).run()

        self.assertEqual(callback_count, 4)
        self.assertIsInstance(result, SimulationResult)
        self.assertEqual(result.positions_history.shape, (2, 4, 3))

    def test_simulation_runner_stop_predicate_stops_cleanly(self) -> None:
        inputs = _build_inputs()
        inputs.cfg.runtime.max_iterations = 5
        inputs.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
        callback_count = 0

        def callback(points: np.ndarray, loss: float) -> None:
            nonlocal callback_count
            self.assertEqual(points.shape, inputs.initial_points.shape)
            self.assertGreaterEqual(loss, 0.0)
            callback_count += 1

        def should_stop() -> bool:
            return callback_count >= 2

        result = SimulationRunner(inputs, callback=callback, should_stop=should_stop).run()

        self.assertEqual(callback_count, 2)
        self.assertEqual(result.positions_history.shape, (2, 2, 3))

    def test_simulation_runner_stop_before_first_iteration_returns_initial_frame(self) -> None:
        inputs = _build_inputs()
        inputs.cfg.runtime.max_iterations = 5
        inputs.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE

        runner = SimulationRunner(inputs, should_stop=lambda: True)
        expected_positions = np.asarray(points_positions(runner.points), dtype=float)
        expected_communication = runner.adapter.communication_enabled_mask()

        result = runner.run()

        self.assertEqual(result.positions_history.shape, (2, 1, 3))
        np.testing.assert_allclose(
            result.positions_history[:, 0, :],
            expected_positions,
            rtol=0.0,
            atol=1e-12,
        )
        self.assertEqual(result.communication_history.shape, (1, 2))
        np.testing.assert_array_equal(
            result.communication_history[0],
            expected_communication,
        )
        self.assertEqual(result.loss_history.shape, (0,))

    def test_simulation_runner_pause_waiter_blocks_until_resumed(self) -> None:
        inputs = _build_inputs()
        inputs.cfg.runtime.max_iterations = 3
        inputs.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
        callback_count = 0
        first_iteration_complete = threading.Event()
        resume_event = threading.Event()
        result_holder: dict[str, SimulationResult] = {}

        def callback(points: np.ndarray, loss: float) -> None:
            nonlocal callback_count
            self.assertEqual(points.shape, inputs.initial_points.shape)
            self.assertGreaterEqual(loss, 0.0)
            callback_count += 1
            if callback_count == 1:
                first_iteration_complete.set()

        def wait_if_paused() -> None:
            if first_iteration_complete.is_set() and not resume_event.is_set():
                resume_event.wait(timeout=1.0)

        runner = SimulationRunner(inputs, callback=callback, wait_if_paused=wait_if_paused)
        worker = threading.Thread(target=lambda: result_holder.setdefault("result", runner.run()), daemon=True)
        worker.start()

        self.assertTrue(first_iteration_complete.wait(timeout=1.0))
        time.sleep(0.05)
        self.assertEqual(callback_count, 1)

        resume_event.set()
        worker.join(timeout=1.0)

        self.assertFalse(worker.is_alive())
        self.assertEqual(callback_count, 3)
        self.assertEqual(result_holder["result"].positions_history.shape, (2, 3, 3))

    def test_simulation_runner_cancel_wins_from_paused_state(self) -> None:
        inputs = _build_inputs()
        inputs.cfg.runtime.max_iterations = 4
        inputs.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
        callback_count = 0
        first_iteration_complete = threading.Event()
        cancel_event = threading.Event()
        result_holder: dict[str, SimulationResult] = {}

        def callback(points: np.ndarray, loss: float) -> None:
            nonlocal callback_count
            self.assertEqual(points.shape, inputs.initial_points.shape)
            self.assertGreaterEqual(loss, 0.0)
            callback_count += 1
            if callback_count == 1:
                first_iteration_complete.set()

        def wait_if_paused() -> None:
            while first_iteration_complete.is_set() and not cancel_event.is_set():
                cancel_event.wait(timeout=0.01)

        runner = SimulationRunner(
            inputs,
            callback=callback,
            should_stop=lambda: cancel_event.is_set(),
            wait_if_paused=wait_if_paused,
        )
        worker = threading.Thread(target=lambda: result_holder.setdefault("result", runner.run()), daemon=True)
        worker.start()

        self.assertTrue(first_iteration_complete.wait(timeout=1.0))
        time.sleep(0.05)
        self.assertEqual(callback_count, 1)

        cancel_event.set()
        worker.join(timeout=1.0)

        self.assertFalse(worker.is_alive())
        self.assertEqual(callback_count, 1)
        self.assertEqual(result_holder["result"].positions_history.shape, (2, 1, 3))

    def test_existing_run_simulation_uses_point_runtime_shim(self) -> None:
        cfg = SimulationConfig(seed=202)
        cfg.control_algorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF
        cfg.runtime.dt = 0.01
        cfg.runtime.max_iterations = 3
        cfg.runtime.max_speed = 2.0
        cfg.runtime.max_acceleration = 10.0
        cfg.runtime.acceleration_lag_tau = 0.0
        cfg.visualization.plot = False
        cfg.logging.log_level = 40
        cfg.structure.scale = 3.0
        cfg.sensors.distance_noise_std = 0.0

        run_config = SimulationRunConfiguration(
            cfg=cfg,
            scenario=algorithm_only_flat_scenario(3.0),
        )

        history = run_simulation(run_config)

        self.assertIsNotNone(history)
        self.assertEqual(history.positions_history.ndim, 3)
        self.assertEqual(history.loss_history.ndim, 1)
        self.assertGreater(history.positions_history.shape[0], 1)
        self.assertGreaterEqual(history.positions_history.shape[1], 1)
        self.assertEqual(history.loss_history.shape[0], history.positions_history.shape[1])

    def test_simulation_runner_records_expected_per_frame_loss_for_frozen_points(self) -> None:
        inputs = _build_inputs()
        inputs.cfg.runtime.max_iterations = 3
        inputs.cfg.runtime.evaluation_metric = EvaluationMetric.MAE
        inputs.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE

        frozen_scenario = Scenario(
            name="frozen_loss",
            structure=StructureType.Line(2),
            initialization=InitialStateSpec(mode="desired"),
            defaults=PointPlan(initial_mode="frozen"),
        )
        adapter = compile_scenario(frozen_scenario, n_points=2).scenario_adapter.with_runtime_data(
            initial_points=np.asarray(inputs.initial_points, dtype=float),
            desired_distances=np.asarray(inputs.targets.desired_distances, dtype=float),
        )
        simulation_inputs = SimulationInputs(
            cfg=inputs.cfg,
            initial_points=np.asarray(inputs.initial_points, dtype=float),
            targets=inputs.targets,
            scenario_adapter=adapter,
        )

        result = SimulationRunner(simulation_inputs).run()

        np.testing.assert_allclose(
            result.loss_history,
            np.asarray([0.5, 0.5, 0.5], dtype=float),
            rtol=0.0,
            atol=1e-12,
        )
        self.assertEqual(result.positions_history.shape, (2, 3, 3))

    def test_simulation_runner_can_skip_point_error_computation(self) -> None:
        inputs = _build_inputs()
        inputs.cfg.runtime.max_iterations = 2
        inputs.cfg.runtime.evaluation_metric = EvaluationMetric.MAE
        inputs.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE

        runner = SimulationRunner(inputs, compute_point_error=False)
        result = runner.run()

        expected_losses = np.asarray(
            [
                formation_loss(
                    result.positions_history[:, frame_index, :],
                    inputs.targets.desired_distances,
                    inputs.cfg.runtime.evaluation_metric,
                )
                for frame_index in range(result.positions_history.shape[1])
            ],
            dtype=float,
        )

        np.testing.assert_allclose(result.loss_history, expected_losses, rtol=0.0, atol=1e-12)
        self.assertIsNone(runner.latest_point_errors)
        self.assertIsNone(runner.latest_mean_point_error)

    def test_point_errors_reuse_existing_mae_loss_per_point(self) -> None:
        inputs = _build_inputs()
        points = np.asarray(
            [
                [0.0, 0.0, 0.0],
                [1.5, 0.0, 0.0],
            ],
            dtype=float,
        )

        loss_value, per_point, mean_point_error = point_errors(
            points,
            inputs.targets.desired_distances,
            EvaluationMetric.MAE,
        )

        self.assertAlmostEqual(loss_value, 0.5, places=12)
        np.testing.assert_allclose(per_point, np.asarray([0.5, 0.5], dtype=float), rtol=0.0, atol=1e-12)
        self.assertAlmostEqual(mean_point_error, 0.5, places=12)

    def test_point_errors_return_rmse_in_meters(self) -> None:
        inputs = _build_inputs()
        points = np.asarray(
            [
                [0.0, 0.0, 0.0],
                [1.5, 0.0, 0.0],
            ],
            dtype=float,
        )

        loss_value, per_point, mean_point_error = point_errors(
            points,
            inputs.targets.desired_distances,
            EvaluationMetric.RMSE,
        )

        self.assertAlmostEqual(loss_value, 0.5, places=12)
        np.testing.assert_allclose(per_point, np.asarray([0.5, 0.5], dtype=float), rtol=0.0, atol=1e-12)
        self.assertAlmostEqual(mean_point_error, 0.5, places=12)

    def test_rmse_point_errors_reconstruct_global_rmse_by_rms(self) -> None:
        points = np.asarray(
            [
                [0.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [0.0, 3.0, 0.0],
            ],
            dtype=float,
        )
        desired_distances = np.asarray(
            [
                [0.0, 1.0, 1.0],
                [1.0, 0.0, 1.0],
                [1.0, 1.0, 0.0],
            ],
            dtype=float,
        )

        loss_value, per_point, point_rms = point_errors(
            points,
            desired_distances,
            EvaluationMetric.RMSE,
        )

        self.assertAlmostEqual(
            point_rms,
            float(np.sqrt(np.mean(per_point ** 2))),
            places=12,
        )
        self.assertAlmostEqual(loss_value, point_rms, places=12)

    def test_runner_always_records_mae_and_rmse_histories(self) -> None:
        inputs = _build_inputs()
        inputs.cfg.runtime.max_iterations = 3
        inputs.cfg.runtime.evaluation_metric = EvaluationMetric.RMSE
        inputs.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE

        result = SimulationRunner(inputs, compute_point_error=True).run()

        self.assertEqual(set(result.evaluation_histories), {"mae", "rmse"})
        self.assertEqual(set(result.point_error_histories), {"mae", "rmse"})
        self.assertEqual(result.evaluation_histories["mae"].shape, (3,))
        self.assertEqual(result.evaluation_histories["rmse"].shape, (3,))
        self.assertEqual(result.point_error_histories["mae"].shape[0], 3)
        self.assertEqual(result.point_error_histories["rmse"].shape[0], 3)
        np.testing.assert_allclose(
            result.loss_history,
            result.evaluation_histories["rmse"],
            rtol=0.0,
            atol=1e-12,
        )
        np.testing.assert_allclose(
            result.evaluation_histories["rmse"],
            np.sqrt(np.mean(result.point_error_histories["rmse"] ** 2, axis=1)),
            rtol=0.0,
            atol=1e-12,
        )

    def test_runner_can_skip_metric_history_retention_for_web_ownership(self) -> None:
        inputs = _build_inputs()
        inputs.cfg.runtime.max_iterations = 3
        inputs.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE

        runner = SimulationRunner(
            inputs,
            compute_point_error=True,
            retain_metric_histories=False,
        )
        result = runner.run()

        self.assertEqual(result.loss_history.shape, (0,))
        self.assertEqual(set(result.evaluation_histories), {"mae", "rmse"})
        self.assertTrue(all(history.shape == (0,) for history in result.evaluation_histories.values()))
        self.assertEqual(set(result.point_error_histories), {"mae", "rmse"})
        self.assertTrue(all(history.shape[0] == 0 for history in result.point_error_histories.values()))
        self.assertEqual(runner.performance_snapshot()["stored_metric_frame_count"], 0)
        self.assertEqual(set(runner.latest_evaluation_metrics), {"mae", "rmse"})

    def test_engine_selects_control_strategy_during_construction(self) -> None:
        engine, _ = self._build_two_point_engine(
            scenario_adapter=ScenarioAdapter(
                (),
                initial_points=np.asarray([[0.0, 0.0, 0.0], [1.5, 0.0, 0.0]], dtype=float),
                desired_distances=np.asarray([[0.0, 1.0], [1.0, 0.0]], dtype=float),
            ),
        )

        self.assertIsInstance(engine.control_strategy, LocalPairRelativeEkfControlStrategy)

    def test_engine_fails_fast_for_unimplemented_control_algorithm(self) -> None:
        cfg = SimulationConfig(seed=13)
        cfg.control_algorithm = ControlAlgorithm.PAIR_DISTANCE_SETPOINT
        cfg.visualization.plot = False

        desired_distances = np.asarray(
            [
                [0.0, 1.0],
                [1.0, 0.0],
            ],
            dtype=float,
        )
        points = [
            Point(
                index=0,
                position=np.asarray([0.0, 0.0, 0.0], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=desired_distances[0],
                sensor_emulator=_NoopSensorEmulator(),
            ),
            Point(
                index=1,
                position=np.asarray([1.0, 0.0, 0.0], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=desired_distances[1],
                sensor_emulator=_NoopSensorEmulator(),
            ),
        ]

        with self.assertRaisesRegex(ValueError, "not implemented yet"):
            _build_engine(
                cfg=cfg,
                points=points,
                desired_distances=desired_distances,
                scenario_adapter=ScenarioAdapter(
                    (),
                    initial_points=np.asarray([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], dtype=float),
                    desired_distances=desired_distances,
                ),
            )

    def test_engine_uses_stubbed_ekf_acceleration_in_algorithm_mode(self) -> None:
        engine, _ = self._build_two_point_engine(
            scenario_adapter=ScenarioAdapter(
                (),
                initial_points=np.asarray([[0.0, 0.0, 0.0], [1.5, 0.0, 0.0]], dtype=float),
                desired_distances=np.asarray([[0.0, 1.0], [1.0, 0.0]], dtype=float),
            ),
        )
        engine.controllers[0] = _StubController(np.asarray([0.25, 0.5, 0.0], dtype=float))

        updated_points = engine.step()

        np.testing.assert_allclose(
            updated_points[0].desired_acceleration,
            np.asarray([0.25, 0.5, 0.0], dtype=float),
            rtol=0.0,
            atol=1e-12,
        )
        self.assertEqual(engine.controllers[0].call_count, 1)

    def test_engine_updates_algorithm_control_only_at_configured_rate(self) -> None:
        engine, _ = self._build_two_point_engine(
            scenario_adapter=ScenarioAdapter(
                (),
                initial_points=np.asarray([[0.0, 0.0, 0.0], [1.5, 0.0, 0.0]], dtype=float),
                desired_distances=np.asarray([[0.0, 1.0], [1.0, 0.0]], dtype=float),
            ),
        )
        engine.cfg.runtime.control_update_rate_hz = 5.0
        engine._control_update_interval_s = 1.0 / float(engine.cfg.runtime.control_update_rate_hz)
        engine._algorithm_control_elapsed_s[:] = engine._control_update_interval_s
        engine.controllers[0] = _SequenceController(
            [
                np.asarray([1.0, 0.0, 0.0], dtype=float),
                np.asarray([3.0, 0.0, 0.0], dtype=float),
            ],
        )

        step0 = engine.step()
        step1 = engine.step()
        step2 = engine.step()

        np.testing.assert_allclose(step0[0].desired_acceleration, np.asarray([1.0, 0.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(step1[0].desired_acceleration, np.asarray([1.0, 0.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(step2[0].desired_acceleration, np.asarray([3.0, 0.0, 0.0], dtype=float), atol=1e-12)
        self.assertEqual(engine.controllers[0].call_count, 2)

    def test_engine_adapts_manual_and_frozen_modes_to_acceleration(self) -> None:
        scenario = Scenario(
            name="manual_and_frozen",
            structure=StructureType.Predefined("triangle"),
            initialization=InitialStateSpec(mode="desired"),
            defaults=PointPlan(
                initial_mode="manual",
                manual_motion=ConstantVelocity([0.2, 0.0, 0.0]),
            ),
            point_overrides=[
                PointPlan(
                    point_index=1,
                    initial_mode="frozen",
                ),
            ],
        )
        adapter = compile_scenario(scenario, n_points=2).scenario_adapter
        engine, points = self._build_two_point_engine(scenario_adapter=adapter)
        points[1].velocity = np.asarray([0.3, 0.0, 0.0], dtype=float)
        engine.points[1].velocity = np.asarray([0.3, 0.0, 0.0], dtype=float)
        engine.controllers[0] = _StubController(np.asarray([9.0, 9.0, 9.0], dtype=float))

        updated_points = engine.step()

        np.testing.assert_allclose(
            updated_points[0].desired_acceleration,
            np.asarray([2.0, 0.0, 0.0], dtype=float),
            rtol=0.0,
            atol=1e-12,
        )
        np.testing.assert_allclose(
            updated_points[1].desired_acceleration,
            np.asarray([-3.0, 0.0, 0.0], dtype=float),
            rtol=0.0,
            atol=1e-12,
        )
        self.assertEqual(engine.controllers[0].call_count, 0)

    def test_engine_honors_runtime_mode_transitions_and_manual_motion_updates(self) -> None:
        scenario = Scenario(
            name="runtime_transitions",
            structure=StructureType.Predefined("triangle"),
            initialization=InitialStateSpec(mode="desired"),
            defaults=PointPlan(
                initial_mode="manual",
                manual_motion=ConstantVelocity([0.2, 0.0, 0.0]),
                transitions=[
                    TransitionRule(when=IterationAt(0), then=SetMode(mode="algorithm")),
                    TransitionRule(
                        when=IterationAt(1),
                        then=SetMode(mode="manual", manual_motion=ConstantVelocity([0.0, 0.3, 0.0])),
                    ),
                    TransitionRule(
                        when=IterationAt(2),
                        then=UpdateManualMotion(manual_motion=ConstantVelocity([0.0, 0.0, 0.4])),
                    ),
                ],
            ),
        )
        adapter = compile_scenario(scenario, n_points=2).scenario_adapter
        engine, _ = self._build_two_point_engine(scenario_adapter=adapter)
        engine.controllers[0] = _StubController(np.asarray([0.5, 0.0, 0.0], dtype=float))

        step0 = engine.step()
        step1 = engine.step()
        step2 = engine.step()
        step3 = engine.step()

        np.testing.assert_allclose(step0[0].desired_acceleration, np.asarray([2.0, 0.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(step1[0].desired_acceleration, np.asarray([0.5, 0.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(step2[0].desired_acceleration, np.asarray([-2.5, 3.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(step3[0].desired_acceleration, np.asarray([0.0, -3.0, 4.0], dtype=float), atol=1e-12)
        self.assertEqual(adapter.mode_for_point(0), "manual")

    def test_engine_manual_mode_is_not_throttled_by_control_update_rate(self) -> None:
        scenario = Scenario(
            name="manual_rate_passthrough",
            structure=StructureType.Predefined("triangle"),
            initialization=InitialStateSpec(mode="desired"),
            defaults=PointPlan(
                initial_mode="manual",
                manual_motion=ConstantVelocity([0.2, 0.0, 0.0]),
                transitions=[
                    TransitionRule(
                        when=IterationAt(1),
                        then=UpdateManualMotion(manual_motion=ConstantVelocity([0.0, 0.3, 0.0])),
                    ),
                    TransitionRule(
                        when=IterationAt(2),
                        then=UpdateManualMotion(manual_motion=ConstantVelocity([0.0, 0.0, 0.4])),
                    ),
                ],
            ),
        )
        adapter = compile_scenario(scenario, n_points=2).scenario_adapter
        engine, _ = self._build_two_point_engine(scenario_adapter=adapter)
        engine.cfg.runtime.control_update_rate_hz = 1.0
        engine._control_update_interval_s = 1.0 / float(engine.cfg.runtime.control_update_rate_hz)
        engine._algorithm_control_elapsed_s[:] = 0.0

        step0 = engine.step()
        step1 = engine.step()
        step2 = engine.step()
        step3 = engine.step()

        np.testing.assert_allclose(step0[0].desired_acceleration, np.asarray([2.0, 0.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(step1[0].desired_acceleration, np.asarray([0.0, 0.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(step2[0].desired_acceleration, np.asarray([-2.0, 3.0, 0.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(step3[0].desired_acceleration, np.asarray([0.0, -3.0, 4.0], dtype=float), atol=1e-12)

    def test_engine_uses_direct_manual_acceleration_without_velocity_conversion(self) -> None:
        scenario = Scenario(
            name="manual_linear_acceleration",
            structure=StructureType.Predefined("triangle"),
            initialization=InitialStateSpec(mode="desired"),
            defaults=PointPlan(
                initial_mode="manual",
                manual_motion=LinearAcceleration(a=[0.0, 0.3, 0.0]),
            ),
        )
        adapter = compile_scenario(scenario, n_points=2).scenario_adapter
        engine, _ = self._build_two_point_engine(scenario_adapter=adapter)
        engine.controllers[0] = _StubController(np.asarray([9.0, 9.0, 9.0], dtype=float))

        updated_points = engine.step()

        np.testing.assert_allclose(
            updated_points[0].desired_acceleration,
            np.asarray([0.0, 0.3, 0.0], dtype=float),
            rtol=0.0,
            atol=1e-12,
        )
        self.assertEqual(engine.controllers[0].call_count, 0)

    def test_engine_internal_iteration_advances_from_zero(self) -> None:
        engine, _ = self._build_two_point_engine(
            scenario_adapter=ScenarioAdapter(
                (),
                initial_points=np.asarray([[0.0, 0.0, 0.0], [1.5, 0.0, 0.0]], dtype=float),
                desired_distances=np.asarray([[0.0, 1.0], [1.0, 0.0]], dtype=float),
            ),
        )
        engine.controllers[0] = _StubController(np.asarray([0.1, 0.0, 0.0], dtype=float))

        _ = engine.step()
        first_state = engine._current_step_state
        _ = engine.step()
        second_state = engine._current_step_state

        assert first_state is not None
        assert second_state is not None
        self.assertEqual(first_state.it, 0)
        self.assertEqual(second_state.it, 1)

    def test_engine_current_step_state_tracks_positions(self) -> None:
        engine, _ = self._build_two_point_engine(
            scenario_adapter=ScenarioAdapter(
                (),
                initial_points=np.asarray([[0.0, 0.0, 0.0], [1.5, 0.0, 0.0]], dtype=float),
                desired_distances=np.asarray([[0.0, 1.0], [1.0, 0.0]], dtype=float),
            ),
        )
        engine.controllers[0] = _StubController(np.asarray([0.1, 0.0, 0.0], dtype=float))

        updated_points = engine.step()
        state = engine.current_step_state

        assert state is not None
        expected_positions = np.stack([np.asarray(point.position, dtype=float) for point in updated_points], axis=0)
        np.testing.assert_allclose(state.positions, expected_positions, rtol=0.0, atol=1e-12)
        self.assertEqual(state.it, 0)

    def test_simulation_runner_callback_receives_engine_step_snapshot(self) -> None:
        inputs = _build_inputs()
        inputs.cfg.runtime.max_iterations = 1
        inputs.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
        snapshots: list[tuple[np.ndarray, float]] = []

        def callback(points: np.ndarray, loss: float) -> None:
            snapshots.append((np.asarray(points, dtype=float).copy(), float(loss)))

        runner = SimulationRunner(inputs, callback=callback)
        result = runner.run()
        state = runner.engine.current_step_state

        assert state is not None
        self.assertEqual(len(snapshots), 1)
        callback_points, callback_loss = snapshots[0]
        np.testing.assert_allclose(callback_points, state.positions, rtol=0.0, atol=1e-12)
        self.assertAlmostEqual(
            callback_loss,
            formation_loss(
                state.positions,
                inputs.targets.desired_distances,
                inputs.cfg.runtime.evaluation_metric,
            ),
            places=12,
        )
        np.testing.assert_allclose(result.positions_history[:, 0, :], state.positions, rtol=0.0, atol=1e-12)
        self.assertAlmostEqual(float(result.loss_history[0]), callback_loss, places=12)

    def test_simulation_runner_raises_when_engine_step_state_is_missing(self) -> None:
        inputs = _build_inputs()
        inputs.cfg.runtime.max_iterations = 1
        inputs.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
        runner = SimulationRunner(inputs)
        original_step = runner.engine.step

        def _step_without_state():
            updated_points = original_step()
            runner.engine._current_step_state = None
            return updated_points

        runner.engine.step = _step_without_state  # type: ignore[method-assign]

        with self.assertRaisesRegex(RuntimeError, "did not record a current_step_state"):
            runner.run()

if __name__ == "__main__":
    unittest.main()

