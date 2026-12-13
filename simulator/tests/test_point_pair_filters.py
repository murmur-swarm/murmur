from __future__ import annotations

import importlib.util
import sys
import types
import unittest
from pathlib import Path

import numpy as np

from simulator.config import EkfInitializationMode, SimulationConfig
from simulator.estimation import RelativeRangeEKF, RelativeRangeEKFConfig
from simulator.core.models import (
    MeasurementId,
    MeasurementSample,
    Point,
    PointMeasurements,
    SimulationResult,
)


class _StepRecordingFilter:
    def __init__(self) -> None:
        self.predict_calls: list[dict[str, object]] = []
        self.step_calls: list[dict[str, object]] = []

    def predict(self, *, dt: float, control_relative_acceleration_xy: np.ndarray) -> None:
        self.predict_calls.append(
            {
                "dt": float(dt),
                "control_relative_acceleration_xy": np.asarray(control_relative_acceleration_xy, dtype=float).copy(),
            }
        )

    def step(
        self,
        *,
        dt: float,
        control_relative_acceleration_xy: np.ndarray,
        measured_distance: float,
    ) -> bool:
        self.step_calls.append(
            {
                "dt": float(dt),
                "control_relative_acceleration_xy": np.asarray(control_relative_acceleration_xy, dtype=float).copy(),
                "measured_distance": float(measured_distance),
            }
        )
        return True


class SimulationRunnerPairFilterTests(unittest.TestCase):
    @staticmethod
    def _load_simulation_runner_module(module_name: str, *, estimation_init_mod: types.ModuleType):
        repo_root = Path(__file__).resolve().parents[2]
        module_path = repo_root / "simulator" / "core" / "simulation_runner.py"
        original_modules = {name: sys.modules.get(name) for name in [
            "simulator",
            "simulator.core",
            "simulator.core.setup",
            "simulator.core.engine",
            "simulator.scenarios.adapter",
            "simulator.core.models",
            "simulator.estimation",
            "simulator.estimation.relative_range_ekf_initialization",
            "simulator.core.sensors",
        ]}

        try:
            simulator_pkg = types.ModuleType("simulator")
            simulator_pkg.__path__ = [str(repo_root / "simulator")]
            sys.modules["simulator"] = simulator_pkg

            core_mod = types.ModuleType("simulator.core")
            core_mod.__path__ = [str(repo_root / "simulator" / "core")]
            core_mod.PointRuntimeSession = object
            sys.modules["simulator.core"] = core_mod

            optimization_setup_mod = types.ModuleType("simulator.core.setup")
            optimization_setup_mod.SimulationInputs = object
            sys.modules["simulator.core.setup"] = optimization_setup_mod

            point_runtime_engine_mod = types.ModuleType("simulator.core.engine")
            point_runtime_engine_mod.SimulationEngine = object
            sys.modules["simulator.core.engine"] = point_runtime_engine_mod

            point_runtime_scenario_adapter_mod = types.ModuleType("simulator.scenarios.adapter")
            point_runtime_scenario_adapter_mod.ScenarioAdapter = object
            sys.modules["simulator.scenarios.adapter"] = point_runtime_scenario_adapter_mod

            point_runtime_models_mod = types.ModuleType("simulator.core.models")
            point_runtime_models_mod.Point = Point
            point_runtime_models_mod.PairKey = tuple
            point_runtime_models_mod.MeasurementId = MeasurementId
            point_runtime_models_mod.MeasurementSample = MeasurementSample
            point_runtime_models_mod.PointMeasurements = PointMeasurements
            point_runtime_models_mod.SimulationResult = SimulationResult
            point_runtime_models_mod.SensorEmulator = object
            point_runtime_models_mod.points_positions = lambda points: np.stack(
                [np.asarray(point.position, dtype=float) for point in points],
                axis=0,
            )
            sys.modules["simulator.core.models"] = point_runtime_models_mod

            estimation_mod = types.ModuleType("simulator.estimation")
            estimation_mod.__path__ = [str(repo_root / "simulator" / "estimation")]
            estimation_mod.RelativeRangeEKF = RelativeRangeEKF
            estimation_mod.RelativeRangeEKFConfig = RelativeRangeEKFConfig
            sys.modules["simulator.estimation"] = estimation_mod
            sys.modules["simulator.estimation.relative_range_ekf_initialization"] = estimation_init_mod

            sensors_mod = types.ModuleType("simulator.core.sensors")
            sensors_mod.SensorEmulator = object
            sys.modules["simulator.core.sensors"] = sensors_mod

            spec = importlib.util.spec_from_file_location(module_name, module_path)
            module = importlib.util.module_from_spec(spec)
            assert spec.loader is not None
            spec.loader.exec_module(module)
            return module
        finally:
            for name, original_module in original_modules.items():
                if original_module is None:
                    sys.modules.pop(name, None)
                else:
                    sys.modules[name] = original_module

    def test_initialize_point_ekf_filters_assigns_higher_index_filters(self) -> None:
        estimation_init_mod = types.ModuleType("simulator.estimation.relative_range_ekf_initialization")
        estimation_init_mod.initialize_relative_state = lambda **kwargs: (
            np.asarray(kwargs["ekf_initial_state"][(kwargs["i_idx"], kwargs["j_idx"])].initial_relative_position, dtype=float),
            np.asarray(kwargs["ekf_initial_state"][(kwargs["i_idx"], kwargs["j_idx"])].initial_relative_velocity, dtype=float),
        )
        estimation_init_mod.build_mds_positions = lambda **kwargs: None
        estimation_init_mod.resolve_random_half_range = lambda cfg: float(cfg.runtime.uniform_half_range)
        estimation_init_mod.EKFInitialStateMap = dict
        estimation_init_mod.RelativeEKFInitialState = lambda **kwargs: types.SimpleNamespace(**kwargs)
        module = self._load_simulation_runner_module(
            "isolated_simulator_optimization_services",
            estimation_init_mod=estimation_init_mod,
        )

        runner = module.SimulationRunner.__new__(module.SimulationRunner)
        runner.cfg = SimulationConfig()
        runner.cfg.runtime.ekf_initialization = EkfInitializationMode.RANDOM_POSITION_ZERO_VELOCITY
        runner.rng = np.random.default_rng(3)
        runner.num_points = 5
        runner.adapter = types.SimpleNamespace(num_points=5)
        runner.points = [
            Point(
                index=i,
                position=np.asarray([float(i), 0.0, 0.0], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.zeros(5, dtype=float),
            )
            for i in range(5)
        ]
        runner._initialize_point_ekf_ready_maps()
        runner._initialize_point_ekf_filters()

        self.assertEqual(set(runner.points[2].ekf_filters), {(2, 3), (2, 4)})
        self.assertEqual(runner.points[4].ekf_filters, {})
        self.assertTrue(all(isinstance(value, RelativeRangeEKF) for value in runner.points[2].ekf_filters.values()))
        self.assertEqual(runner.points[2].ekf_ready_by_pair, {(0, 2): False, (1, 2): False, (2, 3): False, (2, 4): False})
        self.assertEqual(runner.points[4].ekf_ready_by_pair, {(0, 4): False, (1, 4): False, (2, 4): False, (3, 4): False})
        self.assertEqual(runner.ekf_initialization, EkfInitializationMode.RANDOM_POSITION_ZERO_VELOCITY)
        np.testing.assert_allclose(
            runner.points[2].ekf_filters[(2, 3)].estimate.relative_velocity_xy,
            np.zeros(2, dtype=float),
            atol=1e-12,
        )

    def test_bulk_initializers_assign_runtime_helpers_to_all_points(self) -> None:
        estimation_init_mod = types.ModuleType("simulator.estimation.relative_range_ekf_initialization")
        estimation_init_mod.initialize_relative_state = lambda **kwargs: (
            np.asarray(kwargs["ekf_initial_state"][(kwargs["i_idx"], kwargs["j_idx"])].initial_relative_position, dtype=float),
            np.asarray(kwargs["ekf_initial_state"][(kwargs["i_idx"], kwargs["j_idx"])].initial_relative_velocity, dtype=float),
        )
        estimation_init_mod.build_mds_positions = lambda **kwargs: None
        estimation_init_mod.resolve_random_half_range = lambda cfg: float(cfg.runtime.uniform_half_range)
        estimation_init_mod.EKFInitialStateMap = dict
        estimation_init_mod.RelativeEKFInitialState = lambda **kwargs: types.SimpleNamespace(**kwargs)
        module = self._load_simulation_runner_module(
            "isolated_simulator_optimization_services_bulk",
            estimation_init_mod=estimation_init_mod,
        )

        runner = module.SimulationRunner.__new__(module.SimulationRunner)
        runner.cfg = SimulationConfig()
        runner.cfg.runtime.ekf_initialization = EkfInitializationMode.RANDOM_POSITION_ZERO_VELOCITY
        runner.rng = np.random.default_rng(17)
        runner.num_points = 3
        runner.adapter = types.SimpleNamespace(num_points=3)
        runner.points = [
            Point(
                index=i,
                position=np.asarray([float(i), 0.0, 0.0], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.zeros(3, dtype=float),
            )
            for i in range(3)
        ]

        sensor_emulators = [object(), object(), object()]
        runner._get_sensor_emulator_for_point = lambda point_index: sensor_emulators[point_index]

        runner._initialize_point_ekf_ready_maps()
        runner._initialize_point_ekf_filters()
        runner._initialize_point_sensor_emulators()

        self.assertEqual(
            [point.ekf_ready_by_pair for point in runner.points],
            [
                {(0, 1): False, (0, 2): False},
                {(0, 1): False, (1, 2): False},
                {(0, 2): False, (1, 2): False},
            ],
        )
        self.assertEqual(
            [set(point.ekf_filters) for point in runner.points],
            [
                {(0, 1), (0, 2)},
                {(1, 2)},
                set(),
            ],
        )
        self.assertEqual([point.sensor_emulator for point in runner.points], sensor_emulators)

    def test_initialize_ekf_context_uses_mds_positions_when_available(self) -> None:
        estimation_init_mod = types.ModuleType("simulator.estimation.relative_range_ekf_initialization")
        estimation_init_mod.initialize_relative_state = lambda **kwargs: (
            np.asarray(kwargs["ekf_initial_state"][(kwargs["i_idx"], kwargs["j_idx"])].initial_relative_position, dtype=float),
            np.asarray(kwargs["ekf_initial_state"][(kwargs["i_idx"], kwargs["j_idx"])].initial_relative_velocity, dtype=float),
        )
        estimation_init_mod.build_mds_positions = lambda **kwargs: np.asarray(
            [
                [0.0, 0.0],
                [2.0, 0.0],
                [5.0, 0.0],
            ],
            dtype=float,
        )
        estimation_init_mod.resolve_random_half_range = lambda cfg: float(cfg.runtime.uniform_half_range)
        estimation_init_mod.EKFInitialStateMap = dict
        estimation_init_mod.RelativeEKFInitialState = lambda **kwargs: types.SimpleNamespace(**kwargs)
        module = self._load_simulation_runner_module(
            "isolated_simulator_optimization_services_mds",
            estimation_init_mod=estimation_init_mod,
        )

        runner = module.SimulationRunner.__new__(module.SimulationRunner)
        runner.cfg = SimulationConfig()
        runner.cfg.runtime.ekf_initialization = EkfInitializationMode.MDS
        runner.rng = np.random.default_rng(7)
        runner.num_points = 3
        runner._distance_biases = np.zeros(3, dtype=float)
        runner.adapter = types.SimpleNamespace(num_points=3)
        runner.points = [
            Point(
                index=i,
                position=np.asarray([float(i), 0.0, 0.0], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.zeros(3, dtype=float),
            )
            for i in range(3)
        ]

        runner._initialize_point_ekf_ready_maps()
        runner._initialize_point_ekf_filters()
        estimate = runner.points[0].ekf_filters[(0, 2)].estimate

        np.testing.assert_allclose(
            runner.points[0].ekf_filters[(0, 2)].estimate.relative_position_xy,
            np.asarray([5.0, 0.0], dtype=float),
            atol=1e-12,
        )
        np.testing.assert_allclose(
            runner.points[0].ekf_filters[(0, 2)].estimate.relative_velocity_xy,
            np.zeros(2, dtype=float),
            atol=1e-12,
        )
        np.testing.assert_allclose(estimate.relative_position_xy, np.asarray([5.0, 0.0], dtype=float), atol=1e-12)

    def test_true_state_mode_does_not_build_auxiliary_initialization_data(self) -> None:
        estimation_init_mod = types.ModuleType("simulator.estimation.relative_range_ekf_initialization")
        estimation_init_mod.initialize_relative_state = lambda **kwargs: (
            np.asarray(kwargs["ekf_initial_state"][(kwargs["i_idx"], kwargs["j_idx"])].initial_relative_position, dtype=float),
            np.asarray(kwargs["ekf_initial_state"][(kwargs["i_idx"], kwargs["j_idx"])].initial_relative_velocity, dtype=float),
        )
        estimation_init_mod.build_mds_positions = lambda **kwargs: (_ for _ in ()).throw(
            AssertionError("MDS builder should not run for true_state")
        )
        estimation_init_mod.resolve_random_half_range = lambda cfg: float(cfg.runtime.uniform_half_range)
        estimation_init_mod.EKFInitialStateMap = dict
        estimation_init_mod.RelativeEKFInitialState = lambda **kwargs: types.SimpleNamespace(**kwargs)
        module = self._load_simulation_runner_module(
            "isolated_simulator_optimization_services_true_state",
            estimation_init_mod=estimation_init_mod,
        )

        runner = module.SimulationRunner.__new__(module.SimulationRunner)
        runner.cfg = SimulationConfig()
        runner.cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
        runner.rng = np.random.default_rng(11)
        runner.num_points = 2
        runner.adapter = types.SimpleNamespace(num_points=2)
        runner.points = [
            Point(
                index=0,
                position=np.asarray([1.0, 2.0, 0.0], dtype=float),
                velocity=np.asarray([0.5, 0.0, 0.0], dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.zeros(2, dtype=float),
            ),
            Point(
                index=1,
                position=np.asarray([4.0, 6.0, 0.0], dtype=float),
                velocity=np.asarray([1.0, 1.0, 0.0], dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.zeros(2, dtype=float),
            ),
        ]

        runner._initialize_point_ekf_ready_maps()
        runner._initialize_point_ekf_filters()
        filters = runner.points[0].ekf_filters

        np.testing.assert_allclose(
            filters[(0, 1)].estimate.relative_position_xy,
            np.asarray([3.0, 4.0], dtype=float),
            atol=1e-12,
        )
        np.testing.assert_allclose(
            filters[(0, 1)].estimate.relative_velocity_xy,
            np.asarray([0.5, 1.0], dtype=float),
            atol=1e-12,
        )
        np.testing.assert_allclose(filters[(0, 1)].estimate.relative_position_xy, np.asarray([3.0, 4.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(filters[(0, 1)].estimate.relative_velocity_xy, np.asarray([0.5, 1.0], dtype=float), atol=1e-12)

    def test_random_mode_does_not_build_auxiliary_initialization_data(self) -> None:
        estimation_init_mod = types.ModuleType("simulator.estimation.relative_range_ekf_initialization")
        estimation_init_mod.initialize_relative_state = lambda **kwargs: (
            np.asarray(kwargs["ekf_initial_state"][(kwargs["i_idx"], kwargs["j_idx"])].initial_relative_position, dtype=float),
            np.asarray(kwargs["ekf_initial_state"][(kwargs["i_idx"], kwargs["j_idx"])].initial_relative_velocity, dtype=float),
        )
        estimation_init_mod.build_mds_positions = lambda **kwargs: (_ for _ in ()).throw(
            AssertionError("MDS builder should not run for random")
        )
        estimation_init_mod.resolve_random_half_range = lambda cfg: float(cfg.runtime.uniform_half_range)
        estimation_init_mod.EKFInitialStateMap = dict
        estimation_init_mod.RelativeEKFInitialState = lambda **kwargs: types.SimpleNamespace(**kwargs)
        module = self._load_simulation_runner_module(
            "isolated_simulator_optimization_services_random",
            estimation_init_mod=estimation_init_mod,
        )

        runner = module.SimulationRunner.__new__(module.SimulationRunner)
        runner.cfg = SimulationConfig()
        runner.cfg.runtime.ekf_initialization = EkfInitializationMode.RANDOM
        runner.rng = np.random.default_rng(13)
        runner.num_points = 2
        runner.adapter = types.SimpleNamespace(num_points=2)
        runner.points = [
            Point(
                index=0,
                position=np.asarray([0.0, 0.0, 0.0], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.zeros(2, dtype=float),
            ),
            Point(
                index=1,
                position=np.asarray([1.0, 1.0, 0.0], dtype=float),
                velocity=np.zeros(3, dtype=float),
                acceleration=np.zeros(3, dtype=float),
                desired_acceleration=np.zeros(3, dtype=float),
                desired_distances=np.zeros(2, dtype=float),
            ),
        ]

        runner._initialize_point_ekf_ready_maps()
        runner._initialize_point_ekf_filters()
        filters = runner.points[0].ekf_filters

        expected_position_xy = filters[(0, 1)].estimate.relative_position_xy
        expected_velocity_xy = filters[(0, 1)].estimate.relative_velocity_xy
        self.assertTrue(np.all(np.abs(expected_position_xy) <= runner.cfg.runtime.uniform_half_range))
        self.assertTrue(np.all(np.abs(expected_velocity_xy) <= runner.cfg.runtime.uniform_half_range))
        np.testing.assert_allclose(filters[(0, 1)].estimate.relative_position_xy, expected_position_xy, atol=1e-12)
        np.testing.assert_allclose(filters[(0, 1)].estimate.relative_velocity_xy, expected_velocity_xy, atol=1e-12)


if __name__ == "__main__":
    unittest.main()

