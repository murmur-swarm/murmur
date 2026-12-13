from __future__ import annotations

import unittest

import numpy as np

from simulator.config import (
    ControlAlgorithm,
    EkfBackend,
    EkfInitializationMode,
    GuidanceBackend,
    GuidanceRuntimeBackend,
    SimulationConfig,
)
from simulator.core.geometry import distance_matrix, indexed_pair_distances
from simulator.core.structures import StructureType
from simulator.core.simulation_runner import SimulationRunner
from simulator.core.setup import SimulationInputs, StructureTargets, build_simulation_inputs, resolve_scenario_adapter


def _desired_distances(points: np.ndarray) -> np.ndarray:
    return np.asarray(distance_matrix(np.asarray(points, dtype=float)), dtype=float)


class CharacterizationTests(unittest.TestCase):
    def setUp(self) -> None:
        self.target = np.array(
            [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            dtype=float,
        )
        self.initial = np.array(
            [
                [0.0, 0.0, 0.0],
                [1.4, 0.2, 0.0],
                [0.1, 1.3, 0.0],
            ],
            dtype=float,
        )
        self.desired_distances = _desired_distances(self.target)

    def test_indexed_pair_distances_match_scalar_norms_bit_for_bit(self) -> None:
        pair_i, pair_j = np.triu_indices(self.initial.shape[0], k=1)
        expected = np.asarray(
            [
                np.linalg.norm(self.initial[i] - self.initial[j])
                for i, j in zip(pair_i, pair_j)
            ],
            dtype=float,
        )

        actual = indexed_pair_distances(self.initial, pair_i, pair_j)

        np.testing.assert_array_equal(actual, expected)

    def test_run_simulation_callback_contract_and_determinism(self) -> None:
        cfg = SimulationConfig(seed=11)
        cfg.control_algorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF
        cfg.runtime.max_iterations = 8
        cfg.sensors.distance_noise_std = 0.0

        callback_count = 0

        def callback(points, loss):
            nonlocal callback_count
            self.assertGreaterEqual(loss, 0.0)
            callback_count += 1
            self.assertEqual(points.shape, self.initial.shape)

        simulation_inputs = SimulationInputs(
            cfg=cfg,
            initial_points=self.initial,
            targets=StructureTargets(
                desired_points=self.target,
                desired_distances=self.desired_distances,
                desired_heights=self.target[:, 2],
            ),
            scenario_adapter=resolve_scenario_adapter(
                cfg=cfg,
                desired_heights=self.target[:, 2],
                initial_points=self.initial,
                desired_distances=self.desired_distances,
            ),
        )

        with_callback = SimulationRunner(simulation_inputs, callback=callback).run()
        without_callback = SimulationRunner(simulation_inputs, callback=None).run()

        self.assertGreater(callback_count, 0)
        np.testing.assert_allclose(with_callback.positions_history, without_callback.positions_history, rtol=0.0, atol=1e-12)
        np.testing.assert_allclose(with_callback.loss_history, without_callback.loss_history, rtol=0.0, atol=1e-12)

    def test_simulation_runner_matches_direct_runner_invocation(self) -> None:
        cfg = SimulationConfig(seed=29)
        cfg.control_algorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF
        cfg.runtime.max_iterations = 8
        cfg.sensors.distance_noise_std = 0.0

        simulation_inputs = SimulationInputs(
            cfg=cfg,
            initial_points=self.initial,
            targets=StructureTargets(
                desired_points=self.target,
                desired_distances=self.desired_distances,
                desired_heights=self.target[:, 2],
            ),
            scenario_adapter=resolve_scenario_adapter(
                cfg=cfg,
                desired_heights=self.target[:, 2],
                initial_points=self.initial,
                desired_distances=self.desired_distances,
            ),
        )

        with_runner = SimulationRunner(simulation_inputs).run()
        with_direct_runner = SimulationRunner(simulation_inputs).run()

        np.testing.assert_allclose(with_runner.positions_history, with_direct_runner.positions_history, rtol=0.0, atol=1e-12)
        np.testing.assert_allclose(with_runner.loss_history, with_direct_runner.loss_history, rtol=0.0, atol=1e-12)

    def test_backend_profiling_is_opt_in_and_does_not_change_results(self) -> None:
        cfg = SimulationConfig(seed=37)
        cfg.control_algorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF
        cfg.runtime.ekf_backend = EkfBackend.PYTHON
        cfg.runtime.guidance_backend = GuidanceBackend.PYTHON
        cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.PYTHON
        cfg.runtime.max_iterations = 20
        cfg.sensors.distance_noise_std = 0.0

        simulation_inputs = SimulationInputs(
            cfg=cfg,
            initial_points=self.initial,
            targets=StructureTargets(
                desired_points=self.target,
                desired_distances=self.desired_distances,
                desired_heights=self.target[:, 2],
            ),
            scenario_adapter=resolve_scenario_adapter(
                cfg=cfg,
                desired_heights=self.target[:, 2],
                initial_points=self.initial,
                desired_distances=self.desired_distances,
            ),
        )

        unprofiled_runner = SimulationRunner(simulation_inputs)
        unprofiled_result = unprofiled_runner.run()
        profiled_runner = SimulationRunner(simulation_inputs, profile_backends=True)
        profiled_result = profiled_runner.run()

        np.testing.assert_allclose(
            profiled_result.positions_history,
            unprofiled_result.positions_history,
            rtol=0.0,
            atol=1e-12,
        )
        np.testing.assert_allclose(
            profiled_result.loss_history,
            unprofiled_result.loss_history,
            rtol=0.0,
            atol=1e-12,
        )
        self.assertEqual(
            unprofiled_runner.engine.backend_performance_snapshot()["ekf_event_count"],
            0,
        )
        snapshot = profiled_runner.engine.backend_performance_snapshot()
        self.assertTrue(snapshot["profiling_enabled"])
        self.assertGreater(snapshot["ekf_event_count"], 0)
        self.assertGreater(snapshot["ekf_elapsed_seconds"], 0.0)
        self.assertGreater(snapshot["guidance_update_count"], 0)
        self.assertGreater(snapshot["guidance_elapsed_seconds"], 0.0)
        self.assertEqual(snapshot["point_clone_count"], 60)
        self.assertEqual(snapshot["native_estimate_publish_count"], 0)
        self.assertEqual(snapshot["native_readiness_sync_count"], 0)
        runner_snapshot = profiled_runner.performance_snapshot()
        self.assertEqual(runner_snapshot["stored_position_frame_count"], 20)
        self.assertEqual(runner_snapshot["stored_communication_frame_count"], 20)
        self.assertEqual(runner_snapshot["state_callback_count"], 0)

    def test_summary_run_matches_full_metrics_without_retaining_frames(self) -> None:
        cfg = SimulationConfig(seed=41)
        cfg.control_algorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF
        cfg.runtime.max_iterations = 20
        cfg.sensors.distance_noise_std = 0.0
        simulation_inputs = SimulationInputs(
            cfg=cfg,
            initial_points=self.initial,
            targets=StructureTargets(
                desired_points=self.target,
                desired_distances=self.desired_distances,
                desired_heights=self.target[:, 2],
            ),
            scenario_adapter=resolve_scenario_adapter(
                cfg=cfg,
                desired_heights=self.target[:, 2],
                initial_points=self.initial,
                desired_distances=self.desired_distances,
            ),
        )

        full_result = SimulationRunner(simulation_inputs).run()
        observed_iterations: list[int] = []
        summary_runner = SimulationRunner(simulation_inputs, profile_backends=True)
        summary = summary_runner.run_summary(
            iteration_callback=observed_iterations.append,
        )

        self.assertEqual(summary.iteration_count, 20)
        self.assertEqual(
            summary.final_evaluation_value,
            float(full_result.loss_history[-1]),
        )
        self.assertEqual(
            summary.minimum_evaluation_value,
            float(np.min(full_result.loss_history)),
        )
        self.assertEqual(
            summary.mean_evaluation_value,
            float(np.mean(full_result.loss_history)),
        )
        self.assertEqual(observed_iterations, list(range(1, 21)))
        snapshot = summary_runner.performance_snapshot()
        self.assertEqual(snapshot["stored_position_frame_count"], 0)
        self.assertEqual(snapshot["stored_communication_frame_count"], 0)
        self.assertEqual(snapshot["iteration_callback_count"], 20)
        self.assertEqual(summary_runner.loss_history, [])

    def test_simulation_runner_callback_contract_and_determinism(self) -> None:
        cfg = SimulationConfig(seed=31)
        cfg.control_algorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF
        cfg.runtime.max_iterations = 8
        cfg.sensors.distance_noise_std = 0.0

        callback_count = 0

        def callback(points, loss):
            nonlocal callback_count
            self.assertGreaterEqual(loss, 0.0)
            callback_count += 1
            self.assertEqual(points.shape, self.initial.shape)

        simulation_inputs = SimulationInputs(
            cfg=cfg,
            initial_points=self.initial,
            targets=StructureTargets(
                desired_points=self.target,
                desired_distances=self.desired_distances,
                desired_heights=self.target[:, 2],
            ),
            scenario_adapter=resolve_scenario_adapter(
                cfg=cfg,
                desired_heights=self.target[:, 2],
                initial_points=self.initial,
                desired_distances=self.desired_distances,
            ),
        )

        with_callback = SimulationRunner(simulation_inputs, callback=callback).run()
        without_callback = SimulationRunner(simulation_inputs, callback=None).run()

        self.assertGreater(callback_count, 0)
        np.testing.assert_allclose(with_callback.positions_history, without_callback.positions_history, rtol=0.0, atol=1e-12)
        np.testing.assert_allclose(with_callback.loss_history, without_callback.loss_history, rtol=0.0, atol=1e-12)

    def test_build_simulation_inputs_wires_flow(self) -> None:
        cfg = SimulationConfig(seed=7)
        cfg.control_algorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF
        cfg.runtime.max_iterations = 6
        cfg.sensors.distance_noise_std = 0.0

        simulation_inputs = build_simulation_inputs(
            cfg=cfg,
            structure=StructureType.Predefined("triangle"),
        )

        targets = simulation_inputs.targets
        self.assertEqual(targets.desired_points.shape[1], 3)
        self.assertEqual(targets.desired_heights.shape[0], targets.desired_points.shape[0])
        self.assertEqual(simulation_inputs.desired_distances.shape[0], targets.desired_points.shape[0])
        self.assertEqual(simulation_inputs.cfg.runtime.ekf_initialization, EkfInitializationMode.MDS)

    def test_build_initial_points_uses_uniform_random_layout(self) -> None:
        cfg = SimulationConfig(seed=19)

        simulation_inputs = build_simulation_inputs(
            cfg=cfg,
            structure=StructureType.Predefined("triangle"),
        )

        self.assertEqual(simulation_inputs.initial_points.shape, simulation_inputs.targets.desired_points.shape)
        self.assertFalse(np.allclose(simulation_inputs.initial_points, simulation_inputs.targets.desired_points))


if __name__ == "__main__":
    unittest.main()


