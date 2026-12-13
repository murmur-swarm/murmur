from __future__ import annotations

import unittest

import numpy as np

from simulator.config import ControlAlgorithm, EkfBackend, EkfInitializationMode, SimulationConfig
from simulator.core.structures import StructureType
from simulator.core.runner import SimulationRunConfiguration
from simulator.core.simulation_runner import SimulationRunner
from simulator.scenarios import (
    algorithm_only_scenario,
    ConstantVelocity,
    defaults_with_overrides_scenario,
    InitialStateSpec,
    IterationAt,
    multiple_point_assignment_scenario,
    PointPlan,
    RadialAcceleration,
    Scenario,
    ScenarioAdapter,
    SetCommunication,
    SetMode,
    TransitionRule,
    UpdateManualMotion,
    prepare_simulation_inputs_for_scenario,
    compile_scenario,
)

TEST_STRUCTURE = StructureType.Predefined("triangle")


class ScenarioSystemTests(unittest.TestCase):
    @staticmethod
    def _build_run_config(
        *,
        cfg: SimulationConfig,
        control_algorithm: ControlAlgorithm,
        scenario: Scenario,
    ) -> SimulationRunConfiguration:
        cfg.control_algorithm = control_algorithm
        return SimulationRunConfiguration(
            cfg=cfg,
            scenario=scenario,
        )

    def _planner_order_step(
        self,
        *,
        policy: ScenarioAdapter,
        iteration: int,
        algorithm_velocity: np.ndarray,
    ) -> tuple[bool, np.ndarray]:
        cfg = SimulationConfig()
        requires_algorithm = policy.requires_algorithm_control(0)
        if requires_algorithm:
            desired = np.asarray(algorithm_velocity, dtype=float)
        else:
            desired = np.asarray(
                policy.manual_control_command(
                    0,
                    point_i=np.zeros(3, dtype=float),
                    prev_velocity=np.zeros(3, dtype=float),
                    cfg=cfg,
                ).value,
                dtype=float,
            )
        policy.advance_all(iteration)
        return requires_algorithm, desired

    def test_motion_mode_decisions_apply_transitions_on_next_iteration(self) -> None:
        scenario = Scenario(
            name="mode_timing",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(
                initial_mode="manual",
                manual_motion=ConstantVelocity([0.0, 0.05, 0.0]),
                transitions=[
                    TransitionRule(when=IterationAt(1), then=SetMode(mode="algorithm")),
                    TransitionRule(
                        when=IterationAt(2),
                        then=SetMode(mode="manual", manual_motion=ConstantVelocity([0.03, 0.0, 0.0])),
                    ),
                    TransitionRule(when=IterationAt(3), then=SetMode(mode="algorithm")),
                ],
            ),
        )
        policy = compile_scenario(scenario, n_points=1).scenario_adapter

        required0, desired0 = self._planner_order_step(
            policy=policy,
            iteration=0,
            algorithm_velocity=np.array([9.0, 9.0, 9.0], dtype=float),
        )
        self.assertFalse(required0)
        np.testing.assert_allclose(desired0, np.array([0.0, 0.05, 0.0], dtype=float), rtol=0.0, atol=1e-12)

        required1, desired1 = self._planner_order_step(
            policy=policy,
            iteration=1,
            algorithm_velocity=np.array([1.0, 2.0, 3.0], dtype=float),
        )
        self.assertFalse(required1)
        np.testing.assert_allclose(desired1, np.array([0.0, 0.05, 0.0], dtype=float), rtol=0.0, atol=1e-12)

        required2, desired2 = self._planner_order_step(
            policy=policy,
            iteration=2,
            algorithm_velocity=np.array([4.0, 5.0, 6.0], dtype=float),
        )
        self.assertTrue(required2)
        np.testing.assert_allclose(desired2, np.array([4.0, 5.0, 6.0], dtype=float), rtol=0.0, atol=1e-12)

        required3, desired3 = self._planner_order_step(
            policy=policy,
            iteration=3,
            algorithm_velocity=np.array([7.0, 8.0, 9.0], dtype=float),
        )
        self.assertFalse(required3)
        np.testing.assert_allclose(desired3, np.array([0.03, 0.0, 0.0], dtype=float), rtol=0.0, atol=1e-12)

    def test_communication_transitions_are_independent_from_control_mode(self) -> None:
        scenario = Scenario(
            name="communication_transitions",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="desired"),
            defaults=PointPlan(initial_mode="algorithm"),
            point_overrides=[
                PointPlan(
                    point_index=1,
                    initial_mode="manual",
                    manual_motion=ConstantVelocity([0.1, 0.0, 0.0]),
                    transitions=[
                        TransitionRule(
                            when=IterationAt(1),
                            then=SetCommunication(enabled=False),
                        ),
                        TransitionRule(
                            when=IterationAt(3),
                            then=SetCommunication(enabled=True),
                        ),
                    ],
                ),
            ],
        )
        adapter = compile_scenario(scenario, n_points=3).scenario_adapter

        self.assertTrue(adapter.communication_enabled_for_point(1))
        self.assertEqual(adapter.mode_for_point(1), "manual")
        adapter.advance_all(1)
        self.assertFalse(adapter.communication_enabled_for_point(1))
        self.assertEqual(adapter.mode_for_point(1), "manual")
        adapter.advance_all(2)
        self.assertFalse(adapter.communication_enabled_for_point(1))
        adapter.advance_all(3)
        self.assertTrue(adapter.communication_enabled_for_point(1))
        self.assertEqual(adapter.communication_enabled_mask().tolist(), [True, True, True])

    def test_communication_transition_can_target_point_without_override(self) -> None:
        scenario = Scenario(
            name="direct_communication_target",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="desired"),
            defaults=PointPlan(
                initial_mode="algorithm",
                transitions=[
                    TransitionRule(
                        when=IterationAt(2),
                        then=SetCommunication(enabled=False, point_index=1),
                    ),
                ],
            ),
            point_overrides=[
                PointPlan(
                    point_index=1,
                    initial_mode="frozen",
                ),
            ],
        )
        adapter = compile_scenario(scenario, n_points=3).scenario_adapter

        adapter.advance_all(2)

        self.assertEqual(
            adapter.communication_enabled_mask().tolist(),
            [True, False, True],
        )

    def test_communication_transition_target_selector_is_validated(self) -> None:
        scenario = Scenario(
            name="bad_direct_communication_target",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="desired"),
            defaults=PointPlan(
                initial_mode="algorithm",
                transitions=[
                    TransitionRule(
                        when=IterationAt(2),
                        then=SetCommunication(enabled=False, point_index=8),
                    ),
                ],
            ),
        )

        with self.assertRaisesRegex(ValueError, "out-of-range index 8"):
            compile_scenario(scenario, n_points=3)

    def test_communication_transition_requires_boolean_enabled(self) -> None:
        scenario = Scenario(
            name="bad_communication_transition",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="desired"),
            defaults=PointPlan(
                initial_mode="algorithm",
                transitions=[
                    TransitionRule(
                        when=IterationAt(1),
                        then=SetCommunication(enabled=0),  # type: ignore[arg-type]
                    ),
                ],
            ),
        )

        with self.assertRaisesRegex(ValueError, "enabled must be a boolean"):
            compile_scenario(scenario, n_points=3)

    def test_failed_pair_ekf_stays_unchanged_until_recovery(self) -> None:
        cfg = SimulationConfig(seed=17)
        cfg.runtime.ekf_backend = EkfBackend.PYTHON
        cfg.runtime.dt = 1.0
        cfg.runtime.max_iterations = 5
        cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
        cfg.sensors.distance_update_rate_hz = 1.0
        cfg.sensors.acceleration_update_rate_hz = 1.0
        cfg.sensors.barometer_update_rate_hz = 1.0
        cfg.sensors.distance_noise_std = 0.0
        cfg.sensors.acceleration_sensor_noise_std = 0.0
        scenario = Scenario(
            name="ekf_failure_gap",
            structure=StructureType.Predefined("line"),
            initialization=InitialStateSpec(mode="desired"),
            defaults=PointPlan(initial_mode="frozen"),
            point_overrides=[
                PointPlan(
                    point_index=1,
                    initial_mode="frozen",
                    transitions=[
                        TransitionRule(
                            when=IterationAt(1),
                            then=SetCommunication(enabled=False),
                        ),
                        TransitionRule(
                            when=IterationAt(3),
                            then=SetCommunication(enabled=True),
                        ),
                    ],
                ),
            ],
        )
        inputs = prepare_simulation_inputs_for_scenario(
            run_config=self._build_run_config(
                cfg=cfg,
                control_algorithm=ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF,
                scenario=scenario,
            ),
        )
        runner = SimulationRunner(inputs)
        pair_filter = runner.points[0].ekf_filters[(0, 1)]

        runner.engine.step()
        runner.engine.step()
        state_before_failure = np.asarray(pair_filter._ekf.x, dtype=float).copy()
        covariance_before_failure = np.asarray(pair_filter._ekf.P, dtype=float).copy()
        time_before_failure = pair_filter.filter_time_s
        runner.engine.step()
        runner.engine.step()

        np.testing.assert_allclose(pair_filter._ekf.x, state_before_failure)
        np.testing.assert_allclose(pair_filter._ekf.P, covariance_before_failure)
        self.assertEqual(pair_filter.filter_time_s, time_before_failure)

        runner.engine.step()
        self.assertGreater(pair_filter.filter_time_s, time_before_failure)

    def test_manual_mode_without_transitions_stays_manual(self) -> None:
        scenario = Scenario(
            name="manual_stable",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(initial_mode="manual", manual_motion=ConstantVelocity([0.0, 0.01, 0.0])),
        )
        policy = compile_scenario(scenario, n_points=1).scenario_adapter

        required0, desired0 = self._planner_order_step(
            policy=policy,
            iteration=0,
            algorithm_velocity=np.array([1.0, 1.0, 1.0], dtype=float),
        )
        required1, desired1 = self._planner_order_step(
            policy=policy,
            iteration=1,
            algorithm_velocity=np.array([2.0, 2.0, 2.0], dtype=float),
        )

        self.assertFalse(required0)
        self.assertFalse(required1)
        np.testing.assert_allclose(desired0, np.array([0.0, 0.01, 0.0], dtype=float), rtol=0.0, atol=1e-12)
        np.testing.assert_allclose(desired1, np.array([0.0, 0.01, 0.0], dtype=float), rtol=0.0, atol=1e-12)

    def test_algorithm_mode_without_transitions_stays_algorithm(self) -> None:
        scenario = Scenario(
            name="algorithm_stable",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(initial_mode="algorithm"),
        )
        policy = compile_scenario(scenario, n_points=1).scenario_adapter

        required0, desired0 = self._planner_order_step(
            policy=policy,
            iteration=0,
            algorithm_velocity=np.array([0.1, 0.2, 0.3], dtype=float),
        )
        required1, desired1 = self._planner_order_step(
            policy=policy,
            iteration=1,
            algorithm_velocity=np.array([0.4, 0.5, 0.6], dtype=float),
        )

        self.assertTrue(required0)
        self.assertTrue(required1)
        np.testing.assert_allclose(desired0, np.array([0.1, 0.2, 0.3], dtype=float), rtol=0.0, atol=1e-12)
        np.testing.assert_allclose(desired1, np.array([0.4, 0.5, 0.6], dtype=float), rtol=0.0, atol=1e-12)

    def test_algorithm_only_scenario(self) -> None:
        cfg = SimulationConfig(seed=101)
        cfg.runtime.max_iterations = 4
        cfg.visualization.plot = False

        scenario = algorithm_only_scenario()

        simulation_inputs = prepare_simulation_inputs_for_scenario(
            run_config=self._build_run_config(
                cfg=cfg,
                control_algorithm=ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF,
                scenario=scenario,
            ),
        )

        self.assertEqual(simulation_inputs.initial_points.shape, (12, 3))
        self.assertEqual(simulation_inputs.targets.desired_points.shape, (12, 3))

        policy = simulation_inputs.scenario_adapter
        self.assertIsInstance(policy, ScenarioAdapter)
        assert isinstance(policy, ScenarioAdapter)
        self.assertEqual(policy.mode_for_point(0), "algorithm")
        self.assertEqual(policy.mode_for_point(1), "algorithm")
        self.assertEqual(policy.mode_for_point(2), "algorithm")

        result = SimulationRunner(simulation_inputs).run()
        self.assertEqual(result.positions_history.shape, (12, 4, 3))
        self.assertEqual(result.loss_history.shape, (4,))

    def test_simulation_runner_requires_prepared_inputs(self) -> None:
        cfg = SimulationConfig(seed=303)
        cfg.runtime.max_iterations = 4
        cfg.visualization.plot = False

        scenario = algorithm_only_scenario()

        with self.assertRaises(TypeError):
            SimulationRunner(
                cfg=cfg,
                callback=scenario,
            )

    def test_defaults_and_overrides(self) -> None:
        scenario = defaults_with_overrides_scenario()
        normalized = compile_scenario(scenario, n_points=4).normalized

        self.assertEqual(normalized.per_point_plans[0].initial_mode, "algorithm")
        self.assertEqual(normalized.per_point_plans[1].initial_mode, "manual")
        np.testing.assert_allclose(
            normalized.per_point_plans[1].initial_manual_velocity,
            np.zeros(3, dtype=float),
            rtol=0.0,
            atol=1e-12,
        )
        np.testing.assert_allclose(
            normalized.per_point_plans[2].initial_manual_velocity,
            np.array([0.0, 0.02, 0.0], dtype=float),
            rtol=0.0,
            atol=1e-12,
        )

    def test_runtime_ekf_initialization_random_builds_inputs(self) -> None:
        cfg = SimulationConfig(seed=7)
        cfg.runtime.ekf_initialization = EkfInitializationMode.RANDOM
        scenario = Scenario(
            name="scenario_without_ekf_policy_class",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(initial_mode="algorithm"),
        )
        simulation_inputs = prepare_simulation_inputs_for_scenario(
            run_config=self._build_run_config(
                cfg=cfg,
                control_algorithm=ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF,
                scenario=scenario,
            ),
        )
        self.assertEqual(simulation_inputs.cfg.runtime.ekf_initialization, EkfInitializationMode.RANDOM)
        self.assertIsNotNone(simulation_inputs.scenario_adapter)

    def test_runtime_ekf_initialization_true_state_builds_inputs(self) -> None:
        cfg = SimulationConfig(seed=7)
        cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
        scenario = Scenario(
            name="scenario_with_relative_ekf_helper",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(initial_mode="algorithm"),
        )
        simulation_inputs = prepare_simulation_inputs_for_scenario(
            run_config=self._build_run_config(
                cfg=cfg,
                control_algorithm=ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF,
                scenario=scenario,
            ),
        )
        self.assertEqual(simulation_inputs.cfg.runtime.ekf_initialization, EkfInitializationMode.TRUE_STATE)
        self.assertIsNotNone(simulation_inputs.scenario_adapter)

    def test_multiple_point_assignment(self) -> None:
        scenario = multiple_point_assignment_scenario()
        normalized = compile_scenario(scenario, n_points=4).normalized

        self.assertEqual(normalized.per_point_plans[0].initial_mode, "manual")
        self.assertEqual(normalized.per_point_plans[1].initial_mode, "manual")
        self.assertEqual(normalized.per_point_plans[2].initial_mode, "manual")
        self.assertEqual(normalized.per_point_plans[3].initial_mode, "algorithm")

    def test_invalid_index_error(self) -> None:
        scenario = Scenario(
            name="bad_index",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(initial_mode="algorithm"),
            point_overrides=[
                PointPlan(
                    point_index=99,
                    initial_mode="manual",
                    manual_motion=ConstantVelocity([0.0, 0.0, 0.0]),
                )
            ],
        )

        with self.assertRaisesRegex(ValueError, "out-of-range index 99"):
            compile_scenario(scenario, n_points=4)

    def test_transition_validation(self) -> None:
        scenario = Scenario(
            name="bad_transition",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(
                initial_mode="algorithm",
                transitions=[
                    TransitionRule(
                        when=IterationAt(10),
                        then=SetMode(mode="algorithm", duration=5),
                    )
                ],
            ),
        )

        with self.assertRaisesRegex(ValueError, "duration is supported only for manual/frozen actions"):
            compile_scenario(scenario, n_points=4)

    def test_update_manual_motion_in_manual_mode(self) -> None:
        scenario = Scenario(
            name="update_velocity_manual",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(
                initial_mode="manual",
                manual_motion=ConstantVelocity([0.0, 0.05, 0.0]),
                transitions=[
                    TransitionRule(
                        when=IterationAt(1),
                        then=UpdateManualMotion(manual_motion=ConstantVelocity([0.05, 0.0, 0.0])),
                    )
                ],
            ),
        )
        policy = compile_scenario(scenario, n_points=4).scenario_adapter

        v0 = policy.manual_control_command(
            2,
            point_i=np.zeros(3, dtype=float),
            prev_velocity=np.zeros(3, dtype=float),
            cfg=SimulationConfig(),
        )
        self.assertEqual(v0.kind, "velocity")
        np.testing.assert_allclose(v0.value, np.array([0.0, 0.05, 0.0], dtype=float), rtol=0.0, atol=1e-12)
        policy.advance_all(0)

        v1 = policy.manual_control_command(
            2,
            point_i=np.zeros(3, dtype=float),
            prev_velocity=np.zeros(3, dtype=float),
            cfg=SimulationConfig(),
        )
        self.assertEqual(v1.kind, "velocity")
        np.testing.assert_allclose(v1.value, np.array([0.0, 0.05, 0.0], dtype=float), rtol=0.0, atol=1e-12)
        policy.advance_all(1)
        v2 = policy.manual_control_command(
            2,
            point_i=np.zeros(3, dtype=float),
            prev_velocity=np.zeros(3, dtype=float),
            cfg=SimulationConfig(),
        )
        self.assertEqual(v2.kind, "velocity")
        np.testing.assert_allclose(v2.value, np.array([0.05, 0.0, 0.0], dtype=float), rtol=0.0, atol=1e-12)
        self.assertEqual(policy.mode_for_point(2), "manual")

    def test_update_manual_motion_multiple_updates(self) -> None:
        scenario = Scenario(
            name="update_velocity_multiple",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(
                initial_mode="manual",
                manual_motion=ConstantVelocity([0.0, 0.01, 0.0]),
                transitions=[
                    TransitionRule(
                        when=IterationAt(1),
                        then=UpdateManualMotion(manual_motion=ConstantVelocity([0.02, 0.0, 0.0])),
                    ),
                    TransitionRule(
                        when=IterationAt(2),
                        then=UpdateManualMotion(manual_motion=ConstantVelocity([0.0, 0.0, 0.03])),
                    ),
                ],
            ),
        )
        policy = compile_scenario(scenario, n_points=4).scenario_adapter

        v1 = policy.manual_control_command(
            1,
            point_i=np.zeros(3, dtype=float),
            prev_velocity=np.zeros(3, dtype=float),
            cfg=SimulationConfig(),
        )
        np.testing.assert_allclose(v1.value, np.array([0.0, 0.01, 0.0], dtype=float), rtol=0.0, atol=1e-12)
        policy.advance_all(1)
        v2 = policy.manual_control_command(
            1,
            point_i=np.zeros(3, dtype=float),
            prev_velocity=np.zeros(3, dtype=float),
            cfg=SimulationConfig(),
        )
        np.testing.assert_allclose(v2.value, np.array([0.02, 0.0, 0.0], dtype=float), rtol=0.0, atol=1e-12)
        policy.advance_all(2)
        v3 = policy.manual_control_command(
            1,
            point_i=np.zeros(3, dtype=float),
            prev_velocity=np.zeros(3, dtype=float),
            cfg=SimulationConfig(),
        )
        np.testing.assert_allclose(v3.value, np.array([0.0, 0.0, 0.03], dtype=float), rtol=0.0, atol=1e-12)

    def test_update_manual_motion_errors_when_not_manual(self) -> None:
        scenario = Scenario(
            name="update_velocity_not_manual",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(
                initial_mode="algorithm",
                transitions=[
                    TransitionRule(
                        when=IterationAt(0),
                        then=UpdateManualMotion(manual_motion=ConstantVelocity([0.0, 0.05, 0.0])),
                    )
                ],
            ),
        )
        policy = compile_scenario(scenario, n_points=4).scenario_adapter

        with self.assertRaisesRegex(ValueError, "UpdateManualMotion requires manual mode"):
            policy.advance_all(0)
            policy.manual_control_command(
                0,
                point_i=np.zeros(3, dtype=float),
                prev_velocity=np.zeros(3, dtype=float),
                cfg=SimulationConfig(),
            )

    def test_update_manual_motion_validation(self) -> None:
        scenario = Scenario(
            name="bad_update_velocity_shape",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(
                initial_mode="manual",
                manual_motion=ConstantVelocity([0.0, 0.05, 0.0]),
                transitions=[
                    TransitionRule(
                        when=IterationAt(5),
                        then=UpdateManualMotion(manual_motion=ConstantVelocity([0.1, 0.2])),
                    )
                ],
            ),
        )

        with self.assertRaisesRegex(ValueError, r"manual_motion\.velocity must have shape \(3,\)"):
            compile_scenario(scenario, n_points=4)

    def test_update_manual_motion_integrates_with_set_mode(self) -> None:
        scenario = Scenario(
            name="update_velocity_and_mode",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(
                initial_mode="algorithm",
                transitions=[
                    TransitionRule(
                        when=IterationAt(0),
                        then=SetMode(mode="manual", manual_motion=ConstantVelocity([0.0, 0.02, 0.0])),
                    ),
                    TransitionRule(
                        when=IterationAt(1),
                        then=UpdateManualMotion(manual_motion=ConstantVelocity([0.03, 0.0, 0.0])),
                    ),
                    TransitionRule(
                        when=IterationAt(2),
                        then=SetMode(mode="algorithm"),
                    ),
                ],
            ),
        )
        policy = compile_scenario(scenario, n_points=4).scenario_adapter

        self.assertTrue(policy.requires_algorithm_control(0))
        self.assertEqual(policy.mode_for_point(0), "algorithm")
        policy.advance_all(0)

        v1 = policy.manual_control_command(
            0,
            point_i=np.zeros(3, dtype=float),
            prev_velocity=np.zeros(3, dtype=float),
            cfg=SimulationConfig(),
        )
        np.testing.assert_allclose(v1.value, np.array([0.0, 0.02, 0.0], dtype=float), rtol=0.0, atol=1e-12)
        self.assertEqual(policy.mode_for_point(0), "manual")
        policy.advance_all(1)

        v2 = policy.manual_control_command(
            0,
            point_i=np.zeros(3, dtype=float),
            prev_velocity=np.zeros(3, dtype=float),
            cfg=SimulationConfig(),
        )
        np.testing.assert_allclose(v2.value, np.array([0.03, 0.0, 0.0], dtype=float), rtol=0.0, atol=1e-12)
        self.assertEqual(policy.mode_for_point(0), "manual")
        policy.advance_all(2)
        self.assertTrue(policy.requires_algorithm_control(0))
        self.assertEqual(policy.mode_for_point(0), "algorithm")

    def test_radial_acceleration_uses_provided_speed_magnitude(self) -> None:
        scenario = Scenario(
            name="radial_speed_requested",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(
                initial_mode="manual",
                manual_motion=RadialAcceleration(acceleration=1.0, speed_magnitude=3.0),
            ),
        )
        policy = compile_scenario(scenario, n_points=1).scenario_adapter

        v = policy.manual_control_command(
            0,
            point_i=np.array([1.0, 0.0, 0.0], dtype=float),
            prev_velocity=np.array([0.0, 0.1, 0.0], dtype=float),
            cfg=SimulationConfig(),
        )
        self.assertEqual(v.kind, "velocity")
        self.assertAlmostEqual(float(np.linalg.norm(v.value)), 3.0, places=12)

    def test_radial_acceleration_uses_initial_speed_when_requested_speed_is_none(self) -> None:
        scenario = Scenario(
            name="radial_speed_initial",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(
                initial_mode="manual",
                manual_motion=RadialAcceleration(acceleration=1.0, speed_magnitude=None),
            ),
        )
        policy = compile_scenario(scenario, n_points=1).scenario_adapter
        cfg = SimulationConfig()

        v0 = policy.manual_control_command(
            0,
            point_i=np.array([1.0, 0.0, 0.0], dtype=float),
            prev_velocity=np.array([0.0, 2.0, 0.0], dtype=float),
            cfg=cfg,
        )
        v1 = policy.manual_control_command(
            0,
            point_i=np.array([1.0, 0.0, 0.0], dtype=float),
            prev_velocity=np.array([0.0, 9.0, 0.0], dtype=float),
            cfg=cfg,
        )

        self.assertAlmostEqual(float(np.linalg.norm(v0.value)), 2.0, places=12)
        self.assertAlmostEqual(float(np.linalg.norm(v1.value)), 2.0, places=12)

    def test_radial_acceleration_speed_unchanged_when_within_max_acceleration(self) -> None:
        scenario = Scenario(
            name="radial_speed_feasible",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(
                initial_mode="manual",
                manual_motion=RadialAcceleration(acceleration=1.0, speed_magnitude=2.0),
            ),
        )
        policy = compile_scenario(scenario, n_points=1).scenario_adapter
        cfg = SimulationConfig()
        cfg.runtime.max_acceleration = 3.0

        v = policy.manual_control_command(
            0,
            point_i=np.array([2.0, 0.0, 0.0], dtype=float),
            prev_velocity=np.zeros(3, dtype=float),
            cfg=cfg,
        )
        self.assertAlmostEqual(float(np.linalg.norm(v.value)), 2.0, places=12)

    def test_radial_acceleration_speed_reduced_when_exceeding_max_acceleration(self) -> None:
        scenario = Scenario(
            name="radial_speed_capped",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(
                initial_mode="manual",
                manual_motion=RadialAcceleration(acceleration=1.0, speed_magnitude=5.0),
            ),
        )
        policy = compile_scenario(scenario, n_points=1).scenario_adapter
        cfg = SimulationConfig()
        cfg.runtime.max_acceleration = 4.0

        v = policy.manual_control_command(
            0,
            point_i=np.array([1.0, 0.0, 0.0], dtype=float),
            prev_velocity=np.zeros(3, dtype=float),
            cfg=cfg,
        )
        self.assertAlmostEqual(float(np.linalg.norm(v.value)), 2.0, places=12)

    def test_radial_acceleration_validates_radius_speed_and_max_acceleration(self) -> None:
        with self.assertRaisesRegex(ValueError, "speed_magnitude must be >= 0"):
            compile_scenario(
                Scenario(
                    name="radial_bad_speed",
                    structure=TEST_STRUCTURE,
                    initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
                    defaults=PointPlan(
                        initial_mode="manual",
                        manual_motion=RadialAcceleration(acceleration=1.0, speed_magnitude=-1.0),
                    ),
                ),
                n_points=1,
            )

        scenario = Scenario(
            name="radial_bad_runtime_values",
            structure=TEST_STRUCTURE,
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(
                initial_mode="manual",
                manual_motion=RadialAcceleration(acceleration=1.0, speed_magnitude=1.0),
            ),
        )
        policy = compile_scenario(scenario, n_points=1).scenario_adapter

        cfg_bad_acc = SimulationConfig()
        cfg_bad_acc.runtime.max_acceleration = 0.0
        with self.assertRaisesRegex(ValueError, "max_acceleration must be > 0"):
            policy.manual_control_command(
                0,
                point_i=np.array([1.0, 0.0, 0.0], dtype=float),
                prev_velocity=np.zeros(3, dtype=float),
                cfg=cfg_bad_acc,
            )

        with self.assertRaisesRegex(ValueError, "radius must be > 0"):
            policy.manual_control_command(
                0,
                point_i=np.array([0.0, 0.0, 0.0], dtype=float),
                prev_velocity=np.zeros(3, dtype=float),
                cfg=SimulationConfig(),
            )

    def test_scenario_structure_controls_target_point_count(self) -> None:
        scenario = Scenario(
            name="structure_controls_point_count",
            structure=StructureType.RegularPolygon(5),
            initialization=InitialStateSpec(mode="random_uniform", half_range=5.0),
            defaults=PointPlan(initial_mode="algorithm"),
        )
        simulation_inputs = prepare_simulation_inputs_for_scenario(
            run_config=self._build_run_config(
                cfg=SimulationConfig(seed=11),
                control_algorithm=ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF,
                scenario=scenario,
            ),
        )

        self.assertEqual(simulation_inputs.targets.desired_points.shape, (5, 3))
        self.assertEqual(simulation_inputs.initial_points.shape, (5, 3))


if __name__ == "__main__":
    unittest.main()
