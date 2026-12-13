from __future__ import annotations

import importlib
import subprocess
import sys
import unittest
from unittest.mock import patch

import numpy as np

import simulator
from simulator import core as simulation_core
from simulator.config import (
    ControlAlgorithm,
    EkfBackend,
    EvaluationMetric,
    GuidanceBackend,
    GuidanceRuntimeBackend,
    RangeBiasProfile,
    SimulationConfig,
    SpatialDimension,
)
from simulator.core.geometry import (
    distance_matrix,
    dynamic_range_bias,
    error_matrix,
    evaluation_metrics_from_pair_errors,
    point_error_evaluation_from_pair_errors,
    formation_loss,
    formation_loss_from_errors,
    formation_loss_from_distances,
    relative_altitude_rmse,
    sample_point_distance_biases,
    upper_triangle_distance_errors,
)
from simulator.core.structures import (
    MAX_STRUCTURE_POINTS,
    StructureKind,
    StructureType,
    get_structure,
)
from simulator.integrations.matlab import run_simulation_headless
from simulator.main import build_simulation_run_configuration
from simulator.core.models import SimulationResult
from simulator.core.runner import SimulationRunConfiguration
from simulator.config.validation import validate_config
from simulator.core.setup import StructureSpec, build_simulation_inputs, build_structure_targets
from simulator.scenarios.models import InitialStateSpec, PointPlan, Scenario


class PublicContractsTests(unittest.TestCase):
    def test_relative_altitude_rmse_uses_all_pairs_and_ignores_common_z_shift(
        self,
    ) -> None:
        target = np.asarray(
            [[0.0, 0.0, -1.0], [2.0, 0.0, 0.5], [0.0, 3.0, 2.0]],
            dtype=float,
        )
        desired = target[np.newaxis, :, 2] - target[:, np.newaxis, 2]
        actual = target.copy()
        actual[:, 2] += np.asarray([0.0, 0.3, -0.6])
        expected_errors = np.asarray([0.3, -0.6, -0.9])

        measured = relative_altitude_rmse(actual, desired)
        shifted = relative_altitude_rmse(
            actual + np.asarray([4.0, -2.0, 100.0]),
            desired,
        )

        self.assertAlmostEqual(
            measured,
            float(np.sqrt(np.mean(np.square(expected_errors)))),
        )
        self.assertAlmostEqual(shifted, measured)

    def test_structure_layout_config_does_not_embed_structure_selection(self) -> None:
        cfg = SimulationConfig()

        self.assertTrue(hasattr(cfg, "structure"))
        self.assertTrue(hasattr(cfg.structure, "scale"))
        self.assertTrue(hasattr(cfg.structure, "translation"))
        self.assertTrue(hasattr(cfg.structure, "rotation_deg"))
        self.assertIs(cfg.spatial_dimension, SpatialDimension.TWO_D)
        self.assertIn("SpatialDimension", simulator.__all__)
        self.assertFalse(hasattr(cfg.structure, "structure"))
        self.assertTrue(hasattr(cfg.runtime, "loss_threshold"))
        self.assertTrue(hasattr(cfg.runtime, "control_update_rate_hz"))
        self.assertEqual(cfg.runtime.reconnect_filter_warmup_s, 2.5)
        self.assertEqual(cfg.runtime.reconnect_ramp_initial_weight, 0.1)
        self.assertEqual(cfg.runtime.reconnect_ramp_duration_s, 1.0)
        self.assertFalse(hasattr(cfg.runtime, "target_abs_error"))
        self.assertEqual(cfg.runtime.loss_threshold, 0.25)
        self.assertEqual(cfg.runtime.control_update_rate_hz, 10.0)
        self.assertEqual(cfg.runtime.relative_altitude_weight, 1.0)
        self.assertIs(cfg.runtime.evaluation_metric, EvaluationMetric.MAE)
        self.assertEqual(cfg.sensors.distance_bias_std, 0.0)
        self.assertIs(cfg.sensors.range_bias_profile, RangeBiasProfile.NONE)

    def test_validate_config_rejects_invalid_relative_altitude_weight(self) -> None:
        for invalid_weight in (-0.1, np.nan, np.inf):
            with self.subTest(invalid_weight=invalid_weight):
                run_config = build_simulation_run_configuration()
                run_config.cfg.runtime.relative_altitude_weight = invalid_weight
                with self.assertRaisesRegex(ValueError, "relative_altitude_weight"):
                    validate_config(run_config)

    def test_validate_config_rejects_invalid_distance_bias_std(self) -> None:
        for invalid_std in (-0.1, np.nan, np.inf):
            with self.subTest(invalid_std=invalid_std):
                run_config = build_simulation_run_configuration()
                run_config.cfg.sensors.distance_bias_std = invalid_std
                with self.assertRaisesRegex(ValueError, "distance_bias_std"):
                    validate_config(run_config)

    def test_validate_config_rejects_invalid_range_bias_profile(self) -> None:
        run_config = build_simulation_run_configuration()
        run_config.cfg.sensors.range_bias_profile = "aps011"  # type: ignore[assignment]
        with self.assertRaisesRegex(ValueError, "range_bias_profile"):
            validate_config(run_config)

    def test_validate_config_rejects_non_positive_control_update_rate(self) -> None:
        run_config = build_simulation_run_configuration()
        run_config.cfg.runtime.control_update_rate_hz = 0.0

        with self.assertRaisesRegex(ValueError, "runtime.control_update_rate_hz must be > 0"):
            validate_config(run_config)

    def test_validate_config_rejects_control_update_rate_faster_than_dt(self) -> None:
        run_config = build_simulation_run_configuration()
        run_config.cfg.runtime.dt = 0.2
        run_config.cfg.runtime.control_update_rate_hz = 10.0

        with self.assertRaisesRegex(ValueError, "runtime.control_update_rate_hz .* is too large"):
            validate_config(run_config)

    def test_validate_config_rejects_c_runtime_with_python_guidance(self) -> None:
        run_config = build_simulation_run_configuration()
        run_config.cfg.runtime.guidance_backend = GuidanceBackend.PYTHON
        run_config.cfg.runtime.guidance_runtime_backend = (
            GuidanceRuntimeBackend.C
        )

        with self.assertRaisesRegex(
            ValueError,
            "guidance_runtime_backend='c' requires",
        ):
            validate_config(run_config)

    def test_validate_config_rejects_invalid_reconnect_recovery_values(self) -> None:
        run_config = build_simulation_run_configuration()
        run_config.cfg.runtime.reconnect_filter_warmup_s = -0.1
        with self.assertRaisesRegex(ValueError, "reconnect_filter_warmup_s"):
            validate_config(run_config)

        run_config.cfg.runtime.reconnect_filter_warmup_s = 0.0
        run_config.cfg.runtime.reconnect_ramp_initial_weight = 0.0
        with self.assertRaisesRegex(ValueError, "reconnect_ramp_initial_weight"):
            validate_config(run_config)

        run_config.cfg.runtime.reconnect_ramp_initial_weight = 0.1
        run_config.cfg.runtime.reconnect_ramp_duration_s = 0.0
        with self.assertRaisesRegex(ValueError, "reconnect_ramp_duration_s"):
            validate_config(run_config)

    def test_distance_and_error_helpers_are_split_and_exported(self) -> None:
        points = np.array(
            [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            dtype=float,
        )
        desired = np.array(
            [
                [0.0, 1.0, 2.0],
                [1.0, 0.0, 3.0],
                [2.0, 3.0, 0.0],
            ],
            dtype=float,
        )

        current = distance_matrix(points)
        errors = error_matrix(current, desired)
        upper_errors = upper_triangle_distance_errors(current, desired)
        loss = formation_loss_from_distances(current, desired, EvaluationMetric.MAE)

        np.testing.assert_allclose(current, current.T, rtol=0.0, atol=1e-12)
        np.testing.assert_allclose(np.diag(current), np.zeros(3, dtype=float), rtol=0.0, atol=1e-12)
        np.testing.assert_allclose(errors, current - desired, rtol=0.0, atol=1e-12)
        np.testing.assert_allclose(upper_errors, np.asarray([0.0, -1.0, -1.5857864376269049], dtype=float))
        self.assertAlmostEqual(loss, 2.585786437626905 / 3.0, places=12)
        self.assertFalse(hasattr(simulator, "distance_and_error_matrices"))
        self.assertIn("distance_matrix", simulator.__all__)
        self.assertIn("error_matrix", simulator.__all__)
        self.assertIn("formation_loss", simulator.__all__)
        self.assertIn("EvaluationMetric", simulator.__all__)
        self.assertIn("EkfBackend", simulator.__all__)
        self.assertIn("GuidanceBackend", simulator.__all__)
        self.assertIn("GuidanceRuntimeBackend", simulator.__all__)
        self.assertIs(
            SimulationConfig().runtime.ekf_backend,
            EkfBackend.C,
        )
        # C by default again since Phase D: the native guidance evaluates the
        # same relative-state law (firmware/murmur_swarm) for the base config.
        self.assertIs(
            SimulationConfig().runtime.guidance_backend,
            GuidanceBackend.C,
        )
        self.assertIs(
            SimulationConfig().runtime.guidance_runtime_backend,
            GuidanceRuntimeBackend.C,
        )
        self.assertIn("SimulationResult", simulator.__all__)
        self.assertIn("SimulationRunner", simulator.__all__)
        self.assertIn("run_simulation", simulator.__all__)
        self.assertIn("SimulationConfig", simulator.__all__)
        self.assertNotIn("distance_and_error_matrices", simulation_core.__all__)

    def test_distance_matrix_zero_noise_does_not_require_rng(self) -> None:
        points = np.array(
            [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            dtype=float,
        )

        without_rng = distance_matrix(points, distance_noise_std=0.0, rng=None)
        with_rng = distance_matrix(points, distance_noise_std=0.0, rng=np.random.default_rng(123))

        np.testing.assert_allclose(without_rng, with_rng, rtol=0.0, atol=1e-12)

    def test_distance_matrix_requires_rng_when_noise_is_nonzero(self) -> None:
        points = np.array(
            [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
            ],
            dtype=float,
        )

        with self.assertRaisesRegex(ValueError, "rng is required"):
            distance_matrix(points, distance_noise_std=0.1, rng=None)

    def test_distance_matrix_adds_endpoint_biases_and_clamps_to_zero(self) -> None:
        points = np.asarray(
            [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [4.0, 0.0, 0.0]],
            dtype=float,
        )

        measured = distance_matrix(
            points,
            distance_biases=np.asarray([0.2, -0.05, -5.0], dtype=float),
        )

        self.assertAlmostEqual(measured[0, 1], 1.15, places=12)
        self.assertEqual(measured[0, 2], 0.0)
        self.assertEqual(measured[1, 2], 0.0)
        np.testing.assert_allclose(measured, measured.T, rtol=0.0, atol=0.0)

    def test_zero_distance_bias_std_does_not_advance_rng(self) -> None:
        biased_rng = np.random.default_rng(123)
        reference_rng = np.random.default_rng(123)

        biases = sample_point_distance_biases(
            4,
            distance_bias_std=0.0,
            rng=biased_rng,
        )

        np.testing.assert_allclose(biases, np.zeros(4), rtol=0.0, atol=0.0)
        self.assertEqual(biased_rng.random(), reference_rng.random())

    def test_distance_bias_sampling_is_seeded_and_per_point(self) -> None:
        first = sample_point_distance_biases(
            4,
            distance_bias_std=0.1,
            rng=np.random.default_rng(321),
        )
        second = sample_point_distance_biases(
            4,
            distance_bias_std=0.1,
            rng=np.random.default_rng(321),
        )

        self.assertEqual(first.shape, (4,))
        np.testing.assert_allclose(first, second, rtol=0.0, atol=0.0)
        self.assertFalse(np.all(first == first[0]))

    def test_aps011_distance_profile_matches_decawave_ch2_prf64_table(self) -> None:
        expected = {
            1.0: -0.13,
            1.25: -0.11,
            2.0: -0.10,
            8.0: 0.0,
            8.5: 0.01,
            100.0: 0.08,
        }
        for distance, bias in expected.items():
            with self.subTest(distance=distance):
                self.assertAlmostEqual(
                    dynamic_range_bias(
                        distance,
                        profile=RangeBiasProfile.APS011_CH2_PRF64,
                    ),
                    bias,
                    places=12,
                )

    def test_bp400_distance_profile_interpolates_and_clamps_to_measured_range(self) -> None:
        expected = {
            0.5: -0.19,
            1.0: -0.19,
            1.5: -0.125,
            4.0: 0.0,
            5.0: 0.02,
            8.0: 0.02,
        }
        for distance, bias in expected.items():
            with self.subTest(distance=distance):
                self.assertAlmostEqual(
                    dynamic_range_bias(
                        distance,
                        profile=RangeBiasProfile.BP400_EMPIRICAL,
                    ),
                    bias,
                    places=12,
                )

    def test_distance_matrix_combines_dynamic_endpoint_and_noise_biases(self) -> None:
        measured = distance_matrix(
            np.asarray([[0.0, 0.0, 0.0], [2.0, 0.0, 0.0]]),
            distance_biases=np.asarray([0.1, -0.02]),
            range_bias_profile=RangeBiasProfile.BP400_EMPIRICAL,
        )

        self.assertAlmostEqual(measured[0, 1], 2.02, places=12)

    def test_build_simulation_run_configuration_returns_single_run_object(self) -> None:
        run_config = build_simulation_run_configuration()

        self.assertIsInstance(run_config.cfg, SimulationConfig)
        self.assertIsInstance(run_config.cfg.control_algorithm, ControlAlgorithm)
        self.assertFalse(hasattr(run_config, "control_algorithm"))
        self.assertEqual(run_config.scenario.structure, StructureType.Predefined("hexagram"))

    def test_matlab_headless_wrapper_calls_main_in_matlab_mode(self) -> None:
        expected = np.asarray([[1.0, 2.0, 3.0]], dtype=float)
        simulated = SimulationResult(
            positions_history=expected,
            loss_history=np.asarray([0.5], dtype=float),
        )

        with patch("simulator.integrations.matlab.bridge.main", return_value=simulated) as mocked_main:
            wrapped = run_simulation_headless()

        mocked_main.assert_called_once_with(matlab=True)
        self.assertEqual(wrapped.dtype, np.float64)
        np.testing.assert_allclose(wrapped, expected, rtol=0.0, atol=1e-12)

    def test_build_simulation_inputs_preserves_desired_heights(self) -> None:
        cfg = SimulationConfig(seed=5)
        cfg.control_algorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF
        cfg.structure.scale = 2.0

        simulation_inputs = build_simulation_inputs(
            cfg=cfg,
            structure=StructureType.Predefined("triangle"),
        )

        targets = simulation_inputs.targets
        self.assertEqual(targets.desired_heights.shape[0], targets.desired_points.shape[0])
        np.testing.assert_allclose(
            simulation_inputs.targets.desired_heights,
            targets.desired_heights,
            rtol=0.0,
            atol=1e-12,
        )

    def test_setup_builds_runtime_components(self) -> None:
        cfg = SimulationConfig(seed=9)
        cfg.control_algorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF
        simulation_inputs = build_simulation_inputs(
            cfg=cfg,
            structure=StructureType.Predefined("triangle"),
        )
        self.assertIsNotNone(simulation_inputs.scenario_adapter)

    def test_3d_structure_transform_supports_xyz_and_rpy(self) -> None:
        transformed = get_structure(
            StructureType.Predefined("line"),
            translation_xyz=(1.0, 2.0, 3.0),
            rotation_rpy_deg=(0.0, 90.0, 0.0),
        )

        np.testing.assert_allclose(
            transformed,
            np.asarray([[1.0, 2.0, 3.0], [1.0, 2.0, 2.0]]),
            atol=1e-12,
        )

        targets = build_structure_targets(
            StructureSpec(
                structure=StructureType.Predefined("line"),
                translation_xyz=(1.0, 2.0, 3.0),
                rotation_rpy_deg=(0.0, 90.0, 0.0),
                spatial_dimension=SpatialDimension.THREE_D,
            )
        )
        np.testing.assert_allclose(targets.desired_heights, [3.0, 2.0], atol=1e-12)
        np.testing.assert_allclose(
            targets.desired_relative_altitudes,
            [[0.0, -1.0], [1.0, 0.0]],
            atol=1e-12,
        )

        cfg = SimulationConfig(seed=13)
        cfg.spatial_dimension = SpatialDimension.THREE_D
        cfg.structure.scale = 1.0
        cfg.structure.translation_xyz = (1.0, 2.0, 3.0)
        cfg.structure.rotation_rpy_deg = (0.0, 90.0, 0.0)
        inputs = build_simulation_inputs(
            cfg=cfg,
            structure=StructureType.Predefined("line"),
        )
        np.testing.assert_allclose(
            inputs.scenario_adapter.desired_relative_altitudes_for_point(
                point_index=0
            ),
            [0.0, -1.0],
            atol=1e-12,
        )

    def test_legacy_xy_structure_transform_remains_supported(self) -> None:
        legacy = get_structure(
            StructureType.Predefined("line"),
            translation=(1.0, 2.0),
            rotation_deg=90.0,
        )
        generic = get_structure(
            StructureType.Predefined("line"),
            translation_xyz=(1.0, 2.0, 0.0),
            rotation_rpy_deg=(0.0, 0.0, 90.0),
        )
        np.testing.assert_allclose(legacy, generic, atol=1e-12)

    def test_2d_mode_rejects_nonplanar_target_and_flattens_initial_points(self) -> None:
        cfg = SimulationConfig(seed=11)
        planar_inputs = build_simulation_inputs(
            cfg=cfg,
            structure=StructureType.Predefined("triangle"),
        )
        np.testing.assert_allclose(planar_inputs.initial_points[:, 2], 0.0)

        with self.assertRaisesRegex(ValueError, "planar target structure"):
            build_structure_targets(
                StructureSpec(
                    structure=StructureType.Predefined("pyramid"),
                    spatial_dimension=SpatialDimension.TWO_D,
                )
            )

        targets_3d = build_structure_targets(
            StructureSpec(
                structure=StructureType.Predefined("pyramid"),
                spatial_dimension=SpatialDimension.THREE_D,
            )
        )
        self.assertGreater(float(np.ptp(targets_3d.desired_points[:, 2])), 0.0)

    def test_dimension_constraints_are_validated_before_execution(self) -> None:
        planar_cfg = SimulationConfig(seed=11)
        nonplanar_scenario = Scenario(
            name="nonplanar",
            structure=StructureType.Predefined("pyramid"),
            initialization=InitialStateSpec(mode="random_uniform"),
            defaults=PointPlan(initial_mode="algorithm"),
        )
        with self.assertRaisesRegex(ValueError, "planar target structure"):
            validate_config(
                SimulationRunConfiguration(
                    cfg=planar_cfg,
                    scenario=nonplanar_scenario,
                )
            )

        three_d_cfg = SimulationConfig(seed=11)
        three_d_cfg.spatial_dimension = SpatialDimension.THREE_D
        triangle_scenario = Scenario(
            name="triangle",
            structure=StructureType.Predefined("triangle"),
            initialization=InitialStateSpec(mode="random_uniform"),
            defaults=PointPlan(initial_mode="algorithm"),
        )
        with self.assertRaisesRegex(ValueError, "at least 4 points"):
            validate_config(
                SimulationRunConfiguration(
                    cfg=three_d_cfg,
                    scenario=triangle_scenario,
                )
            )

    def test_dynamic_structure_type_regular_polygon_builds_requested_points(self) -> None:
        pts = get_structure(StructureType.RegularPolygon(5))
        self.assertEqual(pts.shape, (5, 3))
        np.testing.assert_allclose(pts[:, 2], np.zeros(5, dtype=float), rtol=0.0, atol=1e-12)
        np.testing.assert_allclose(
            np.linalg.norm(pts[:, :2], axis=1),
            np.full(5, 0.5, dtype=float),
            rtol=0.0,
            atol=1e-12,
        )

        scale = 7.5
        scaled_pts = get_structure(StructureType.RegularPolygon(5), scale=scale)
        np.testing.assert_allclose(
            np.linalg.norm(scaled_pts[:, :2], axis=1),
            np.full(5, scale / 2.0, dtype=float),
            rtol=0.0,
            atol=1e-12,
        )

    def test_dynamic_structure_type_line_builds_requested_points(self) -> None:
        pts = get_structure(StructureType.Line(10))
        self.assertEqual(pts.shape, (10, 3))
        np.testing.assert_allclose(pts[:, 1:], np.zeros((10, 2), dtype=float), rtol=0.0, atol=1e-12)
        self.assertAlmostEqual(float(np.mean(pts[:, 0])), 0.0, places=12)

    def test_dynamic_structure_type_validates_point_counts(self) -> None:
        with self.assertRaisesRegex(ValueError, ">= 3"):
            StructureType.RegularPolygon(2)
        with self.assertRaisesRegex(ValueError, ">= 2"):
            StructureType.Line(1)
        with self.assertRaisesRegex(ValueError, "<= 256"):
            StructureType.RegularPolygon(MAX_STRUCTURE_POINTS + 1)
        with self.assertRaisesRegex(ValueError, "<= 256"):
            StructureType.Line(MAX_STRUCTURE_POINTS + 1)

        self.assertEqual(
            get_structure(StructureType.RegularPolygon(MAX_STRUCTURE_POINTS)).shape,
            (MAX_STRUCTURE_POINTS, 3),
        )
        with self.assertRaisesRegex(ValueError, "<= 256"):
            StructureType(
                kind=StructureKind.LINE,
                n_points=MAX_STRUCTURE_POINTS + 1,
            )

    def test_predefined_structure_selection_is_explicit(self) -> None:
        triangle = get_structure(StructureType.Predefined("triangle"))
        self.assertEqual(triangle.shape, (3, 3))

    def test_core_package_exports_simulation_runner_names(self) -> None:
        core_package = importlib.import_module("simulator.core")
        SimulationRunner = core_package.SimulationRunner
        run_simulation = core_package.run_simulation

        self.assertTrue(callable(run_simulation))
        self.assertTrue(callable(SimulationRunner))

    def test_lazy_app_exports_are_discoverable_without_loading_fastapi(self) -> None:
        completed = subprocess.run(
            [
                sys.executable,
                "-c",
                (
                    "import sys; "
                    "import simulator.app as simulator_app; "
                    "assert {'app', 'create_app'} <= set(dir(simulator_app)); "
                    "assert not hasattr(simulator_app, 'not_an_export'); "
                    "assert 'fastapi' not in sys.modules"
                ),
            ],
            check=False,
            capture_output=True,
            text=True,
        )

        self.assertEqual(completed.returncode, 0, completed.stderr)

    def test_formation_loss_uses_true_positions_without_noise(self) -> None:
        points = np.asarray(
            [
                [0.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
            ],
            dtype=float,
        )
        desired = np.asarray(
            [
                [0.0, 1.0],
                [1.0, 0.0],
            ],
            dtype=float,
        )

        self.assertAlmostEqual(
            formation_loss(points, desired, EvaluationMetric.MAE),
            1.0,
            places=12,
        )

    def test_formation_loss_variants_aggregate_upper_triangle_only(self) -> None:
        current = np.asarray(
            [
                [0.0, 2.0, 4.0],
                [2.0, 0.0, 7.0],
                [4.0, 7.0, 0.0],
            ],
            dtype=float,
        )
        desired = np.asarray(
            [
                [0.0, 1.0, 1.0],
                [1.0, 0.0, 5.0],
                [1.0, 5.0, 0.0],
            ],
            dtype=float,
        )

        np.testing.assert_allclose(
            upper_triangle_distance_errors(current, desired),
            np.asarray([1.0, 3.0, 2.0], dtype=float),
            rtol=0.0,
            atol=1e-12,
        )
        self.assertAlmostEqual(
            formation_loss_from_distances(current, desired, EvaluationMetric.MAE),
            2.0,
            places=12,
        )
        self.assertAlmostEqual(
            formation_loss_from_distances(current, desired, EvaluationMetric.RMSE),
            np.sqrt(14.0 / 3.0),
            places=12,
        )

    def test_formation_loss_means_do_not_scale_with_pair_count(self) -> None:
        three_pair_errors = np.asarray([2.0, -2.0, 2.0], dtype=float)
        six_pair_errors = np.tile(three_pair_errors, 2)

        for metric, expected in (
            (EvaluationMetric.MAE, 2.0),
            (EvaluationMetric.RMSE, 2.0),
        ):
            self.assertEqual(
                formation_loss_from_errors(np.asarray([], dtype=float), metric),
                0.0,
            )
            self.assertAlmostEqual(
                formation_loss_from_errors(three_pair_errors, metric),
                expected,
                places=12,
            )
            self.assertAlmostEqual(
                formation_loss_from_errors(six_pair_errors, metric),
                expected,
                places=12,
            )

    def test_pair_error_metrics_share_one_numerical_source(self) -> None:
        errors = np.asarray([1.0, -3.0, 2.0], dtype=float)
        pair_i = np.asarray([0, 0, 1], dtype=int)
        pair_j = np.asarray([1, 2, 2], dtype=int)

        metrics, point_values, summaries = evaluation_metrics_from_pair_errors(
            errors,
            point_count=3,
            pair_i=pair_i,
            pair_j=pair_j,
        )
        point_stddevs = point_error_evaluation_from_pair_errors(
            errors,
            point_count=3,
            pair_i=pair_i,
            pair_j=pair_j,
        ).point_error_stddevs

        self.assertAlmostEqual(metrics["mae"], 2.0, places=12)
        self.assertAlmostEqual(metrics["rmse"], np.sqrt(14.0 / 3.0), places=12)
        np.testing.assert_allclose(
            point_values["mae"],
            np.asarray([2.0, 1.5, 2.5], dtype=float),
            rtol=0.0,
            atol=1e-12,
        )
        np.testing.assert_allclose(
            point_values["rmse"],
            np.sqrt(np.asarray([5.0, 2.5, 6.5], dtype=float)),
            rtol=0.0,
            atol=1e-12,
        )
        np.testing.assert_allclose(
            point_stddevs,
            np.asarray([1.0, 0.5, 0.5], dtype=float),
            rtol=0.0,
            atol=1e-12,
        )
        self.assertAlmostEqual(summaries["mae"], 2.0, places=12)
        self.assertAlmostEqual(
            summaries["rmse"],
            np.sqrt(np.mean(point_values["rmse"] ** 2)),
            places=12,
        )

    def test_point_error_stddev_is_nan_without_incident_links(self) -> None:
        evaluation = point_error_evaluation_from_pair_errors(
            np.asarray([], dtype=float),
            point_count=1,
            pair_i=np.asarray([], dtype=int),
            pair_j=np.asarray([], dtype=int),
        )
        self.assertTrue(np.isnan(evaluation.point_error_stddevs[0]))

    def test_simulation_result_does_not_infer_evaluation_metric(self) -> None:
        result = SimulationResult(
            positions_history=np.zeros((1, 2, 3), dtype=float),
            loss_history=np.asarray([1.0, 2.0], dtype=float),
        )

        self.assertEqual(result.evaluation_histories, {})


if __name__ == "__main__":
    unittest.main()

