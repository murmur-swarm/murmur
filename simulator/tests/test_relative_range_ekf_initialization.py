from __future__ import annotations

import unittest
from unittest.mock import patch

import numpy as np

from simulator.config import RangeBiasProfile, SimulationConfig, SpatialDimension
from simulator.core.geometry import distance_matrix
from simulator.estimation import relative_range_ekf_initialization as ekf_init_mod
from simulator.estimation.relative_range_ekf_initialization import (
    RelativeEKFInitialState,
    build_mds_positions,
    build_mds_positions_from_distance_snapshots,
    build_mds_positions_xy,
    build_mds_positions_xy_from_distance_snapshots,
    initialize_relative_state,
)


class RelativeRangeEKFInitializationTests(unittest.TestCase):
    def setUp(self) -> None:
        self.cfg = SimulationConfig(seed=1)
        self.cfg.runtime.uniform_half_range = 3.0
        self.cfg.sensors.distance_noise_std = 0.0
        self.positions = np.asarray(
            [
                [0.0, 0.0, 0.0],
                [2.0, -1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            dtype=float,
        )
        self.velocities = np.asarray(
            [
                [0.5, 0.2, 0.0],
                [1.5, -0.1, 0.0],
                [0.0, 0.0, 0.0],
            ],
            dtype=float,
        )

    def test_initialize_relative_state_returns_precomputed_pair_state(self) -> None:
        ekf_initial_state = {
            (0, 1): RelativeEKFInitialState(
                initial_relative_position_xy=np.asarray([2.0, -1.0], dtype=float),
                initial_relative_velocity_xy=np.asarray([1.0, -0.3], dtype=float),
            )
        }

        init_position_xy, init_velocity_xy = initialize_relative_state(
            i_idx=0,
            j_idx=1,
            ekf_initial_state=ekf_initial_state,
        )

        np.testing.assert_allclose(init_position_xy, np.asarray([2.0, -1.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(init_velocity_xy, np.asarray([1.0, -0.3], dtype=float), atol=1e-12)

    def test_initialize_relative_state_normalizes_pair_key_order(self) -> None:
        ekf_initial_state = {
            (0, 2): RelativeEKFInitialState(
                initial_relative_position_xy=np.asarray([0.0, 4.0], dtype=float),
                initial_relative_velocity_xy=np.zeros(2, dtype=float),
            )
        }
        init_position_xy, init_velocity_xy = initialize_relative_state(
            i_idx=2,
            j_idx=0,
            ekf_initial_state=ekf_initial_state,
        )

        np.testing.assert_allclose(init_position_xy, np.asarray([0.0, 4.0], dtype=float), atol=1e-12)
        np.testing.assert_allclose(init_velocity_xy, np.zeros(2, dtype=float), atol=1e-12)

    def test_missing_pair_state_raises(self) -> None:
        with self.assertRaisesRegex(ValueError, "Missing EKF initial state"):
            initialize_relative_state(
                i_idx=0,
                j_idx=1,
                ekf_initial_state={},
            )

    def test_malformed_pair_state_raises(self) -> None:
        with self.assertRaisesRegex(ValueError, "must be a RelativeEKFInitialState"):
            initialize_relative_state(
                i_idx=0,
                j_idx=1,
                ekf_initial_state={(0, 1): object()},  # type: ignore[dict-item]
            )

    def test_mds_builder_returns_none_when_fewer_than_three_points_are_available(self) -> None:
        positions = np.asarray(
            [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
            ],
            dtype=float,
        )

        self.assertIsNone(
            build_mds_positions_xy(
                positions=positions,
                cfg=self.cfg,
                rng=np.random.default_rng(8),
            )
        )

    def test_mds_builder_recovers_world_orientation_without_reflection(self) -> None:
        positions = np.asarray(
            [
                [3.0, 2.0, 0.0],
                [-1.0, -4.0, 0.0],
                [2.0, 5.0, 0.0],
            ],
            dtype=float,
        )

        mds_positions = build_mds_positions_xy(
            positions=positions,
            cfg=self.cfg,
            rng=np.random.default_rng(9),
        )

        self.assertIsNotNone(mds_positions)
        assert mds_positions is not None

        true_relative_xy = np.asarray(positions[:, :2] - positions[0, :2], dtype=float)
        np.testing.assert_allclose(mds_positions, true_relative_xy, atol=1e-8)
        np.testing.assert_allclose(mds_positions[1], np.asarray([-4.0, -6.0], dtype=float), atol=1e-8)

    def test_mds_snapshot_api_recovers_physical_orientation(self) -> None:
        positions = np.asarray(
            [
                [3.0, 2.0, 0.0],
                [-1.0, -4.0, 0.0],
                [2.0, 5.0, 0.0],
                [-3.5, 1.5, 0.0],
            ],
            dtype=float,
        )
        first_displacement = np.asarray([0.8, 0.3], dtype=float)
        second_displacement = np.asarray([-0.2, 0.9], dtype=float)
        cumulative_displacements = np.asarray(
            [first_displacement, first_displacement + second_displacement],
            dtype=float,
        )
        snapshot_positions = positions.copy()
        distance_snapshots = [distance_matrix(snapshot_positions)]
        for motion_step in (first_displacement, second_displacement):
            snapshot_positions = snapshot_positions.copy()
            snapshot_positions[0, :2] += motion_step
            distance_snapshots.append(distance_matrix(snapshot_positions))

        recovered = build_mds_positions_xy_from_distance_snapshots(
            distance_snapshots=distance_snapshots,
            reference_displacements_xy=cumulative_displacements,
            moving_index=0,
        )

        expected = positions[:, :2] - positions[0, :2]
        np.testing.assert_allclose(recovered, expected, atol=1e-8)

    def test_mds_snapshot_api_rejects_collinear_reference_motions(self) -> None:
        positions = np.asarray(
            [[0.0, 0.0, 0.0], [2.0, -1.0, 0.0], [0.0, 1.0, 0.0]],
            dtype=float,
        )
        distance_snapshots = [distance_matrix(positions) for _ in range(3)]

        with self.assertRaisesRegex(ValueError, "non-collinear"):
            build_mds_positions_xy_from_distance_snapshots(
                distance_snapshots=distance_snapshots,
                reference_displacements_xy=np.asarray([[1.0, 0.0], [2.0, 0.0]], dtype=float),
            )

    def test_mds_builder_remains_close_with_range_noise(self) -> None:
        positions = np.asarray(
            [
                [3.0, 2.0, 0.0],
                [-1.0, -4.0, 0.0],
                [2.0, 5.0, 0.0],
                [-3.5, 1.5, 0.0],
            ],
            dtype=float,
        )
        self.cfg.sensors.distance_noise_std = 0.01

        recovered = build_mds_positions_xy(
            positions=positions,
            cfg=self.cfg,
            rng=np.random.default_rng(19),
        )

        self.assertIsNotNone(recovered)
        assert recovered is not None
        expected = positions[:, :2] - positions[0, :2]
        np.testing.assert_allclose(recovered, expected, atol=0.08)

    def test_mds_builder_reuses_one_bias_vector_for_every_snapshot(self) -> None:
        biases = np.asarray([0.1, -0.04, 0.02], dtype=float)
        observed_biases: list[np.ndarray] = []
        observed_profiles: list[RangeBiasProfile] = []
        self.cfg.sensors.range_bias_profile = RangeBiasProfile.BP400_EMPIRICAL
        original_distance_matrix = ekf_init_mod.distance_matrix

        def recording_distance_matrix(*args, **kwargs):
            observed_biases.append(np.asarray(kwargs["distance_biases"], dtype=float).copy())
            observed_profiles.append(kwargs["range_bias_profile"])
            return original_distance_matrix(*args, **kwargs)

        with patch.object(
            ekf_init_mod,
            "distance_matrix",
            side_effect=recording_distance_matrix,
        ):
            recovered = build_mds_positions(
                positions=self.positions,
                cfg=self.cfg,
                rng=np.random.default_rng(23),
                distance_biases=biases,
            )

        self.assertIsNotNone(recovered)
        self.assertEqual(len(observed_biases), 3)
        for observed in observed_biases:
            np.testing.assert_allclose(observed, biases, rtol=0.0, atol=0.0)
        self.assertEqual(
            observed_profiles,
            [RangeBiasProfile.BP400_EMPIRICAL] * 3,
        )

    def test_3d_mds_builder_recovers_world_orientation(self) -> None:
        positions = np.asarray(
            [
                [2.0, 3.0, 4.0],
                [-1.0, 0.0, 1.0],
                [1.0, -2.0, 0.0],
                [0.5, 1.5, -3.0],
            ],
            dtype=float,
        )
        self.cfg.spatial_dimension = SpatialDimension.THREE_D

        recovered = build_mds_positions(
            positions=positions,
            cfg=self.cfg,
            rng=np.random.default_rng(27),
        )

        self.assertIsNotNone(recovered)
        assert recovered is not None
        np.testing.assert_allclose(recovered, positions - positions[0], atol=1e-8)

    def test_3d_snapshot_api_recovers_physical_orientation(self) -> None:
        positions = np.asarray(
            [
                [2.0, 3.0, 4.0],
                [-1.0, 0.0, 1.0],
                [1.0, -2.0, 0.0],
                [0.5, 1.5, -3.0],
                [4.0, -1.0, 2.0],
            ],
            dtype=float,
        )
        motion_steps = np.asarray(
            [[0.8, 0.1, 0.2], [-0.2, 0.9, 0.1], [0.1, -0.3, 0.7]],
            dtype=float,
        )
        cumulative_displacements = np.cumsum(motion_steps, axis=0)
        snapshot_positions = positions.copy()
        snapshots = [distance_matrix(snapshot_positions)]
        for motion_step in motion_steps:
            snapshot_positions = snapshot_positions.copy()
            snapshot_positions[0] += motion_step
            snapshots.append(distance_matrix(snapshot_positions))

        recovered = build_mds_positions_from_distance_snapshots(
            distance_snapshots=snapshots,
            reference_displacements=cumulative_displacements,
            spatial_dimension=SpatialDimension.THREE_D,
        )

        np.testing.assert_allclose(recovered, positions - positions[0], atol=1e-8)

    def test_3d_mds_remains_close_with_range_noise(self) -> None:
        positions = np.asarray(
            [
                [2.0, 3.0, 4.0],
                [-1.0, 0.0, 1.0],
                [1.0, -2.0, 0.0],
                [0.5, 1.5, -3.0],
                [4.0, -1.0, 2.0],
            ],
            dtype=float,
        )
        self.cfg.spatial_dimension = SpatialDimension.THREE_D
        self.cfg.sensors.distance_noise_std = 0.005

        recovered = build_mds_positions(
            positions=positions,
            cfg=self.cfg,
            rng=np.random.default_rng(29),
        )

        self.assertIsNotNone(recovered)
        assert recovered is not None
        np.testing.assert_allclose(recovered, positions - positions[0], atol=0.08)

    def test_3d_snapshot_api_rejects_coplanar_reference_motions(self) -> None:
        positions = np.asarray(
            [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=float,
        )
        snapshots = [distance_matrix(positions) for _ in range(4)]

        with self.assertRaisesRegex(ValueError, "span three dimensions"):
            build_mds_positions_from_distance_snapshots(
                distance_snapshots=snapshots,
                reference_displacements=np.asarray(
                    [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 1.0, 0.0]],
                    dtype=float,
                ),
                spatial_dimension=SpatialDimension.THREE_D,
            )

    def test_3d_mds_requires_at_least_four_physical_points(self) -> None:
        self.cfg.spatial_dimension = SpatialDimension.THREE_D
        self.assertIsNone(
            build_mds_positions(
                positions=self.positions,
                cfg=self.cfg,
                rng=np.random.default_rng(31),
            )
        )

    def test_mds_builder_is_stable_when_eigenvector_signs_flip(self) -> None:
        positions = np.asarray(
            [
                [3.0, 2.0, 0.0],
                [-1.0, -4.0, 0.0],
                [2.0, 5.0, 0.0],
                [-3.5, 1.5, 0.0],
            ],
            dtype=float,
        )
        original_eigh = np.linalg.eigh
        call_count = 0

        def eigh_with_backend_sign_flips(matrix: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
            nonlocal call_count
            eigenvalues, eigenvectors = original_eigh(matrix)
            eigenvectors = eigenvectors.copy()
            eigenvectors[:, -1 if call_count % 2 == 0 else -2] *= -1.0
            call_count += 1
            return eigenvalues, eigenvectors

        with patch.object(ekf_init_mod.np.linalg, "eigh", side_effect=eigh_with_backend_sign_flips):
            mds_positions = build_mds_positions_xy(
                positions=positions,
                cfg=self.cfg,
                rng=np.random.default_rng(9),
            )

        self.assertIsNotNone(mds_positions)
        assert mds_positions is not None
        true_relative_xy = np.asarray(positions[:, :2] - positions[0, :2], dtype=float)
        np.testing.assert_allclose(mds_positions, true_relative_xy, atol=1e-8)

    def test_mds_builder_logs_debug_comparison_against_true_coordinates(self) -> None:
        positions = np.asarray(
            [
                [3.0, 2.0, 0.0],
                [-1.0, -4.0, 0.0],
                [2.0, 5.0, 0.0],
                [-3.5, 1.5, 0.0],
            ],
            dtype=float,
        )

        with self.assertLogs(ekf_init_mod.logger.name, level="DEBUG") as captured_logs:
            mds_positions = build_mds_positions_xy(
                positions=positions,
                cfg=self.cfg,
                rng=np.random.default_rng(9),
            )

        self.assertIsNotNone(mds_positions)
        joined_logs = "\n".join(captured_logs.output)
        self.assertIn("MDS-MAP XY debug comparison", joined_logs)
        self.assertIn("true_relative_xy", joined_logs)
        self.assertIn("mds_positions_xy", joined_logs)
        self.assertIn("comparison_error_xy", joined_logs)

    def test_relative_ekf_initial_state_validates_vector_shapes(self) -> None:
        with self.assertRaisesRegex(ValueError, "shape"):
            RelativeEKFInitialState(
                initial_relative_position_xy=np.asarray([1.0, 2.0, 3.0], dtype=float),
                initial_relative_velocity_xy=np.zeros(2, dtype=float),
            )


if __name__ == "__main__":
    unittest.main()
