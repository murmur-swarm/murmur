from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from typing import TYPE_CHECKING, TypeAlias

import logging
import numpy as np

from simulator.config import SpatialDimension
from simulator.core.geometry import distance_matrix, sample_point_distance_biases

if TYPE_CHECKING:
    from simulator.config import SimulationConfig

PairKey: TypeAlias = tuple[int, int]
logger = logging.getLogger(__name__)


@dataclass(frozen=True, slots=True, init=False)
class RelativeEKFInitialState:
    initial_relative_position: np.ndarray
    initial_relative_velocity: np.ndarray

    def __init__(
        self,
        initial_relative_position: np.ndarray | None = None,
        initial_relative_velocity: np.ndarray | None = None,
        *,
        initial_relative_position_xy: np.ndarray | None = None,
        initial_relative_velocity_xy: np.ndarray | None = None,
    ) -> None:
        if initial_relative_position is not None and initial_relative_position_xy is not None:
            raise ValueError("relative position aliases cannot both be provided")
        if initial_relative_velocity is not None and initial_relative_velocity_xy is not None:
            raise ValueError("relative velocity aliases cannot both be provided")
        position = np.asarray(
            initial_relative_position
            if initial_relative_position is not None
            else initial_relative_position_xy,
            dtype=float,
        )
        velocity = np.asarray(
            initial_relative_velocity
            if initial_relative_velocity is not None
            else initial_relative_velocity_xy,
            dtype=float,
        )
        if position.shape not in ((2,), (3,)):
            raise ValueError("initial_relative_position must have shape (2,) or (3,)")
        if velocity.shape != position.shape:
            raise ValueError("initial_relative_velocity must match position shape")
        object.__setattr__(self, "initial_relative_position", position.copy())
        object.__setattr__(self, "initial_relative_velocity", velocity.copy())

    @property
    def initial_relative_position_xy(self) -> np.ndarray:
        return np.asarray(self.initial_relative_position[:2], dtype=float).copy()

    @property
    def initial_relative_velocity_xy(self) -> np.ndarray:
        return np.asarray(self.initial_relative_velocity[:2], dtype=float).copy()


EKFInitialStateMap: TypeAlias = dict[PairKey, RelativeEKFInitialState]


def resolve_random_half_range(cfg: SimulationConfig) -> float:
    bound = float(cfg.runtime.uniform_half_range)
    if not np.isfinite(bound) or bound <= 0.0:
        raise ValueError("cfg.runtime.uniform_half_range must be finite and > 0")
    return bound


def initialize_relative_state(
    *,
    i_idx: int,
    j_idx: int,
    ekf_initial_state: EKFInitialStateMap,
) -> tuple[np.ndarray, np.ndarray]:
    pair_key = (min(int(i_idx), int(j_idx)), max(int(i_idx), int(j_idx)))
    pair_state = ekf_initial_state.get(pair_key)
    if pair_state is None:
        raise ValueError(f"Missing EKF initial state for pair {pair_key}")
    if not isinstance(pair_state, RelativeEKFInitialState):
        raise ValueError(f"EKF initial state for pair {pair_key} must be a RelativeEKFInitialState")
    return (
        np.asarray(pair_state.initial_relative_position, dtype=float).copy(),
        np.asarray(pair_state.initial_relative_velocity, dtype=float).copy(),
    )


def _axis_count(value: SpatialDimension | int) -> int:
    dimension = value.axis_count if isinstance(value, SpatialDimension) else int(value)
    if dimension not in (2, 3):
        raise ValueError("spatial dimension must be 2 or 3")
    return dimension


def build_mds_positions(
    *,
    positions: np.ndarray,
    cfg: SimulationConfig,
    rng: np.random.Generator,
    reference_index: int = 0,
    reference_motion_steps: Sequence[np.ndarray] | np.ndarray | None = None,
    spatial_dimension: SpatialDimension | int | None = None,
    distance_biases: np.ndarray | None = None,
) -> np.ndarray | None:
    """Recover world-oriented positions for the configured spatial dimension."""
    dimension = _axis_count(
        cfg.spatial_dimension if spatial_dimension is None else spatial_dimension
    )
    positions = np.asarray(positions, dtype=float)
    if (
        positions.ndim != 2
        or positions.shape[0] < dimension + 1
        or positions.shape[1] < dimension
    ):
        return None

    motion_steps = (
        np.eye(dimension, dtype=float)
        if reference_motion_steps is None
        else np.asarray(reference_motion_steps, dtype=float)
    )
    if motion_steps.ndim != 2 or motion_steps.shape[1] != dimension:
        raise ValueError(
            f"reference_motion_steps must have shape (n_steps, {dimension})"
        )
    cumulative_displacements = np.cumsum(motion_steps, axis=0)
    snapshot_positions = positions.copy()
    resolved_distance_biases = (
        sample_point_distance_biases(
            positions.shape[0],
            distance_bias_std=float(cfg.sensors.distance_bias_std),
            rng=rng,
        )
        if distance_biases is None
        else np.asarray(distance_biases, dtype=float)
    )
    distance_snapshots = [
        distance_matrix(
            snapshot_positions,
            distance_noise_std=float(cfg.sensors.distance_noise_std),
            distance_biases=resolved_distance_biases,
            range_bias_profile=cfg.sensors.range_bias_profile,
            rng=rng,
        )
    ]
    for motion_step in motion_steps:
        snapshot_positions = snapshot_positions.copy()
        snapshot_positions[int(reference_index), :dimension] += motion_step
        distance_snapshots.append(
            distance_matrix(
                snapshot_positions,
                distance_noise_std=float(cfg.sensors.distance_noise_std),
                distance_biases=resolved_distance_biases,
                range_bias_profile=cfg.sensors.range_bias_profile,
                rng=rng,
            )
        )

    mds_positions = build_mds_positions_from_distance_snapshots(
        distance_snapshots=distance_snapshots,
        reference_displacements=cumulative_displacements,
        spatial_dimension=dimension,
        moving_index=int(reference_index),
    )

    _log_mds_debug_comparison_general(
        positions=positions,
        mds_positions=mds_positions,
        reference_index=int(reference_index),
        spatial_dimension=dimension,
    )
    return mds_positions


def build_mds_positions_xy(
    *,
    positions: np.ndarray,
    cfg: SimulationConfig,
    rng: np.random.Generator,
    reference_index: int = 0,
    reference_displacement_xy: tuple[float, float] = (1.0, 0.0),
    secondary_reference_displacement_xy: tuple[float, float] = (0.0, 1.0),
) -> np.ndarray | None:
    """Backward-compatible two-dimensional MDS initialization wrapper."""
    return build_mds_positions(
        positions=positions,
        cfg=cfg,
        rng=rng,
        reference_index=reference_index,
        reference_motion_steps=np.asarray(
            [reference_displacement_xy, secondary_reference_displacement_xy],
            dtype=float,
        ),
        spatial_dimension=SpatialDimension.TWO_D,
    )


def _log_mds_debug_comparison(
    *,
    positions: np.ndarray,
    mds_positions_xy: np.ndarray,
    reference_index: int,
) -> None:
    """Emit a debug-only comparison between true and MDS-derived XY positions."""
    if not logger.isEnabledFor(logging.DEBUG):
        return

    true_relative_xy = np.asarray(
        positions[:, :2] - positions[int(reference_index), :2],
        dtype=float,
    )
    comparison_error_xy = np.asarray(mds_positions_xy - true_relative_xy, dtype=float)
    rmse = float(np.sqrt(np.mean(comparison_error_xy ** 2)))
    max_abs_error = float(np.max(np.abs(comparison_error_xy)))
    logger.debug(
        "MDS-MAP XY debug comparison for reference_index=%d | rmse=%.6f | max_abs_error=%.6f\n"
        "true_relative_xy=\n%s\n"
        "mds_positions_xy=\n%s\n"
        "comparison_error_xy=\n%s",
        int(reference_index),
        rmse,
        max_abs_error,
        np.array2string(true_relative_xy, precision=6),
        np.array2string(mds_positions_xy, precision=6),
        np.array2string(comparison_error_xy, precision=6),
    )


def _log_mds_debug_comparison_general(
    *,
    positions: np.ndarray,
    mds_positions: np.ndarray,
    reference_index: int,
    spatial_dimension: int,
) -> None:
    if spatial_dimension == 2:
        _log_mds_debug_comparison(
            positions=positions,
            mds_positions_xy=mds_positions,
            reference_index=reference_index,
        )
        return
    if not logger.isEnabledFor(logging.DEBUG):
        return
    true_relative = np.asarray(
        positions[:, :spatial_dimension]
        - positions[int(reference_index), :spatial_dimension],
        dtype=float,
    )
    comparison_error = np.asarray(mds_positions - true_relative, dtype=float)
    logger.debug(
        "MDS-MAP 3D debug comparison for reference_index=%d | rmse=%.6f | "
        "max_abs_error=%.6f\ntrue_relative=\n%s\nmds_positions=\n%s\n"
        "comparison_error=\n%s",
        int(reference_index),
        float(np.sqrt(np.mean(comparison_error ** 2))),
        float(np.max(np.abs(comparison_error))),
        np.array2string(true_relative, precision=6),
        np.array2string(mds_positions, precision=6),
        np.array2string(comparison_error, precision=6),
    )


def build_mds_positions_from_distance_snapshots(
    *,
    distance_snapshots: Sequence[np.ndarray],
    reference_displacements: Sequence[np.ndarray] | np.ndarray,
    spatial_dimension: SpatialDimension | int,
    moving_index: int = 0,
) -> np.ndarray:
    """Recover world-oriented positions from physical range snapshots.

    ``distance_snapshots[0]`` is measured before the reference moves. Each
    later snapshot corresponds to the matching cumulative displacement in
    ``reference_displacements``, measured from that initial reference pose.
    All other points must remain stationary while the snapshots are captured.
    The displacements must span the selected spatial dimension to resolve the
    rotation and reflection ambiguity of the MDS embedding.
    """
    dimension = _axis_count(spatial_dimension)
    snapshots = [np.asarray(snapshot, dtype=float) for snapshot in distance_snapshots]
    if len(snapshots) < dimension + 1:
        raise ValueError(
            f"at least {dimension + 1} distance snapshots are required"
        )
    if len(snapshots) != len(reference_displacements) + 1:
        raise ValueError(
            "distance_snapshots must contain one baseline plus one snapshot "
            "per reference displacement"
        )
    for snapshot_index, snapshot in enumerate(snapshots):
        _validate_distance_matrix_for_mds(
            snapshot,
            name=f"distance_snapshots[{snapshot_index}]",
            spatial_dimension=dimension,
        )
        if snapshot.shape != snapshots[0].shape:
            raise ValueError("all distance snapshots must have the same shape")

    displacements = np.asarray(reference_displacements, dtype=float)
    if displacements.ndim != 2 or displacements.shape[1] != dimension:
        raise ValueError(
            "reference_displacements must have shape "
            f"(n_snapshots - 1, {dimension})"
        )
    if not np.all(np.isfinite(displacements)):
        raise ValueError("reference_displacements must be finite")
    displacement_singular_values = np.linalg.svd(displacements, compute_uv=False)
    displacement_scale = max(1.0, float(displacement_singular_values[0]))
    if (
        displacement_singular_values.size < dimension
        or displacement_singular_values[dimension - 1] <= (
            64.0 * np.finfo(float).eps * displacement_scale
        )
    ):
        if dimension == 2:
            raise ValueError("reference displacements must include two non-collinear motions")
        raise ValueError("reference displacements must span three dimensions")

    n_points = int(snapshots[0].shape[0])
    moving_index = int(moving_index)
    if moving_index < 0 or moving_index >= n_points:
        raise ValueError(f"moving_index must be in [0, {n_points - 1}], got {moving_index}")

    stationary_indices = [index for index in range(n_points) if index != moving_index]
    stationary_count = len(stationary_indices)
    reference_pose_count = len(snapshots)
    augmented_distances = np.zeros(
        (stationary_count + reference_pose_count, stationary_count + reference_pose_count),
        dtype=float,
    )

    stationary_selector = np.ix_(stationary_indices, stationary_indices)
    augmented_distances[:stationary_count, :stationary_count] = np.mean(
        np.stack([snapshot[stationary_selector] for snapshot in snapshots], axis=0),
        axis=0,
    )
    for pose_index, snapshot in enumerate(snapshots):
        augmented_index = stationary_count + pose_index
        ranges_to_stationary = snapshot[moving_index, stationary_indices]
        augmented_distances[augmented_index, :stationary_count] = ranges_to_stationary
        augmented_distances[:stationary_count, augmented_index] = ranges_to_stationary

    known_reference_positions = np.vstack(
        (np.zeros((1, dimension), dtype=float), displacements)
    )
    for first_pose in range(reference_pose_count):
        for second_pose in range(first_pose + 1, reference_pose_count):
            known_distance = float(
                np.linalg.norm(
                    known_reference_positions[second_pose] - known_reference_positions[first_pose]
                )
            )
            first_index = stationary_count + first_pose
            second_index = stationary_count + second_pose
            augmented_distances[first_index, second_index] = known_distance
            augmented_distances[second_index, first_index] = known_distance

    augmented_positions = _classical_mds(
        augmented_distances,
        spatial_dimension=dimension,
    )
    baseline_reference_index = stationary_count
    relative_positions = augmented_positions - augmented_positions[baseline_reference_index]
    reconstructed_displacements = relative_positions[stationary_count + 1 :]
    cross_covariance = reconstructed_displacements.T @ displacements
    left_vectors, _, right_vectors_transposed = np.linalg.svd(cross_covariance)
    world_transform = left_vectors @ right_vectors_transposed
    world_positions = relative_positions @ world_transform

    result = np.zeros((n_points, dimension), dtype=float)
    result[moving_index] = world_positions[baseline_reference_index]
    result[stationary_indices] = world_positions[:stationary_count]
    return result


def build_mds_positions_xy_from_distance_snapshots(
    *,
    distance_snapshots: Sequence[np.ndarray],
    reference_displacements_xy: Sequence[np.ndarray] | np.ndarray,
    moving_index: int = 0,
) -> np.ndarray:
    """Backward-compatible wrapper for two-dimensional snapshot MDS."""
    return build_mds_positions_from_distance_snapshots(
        distance_snapshots=distance_snapshots,
        reference_displacements=reference_displacements_xy,
        spatial_dimension=SpatialDimension.TWO_D,
        moving_index=moving_index,
    )


def _classical_mds(
    D: np.ndarray,
    *,
    spatial_dimension: SpatialDimension | int,
) -> np.ndarray:
    dimension = _axis_count(spatial_dimension)
    D = np.asarray(D, dtype=float)
    _validate_distance_matrix_for_mds(
        D,
        name="D",
        spatial_dimension=dimension,
    )

    n_points = int(D.shape[0])
    centering = np.eye(n_points, dtype=float) - np.ones((n_points, n_points), dtype=float) / n_points
    gram = -0.5 * centering @ (D ** 2) @ centering
    gram = 0.5 * (gram + gram.T)

    eigvals, eigvecs = np.linalg.eigh(gram)
    order = np.argsort(eigvals)[::-1]
    eigvals = np.asarray(eigvals[order], dtype=float)
    eigvecs = np.asarray(eigvecs[:, order], dtype=float)

    if eigvals.shape[0] < dimension:
        raise ValueError(f"MDS requires at least {dimension} eigenvalues")

    lambdas = np.maximum(eigvals[:dimension], 0.0)
    return eigvecs[:, :dimension] * np.sqrt(lambdas)


def _classical_mds_2d(D: np.ndarray) -> np.ndarray:
    """Backward-compatible two-dimensional classical MDS wrapper."""
    return _classical_mds(D, spatial_dimension=SpatialDimension.TWO_D)


def _validate_distance_matrix_for_mds(
    D: np.ndarray,
    *,
    name: str,
    spatial_dimension: SpatialDimension | int = SpatialDimension.TWO_D,
) -> None:
    dimension = _axis_count(spatial_dimension)
    D = np.asarray(D, dtype=float)

    if D.ndim != 2 or D.shape[0] != D.shape[1]:
        raise ValueError(f"{name} must be a square matrix")

    if D.shape[0] < dimension + 1:
        raise ValueError(
            f"{name} must contain at least {dimension + 1} nodes for "
            f"MDS-MAP {dimension}D initialization"
        )

    if not np.all(np.isfinite(D)):
        raise ValueError(f"{name} must contain only finite values")

    if np.any(D < 0.0):
        raise ValueError(f"{name} must not contain negative distances")

    if not np.allclose(D, D.T, atol=1e-8):
        raise ValueError(f"{name} must be symmetric")

    if not np.allclose(np.diag(D), 0.0, atol=1e-8):
        raise ValueError(f"{name} diagonal must be zero")
