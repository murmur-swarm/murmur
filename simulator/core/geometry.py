"""Geometry utilities for 3D point optimization.

This module implements distance calculations, error metrics, and input
validation.

Notes
-----
- Distances are computed from the underlying point coordinates.
- Optimizers may be coordinate-gradient based or coordinate-agnostic.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from simulator.config.config_models import EvaluationMetric, RangeBiasProfile


_APS011_CH2_PRF64_RANGE_25CM = np.asarray(
    [
        1, 2, 2, 3, 4, 4, 6, 9, 12, 14, 17, 19, 21,
        24, 26, 28, 31, 33, 37, 42, 49, 68, 89, 105, 138, 255,
    ],
    dtype=int,
)
_APS011_CH2_PRF64_MIN_BIAS_CM = -17
_BP400_EMPIRICAL_DISTANCE_M = np.asarray([1.0, 2.0, 3.0, 4.0, 5.0])
_BP400_EMPIRICAL_BIAS_M = np.asarray([-0.19, -0.06, -0.03, 0.0, 0.02])


def compute_distance(p1: np.ndarray, p2: np.ndarray) -> float:
    """Compute the Euclidean distance between two 3D points.

    Parameters
    ----------
    p1 : numpy.ndarray
        First point with shape ``(3,)``.
    p2 : numpy.ndarray
        Second point with shape ``(3,)``.

    Returns
    -------
    float
        Euclidean distance between the points.

    Raises
    ------
    ValueError
        If either point is not finite or does not have shape ``(3,)``.
    """
    p1 = _as_point(p1)
    p2 = _as_point(p2)
    return float(np.linalg.norm(p1 - p2))


def sample_point_distance_biases(
    point_count: int,
    *,
    distance_bias_std: float,
    rng: np.random.Generator,
) -> np.ndarray:
    """Sample one persistent Gaussian distance bias for every point."""
    count = int(point_count)
    std = float(distance_bias_std)
    if count < 0:
        raise ValueError("point_count must be >= 0")
    if not np.isfinite(std) or std < 0.0:
        raise ValueError("distance_bias_std must be finite and >= 0")
    if std == 0.0:
        return np.zeros(count, dtype=float)
    return np.asarray(rng.normal(loc=0.0, scale=std, size=count), dtype=float)


def dynamic_range_bias(
    distance_m: float,
    *,
    profile: RangeBiasProfile,
) -> float:
    """Return raw measurement bias for a distance-based DW1000 profile."""
    distance = float(distance_m)
    if not np.isfinite(distance) or distance < 0.0:
        raise ValueError("distance_m must be finite and >= 0")
    if not isinstance(profile, RangeBiasProfile):
        raise ValueError("profile must be a RangeBiasProfile")
    if profile is RangeBiasProfile.NONE:
        return 0.0
    if profile is RangeBiasProfile.APS011_CH2_PRF64:
        range_25cm = min(int(distance * 4.0), 255)
        table_index = int(
            np.searchsorted(
                _APS011_CH2_PRF64_RANGE_25CM,
                range_25cm,
                side="left",
            )
        )
        bias_cm = _APS011_CH2_PRF64_MIN_BIAS_CM + table_index
        return float(bias_cm) * 0.01
    return float(
        np.interp(
            distance,
            _BP400_EMPIRICAL_DISTANCE_M,
            _BP400_EMPIRICAL_BIAS_M,
        )
    )


def distance_matrix(
    points: np.ndarray,
    *,
    distance_noise_std: float = 0.0,
    distance_biases: np.ndarray | None = None,
    range_bias_profile: RangeBiasProfile = RangeBiasProfile.NONE,
    rng: np.random.Generator | None = None,
) -> np.ndarray:
    """Compute the pairwise distance matrix for a point set.

    Parameters
    ----------
    points : numpy.ndarray
        Point coordinates with shape ``(n, 3)``.
    distance_noise_std : float, optional
        Standard deviation of Gaussian noise added to each measured distance.
    distance_biases : numpy.ndarray, optional
        Persistent per-point biases. The bias on a pair is the sum of its two
        endpoint values.
    range_bias_profile : RangeBiasProfile, optional
        Dynamic range-bias approximation evaluated from each true distance.
    rng : numpy.random.Generator, optional
        RNG for reproducible noise. If omitted, a new generator is created.

    Returns
    -------
    numpy.ndarray
        Symmetric distance matrix with shape ``(n, n)``.

    Notes
    -----
    - Negative noisy distances are clamped to 0.0.
    """
    pts = _as_points(points)
    n = pts.shape[0]

    resolved_biases: np.ndarray | None = None
    if distance_biases is not None:
        resolved_biases = np.asarray(distance_biases, dtype=float)
        if resolved_biases.shape != (n,):
            raise ValueError(f"distance_biases must have shape ({n},)")
        if not np.all(np.isfinite(resolved_biases)):
            raise ValueError("distance_biases must contain only finite values")

    if rng is None and distance_noise_std > 0.0:
        raise ValueError("rng is required when distance_noise_std > 0")

    current_distances = np.zeros((n, n), dtype=float)

    for i in range(n):
        for j in range(i + 1, n):
            d_true = float(np.linalg.norm(pts[i] - pts[j]))
            noise = rng.normal(loc=0.0, scale=distance_noise_std) if distance_noise_std > 0 else 0.0
            bias = 0.0 if resolved_biases is None else float(resolved_biases[i] + resolved_biases[j])
            range_bias = dynamic_range_bias(
                d_true,
                profile=range_bias_profile,
            )
            d_meas = max(d_true + bias + range_bias + noise, 0.0)
            current_distances[i, j] = current_distances[j, i] = d_meas

    return current_distances


def relative_altitude_rmse(
    positions: np.ndarray,
    desired_relative_altitudes: np.ndarray,
) -> float:
    """Return pairwise relative-altitude RMSE in metres."""
    point_positions = np.asarray(positions, dtype=float)
    if point_positions.ndim != 2 or point_positions.shape[1] < 3:
        raise ValueError("positions must have shape (n, >=3)")
    point_count = int(point_positions.shape[0])
    desired = np.asarray(desired_relative_altitudes, dtype=float)
    if desired.shape != (point_count, point_count):
        raise ValueError(
            "desired_relative_altitudes must have shape (n, n)"
        )
    if not np.all(np.isfinite(point_positions)) or not np.all(
        np.isfinite(desired)
    ):
        raise ValueError("relative-altitude inputs must be finite")
    if point_count < 2:
        return 0.0
    actual = (
        point_positions[np.newaxis, :, 2]
        - point_positions[:, np.newaxis, 2]
    )
    upper_triangle = np.triu_indices(point_count, k=1)
    errors = actual[upper_triangle] - desired[upper_triangle]
    return float(np.sqrt(np.mean(np.square(errors))))


def error_matrix(
    current_distances: np.ndarray,
    desired_distances: np.ndarray,
) -> np.ndarray:
    """Compute the pairwise distance error matrix.

    Parameters
    ----------
    current_distances : numpy.ndarray
        Measured distance matrix with shape ``(n, n)``.
    desired_distances : numpy.ndarray
        Target distance matrix with shape ``(n, n)``.

    Returns
    -------
    numpy.ndarray
        Symmetric error matrix with shape ``(n, n)`` where each entry is
        ``measured - target``.
    """
    current = np.asarray(current_distances, dtype=float)
    if current.ndim != 2 or current.shape[0] != current.shape[1]:
        raise ValueError("current_distances must have shape (n, n)")

    n = current.shape[0]
    validate_distances(current, n)
    validate_distances(desired_distances, n)

    errors = np.zeros((n, n), dtype=float)

    for i in range(n):
        for j in range(i + 1, n):
            e = float(current[i, j] - desired_distances[i, j])
            errors[i, j] = errors[j, i] = e

    return errors


def upper_triangle_distance_errors(
    current_distances: np.ndarray,
    desired_distances: np.ndarray,
) -> np.ndarray:
    """Return pairwise distance errors for the strict upper triangle only."""
    current = np.asarray(current_distances, dtype=float)
    if current.ndim != 2 or current.shape[0] != current.shape[1]:
        raise ValueError("current_distances must have shape (n, n)")

    n = current.shape[0]
    validate_distances(current, n)
    validate_distances(desired_distances, n)
    upper_i, upper_j = np.triu_indices(n, k=1)
    return np.asarray(current[upper_i, upper_j] - np.asarray(desired_distances, dtype=float)[upper_i, upper_j], dtype=float)


def formation_loss_from_errors(
    errors: np.ndarray,
    metric: EvaluationMetric,
) -> float:
    """Aggregate one scalar formation loss from pairwise distance errors."""
    pair_errors = np.asarray(errors, dtype=float)
    if pair_errors.ndim != 1:
        raise ValueError("errors must be a 1D array")
    if not np.all(np.isfinite(pair_errors)):
        raise ValueError("errors must be finite")

    if pair_errors.size == 0:
        return 0.0
    if metric is EvaluationMetric.MAE:
        return float(np.mean(np.abs(pair_errors)))
    if metric is EvaluationMetric.RMSE:
        return float(np.sqrt(np.mean(pair_errors ** 2)))
    raise ValueError(f"Unsupported evaluation metric: {metric}")


@dataclass(frozen=True, slots=True)
class PointErrorEvaluation:
    """Per-frame metrics and point-level error attribution."""

    metrics: dict[str, float]
    point_errors: dict[str, np.ndarray]
    point_error_stddevs: np.ndarray
    summaries: dict[str, float]


def point_error_evaluation_from_pair_errors(
    errors: np.ndarray,
    *,
    point_count: int,
    pair_i: np.ndarray,
    pair_j: np.ndarray,
    compute_point_errors: bool = True,
) -> PointErrorEvaluation:
    """Compute synchronized metrics, per-point values, deviations, and summaries."""
    pair_errors = np.asarray(errors, dtype=float)
    pair_i_array = np.asarray(pair_i, dtype=int)
    pair_j_array = np.asarray(pair_j, dtype=int)
    if pair_errors.ndim != 1:
        raise ValueError("errors must be a 1D array")
    if pair_i_array.shape != pair_errors.shape or pair_j_array.shape != pair_errors.shape:
        raise ValueError("pair indices must match errors shape")
    if point_count < 0:
        raise ValueError("point_count must be non-negative")
    if not np.all(np.isfinite(pair_errors)):
        raise ValueError("errors must be finite")
    if pair_errors.size and (
        np.any(pair_i_array < 0)
        or np.any(pair_j_array < 0)
        or np.any(pair_i_array >= point_count)
        or np.any(pair_j_array >= point_count)
    ):
        raise ValueError("pair indices must reference valid points")

    absolute_errors = np.abs(pair_errors)
    squared_errors = pair_errors ** 2
    metrics = {
        EvaluationMetric.MAE.value: (
            float(np.mean(absolute_errors)) if pair_errors.size else 0.0
        ),
        EvaluationMetric.RMSE.value: (
            float(np.sqrt(np.mean(squared_errors))) if pair_errors.size else 0.0
        ),
    }
    if not compute_point_errors:
        return PointErrorEvaluation(metrics, {}, np.empty(point_count, dtype=float), {})

    incident_points = np.concatenate((pair_i_array, pair_j_array))
    incident_counts = np.bincount(incident_points, minlength=point_count)
    duplicated_absolute_errors = np.concatenate((absolute_errors, absolute_errors))
    duplicated_squared_errors = np.concatenate((squared_errors, squared_errors))
    absolute_error_sums = np.asarray(
        np.bincount(
            incident_points,
            weights=duplicated_absolute_errors,
            minlength=point_count,
        ),
        dtype=float,
    )
    squared_error_sums = np.asarray(
        np.bincount(
            incident_points,
            weights=duplicated_squared_errors,
            minlength=point_count,
        ),
        dtype=float,
    )
    divisor = np.maximum(incident_counts, 1)
    mae_point_errors = np.divide(
        absolute_error_sums,
        divisor,
        out=np.zeros_like(absolute_error_sums),
        where=incident_counts > 0,
    )
    rmse_point_errors = np.sqrt(
        np.divide(
            squared_error_sums,
            divisor,
            out=np.zeros_like(squared_error_sums),
            where=incident_counts > 0,
        )
    )
    point_errors = {
        EvaluationMetric.MAE.value: mae_point_errors,
        EvaluationMetric.RMSE.value: rmse_point_errors,
    }
    absolute_error_means = np.divide(
        absolute_error_sums,
        divisor,
        out=np.zeros_like(absolute_error_sums),
        where=incident_counts > 0,
    )
    residuals = duplicated_absolute_errors - absolute_error_means[incident_points]
    squared_residual_sums = np.asarray(
        np.bincount(
            incident_points,
            weights=residuals ** 2,
            minlength=point_count,
        ),
        dtype=float,
    )
    point_error_stddevs = np.full(point_count, np.nan, dtype=float)
    point_error_stddevs[incident_counts > 0] = np.sqrt(
        squared_residual_sums[incident_counts > 0] / incident_counts[incident_counts > 0]
    )
    summaries = {
        EvaluationMetric.MAE.value: (
            float(np.mean(mae_point_errors)) if point_count else 0.0
        ),
        EvaluationMetric.RMSE.value: (
            float(np.sqrt(np.mean(rmse_point_errors ** 2)))
            if point_count
            else 0.0
        ),
    }
    return PointErrorEvaluation(metrics, point_errors, point_error_stddevs, summaries)


def evaluation_metrics_from_pair_errors(
    errors: np.ndarray,
    *,
    point_count: int,
    pair_i: np.ndarray,
    pair_j: np.ndarray,
    compute_point_errors: bool = True,
) -> tuple[dict[str, float], dict[str, np.ndarray], dict[str, float]]:
    """Compute the legacy three-value metrics result from pairwise errors."""
    evaluation = point_error_evaluation_from_pair_errors(
        errors,
        point_count=point_count,
        pair_i=pair_i,
        pair_j=pair_j,
        compute_point_errors=compute_point_errors,
    )
    return evaluation.metrics, evaluation.point_errors, evaluation.summaries


def formation_loss_from_distances(
    current_distances: np.ndarray,
    desired_distances: np.ndarray,
    metric: EvaluationMetric,
) -> float:
    """Compute formation loss from two pairwise distance matrices."""
    errors = upper_triangle_distance_errors(current_distances, desired_distances)
    return formation_loss_from_errors(errors, metric)


def indexed_pair_distances(
    points: np.ndarray,
    pair_i: np.ndarray,
    pair_j: np.ndarray,
) -> np.ndarray:
    """Compute selected pair distances with scalar-norm compatibility."""
    point_positions = np.asarray(points, dtype=float)
    return np.fromiter(
        (
            float(np.linalg.norm(point_positions[i] - point_positions[j]))
            for i, j in zip(pair_i, pair_j)
        ),
        dtype=float,
        count=int(len(pair_i)),
    )


def loss_with_point_errors_from_distances(
    current_distances: np.ndarray,
    desired_distances: np.ndarray,
    metric: EvaluationMetric,
) -> tuple[float, np.ndarray, float]:
    """Compute global formation loss plus its per-point attribution.

    The scalar loss matches ``formation_loss_from_distances`` exactly. The
    per-point values apply the selected MAE or RMSE aggregation to each
    point's incident pairs. They attribute error to points and are not additive
    components of the global loss.
    """
    errors = error_matrix(current_distances, desired_distances)
    if metric is EvaluationMetric.MAE:
        penalties = np.abs(errors)
    elif metric is EvaluationMetric.RMSE:
        penalties = errors ** 2
    else:
        raise ValueError(f"Unsupported evaluation metric: {metric}")

    n = penalties.shape[0]
    point_penalties = np.zeros(n, dtype=float)
    incident_counts = np.zeros(n, dtype=int)
    upper_i, upper_j = np.triu_indices(n, k=1)

    for i, j in zip(upper_i, upper_j):
        penalty = float(penalties[i, j])
        point_penalties[i] += penalty
        point_penalties[j] += penalty
        incident_counts[i] += 1
        incident_counts[j] += 1

    point_penalties = np.divide(
        point_penalties,
        np.maximum(incident_counts, 1),
        out=np.zeros_like(point_penalties, dtype=float),
        where=incident_counts > 0,
    )
    if metric is EvaluationMetric.RMSE:
        point_penalties = np.sqrt(point_penalties)
    global_loss = formation_loss_from_errors(errors[upper_i, upper_j], metric)
    if metric is EvaluationMetric.RMSE:
        mean_point_error = float(
            np.sqrt(np.mean(point_penalties ** 2))
        ) if n > 0 else 0.0
    else:
        mean_point_error = float(np.mean(point_penalties)) if n > 0 else 0.0
    return float(global_loss), np.asarray(point_penalties, dtype=float), mean_point_error


def formation_loss(
    points: np.ndarray,
    desired_distances: np.ndarray,
    metric: EvaluationMetric,
) -> float:
    """Compute formation loss from true point positions."""
    current_distances = distance_matrix(points, distance_noise_std=0.0)
    return formation_loss_from_distances(current_distances, desired_distances, metric)


def point_errors(
    points: np.ndarray,
    desired_distances: np.ndarray,
    metric: EvaluationMetric,
) -> tuple[float, np.ndarray, float]:
    """Return the global loss plus a per-point attribution of that error.

    Each point receives the incident-pair MAE or RMSE selected by
    ``metric``. MAE point errors average to global MAE; the RMS of per-point
    RMSE values equals global RMSE. These attribution values are not additive
    components of the global metric.
    """
    current_distances = distance_matrix(points, distance_noise_std=0.0)
    return loss_with_point_errors_from_distances(current_distances, desired_distances, metric)


def validate_distances(desired_distances: np.ndarray, n: int) -> None:
    """Validate a symmetric non-negative ``(n, n)`` distance matrix.

    Parameters
    ----------
    desired_distances : numpy.ndarray
        Target distance matrix.
    n : int
        Expected matrix size.

    Raises
    ------
    ValueError
        If the matrix is not square, symmetric, finite, or non-negative, or if
        the diagonal is not zero.
    """
    distances = np.asarray(desired_distances, dtype=float)
    if distances.shape != (n, n):
        raise ValueError(f"desired_distances must have shape ({n}, {n})")
    if not np.all(np.isfinite(distances)):
        raise ValueError("desired_distances must be finite")
    if np.any(distances < 0):
        raise ValueError("desired_distances must be non-negative")
    if not np.allclose(np.diag(distances), 0.0, atol=1e-12):
        raise ValueError("desired_distances diagonal must be zero")
    if not np.allclose(distances, distances.T, atol=1e-12):
        raise ValueError("desired_distances must be symmetric")

# Internal helpers

def _as_point(p: np.ndarray) -> np.ndarray:
    """Validate a finite point with shape ``(3,)``.

    Raises
    ------
    ValueError
        If the point is not finite or does not have shape ``(3,)``.
    """
    arr = np.asarray(p, dtype=float)
    if arr.shape != (3,) or not np.all(np.isfinite(arr)):
        raise ValueError("point must be a finite array of shape (3,)")
    return arr


def _as_points(points: np.ndarray) -> np.ndarray:
    """Validate a finite array with shape ``(n, 3)``.

    Raises
    ------
    ValueError
        If the array is not finite or does not have shape ``(n, 3)``.
    """
    arr = np.asarray(points, dtype=float)
    if arr.ndim != 2 or arr.shape[1] != 3:
        raise ValueError("points must be an array of shape (n, 3)")
    if not np.all(np.isfinite(arr)):
        raise ValueError("points must contain only finite values")
    return arr

