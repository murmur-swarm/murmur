"""Tests for logger.mds.patch_outliers — the MDS input gate (review fix 2).

The gate runs after the raw distance CSV write and before the MDS solve:
outlier pairs are repaired from the previous cycle, and a frame that cannot
be repaired is skipped entirely.
"""

from __future__ import annotations

from logger.mds import patch_outliers
from logger.parser import MatrixSnapshot

MAX_CM = 50_000  # 500 m — generous mesh-scale threshold for the tests


def snap(distances, iteration=1):
    return MatrixSnapshot(
        iteration=iteration,
        node_count=len(distances),
        distances=distances,
        timestamp=0.0,
    )


def matrix(d12, d13, d23):
    return [
        [0, d12, d13],
        [d12, 0, d23],
        [d13, d23, 0],
    ]


def test_clean_frame_passes_unchanged():
    current = snap(matrix(300, 400, 500))
    prev = snap(matrix(301, 401, 501))

    assert patch_outliers(current, prev, MAX_CM) is True
    assert current.distances == matrix(300, 400, 500)


def test_outlier_patched_from_previous_symmetrically():
    # 65531 = the uint16 wrap of -5 — the exact firmware failure mode.
    current = snap(matrix(300, 65531, 500))
    prev = snap(matrix(301, 402, 501))

    assert patch_outliers(current, prev, MAX_CM) is True
    assert current.distances[0][2] == 402
    assert current.distances[2][0] == 402          # symmetric cell too
    assert current.distances[0][1] == 300          # clean pairs untouched


def test_outlier_without_previous_frame_skips():
    current = snap(matrix(300, 65531, 500))
    assert patch_outliers(current, None, MAX_CM) is False


def test_outlier_when_previous_is_also_outlier_skips():
    current = snap(matrix(300, 65531, 500))
    prev = snap(matrix(301, 65530, 501))
    assert patch_outliers(current, prev, MAX_CM) is False


def test_node_count_mismatch_skips():
    current = snap(matrix(300, 65531, 500))
    prev = snap([[0, 250], [250, 0]])
    assert patch_outliers(current, prev, MAX_CM) is False


def test_multiple_outliers_all_patched():
    current = snap(matrix(65531, 65000, 500))
    prev = snap(matrix(301, 402, 501))

    assert patch_outliers(current, prev, MAX_CM) is True
    assert current.distances[0][1] == 301
    assert current.distances[0][2] == 402
    assert current.distances[1][2] == 500


def test_value_exactly_at_threshold_is_not_an_outlier():
    current = snap(matrix(300, MAX_CM, 500))
    assert patch_outliers(current, None, MAX_CM) is True


def test_empty_snapshot_passes():
    current = MatrixSnapshot(iteration=1, node_count=0, distances=[], timestamp=0.0)
    assert patch_outliers(current, None, MAX_CM) is True
