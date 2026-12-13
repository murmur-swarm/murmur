"""Characterization tests for logger.mds — written BEFORE any code change.

These pin the CURRENT behavior of the classical-MDS solve, the gauge
normalization (N1 at origin, N2 on +X) and the reflection-continuity logic,
so the Phase-2 cleanups can prove they change nothing they shouldn't.

Geometry cases use exact known configurations (Pythagorean triangle, square,
collinear chain) so a behavioral regression breaks loudly, not statistically.
"""

from __future__ import annotations

import math

import pytest

from logger.mds import (
    MDSOrientationState,
    compute_mds_positions,
    normalize_mds_positions,
    resolve_mds_reflection_continuity,
)
from logger.parser import MatrixSnapshot


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------


def snap(distances, node_count=None):
    n = node_count if node_count is not None else len(distances)
    return MatrixSnapshot(iteration=1, node_count=n, distances=distances, timestamp=0.0)


def matrix_from_points(points):
    n = len(points)
    d = [[0.0] * n for _ in range(n)]
    for i in range(n):
        for j in range(n):
            d[i][j] = math.dist(points[i], points[j])
    return d


def pairwise_distances(coords):
    n = len(coords)
    return {
        (i, j): math.dist(coords[i], coords[j])
        for i in range(n)
        for j in range(i + 1, n)
    }


# ---------------------------------------------------------------------------
# compute_mds_positions — known geometry
# ---------------------------------------------------------------------------


def test_right_triangle_345_known_coords():
    # d12=300, d13=400, d23=500 -> right angle at node 1.
    # Gauge: N1=(0,0), N2 on +X => N2=(300,0), N3=(0,+/-400).
    distances = [
        [0, 300, 400],
        [300, 0, 500],
        [400, 500, 0],
    ]
    coords = compute_mds_positions(snap(distances))

    assert coords[0] == pytest.approx((0.0, 0.0), abs=1e-6)
    assert coords[1] == pytest.approx((300.0, 0.0), abs=1e-6)
    assert coords[2][0] == pytest.approx(0.0, abs=1e-6)
    assert abs(coords[2][1]) == pytest.approx(400.0, abs=1e-6)


def test_two_nodes_on_positive_x():
    coords = compute_mds_positions(snap([[0, 250], [250, 0]]))
    assert coords[0] == pytest.approx((0.0, 0.0), abs=1e-9)
    assert coords[1] == pytest.approx((250.0, 0.0), abs=1e-6)


def test_single_node_at_origin():
    assert compute_mds_positions(snap([[0]])) == [(0.0, 0.0)]


def test_empty_matrix():
    assert compute_mds_positions(snap([], node_count=0)) == []


def test_square_roundtrip_distances():
    points = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0), (0.0, 100.0)]
    original = pairwise_distances(points)

    coords = compute_mds_positions(snap(matrix_from_points(points)))
    recovered = pairwise_distances(coords)

    for pair, dist in original.items():
        assert recovered[pair] == pytest.approx(dist, abs=1e-6)


def test_collinear_nodes_collapse_to_x_axis():
    points = [(0.0, 0.0), (100.0, 0.0), (200.0, 0.0)]
    coords = compute_mds_positions(snap(matrix_from_points(points)))

    xs = [c[0] for c in coords]
    ys = [c[1] for c in coords]

    assert xs == pytest.approx([0.0, 100.0, 200.0], abs=1e-4)
    assert ys == pytest.approx([0.0, 0.0, 0.0], abs=1e-3)


def test_distances_reproduced_from_integer_cm_matrix():
    # Integer cm input, the way snapshots actually arrive off the wire.
    distances = [
        [0, 54, 64],
        [54, 0, 98],
        [64, 98, 0],
    ]
    coords = compute_mds_positions(snap(distances))
    recovered = pairwise_distances(coords)

    # 54-64-98 cm is a valid (near-degenerate) triangle; classical MDS must
    # reproduce it almost exactly.
    assert recovered[(0, 1)] == pytest.approx(54.0, abs=0.01)
    assert recovered[(0, 2)] == pytest.approx(64.0, abs=0.01)
    assert recovered[(1, 2)] == pytest.approx(98.0, abs=0.01)


# ---------------------------------------------------------------------------
# normalize_mds_positions — gauge constraints
# ---------------------------------------------------------------------------


def test_normalize_pins_gauge():
    coords = normalize_mds_positions([(50.0, 50.0), (150.0, 50.0), (50.0, 150.0)])

    assert coords[0] == (0.0, 0.0)
    assert coords[1][0] == pytest.approx(100.0, abs=1e-9)
    assert coords[1][1] == 0.0                      # forced exactly
    assert coords[2] == pytest.approx((0.0, 100.0), abs=1e-9)


def test_normalize_rotates_node2_onto_positive_x():
    # Node 2 placed at 135 degrees; after normalization it must sit at (+r, 0).
    r = 200.0
    n2 = (r * math.cos(math.radians(135)), r * math.sin(math.radians(135)))
    coords = normalize_mds_positions([(0.0, 0.0), n2])

    assert coords[1][0] == pytest.approx(r, abs=1e-9)
    assert coords[1][1] == 0.0


def test_normalize_empty():
    assert normalize_mds_positions([]) == []


# ---------------------------------------------------------------------------
# resolve_mds_reflection_continuity
# ---------------------------------------------------------------------------


def test_first_frame_convention_forces_y3_non_positive():
    state = MDSOrientationState()
    resolved = resolve_mds_reflection_continuity(
        [(0.0, 0.0), (300.0, 0.0), (0.0, 400.0)], state
    )
    assert resolved[2][1] == pytest.approx(-400.0)
    assert state.previous_positions == resolved


def test_first_frame_convention_keeps_negative_y3():
    state = MDSOrientationState()
    positions = [(0.0, 0.0), (300.0, 0.0), (0.0, -400.0)]
    resolved = resolve_mds_reflection_continuity(positions, state)
    assert resolved == positions


def test_first_frame_with_two_nodes_passes_through():
    state = MDSOrientationState()
    positions = [(0.0, 0.0), (250.0, 0.0)]
    resolved = resolve_mds_reflection_continuity(positions, state)
    assert resolved == positions
    assert state.previous_positions == positions


def test_reflected_frame_snaps_back_to_previous():
    state = MDSOrientationState()
    first = resolve_mds_reflection_continuity(
        [(0.0, 0.0), (300.0, 0.0), (10.0, -400.0)], state
    )

    # Same constellation arrives mirrored (eigenvector sign flip): continuity
    # must reflect it back to match the previous frame.
    mirrored = [(x, -y) for x, y in first]
    resolved = resolve_mds_reflection_continuity(mirrored, state)

    for got, prev in zip(resolved, first):
        assert got == pytest.approx(prev, abs=1e-9)


def test_unreflected_frame_kept_as_is():
    state = MDSOrientationState()
    first = resolve_mds_reflection_continuity(
        [(0.0, 0.0), (300.0, 0.0), (10.0, -400.0)], state
    )

    nudged = [(x + 1.0, y + 1.0) for x, y in first]
    resolved = resolve_mds_reflection_continuity(nudged, state)
    assert resolved == nudged
    assert state.previous_positions == nudged


def test_first_frame_alternative_convention(monkeypatch):
    # The config constant can flip the first-frame convention to y3 >= 0.
    monkeypatch.setattr("logger.mds.THIRD_NODE_Y_NON_POSITIVE", False)

    state = MDSOrientationState()
    resolved = resolve_mds_reflection_continuity(
        [(0.0, 0.0), (300.0, 0.0), (0.0, -400.0)], state
    )
    assert resolved[2][1] == pytest.approx(400.0)


def test_first_frame_empty_positions():
    state = MDSOrientationState()
    assert resolve_mds_reflection_continuity([], state) == []
    assert state.previous_positions == []


def test_node_count_change_resets_continuity():
    # Fix 8: a stored frame with a different node count is incomparable; the
    # state must reset instead of zip-truncating the error comparison.
    state = MDSOrientationState()
    resolve_mds_reflection_continuity(
        [(0.0, 0.0), (300.0, 0.0), (10.0, -400.0)], state
    )

    positions = [(0.0, 0.0), (100.0, 0.0)]
    resolved = resolve_mds_reflection_continuity(positions, state)

    assert resolved == positions
    assert state.previous_positions == positions


def test_node_count_growth_reapplies_first_frame_convention():
    # After a reset (2 -> 3 nodes) the next frame is a fresh first frame, so
    # the y3 <= 0 convention must apply again.
    state = MDSOrientationState()
    resolve_mds_reflection_continuity([(0.0, 0.0), (250.0, 0.0)], state)

    resolved = resolve_mds_reflection_continuity(
        [(0.0, 0.0), (300.0, 0.0), (0.0, 400.0)], state
    )
    assert resolved[2][1] == pytest.approx(-400.0)


# ---------------------------------------------------------------------------
# full chain: snapshot -> MDS -> continuity
# ---------------------------------------------------------------------------


def test_full_chain_triangle_first_frame():
    distances = [
        [0, 300, 400],
        [300, 0, 500],
        [400, 500, 0],
    ]
    state = MDSOrientationState()

    positions = compute_mds_positions(snap(distances))
    positions = resolve_mds_reflection_continuity(positions, state)

    assert positions[0] == pytest.approx((0.0, 0.0), abs=1e-6)
    assert positions[1] == pytest.approx((300.0, 0.0), abs=1e-6)
    assert positions[2] == pytest.approx((0.0, -400.0), abs=1e-6)
