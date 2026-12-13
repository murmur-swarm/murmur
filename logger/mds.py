"""Classical MDS from a symmetric distance matrix + reflection continuity.

Unchanged behavior from the original BX_test_logger.py; only relocated.
"""

from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

from .parser import MatrixSnapshot


# By convention node 3's y must be non-positive on the first frame.
THIRD_NODE_Y_NON_POSITIVE = True


class MDSOrientationState:
    """Tracks the previous frame's coordinates for reflection continuity."""

    def __init__(self):
        self.previous_positions: Optional[List[Tuple[float, float]]] = None
        # Display-only EMA accumulator (smooth_positions); separate from the
        # continuity reference so smoothing never feeds back into reflection
        # decisions.
        self.smoothed: Optional[List[Tuple[float, float]]] = None


def compute_mds_positions(snapshot: MatrixSnapshot) -> List[Tuple[float, float]]:
    import numpy as np

    n = snapshot.node_count

    if n <= 0:
        return []

    if n == 1:
        return [(0.0, 0.0)]

    d = np.array(snapshot.distances, dtype=float)

    # Classical MDS expects distances. The values are already in cm.
    d2 = d ** 2

    j = np.eye(n) - np.ones((n, n)) / n
    b = -0.5 * j @ d2 @ j

    eigenvalues, eigenvectors = np.linalg.eigh(b)

    order = np.argsort(eigenvalues)[::-1]
    eigenvalues = eigenvalues[order]
    eigenvectors = eigenvectors[:, order]

    coords = np.zeros((n, 2), dtype=float)

    dims = min(2, n)
    for i in range(dims):
        if eigenvalues[i] > 0:
            coords[:, i] = eigenvectors[:, i] * math.sqrt(eigenvalues[i])

    return normalize_mds_positions(coords)


def normalize_mds_positions(coords) -> List[Tuple[float, float]]:
    import numpy as np

    coords = np.array(coords, dtype=float, copy=True)
    n = coords.shape[0]

    if n == 0:
        return []

    # Constraint 1: Node 1 is at the origin.
    coords -= coords[0]

    if n >= 2:
        # Constraint 2: Node 2 is on the positive X axis.
        x2, y2 = coords[1]
        angle = math.atan2(y2, x2)

        cos_a = math.cos(-angle)
        sin_a = math.sin(-angle)

        rot = np.array([
            [cos_a, -sin_a],
            [sin_a,  cos_a],
        ])

        coords = coords @ rot.T

        coords[1, 1] = 0.0

    coords[np.abs(coords) < 1e-9] = 0.0

    return [(float(x), float(y)) for x, y in coords]


def smooth_positions(
    positions: Sequence[Tuple[float, float]],
    state: MDSOrientationState,
    alpha: float,
) -> List[Tuple[float, float]]:
    """Display-only EMA over node positions (review fix 12).

    alpha=1 follows the input exactly; lower alpha = smoother and laggier.
    The accumulator resets when the node count changes.  Apply AFTER
    reflection continuity so smoothing never feeds back into orientation
    decisions, and only to the positions CSV — the distance CSV stays raw.
    """
    if state.smoothed is None or len(state.smoothed) != len(positions):
        state.smoothed = list(positions)
    else:
        state.smoothed = [
            (alpha * x + (1.0 - alpha) * sx, alpha * y + (1.0 - alpha) * sy)
            for (x, y), (sx, sy) in zip(positions, state.smoothed)
        ]

    return list(state.smoothed)


def patch_outliers(
    snapshot: MatrixSnapshot,
    prev: Optional[MatrixSnapshot],
    max_cm: int,
) -> bool:
    """Replace pair distances above ``max_cm`` with the previous snapshot's value.

    Protects the MDS solve: classical MDS squares the distances, so a single
    wrapped/garbage value (e.g. a negative DS-TWR estimate cast to uint16 on
    the wire, ~65000 cm) collapses the whole constellation for the frame.

    Mutates ``snapshot`` in place — call only AFTER the raw distance CSV has
    been written, so the numeric source of truth stays unpatched.  Returns
    False when some outlier cannot be patched (no previous frame, node count
    changed, or the previous value is itself an outlier); the caller should
    then skip the MDS update and keep showing the last good positions.  Pairs
    patched before such an early return keep their patched values, which only
    improves the next frame's chances.
    """
    n = snapshot.node_count

    for r in range(n):
        for c in range(r + 1, n):
            if snapshot.distances[r][c] <= max_cm:
                continue

            if (prev is None
                    or prev.node_count != n
                    or prev.distances[r][c] > max_cm):
                return False

            snapshot.distances[r][c] = prev.distances[r][c]
            snapshot.distances[c][r] = prev.distances[c][r]

    return True


def resolve_mds_reflection_continuity(
    positions: Sequence[Tuple[float, float]],
    state: MDSOrientationState,
) -> List[Tuple[float, float]]:
    # A node-count change (reflash / future join-leave) makes the stored frame
    # incomparable — zip() below would silently truncate. Restart continuity.
    if (state.previous_positions is not None
            and len(state.previous_positions) != len(positions)):
        state.previous_positions = None

    if state.previous_positions is None:
        if len(positions) >= 3:
            y3 = positions[2][1]

            if THIRD_NODE_Y_NON_POSITIVE:
                if y3 > 0:
                    positions = [(x, -y) for x, y in positions]
            else:
                if y3 < 0:
                    positions = [(x, -y) for x, y in positions]

        positions = list(positions)
        state.previous_positions = positions
        return positions

    reflected = [(x, -y) for x, y in positions]

    def squared_error(a, b):
        return sum(
            (x1 - x2) ** 2 + (y1 - y2) ** 2
            for (x1, y1), (x2, y2) in zip(a, b)
        )

    normal_error = squared_error(positions, state.previous_positions)
    reflected_error = squared_error(reflected, state.previous_positions)

    if reflected_error < normal_error:
        positions = reflected

    positions = list(positions)
    state.previous_positions = positions
    return positions
