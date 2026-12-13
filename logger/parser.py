"""Leader matrix protocol parser.

Canonical wire-protocol contract: ``uart_protocol/UART_PROTOCOL.md`` (single source
of truth shared by firmware, this logger, and the Android client).

Wire protocol (firmware-side, do not change):

    BEGIN_MATRIX,<N>
    D,<a>,<b>,<cm>           # one per measured pair (1-indexed a,b)
    ...
    END_MATRIX

The parser is line-driven and stateful.  It builds an NxN symmetric matrix
(`distances[a-1][b-1] = distances[b-1][a-1] = cm`) and on END_MATRIX hands a
typed MatrixSnapshot to the callback.

A snapshot's `timestamp` is wall-clock seconds (`time.time()`).
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Callable, List, Optional


@dataclass
class MatrixSnapshot:
    iteration: int
    node_count: int
    distances: List[List[int]]
    timestamp: float


@dataclass
class PartialMatrixSnapshot:
    node_count: int
    distances: List[List[int]]
    timestamp: float


class MatrixSnapshotStore:
    """Thread-safe single-slot store for the most recent matrix snapshot."""

    def __init__(self):
        self._lock = threading.Lock()
        self._snapshot: Optional[MatrixSnapshot] = None

    def update(self, snapshot: MatrixSnapshot):
        with self._lock:
            self._snapshot = snapshot

    def get(self) -> Optional[MatrixSnapshot]:
        with self._lock:
            return self._snapshot


class LeaderMatrixParser:
    """Consume firmware lines and emit a MatrixSnapshot on each END_MATRIX."""

    def __init__(
        self,
        on_matrix_ready: Optional[Callable[[MatrixSnapshot], None]] = None,
        on_partial_matrix_ready: Optional[Callable[[PartialMatrixSnapshot], None]] = None,
    ):
        self._on_matrix_ready = on_matrix_ready
        self._on_partial_matrix_ready = on_partial_matrix_ready
        self.last_snapshot: Optional[MatrixSnapshot] = None
        self.last_partial_snapshot: Optional[PartialMatrixSnapshot] = None
        self._matrix_iteration = 0
        self._reset()

    def _reset(self):
        self._in_matrix = False
        self._block_kind: Optional[str] = None
        self._node_count = 0
        self._distances: Optional[List[List[int]]] = None

    def feed(self, line: str):
        line = line.strip()
        if not line:
            return

        if line.startswith("BEGIN_MATRIX"):
            self._begin_matrix(line, block_kind="complete")
            return

        if line.startswith("BEGIN_PARTIAL_MATRIX"):
            self._begin_matrix(line, block_kind="partial")
            return

        if not self._in_matrix:
            return

        if line.startswith("END_MATRIX"):
            self._end_matrix(end_kind="complete")
            return

        if line.startswith("END_PARTIAL_MATRIX"):
            self._end_matrix(end_kind="partial")
            return

        if line.startswith("D,"):
            self._handle_distance(line)
            return

    def _begin_matrix(self, line: str, block_kind: str):
        parts = line.split(",")
        if len(parts) != 2:
            self._reset()
            return

        try:
            node_count = int(parts[1])
        except ValueError:
            self._reset()
            return

        if node_count <= 0:
            self._reset()
            return

        self._in_matrix = True
        self._block_kind = block_kind
        self._node_count = node_count
        self._distances = [[0] * node_count for _ in range(node_count)]

    def _handle_distance(self, line: str):
        parts = line.split(",")
        if len(parts) != 4 or self._distances is None:
            return

        try:
            node_a = int(parts[1])
            node_b = int(parts[2])
            dist_cm = int(parts[3])
        except ValueError:
            return

        if not (1 <= node_a <= self._node_count and 1 <= node_b <= self._node_count):
            return

        if node_a == node_b:
            return  # never emitted by firmware; protects the zero diagonal

        a = node_a - 1
        b = node_b - 1
        self._distances[a][b] = dist_cm
        self._distances[b][a] = dist_cm

    def _end_matrix(self, end_kind: str):
        if (not self._in_matrix or self._distances is None
                or self._block_kind != end_kind):
            self._reset()
            return

        if end_kind == "complete":
            self._matrix_iteration += 1

            snapshot = MatrixSnapshot(
                iteration=self._matrix_iteration,
                node_count=self._node_count,
                distances=self._distances,
                timestamp=time.time(),
            )

            self.last_snapshot = snapshot
            callback = self._on_matrix_ready
        else:
            snapshot = PartialMatrixSnapshot(
                node_count=self._node_count,
                distances=self._distances,
                timestamp=time.time(),
            )

            self.last_partial_snapshot = snapshot
            callback = self._on_partial_matrix_ready

        # Reset before invoking user code.  A callback failure must not leave
        # the parser stuck inside the completed block.
        self._reset()

        if callback is not None:
            callback(snapshot)


def validate_matrix_snapshot(snapshot: MatrixSnapshot) -> List[str]:
    """Return human-readable warnings for sanity-check anomalies.

    Bug fix vs. original: report each off-diagonal anomaly only ONCE, against
    the canonical (a < b) ordering.  Previously every condition was emitted
    twice (a,b and b,a) because of the symmetric loop, doubling warning spam.
    """
    warnings: List[str] = []
    n = snapshot.node_count
    d = snapshot.distances

    if len(d) != n:
        return [f"matrix row count mismatch: expected {n}, got {len(d)}"]

    for r, row in enumerate(d):
        if len(row) != n:
            warnings.append(f"row {r + 1} length mismatch: expected {n}, got {len(row)}")
            continue

        if row[r] != 0:
            warnings.append(f"d_{r + 1}_{r + 1} should be 0, got {row[r]}")

        for c in range(r + 1, n):
            value = row[c]

            if value < 0:
                warnings.append(f"d_{r + 1}_{c + 1} is negative: {value}")

            if value == 0:
                warnings.append(f"d_{r + 1}_{c + 1} is missing or zero")

            if d[c][r] != value:
                warnings.append(
                    f"matrix is not symmetric at {r + 1},{c + 1}: "
                    f"{value} != {d[c][r]}"
                )

    return warnings
