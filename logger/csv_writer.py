"""Canonical CSV outputs.

Both formats are unchanged from the original BX_test_logger.py:
  - distance_matrices.csv  : appended, one row per matrix snapshot
  - mds_positions.csv      : atomic full rewrite per snapshot
Downstream consumers (MATLAB plotter, analysis notebooks) depend on these.
"""

from __future__ import annotations

import csv
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Sequence, Tuple

from .parser import MatrixSnapshot


def write_distance_matrix_csv(snapshot: MatrixSnapshot, path: Path):
    header = ["iteration", "timestamp_iso", "node_count"]

    for r in range(snapshot.node_count):
        for c in range(snapshot.node_count):
            header.append(f"d_{r + 1}_{c + 1}_cm")

    # Format in UTC so the CSV is machine-independent (issue #47). Strip the
    # tzinfo afterwards to keep the exact naive-ISO column format consumers
    # (MATLAB plotter, notebooks) already parse — only the value is now UTC.
    timestamp_iso = (
        datetime.fromtimestamp(snapshot.timestamp, tz=timezone.utc)
        .replace(tzinfo=None)
        .isoformat(timespec="milliseconds")
    )

    row = [snapshot.iteration, timestamp_iso, snapshot.node_count]

    for r in range(snapshot.node_count):
        for c in range(snapshot.node_count):
            row.append(snapshot.distances[r][c])

    write_header = not path.exists() or path.stat().st_size == 0

    with path.open("a", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        if write_header:
            writer.writerow(header)
        writer.writerow(row)


def write_mds_positions_csv(positions: Sequence[Tuple[float, float]], path: Path):
    tmp_path = path.with_suffix(".tmp")

    with tmp_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["node", "x_cm", "y_cm"])

        for i, (x, y) in enumerate(positions, start=1):
            writer.writerow([i, f"{x:.6f}", f"{y:.6f}"])

    # Retry the replace a few times on Windows: a reader may briefly hold the
    # file open (the live position viewer polls it at ~5 Hz).
    for _ in range(10):
        try:
            tmp_path.replace(path)
            break
        except PermissionError:
            time.sleep(0.05)
    else:
        print(f"[MDS] failed to replace {path} (file locked)")
