"""Snapshot processing pipeline, decoupled from the serial reader thread.

The serial reader must never wait on disk, numpy or a GUI launcher: at
460800 baud a ~125 ms stall (e.g. the MDS CSV replace retrying against a
reader that holds the file) risks overflowing the OS serial buffer and
silently corrupting a matrix mid-line.  So the reader only enqueues
snapshots; a dedicated consumer thread runs the heavy chain:

    formatter -> raw distance CSV -> outlier gate -> MDS -> positions CSV

Overload is handled by dropping whole display frames EXPLICITLY (with a
console message) instead of losing serial bytes silently.

The raw distance CSV is always written BEFORE the outlier gate runs, so the
numeric source of truth is never patched.
"""

from __future__ import annotations

import queue
import threading
from pathlib import Path
from typing import Callable, Optional

from .csv_writer import write_distance_matrix_csv, write_mds_positions_csv
from .mds import (
    MDSOrientationState,
    compute_mds_positions,
    patch_outliers,
    resolve_mds_reflection_continuity,
    smooth_positions,
)
from .parser import MatrixSnapshot, MatrixSnapshotStore

# Display frames waiting for the consumer; ~6 s of backlog at the 1.3 Hz
# cycle rate, far beyond any realistic stall.
MATRIX_QUEUE_SIZE = 8


class SnapshotPipeline:
    """Owns the per-snapshot processing chain and its state.

    Construct once in the CLI (or a test) with the session outputs, then call
    ``process`` for every MatrixSnapshot — normally from the consumer thread.
    """

    def __init__(
        self,
        *,
        distance_csv: Path,
        mds_csv: Path,
        formatter,
        store: Optional[MatrixSnapshotStore] = None,
        mds_state: Optional[MDSOrientationState] = None,
        enable_mds: bool = True,
        verbose: bool = False,
        outlier_cm: Optional[int] = None,
        smooth_alpha: Optional[float] = None,
        on_mds_written: Optional[Callable[[], None]] = None,
    ):
        self.distance_csv = distance_csv
        self.mds_csv = mds_csv
        self.formatter = formatter
        self.store = store if store is not None else MatrixSnapshotStore()
        self.mds_state = mds_state if mds_state is not None else MDSOrientationState()
        self.enable_mds = enable_mds
        self.verbose = verbose
        self.outlier_cm = outlier_cm
        self.smooth_alpha = smooth_alpha
        self.on_mds_written = on_mds_written

    def process(self, snapshot: MatrixSnapshot):
        prev = self.store.get()
        self.store.update(snapshot)
        self.formatter.on_matrix(snapshot)

        try:
            write_distance_matrix_csv(snapshot, self.distance_csv)
        except Exception as e:
            print(f"[MATRIX] failed to write distance CSV: {e}")

        if not self.enable_mds:
            return

        if (self.outlier_cm is not None
                and not patch_outliers(snapshot, prev, self.outlier_cm)):
            print(f"[MDS] outlier > {self.outlier_cm}cm with no previous value; "
                  f"frame skipped")
            return

        try:
            positions = compute_mds_positions(snapshot)
            positions = resolve_mds_reflection_continuity(positions, self.mds_state)
        except Exception as e:
            print(f"[MDS] failed to compute positions: {e}")
            return

        if self.smooth_alpha is not None:
            positions = smooth_positions(positions, self.mds_state, self.smooth_alpha)

        if self.verbose:
            pos_line = "POS: " + " ".join(
                f"N{i}=({x:.1f},{y:.1f})"
                for i, (x, y) in enumerate(positions, start=1)
            )
            self.formatter.on_raw_line(pos_line)

        try:
            write_mds_positions_csv(positions, self.mds_csv)
        except Exception as e:
            print(f"[MDS] failed to write CSV: {e}")

        if self.on_mds_written is not None:
            self.on_mds_written()


def enqueue_snapshot(matrix_q: "queue.Queue[MatrixSnapshot]", snapshot: MatrixSnapshot):
    """Reader-thread side: hand a snapshot to the consumer without blocking."""
    try:
        matrix_q.put_nowait(snapshot)
    except queue.Full:
        print("[MATRIX] consumer lagging; dropped one display frame")


def matrix_consumer_loop(
    matrix_q: "queue.Queue[MatrixSnapshot]",
    stop_event: threading.Event,
    process_one: Callable[[MatrixSnapshot], None],
):
    """Drain snapshots until stop is requested AND the queue is empty.

    The drain-after-stop guarantee means the final matrix of a session (the
    firmware's response to the shutdown 't0') is still processed.
    """
    while not (stop_event.is_set() and matrix_q.empty()):
        try:
            snapshot = matrix_q.get(timeout=0.2)
        except queue.Empty:
            continue

        try:
            process_one(snapshot)
        except Exception as e:
            print(f"[MATRIX] processing failed: {e}")
