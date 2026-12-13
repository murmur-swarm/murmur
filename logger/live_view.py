"""Live MDS position viewer (matplotlib).

Replaces the legacy MATLAB watcher (watch_mds_positions.m, kept in the repo
for manual use) as the default display:

  - the CSV path arrives as an argument instead of being hardcoded, so any
    --session works;
  - liveness is the viewer process itself — no heartbeat lock file;
  - staleness is visible: markers gray out and the title says STALE when no
    update arrives for a few seconds, so a frozen picture is never mistaken
    for a live one;
  - axis limits expand (never shrink) so distant nodes don't silently leave
    the fixed +/-5 m window the MATLAB script had.

Run standalone:
    python -m logger.live_view logs/full_mesh_mds_positions.csv

Keys:
  - Space toggles the Y flip (same convention as the MATLAB watcher).
  - R (or ר with a Hebrew keyboard layout) rotates the displayed points
    90 degrees counterclockwise.
"""

from __future__ import annotations

import argparse
import csv
import time
from datetime import datetime
from pathlib import Path
from typing import List, Optional, Tuple

POLL_MS = 200          # CSV poll period — same cadence as the MATLAB watcher
STALE_AFTER_S = 3.0    # gray the display when no update arrives for this long
AXIS_MIN_CM = 500.0    # initial +/- axis span; expand-only beyond it
EXPAND_MARGIN = 1.1
SHORTCUT_HINT = "R – rotate 90°   Space – mirror Y"

NodeRow = Tuple[int, float, float]


def read_positions(path: Path) -> Optional[List[NodeRow]]:
    """Parse the positions CSV into [(node, x_cm, y_cm), ...].

    Returns None while the file is unreadable or malformed — including the
    brief window where the logger's atomic replace swaps the file out — so
    the caller just retries on the next poll.
    """
    try:
        with path.open(newline="", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        return [(int(r["node"]), float(r["x_cm"]), float(r["y_cm"])) for r in rows]
    except (OSError, ValueError, KeyError, TypeError):
        return None


def expand_limit(current: float, xs, ys, margin: float = EXPAND_MARGIN) -> float:
    """Expand-only square axis limit so distant nodes never silently vanish."""
    values = [abs(v) * margin for v in list(xs) + list(ys)]
    return max([current] + values)


class LiveView:
    """Polls the positions CSV and redraws a single matplotlib figure.

    The poll body lives in ``tick`` so tests can drive it headless (Agg
    backend) without the GUI timer.
    """

    def __init__(self, csv_path: Path):
        import matplotlib.pyplot as plt  # deferred so tests pick the backend first

        self._plt = plt
        self.csv_path = csv_path
        self.flip_y = False
        self.rotation_degrees = 0
        self.limit = AXIS_MIN_CM
        self.last_mtime: float = -1.0
        self.last_update: Optional[float] = None   # time.monotonic()
        self.last_stamp = "-"
        self._dirty = False

        self.fig, self.ax = plt.subplots(num="MDS Positions")
        self.fig.subplots_adjust(bottom=0.15)
        self.shortcut_hint = self.fig.text(
            0.5,
            0.025,
            SHORTCUT_HINT,
            ha="center",
            va="bottom",
        )
        self.ax.set_xlabel("X [cm]")
        self.ax.set_ylabel("Y [cm]")
        self.ax.grid(True)
        self.ax.set_aspect("equal")
        self.ax.set_xlim(-self.limit, self.limit)
        self.ax.set_ylim(-self.limit, self.limit)
        self.ax.set_title("MDS node positions - waiting for data")

        self.scatter = self.ax.scatter([], [], s=80, color="tab:blue")
        self.labels: list = []

        self.fig.canvas.mpl_connect("key_press_event", self._on_key)

    def _on_key(self, event):
        if event.key == " ":
            self.toggle_flip()
            self.tick()
        elif isinstance(event.key, str) and event.key.lower() in ("r", "ר"):
            self.rotate_counterclockwise()
            self.tick()

    def toggle_flip(self):
        self.flip_y = not self.flip_y
        self._dirty = True

    def rotate_counterclockwise(self):
        self.rotation_degrees = (self.rotation_degrees + 90) % 360
        self._dirty = True

    def _title_notes(self) -> str:
        notes = []
        if self.flip_y:
            notes.append("Y flipped")
        if self.rotation_degrees:
            notes.append(f"rotated {self.rotation_degrees}\N{DEGREE SIGN}")
        return "".join(f"   [{note}]" for note in notes)

    def tick(self):
        try:
            mtime = self.csv_path.stat().st_mtime
        except OSError:
            return                  # file not created yet

        data_changed = mtime != self.last_mtime
        if not data_changed and not self._dirty:
            self._maybe_mark_stale()
            return

        positions = read_positions(self.csv_path)
        if not positions:
            return                  # mid-replace or empty; retry next poll

        self._dirty = False
        self.last_mtime = mtime
        if data_changed:
            self.last_update = time.monotonic()
            self.last_stamp = datetime.now().strftime("%H:%M:%S")

        xs = [x for _, x, _ in positions]
        ys = [(-y if self.flip_y else y) for _, _, y in positions]

        for _ in range(self.rotation_degrees // 90):
            xs, ys = [-y for y in ys], list(xs)

        self.scatter.set_offsets(list(zip(xs, ys)))
        self.scatter.set_color("tab:blue")

        for label in self.labels:
            label.remove()
        self.labels = [
            self.ax.annotate(f"N{node}", (x, y),
                             xytext=(4, 4), textcoords="offset points")
            for (node, _, _), x, y in zip(positions, xs, ys)
        ]

        new_limit = expand_limit(self.limit, xs, ys)
        if new_limit > self.limit:
            self.limit = new_limit
            self.ax.set_xlim(-new_limit, new_limit)
            self.ax.set_ylim(-new_limit, new_limit)

        self.ax.set_title(
            f"MDS node positions - updated {self.last_stamp}{self._title_notes()}"
        )
        self.fig.canvas.draw_idle()
        self._maybe_mark_stale()

    def _maybe_mark_stale(self):
        if self.last_update is None:
            return
        if time.monotonic() - self.last_update <= STALE_AFTER_S:
            return

        self.scatter.set_color("lightgray")
        self.ax.set_title(
            f"MDS node positions - STALE (last {self.last_stamp})"
            f"{self._title_notes()}"
        )
        self.fig.canvas.draw_idle()

    def run(self):
        timer = self.fig.canvas.new_timer(interval=POLL_MS)
        timer.add_callback(self.tick)
        timer.start()
        self._plt.show()


def main(argv=None):
    ap = argparse.ArgumentParser(description="Live MDS position viewer")
    ap.add_argument("csv", type=Path, help="path to {session}_mds_positions.csv")
    args = ap.parse_args(argv)
    LiveView(args.csv).run()


if __name__ == "__main__":
    main()
