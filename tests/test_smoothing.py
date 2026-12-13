"""Tests for logger.mds.smooth_positions and its pipeline wiring (fix 12)."""

from __future__ import annotations

import pytest

from logger.mds import MDSOrientationState, smooth_positions
from logger.parser import MatrixSnapshot
from logger.pipeline import SnapshotPipeline


def test_alpha_one_is_identity():
    state = MDSOrientationState()
    smooth_positions([(0.0, 0.0), (100.0, 0.0)], state, alpha=1.0)
    out = smooth_positions([(0.0, 0.0), (110.0, 0.0)], state, alpha=1.0)
    assert out == [(0.0, 0.0), (110.0, 0.0)]


def test_first_frame_initializes_accumulator():
    state = MDSOrientationState()
    positions = [(0.0, 0.0), (100.0, 50.0)]
    assert smooth_positions(positions, state, alpha=0.4) == positions
    assert state.smoothed == positions


def test_ema_math_on_second_frame():
    state = MDSOrientationState()
    smooth_positions([(0.0, 0.0), (100.0, 0.0)], state, alpha=0.4)
    out = smooth_positions([(0.0, 0.0), (200.0, 10.0)], state, alpha=0.4)

    # 0.4 * new + 0.6 * old
    assert out[1][0] == pytest.approx(0.4 * 200.0 + 0.6 * 100.0)
    assert out[1][1] == pytest.approx(0.4 * 10.0 + 0.6 * 0.0)


def test_node_count_change_resets_accumulator():
    state = MDSOrientationState()
    smooth_positions([(0.0, 0.0), (100.0, 0.0)], state, alpha=0.4)

    positions = [(0.0, 0.0), (100.0, 0.0), (50.0, 80.0)]
    assert smooth_positions(positions, state, alpha=0.4) == positions


def test_smoothing_separate_from_continuity_reference():
    # The continuity reference must stay raw so reflection decisions are not
    # influenced by display smoothing.
    state = MDSOrientationState()
    state.previous_positions = [(0.0, 0.0), (100.0, 0.0)]
    smooth_positions([(0.0, 0.0), (200.0, 0.0)], state, alpha=0.5)
    assert state.previous_positions == [(0.0, 0.0), (100.0, 0.0)]


# ---------------------------------------------------------------------------
# pipeline wiring
# ---------------------------------------------------------------------------


class NullFormatter:
    def on_matrix(self, snapshot):
        pass

    def on_raw_line(self, line):
        pass


def snap(d23, iteration):
    return MatrixSnapshot(
        iteration=iteration,
        node_count=3,
        distances=[
            [0, 300, 400],
            [300, 0, d23],
            [400, d23, 0],
        ],
        timestamp=1_700_000_000.0,
    )


def second_frame_positions(out_dir, smooth_alpha):
    out_dir.mkdir(parents=True, exist_ok=True)
    pipeline = SnapshotPipeline(
        distance_csv=out_dir / "dist.csv",
        mds_csv=out_dir / "mds.csv",
        formatter=NullFormatter(),
        smooth_alpha=smooth_alpha,
    )
    pipeline.process(snap(500, 1))
    pipeline.process(snap(520, 2))
    return (out_dir / "mds.csv").read_text()


def test_pipeline_smoothing_changes_displayed_positions(tmp_path):
    raw = second_frame_positions(tmp_path / "raw", smooth_alpha=None)
    smoothed = second_frame_positions(tmp_path / "ema", smooth_alpha=0.3)
    assert raw != smoothed


def test_pipeline_default_has_no_smoothing(tmp_path):
    default = second_frame_positions(tmp_path / "default", smooth_alpha=None)
    alpha_one = second_frame_positions(tmp_path / "one", smooth_alpha=1.0)
    assert default == alpha_one
