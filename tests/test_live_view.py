"""Tests for logger.live_view — pure helpers + headless (Agg) smoke test."""

from __future__ import annotations

import os
import time
from types import SimpleNamespace

import matplotlib
import pytest
from matplotlib.colors import to_rgba

matplotlib.use("Agg", force=True)   # must run before pyplot is first imported

from logger.live_view import SHORTCUT_HINT, LiveView, expand_limit, read_positions


def write_csv(path, rows):
    lines = ["node,x_cm,y_cm"] + [f"{n},{x:.6f},{y:.6f}" for n, x, y in rows]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def bump_mtime(path):
    t = path.stat().st_mtime + 2
    os.utime(path, (t, t))


# ---------------------------------------------------------------------------
# read_positions
# ---------------------------------------------------------------------------


def test_read_positions_valid(tmp_path):
    path = tmp_path / "mds.csv"
    write_csv(path, [(1, 0.0, 0.0), (2, 300.0, 0.0), (3, 0.0, -400.0)])

    assert read_positions(path) == [
        (1, 0.0, 0.0),
        (2, 300.0, 0.0),
        (3, 0.0, -400.0),
    ]


def test_read_positions_missing_file(tmp_path):
    assert read_positions(tmp_path / "nope.csv") is None


def test_read_positions_wrong_columns(tmp_path):
    path = tmp_path / "mds.csv"
    path.write_text("a,b\n1,2\n", encoding="utf-8")
    assert read_positions(path) is None


def test_read_positions_garbage_values(tmp_path):
    path = tmp_path / "mds.csv"
    path.write_text("node,x_cm,y_cm\nX,?,?\n", encoding="utf-8")
    assert read_positions(path) is None


def test_read_positions_header_only(tmp_path):
    path = tmp_path / "mds.csv"
    path.write_text("node,x_cm,y_cm\n", encoding="utf-8")
    assert read_positions(path) == []


# ---------------------------------------------------------------------------
# expand_limit
# ---------------------------------------------------------------------------


def test_expand_limit_keeps_current_when_inside():
    assert expand_limit(500.0, [100.0, -200.0], [50.0]) == 500.0


def test_expand_limit_grows_with_margin():
    assert expand_limit(500.0, [1000.0], [0.0]) == 1100.0  # 1000 * 1.1


def test_expand_limit_never_shrinks():
    assert expand_limit(2000.0, [10.0], [10.0]) == 2000.0


def test_expand_limit_empty_data():
    assert expand_limit(500.0, [], []) == 500.0


# ---------------------------------------------------------------------------
# LiveView smoke (headless)
# ---------------------------------------------------------------------------


def test_liveview_smoke_update_flip_and_stale(tmp_path):
    import matplotlib.pyplot as plt

    path = tmp_path / "mds.csv"
    write_csv(path, [(1, 0.0, 0.0), (2, 300.0, 0.0), (3, 0.0, -400.0)])

    view = LiveView(path)
    try:
        # First tick: data drawn, title carries the update stamp.
        view.tick()
        offsets = view.scatter.get_offsets()
        assert len(offsets) == 3
        assert list(offsets[2]) == [0.0, -400.0]
        assert "updated" in view.ax.get_title()
        assert len(view.labels) == 3

        # Axis expanded beyond the default +/-500 (margin on 400 stays inside,
        # so feed a far node and check expansion).
        write_csv(path, [(1, 0.0, 0.0), (2, 900.0, 0.0)])
        bump_mtime(path)
        view.tick()
        assert view.limit == pytest.approx(990.0)       # 900 * 1.1
        assert view.ax.get_xlim() == pytest.approx((-990.0, 990.0))

        # Space flip: same file, y negated on redraw.
        view.toggle_flip()
        view.tick()
        assert "[Y flipped]" in view.ax.get_title()

        # No file change + old last_update -> stale marking.
        view.last_update = time.monotonic() - 10.0
        view.tick()
        assert "STALE" in view.ax.get_title()

        # New data arrives -> recovers from stale.
        write_csv(path, [(1, 0.0, 0.0), (2, 300.0, 0.0)])
        bump_mtime(path)
        view.tick()
        assert "updated" in view.ax.get_title()
    finally:
        plt.close(view.fig)


def test_liveview_r_key_rotates_points_labels_and_title(tmp_path):
    import matplotlib.pyplot as plt

    path = tmp_path / "mds.csv"
    write_csv(path, [(1, 100.0, 200.0), (2, -300.0, 50.0)])

    view = LiveView(path)
    try:
        view.tick()
        original_xlim = view.ax.get_xlim()
        original_ylim = view.ax.get_ylim()
        original_xlabel = view.ax.get_xlabel()
        original_ylabel = view.ax.get_ylabel()

        expected_offsets = [
            [[-200.0, 100.0], [-50.0, -300.0]],
            [[-100.0, -200.0], [300.0, -50.0]],
            [[200.0, -100.0], [50.0, 300.0]],
            [[100.0, 200.0], [-300.0, 50.0]],
        ]
        expected_angles = [90, 180, 270, 0]

        for key, offsets, angle in zip(
            ["r", "R", "ר", "R"], expected_offsets, expected_angles
        ):
            view._on_key(SimpleNamespace(key=key))

            assert view.rotation_degrees == angle
            assert view.scatter.get_offsets().tolist() == offsets
            assert [list(label.xy) for label in view.labels] == offsets

            title = view.ax.get_title()
            if angle:
                assert f"[rotated {angle}\N{DEGREE SIGN}]" in title
            else:
                assert "[rotated" not in title

            assert view.ax.get_xlim() == original_xlim
            assert view.ax.get_ylim() == original_ylim
            assert view.ax.get_xlabel() == original_xlabel
            assert view.ax.get_ylabel() == original_ylabel
    finally:
        plt.close(view.fig)


def test_liveview_rotation_combines_with_flip_new_data_and_stale(tmp_path):
    import matplotlib.pyplot as plt

    path = tmp_path / "mds.csv"
    write_csv(path, [(1, 100.0, 200.0)])

    view = LiveView(path)
    try:
        view.tick()
        view.toggle_flip()
        view._on_key(SimpleNamespace(key="r"))

        # Flip first: (100, 200) -> (100, -200), then rotate: (200, 100).
        assert view.scatter.get_offsets().tolist() == [[200.0, 100.0]]
        assert "[Y flipped]" in view.ax.get_title()
        assert "[rotated 90\N{DEGREE SIGN}]" in view.ax.get_title()

        write_csv(path, [(1, -50.0, 300.0)])
        bump_mtime(path)
        view.tick()
        assert view.scatter.get_offsets().tolist() == [[300.0, -50.0]]

        view.last_update = time.monotonic() - 10.0
        view.tick()
        assert "STALE" in view.ax.get_title()
        assert "[rotated 90\N{DEGREE SIGN}]" in view.ax.get_title()
    finally:
        plt.close(view.fig)


@pytest.mark.parametrize(
    ("key", "expected_offsets", "expected_note"),
    [
        ("r", [[-200.0, 100.0]], "[rotated 90\N{DEGREE SIGN}]"),
        (" ", [[100.0, -200.0]], "[Y flipped]"),
    ],
)
def test_liveview_key_redraw_preserves_stale_state(
    tmp_path, key, expected_offsets, expected_note
):
    import matplotlib.pyplot as plt

    path = tmp_path / "mds.csv"
    write_csv(path, [(1, 100.0, 200.0)])

    view = LiveView(path)
    try:
        view.tick()
        view.last_update = time.monotonic() - 10.0
        view.tick()
        last_update = view.last_update
        last_stamp = view.last_stamp

        view._on_key(SimpleNamespace(key=key))

        assert view.scatter.get_offsets().tolist() == expected_offsets
        assert view.last_update == last_update
        assert view.last_stamp == last_stamp
        assert "STALE" in view.ax.get_title()
        assert expected_note in view.ax.get_title()
        assert view.scatter.get_facecolors()[0] == pytest.approx(to_rgba("lightgray"))
    finally:
        plt.close(view.fig)


def test_liveview_key_redraw_preserves_fresh_timestamp(tmp_path):
    import matplotlib.pyplot as plt

    path = tmp_path / "mds.csv"
    write_csv(path, [(1, 100.0, 200.0)])

    view = LiveView(path)
    try:
        view.tick()
        last_update = view.last_update
        last_stamp = view.last_stamp

        view._on_key(SimpleNamespace(key=" "))

        assert view.scatter.get_offsets().tolist() == [[100.0, -200.0]]
        assert view.last_update == last_update
        assert view.last_stamp == last_stamp
        assert "updated" in view.ax.get_title()
        assert view.scatter.get_facecolors()[0] == pytest.approx(to_rgba("tab:blue"))
    finally:
        plt.close(view.fig)


def test_liveview_failed_forced_redraw_retries_without_file_change(
    tmp_path, monkeypatch
):
    import matplotlib.pyplot as plt

    path = tmp_path / "mds.csv"
    write_csv(path, [(1, 100.0, 200.0)])

    view = LiveView(path)
    try:
        view.tick()
        with monkeypatch.context() as patch:
            patch.setattr("logger.live_view.read_positions", lambda _: None)
            view._on_key(SimpleNamespace(key="r"))

        assert view._dirty is True
        assert view.scatter.get_offsets().tolist() == [[100.0, 200.0]]

        view.tick()

        assert view._dirty is False
        assert view.scatter.get_offsets().tolist() == [[-200.0, 100.0]]
    finally:
        plt.close(view.fig)


def test_liveview_shortcut_footer_persists_across_view_states(tmp_path):
    import matplotlib.pyplot as plt

    path = tmp_path / "mds.csv"
    write_csv(path, [(1, 100.0, 200.0)])

    view = LiveView(path)
    try:
        footer = view.shortcut_hint
        assert footer.get_text() == SHORTCUT_HINT
        assert footer in view.fig.texts

        view.tick()
        view._on_key(SimpleNamespace(key="r"))
        view.toggle_flip()
        view.tick()
        view.last_update = time.monotonic() - 10.0
        view.tick()

        assert "STALE" in view.ax.get_title()
        assert view.shortcut_hint is footer
        assert footer.get_text() == SHORTCUT_HINT
        assert footer in view.fig.texts
    finally:
        plt.close(view.fig)


def test_liveview_ignores_missing_and_malformed_file(tmp_path):
    import matplotlib.pyplot as plt

    path = tmp_path / "mds.csv"
    view = LiveView(path)
    try:
        view.tick()                                     # missing file: no-op
        assert view.last_update is None

        path.write_text("garbage,without,columns\n1,2,3\n", encoding="utf-8")
        view.tick()                                     # malformed: no-op
        assert view.last_update is None
        assert len(view.scatter.get_offsets()) == 0
    finally:
        plt.close(view.fig)
