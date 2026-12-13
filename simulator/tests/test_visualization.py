from __future__ import annotations

import numpy as np
import pytest

from simulator.visualization import make_draw_callback


def test_matplotlib_hides_failed_point_and_resets_its_trail(monkeypatch) -> None:
    matplotlib = pytest.importorskip("matplotlib")
    matplotlib.use("Agg", force=True)
    import matplotlib.pyplot as plt

    monkeypatch.setattr(plt, "pause", lambda _duration: None)
    callback = make_draw_callback(
        desired_points=np.asarray([[0.0, 0.0], [2.0, 0.0]], dtype=float),
        fps=1000,
    )

    callback(
        np.asarray([[0.0, 0.0], [2.0, 0.0]], dtype=float),
        0.0,
        np.asarray([True, True], dtype=bool),
    )
    callback(
        np.asarray([[0.5, 0.0], [3.0, 0.0]], dtype=float),
        0.0,
        np.asarray([True, False], dtype=bool),
    )

    axis = plt.gcf().axes[-1]
    assert len(axis.collections[0].get_offsets()) == 1
    assert [text.get_text() for text in axis.texts] == ["0"]

    callback(
        np.asarray([[1.0, 0.0], [4.0, 0.0]], dtype=float),
        0.0,
        np.asarray([True, True], dtype=bool),
    )
    axis = plt.gcf().axes[-1]
    trail_lengths = [len(line.get_xdata()) for line in axis.lines]
    assert trail_lengths == [3, 1]
    plt.close("all")
