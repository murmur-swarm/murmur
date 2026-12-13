from __future__ import annotations

from pathlib import Path

import pytest

from logger.parser import MatrixSnapshot
from logger.protocol_metrics import compute_protocol_metrics, read_distance_matrix_csv

GOLDEN_CSV = Path(__file__).resolve().parent / "golden" / "distance_matrices.csv"


def _snap(t: float, d12: int, d13: int, d23: int) -> MatrixSnapshot:
    m = [[0, d12, d13], [d12, 0, d23], [d13, d23, 0]]
    return MatrixSnapshot(iteration=int(t * 10), node_count=3, distances=m, timestamp=t)


def test_definitions_on_a_hand_made_session():
    # 4 cycles at 10 Hz; pair 1-2 lost once, pair 2-3 lost twice.
    snaps = [
        _snap(0.0, 50, 60, 70),
        _snap(0.1, 0, 60, 70),
        _snap(0.2, 50, 60, 0),
        _snap(0.3, 50, 60, 0),
    ]
    m = compute_protocol_metrics(snaps, nominal_cycle_s=0.08)

    assert m.cycles == 4
    assert m.observed_duration_s == pytest.approx(0.4)
    assert m.cycle_rate_hz == pytest.approx(10.0)
    assert m.ranging_ratio == pytest.approx(9 / 12)
    assert m.complete_cycle_fraction == pytest.approx(1 / 4)
    assert m.cycle_delivery_ratio == pytest.approx(4 / 5)   # one cycle never exported
    assert m.pairs["1-2"].ranging_ratio == pytest.approx(3 / 4)
    assert m.pairs["2-3"].update_rate_hz == pytest.approx(2 / 0.4)


def test_reads_logger_csv():
    snaps = read_distance_matrix_csv(GOLDEN_CSV)
    m = compute_protocol_metrics(snaps, nominal_cycle_s=0.1)
    assert m.node_count == 3
    assert m.cycles == len(snaps) > 0
    assert 0.0 < m.ranging_ratio <= 1.0
    assert all(0.0 <= p.ranging_ratio <= 1.0 for p in m.pairs.values())


def test_rejects_mixed_node_counts():
    other = MatrixSnapshot(iteration=9, node_count=2, distances=[[0, 1], [1, 0]], timestamp=1.0)
    with pytest.raises(ValueError):
        compute_protocol_metrics([_snap(0.0, 1, 1, 1), other])
