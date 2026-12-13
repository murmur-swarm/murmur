"""Golden replay: CSV pipeline output must match tests/golden/ byte-for-byte.

This is the guard for the Phase-4 pipeline extraction: the same fixture with
a frozen clock, pushed through the production snapshot handler, must keep
producing identical distance/MDS CSVs.  Regenerate goldens only on an
intentional format change (python tests/make_golden.py).
"""

from __future__ import annotations

from tests.make_golden import GOLDEN_DIR, replay_fixture_to


def test_csv_outputs_match_golden(tmp_path):
    dist_csv = tmp_path / "distance_matrices.csv"
    mds_csv = tmp_path / "mds_positions.csv"

    replay_fixture_to(dist_csv, mds_csv)

    assert dist_csv.read_text(encoding="utf-8") == \
        (GOLDEN_DIR / "distance_matrices.csv").read_text(encoding="utf-8")
    assert mds_csv.read_text(encoding="utf-8") == \
        (GOLDEN_DIR / "mds_positions.csv").read_text(encoding="utf-8")
