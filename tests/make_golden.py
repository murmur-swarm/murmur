"""Golden-file generator for the CSV pipeline.

Replays tests/fixtures/sample_raw.txt through the PRODUCTION snapshot handler
(BX_test_logger.on_matrix_ready) with a frozen timestamp, capturing the two
canonical CSV outputs into tests/golden/.  test_golden_replay.py then asserts
byte-for-byte equality on every run — this is the safety net for the Phase-4
pipeline extraction.

Regenerate ONLY when the CSV output format changes intentionally:

    python tests/make_golden.py
"""

from __future__ import annotations

import io
import sys
from pathlib import Path

TESTS_DIR = Path(__file__).resolve().parent
ROOT = TESTS_DIR.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

FIXTURE = TESTS_DIR / "fixtures" / "sample_raw.txt"
GOLDEN_DIR = TESTS_DIR / "golden"

# Frozen wall-clock so the timestamp_iso CSV column is deterministic and the
# golden comparison can be byte-for-byte (same machine / timezone).
FROZEN_TS = 1_700_000_000.0


def replay_fixture_to(dist_csv: Path, mds_csv: Path):
    """Feed the fixture through the production snapshot pipeline into the CSVs.

    Originally captured through the pre-refactor BX_test_logger.on_matrix_ready;
    now runs SnapshotPipeline.process — the goldens themselves were NOT
    regenerated, which is exactly what proves the extraction is faithful.
    """
    from logger.format import VerboseFormatter
    from logger.parser import LeaderMatrixParser
    from logger.pipeline import SnapshotPipeline
    from logger.sink import LogSink

    sink = LogSink(log_file=io.StringIO(), console=io.StringIO())
    pipeline = SnapshotPipeline(
        distance_csv=dist_csv,
        mds_csv=mds_csv,
        formatter=VerboseFormatter(sink),
        enable_mds=True,
        verbose=False,
        outlier_cm=None,
    )

    def on_matrix(snapshot):
        snapshot.timestamp = FROZEN_TS
        pipeline.process(snapshot)

    parser = LeaderMatrixParser(on_matrix)
    for line in FIXTURE.read_text(encoding="utf-8").splitlines():
        parser.feed(line)


def main():
    GOLDEN_DIR.mkdir(exist_ok=True)
    dist_csv = GOLDEN_DIR / "distance_matrices.csv"
    mds_csv = GOLDEN_DIR / "mds_positions.csv"

    for path in (dist_csv, mds_csv):
        if path.exists():
            path.unlink()

    replay_fixture_to(dist_csv, mds_csv)
    print(f"golden written: {dist_csv}")
    print(f"golden written: {mds_csv}")


if __name__ == "__main__":
    main()
