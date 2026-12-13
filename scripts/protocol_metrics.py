"""Print the paper's ranging-protocol metrics for a logged session.

Usage:
    python scripts/protocol_metrics.py distance_matrices.csv [--cycle-ms 90]

``--cycle-ms`` is the nominal cycle duration T_cyc (Eq. (cycle_duration) of
the paper; 90 ms for the committed production timing at N = 6).  With it the
cycle delivery ratio also counts cycles the collector never exported.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from logger.protocol_metrics import (  # noqa: E402
    compute_protocol_metrics,
    read_distance_matrix_csv,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("csv", type=Path, help="distance_matrices.csv from the logger")
    parser.add_argument("--cycle-ms", type=float, default=None,
                        help="nominal cycle duration T_cyc in milliseconds")
    args = parser.parse_args(argv)

    snapshots = read_distance_matrix_csv(args.csv)
    nominal = None if args.cycle_ms is None else args.cycle_ms / 1000.0
    metrics = compute_protocol_metrics(snapshots, nominal_cycle_s=nominal)
    print("\n".join(metrics.summary_lines()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
