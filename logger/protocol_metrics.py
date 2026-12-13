"""Protocol-level evaluation metrics for a logged ranging session.

These are the ranging-protocol metrics defined in the paper (Table
"Protocol Evaluation Metrics"), computed from the distance matrices the
passive collector exports once per cycle (``distance_matrices.csv`` or live
``MatrixSnapshot`` objects).  A matrix entry of 0 means "no measurement for
this pair in this cycle" (see logger/FORMAT.md and uart_protocol §3.1).

Definitions, with E exported cycles, P = N(N-1)/2 pairs, v_ij the number of
cycles in which pair (i, j) carries a measurement and T_obs the observed
duration (E cycle periods):

* ranging ratio            rho    = sum_ij v_ij / (E P)
* per-pair ranging ratio   rho_ij = v_ij / E
* per-pair update rate     f_ij   = v_ij / T_obs                [Hz]
* complete-cycle fraction  kappa  = (cycles with all P pairs) / E
* cycle delivery ratio     eta    = E / (T_obs / T_cyc)  (only with a
  nominal cycle duration T_cyc; counts cycles the collector never exported)

Frame-level reception ratios (RESPONSE delivery, report coverage) come from
the DEBUG_MODE STATS counters and are already summarised by the compact
logger (``## DS-TWR STAGE COUNTERS``); they are not repeated here.
"""

from __future__ import annotations

import csv
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Dict, List, Optional, Sequence

from .parser import MatrixSnapshot
from .stats import pair_label, upper_triangle_pairs


@dataclass
class PairMetrics:
    valid: int
    ranging_ratio: float
    update_rate_hz: Optional[float]


@dataclass
class ProtocolMetrics:
    node_count: int
    cycles: int
    observed_duration_s: Optional[float]
    cycle_rate_hz: Optional[float]
    ranging_ratio: float
    complete_cycle_fraction: float
    cycle_delivery_ratio: Optional[float]
    pairs: Dict[str, PairMetrics] = field(default_factory=dict)

    def summary_lines(self) -> List[str]:
        def fmt(x: Optional[float], spec: str) -> str:
            return "n/a" if x is None else format(x, spec)

        lines = [
            f"nodes={self.node_count} cycles={self.cycles} "
            f"T_obs={fmt(self.observed_duration_s, '.2f')} s "
            f"cycle_rate={fmt(self.cycle_rate_hz, '.2f')} Hz",
            f"ranging_ratio={self.ranging_ratio:.4f} "
            f"complete_cycles={self.complete_cycle_fraction:.4f} "
            f"cycle_delivery={fmt(self.cycle_delivery_ratio, '.4f')}",
            "# pair  valid  ratio   rate_Hz",
        ]
        for label, m in self.pairs.items():
            lines.append(
                f"  {label:>5}  {m.valid:5d}  {m.ranging_ratio:.4f}  "
                f"{fmt(m.update_rate_hz, '7.3f')}"
            )
        return lines


def compute_protocol_metrics(
    snapshots: Sequence[MatrixSnapshot],
    nominal_cycle_s: Optional[float] = None,
) -> ProtocolMetrics:
    """Compute the protocol metrics over a session of collector snapshots."""
    if not snapshots:
        raise ValueError("at least one snapshot is required")
    n = snapshots[0].node_count
    if any(s.node_count != n for s in snapshots):
        raise ValueError("node_count changes within the session")
    if nominal_cycle_s is not None and nominal_cycle_s <= 0.0:
        raise ValueError("nominal_cycle_s must be positive")

    labels = upper_triangle_pairs(n)
    valid = {label: 0 for label in labels}
    complete = 0
    for snap in snapshots:
        all_present = True
        for i in range(n):
            for j in range(i + 1, n):
                if snap.distances[i][j] > 0:
                    valid[pair_label(i + 1, j + 1)] += 1
                else:
                    all_present = False
        complete += int(all_present)

    cycles = len(snapshots)
    times = [s.timestamp for s in snapshots]
    span = max(times) - min(times)
    observed: Optional[float]
    if cycles > 1 and span > 0.0:
        observed = span * cycles / (cycles - 1)   # E periods, not E - 1
    elif nominal_cycle_s is not None:
        observed = cycles * nominal_cycle_s
    else:
        observed = None

    pairs = {
        label: PairMetrics(
            valid=v,
            ranging_ratio=v / cycles,
            update_rate_hz=None if observed is None else v / observed,
        )
        for label, v in valid.items()
    }
    total_pairs = len(labels)
    return ProtocolMetrics(
        node_count=n,
        cycles=cycles,
        observed_duration_s=observed,
        cycle_rate_hz=None if observed is None else cycles / observed,
        ranging_ratio=(sum(valid.values()) / (cycles * total_pairs)) if total_pairs else 1.0,
        complete_cycle_fraction=complete / cycles,
        cycle_delivery_ratio=(
            None
            if observed is None or nominal_cycle_s is None
            else cycles / (observed / nominal_cycle_s)
        ),
        pairs=pairs,
    )


def read_distance_matrix_csv(path: Path) -> List[MatrixSnapshot]:
    """Read ``distance_matrices.csv`` (logger/csv_writer.py) back into snapshots."""
    snapshots: List[MatrixSnapshot] = []
    with Path(path).open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            n = int(row["node_count"])
            distances = [
                [int(row[f"d_{r + 1}_{c + 1}_cm"]) for c in range(n)] for r in range(n)
            ]
            stamp = (
                datetime.fromisoformat(row["timestamp_iso"])
                .replace(tzinfo=timezone.utc)
                .timestamp()
            )
            snapshots.append(
                MatrixSnapshot(
                    iteration=int(row["iteration"]),
                    node_count=n,
                    distances=distances,
                    timestamp=stamp,
                )
            )
    return snapshots
