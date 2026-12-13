"""Cycle duration and per-pair update rate versus swarm size.

Evaluates Eq. (cycle_duration) of the paper,
    T_cyc = T_B + (N - 1) T_blk + N T_rep,
for three configurations and writes the data behind the paper's scalability
figure (``--out`` .dat file for pgfplots):

* pairwise    - committed firmware with USE_INTERLEAVED_DSTWR = 0: one
                block per pair plus the beacon block, (N(N-1)/2 + 1) T_blk.
* interleaved - committed firmware timing (node_tdma.h, DEBUG_MODE = 1, the
                build that passes every compile-time timing check).  The
                active slot is the committed 10 ms or, when C + 2 phases no
                longer fit, the smallest 0.5 ms multiple with phases of at
                least tau_min = FINAL_TX_DELAY_US + POST_RMARKER budget.
* anchored    - radio-anchored target of Table II: tau_min = 1 ms, guard
                0.5 ms, beacon block 2 ms, report slot 3.5 ms (requires the
                FINAL and RESPONSE margins, now 1.667 ms and 1 ms, to drop to
                <= 0.85 ms).

The constants below mirror node_tdma.h; tests/test_protocol_timing.py fails
if the header changes without this file.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

# --- committed firmware constants (node_tdma.h / node_common.h) -------------
SLOT_MS_DEBUG = 10            # NODE_TDMA_SLOT_MS, DEBUG_MODE branch
SLOT_MS_PRODUCTION = 5        # NODE_TDMA_SLOT_MS, production branch
GUARD_MS = 5                  # NODE_TDMA_GUARD_MS
FINAL_TX_DELAY_US = 1667      # FINAL_TX_DELAY_US
Q_TX_OFFSET_US = 1000         # ILV_Q_TX_OFFSET_US
POST_RMARKER_US = 150         # ILV_POST_RMARKER_AIRTIME_BUDGET_US
POLL_RMARKER_REQUIRED_US = 750  # ILV_POLL_RMARKER_REQUIRED_US
TIMER_TICK_US = 500           # NODE_TIM_TICK_US

# --- radio-anchored target (paper, Table II) --------------------------------
ANCHORED = dict(tau_us=1000, guard_ms=0.5, beacon_ms=2.0, report_ms=3.5)


def cap(n: int) -> int:
    return (n + 1) // 2


def tau_min_us() -> int:
    """Smallest equal phase admitted by the compile-time checks of node_tdma.c."""
    return max(
        POLL_RMARKER_REQUIRED_US,
        Q_TX_OFFSET_US + POST_RMARKER_US,
        FINAL_TX_DELAY_US + POST_RMARKER_US,
    )


def committed_checks_pass(n: int, slot_ms: float) -> bool:
    """Replicates the STATIC_ASSERTs of node_tdma.c for an active slot."""
    active = slot_ms * 1000.0
    sub = math.floor(active / (cap(n) + 2))
    return (
        POLL_RMARKER_REQUIRED_US <= sub
        and Q_TX_OFFSET_US + POST_RMARKER_US <= sub
        and FINAL_TX_DELAY_US + POST_RMARKER_US <= sub
        and sub + cap(n) * sub + FINAL_TX_DELAY_US + POST_RMARKER_US <= active
    )


def interleaved_slot_ms(n: int) -> float:
    need_us = (cap(n) + 2) * tau_min_us()
    need_ms = math.ceil(need_us / TIMER_TICK_US) * TIMER_TICK_US / 1000.0
    return max(float(SLOT_MS_DEBUG), need_ms)


def cycle_ms(n: int, mode: str) -> float:
    if mode == "pairwise":
        block = SLOT_MS_DEBUG + GUARD_MS
        return (n * (n - 1) / 2 + 1) * block
    if mode == "interleaved":
        block = interleaved_slot_ms(n) + GUARD_MS
        report = math.floor(block / 2)          # ILV_D_REPORT_SLOT_MS = BLOCK / 2
        return block + (n - 1) * block + n * report
    if mode == "anchored":
        block = (cap(n) + 2) * ANCHORED["tau_us"] / 1000.0 + ANCHORED["guard_ms"]
        return ANCHORED["beacon_ms"] + (n - 1) * block + n * ANCHORED["report_ms"]
    raise ValueError(mode)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Cycle duration versus N")
    parser.add_argument("--n-max", type=int, default=12)
    parser.add_argument("--out", type=Path, default=None, help="pgfplots .dat output")
    args = parser.parse_args(argv)

    modes = ("pairwise", "interleaved", "anchored")
    header = "N " + " ".join(f"T_{m}_ms f_{m}_Hz" for m in modes)
    rows = []
    for n in range(2, args.n_max + 1):
        values = []
        for m in modes:
            t = cycle_ms(n, m)
            values += [f"{t:.1f}", f"{1000.0 / t:.3f}"]
        rows.append(f"{n} " + " ".join(values))
    text = "\n".join([header, *rows]) + "\n"
    print(f"tau_min = {tau_min_us()} us; production 5 ms slot passes checks for N=6: "
          f"{committed_checks_pass(6, SLOT_MS_PRODUCTION)}; committed 10 ms slot: "
          + ", ".join(f"N={n}:{committed_checks_pass(n, SLOT_MS_DEBUG)}" for n in range(2, 9)))
    print(text, end="")
    if args.out is not None:
        args.out.write_text(text, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
