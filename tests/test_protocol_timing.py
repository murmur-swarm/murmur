"""Keeps scripts/protocol_timing.py (paper scalability figure) in sync with firmware."""

from __future__ import annotations

import re
from pathlib import Path

import pytest

import protocol_timing as pt

SRC = Path(__file__).resolve().parents[1] / "BPHero_UWB_BP400_Location" / "BP-UWB_LIB" / "Src"


def _defines(path: Path) -> list[tuple[str, int]]:
    text = path.read_text(encoding="utf-8")
    return [(m.group(1), int(m.group(2)))
            for m in re.finditer(r"^\s*#define\s+(\w+)\s+(\d+)u?\b", text, re.MULTILINE)]


def test_constants_mirror_node_tdma_h():
    defs = _defines(SRC / "node_tdma.h")
    slot_values = [v for k, v in defs if k == "NODE_TDMA_SLOT_MS"]
    assert slot_values == [pt.SLOT_MS_DEBUG, pt.SLOT_MS_PRODUCTION]   # #if DEBUG_MODE order
    single = {k: v for k, v in defs if k != "NODE_TDMA_SLOT_MS"}
    assert single["NODE_TDMA_GUARD_MS"] == pt.GUARD_MS
    assert single["FINAL_TX_DELAY_US"] == pt.FINAL_TX_DELAY_US
    assert single["ILV_Q_TX_OFFSET_US"] == pt.Q_TX_OFFSET_US
    assert single["ILV_POST_RMARKER_AIRTIME_BUDGET_US"] == pt.POST_RMARKER_US
    assert single["ILV_POLL_RMARKER_REQUIRED_US"] == pt.POLL_RMARKER_REQUIRED_US
    assert single["NODE_TIM_TICK_US"] == pt.TIMER_TICK_US


def test_committed_debug_mode_is_what_the_paper_reports():
    header = (SRC / "bphero_uwb.h").read_text(encoding="utf-8")
    assert re.search(r"^#define DEBUG_MODE 1\b", header, re.MULTILINE)
    assert re.search(r"^#define NODE_COUNT 6\b", header, re.MULTILINE)


def test_paper_numbers():
    assert pt.tau_min_us() == 1817
    assert pt.cycle_ms(6, "interleaved") == pytest.approx(132.0)    # Table II, firmware
    assert pt.cycle_ms(6, "anchored") == pytest.approx(50.5)        # Table II, target
    assert pt.cycle_ms(6, "pairwise") == pytest.approx(240.0)
    assert pt.committed_checks_pass(6, pt.SLOT_MS_DEBUG)
    assert not pt.committed_checks_pass(7, pt.SLOT_MS_DEBUG)          # N = 7 needs 11 ms
    assert pt.committed_checks_pass(7, pt.interleaved_slot_ms(7))
    assert not pt.committed_checks_pass(6, pt.SLOT_MS_PRODUCTION)     # 5 ms build fails


@pytest.mark.parametrize("n", range(2, 13))
def test_slot_rule_is_minimal_and_admissible(n):
    slot = pt.interleaved_slot_ms(n)
    assert pt.committed_checks_pass(n, slot)
    if slot > pt.SLOT_MS_DEBUG:
        assert not pt.committed_checks_pass(n, slot - pt.TIMER_TICK_US / 1000.0)


@pytest.mark.parametrize("n", range(2, 13))
def test_simulator_protocol_timing_matches(n):
    """The simulator's protocol model uses the same cycle as the paper figure."""
    from simulator.core.uwb_protocol import ProtocolTiming

    assert ProtocolTiming.firmware(n).cycle_s * 1000.0 == pytest.approx(pt.cycle_ms(n, "interleaved"))
    assert ProtocolTiming.radio_anchored(n).cycle_s * 1000.0 == pytest.approx(pt.cycle_ms(n, "anchored"))
    assert ProtocolTiming.firmware(n).slot_s * 1000.0 == pytest.approx(pt.interleaved_slot_ms(n))
