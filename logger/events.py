"""Typed events produced by the line classifier.

The classifier turns each raw UART line into one of these tagged dataclasses,
so the formatter layer can dispatch by type instead of pattern-matching strings.

Matrix snapshots come from the protocol parser (``LeaderMatrixParser``); the
``MatrixEvent`` here is a thin wrapper that carries the snapshot plus the
``relative_time`` (seconds since session start) computed by the dispatcher.
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from typing import List

from .parser import MatrixSnapshot


@dataclass
class SystemEvent:
    text: str
    relative_time: float


@dataclass
class RegDumpLine:
    """One ``reg[XX]=VAL`` or ``reg[FILE:OFF]=VAL`` line.

    ``reg_key`` is the canonical ``XX`` (single) or ``FILE:OFF`` (sub-reg);
    ``value`` is the hex literal as printed by the firmware.
    """
    reg_key: str
    value: str
    is_sub: bool
    relative_time: float


@dataclass
class MatrixEvent:
    snapshot: MatrixSnapshot
    relative_time: float
    warnings: List[str] = field(default_factory=list)


@dataclass
class UnknownLine:
    text: str
    relative_time: float


@dataclass
class StatsEvent:
    """One STATS line emitted by the leader in REPORT slot, containing the
    initiator-side AND responder-side cumulative counters for one node.

    Initiator-side (this node sent Poll):
        poll_sent, ack_received, final_sent, hpdwarn_count, beacon_received

    Responder-side (this node received Poll and replied):
        poll_received, ack_sent, final_received, m_broadcast_sent, m_received_collector

    Cross-referencing initiator and responder counters across nodes tells us
    where on the air a drop happened:
        ΔP(init) > ΔPr(resp)   →  Poll lost
        ΔAs(resp) > ΔA(init)   →  Ack lost
        ΔF(init) > ΔFr(resp)   →  Final lost
        ΔMt(resp) > leader-side d_X_Y populated  →  M lost between responder and leader
    """
    node_addr: int
    poll_sent: int
    ack_received: int
    final_sent: int
    hpdwarn_count: int
    beacon_received: int
    poll_received: int
    ack_sent: int
    final_received: int
    m_broadcast_sent: int
    m_received_collector: int
    relative_time: float
    # Interleaved-only fields.  Absent from pairwise firmware (and from any
    # build predating them), hence the defaults.
    #
    # Collector-side per-source 'D' accounting:
    #   d_rx    — 'D' frames the collector received from this node
    #   d_empty — how many of those carried an empty row (count == 0)
    # d_rx short of this node's Mt => its row was lost on air; d_empty high
    # => the row arrived but the node had measured nothing.
    #
    # Response-window health, measured on that node and carried in its 'D':
    #   partial_g    — slots saved by the deadline with some 'Q's missing
    #   empty_window — slots abandoned with no 'Q' collected at all
    d_rx: int = 0
    d_empty: int = 0
    partial_g: int = 0
    empty_window: int = 0
    # Last hard fault that node recovered from (survive-reset capture):
    #   fault_pc    — faulting PC (decimal); map to a source line via the .map
    #   fault_count — hard faults since power-on (climbing => reset loop)
    fault_pc: int = 0
    fault_count: int = 0


@dataclass
class MatrixErrorEvent:
    """A ranging cycle that did not produce a complete matrix.

    ``kind`` is ``"EMPTY"`` (0 pairs received — the only failure mode possible
    with 2 nodes) or ``"INCOMPLETE"`` (1..expected-1 pairs).  ``missing_pairs``
    lists the pairs the collector did not receive (e.g. ``["1-3", "2-3"]``);
    empty for EMPTY cycles or when the firmware did not attribute them.
    """
    kind: str
    missing_pairs: List[str]
    relative_time: float


@dataclass
class MatrixExportBacklogOverflowEvent:
    count: int
    relative_time: float


# --- regex catalog --------------------------------------------------------

# Single-register: e.g. ``reg[00]=00DECA0130``
_REG_SINGLE_RE = re.compile(r"^reg\[([0-9A-Fa-f]{2})\]=([0-9A-Fa-f]+)\s*$")

# Sub-register: e.g. ``reg[21:00]=98FFFC10``
_REG_SUB_RE = re.compile(r"^reg\[([0-9A-Fa-f]{2}):([0-9A-Fa-f]+)\]=([0-9A-Fa-f]+)\s*$")

# STATS row: e.g. ``STATS,N=1,P=2000,A=2000,F=2000,H=0,B=1050,Pr=1000,As=1000,Fr=1000,Mt=1000,Mr=3000``
# Interleaved builds append ``,Dr=295,De=0,Pg=12,Ew=0,Fp=134231800,Fn=1`` —
# collector-side per-source 'D' accounting, that node's response-window health,
# and its last recovered hard-fault (Fp=faulting PC as decimal, Fn=fault count).
# All optional, like Mr, so pairwise builds and older logs still parse.
_STATS_RE = re.compile(
    r"^STATS,N=(\d+),P=(\d+),A=(\d+),F=(\d+),H=(\d+),B=(\d+),"
    r"Pr=(\d+),As=(\d+),Fr=(\d+),Mt=(\d+)(?:,Mr=(\d+))?"
    r"(?:,Dr=(\d+))?(?:,De=(\d+))?(?:,Pg=(\d+))?(?:,Ew=(\d+))?"
    r"(?:,Fp=(\d+))?(?:,Fn=(\d+))?\s*$"
)

# Matrix cycle error: ``ERR_MATRIX_EMPTY`` or
# ``ERR_MATRIX_INCOMPLETE,missing=1-3;2-3`` (the missing list is optional and
# may carry a trailing ';').
_MATRIX_ERR_RE = re.compile(
    r"^ERR_MATRIX_(EMPTY|INCOMPLETE)(?:,missing=([0-9;\-]*))?\s*$"
)
_MATRIX_EXPORT_BACKLOG_OVERFLOW_RE = re.compile(
    r"^ERR_MATRIX_EXPORT_BACKLOG_OVERFLOW,count=(\d+)\s*$"
)


class LineClassifier:
    """Stateless classifier from a stripped UART line to a typed event.

    ``BEGIN_MATRIX`` / ``D,...`` / ``END_MATRIX`` lines are filtered out by the
    reader thread (consumed by the matrix parser), so they are not classified
    here.  Empty lines return ``None``.
    """

    def classify(self, line: str, relative_time: float):
        stripped = line.strip()
        if not stripped:
            return None

        m = _STATS_RE.match(stripped)
        if m:
            return StatsEvent(
                node_addr=int(m.group(1)),
                poll_sent=int(m.group(2)),
                ack_received=int(m.group(3)),
                final_sent=int(m.group(4)),
                hpdwarn_count=int(m.group(5)),
                beacon_received=int(m.group(6)),
                poll_received=int(m.group(7)),
                ack_sent=int(m.group(8)),
                final_received=int(m.group(9)),
                m_broadcast_sent=int(m.group(10)),
                m_received_collector=int(m.group(11) or 0),
                relative_time=relative_time,
                d_rx=int(m.group(12) or 0),
                d_empty=int(m.group(13) or 0),
                partial_g=int(m.group(14) or 0),
                empty_window=int(m.group(15) or 0),
                fault_pc=int(m.group(16) or 0),
                fault_count=int(m.group(17) or 0),
            )

        m = _MATRIX_ERR_RE.match(stripped)
        if m:
            raw = m.group(2)
            missing = [p for p in raw.split(";") if p] if raw else []
            return MatrixErrorEvent(
                kind=m.group(1),
                missing_pairs=missing,
                relative_time=relative_time,
            )

        m = _MATRIX_EXPORT_BACKLOG_OVERFLOW_RE.match(stripped)
        if m:
            return MatrixExportBacklogOverflowEvent(
                count=int(m.group(1)),
                relative_time=relative_time,
            )

        m = _REG_SUB_RE.match(stripped)
        if m:
            file_, off, value = m.group(1).upper(), m.group(2).upper(), m.group(3).upper()
            return RegDumpLine(
                reg_key=f"{file_}:{off}",
                value=value,
                is_sub=True,
                relative_time=relative_time,
            )

        m = _REG_SINGLE_RE.match(stripped)
        if m:
            return RegDumpLine(
                reg_key=m.group(1).upper(),
                value=m.group(2).upper(),
                is_sub=False,
                relative_time=relative_time,
            )

        if _looks_like_event(stripped):
            return SystemEvent(text=stripped, relative_time=relative_time)

        return UnknownLine(text=stripped, relative_time=relative_time)


# Markers we know firmware uses for noteworthy lines.  An UnknownLine is still
# kept verbatim — this set only decides whether something gets the ``event``
# rendering treatment in the compact formatter.
_EVENT_KEYWORDS = (
    "init pass",
    "Node init",
    "Mesh mode",
    "LINK",
    "PING",
    "LISTEN",
    "PHASE",
    "TRIG",
    "RX watchdog",
    "[N",        # leader-prefixed slave events: [N1] ..., [N2] ...
    "[MATRIX",
)


def _looks_like_event(line: str) -> bool:
    return any(kw in line for kw in _EVENT_KEYWORDS) or line.startswith("---")
