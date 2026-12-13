"""Streaming aggregators used by the compact formatter.

Each aggregator is independently constructible and unit-testable.  They are
streaming on purpose: a long mesh session must not retain unbounded state
besides what is genuinely needed for the final summary (per-pair value lists,
which are still small: at 5 Hz over 1 h that's only ~18000 ints per pair).
"""

from __future__ import annotations

import re
import statistics
from collections import OrderedDict
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Tuple

from .events import StatsEvent
from .parser import MatrixSnapshot


# --- pair-key helpers -----------------------------------------------------

def pair_label(a: int, b: int) -> str:
    """Canonical upper-triangle pair label, 1-indexed (e.g. ``1-2``)."""
    lo, hi = (a, b) if a < b else (b, a)
    return f"{lo}-{hi}"


def upper_triangle_pairs(n: int) -> List[str]:
    return [pair_label(i, j) for i in range(1, n + 1) for j in range(i + 1, n + 1)]


_D_KEY_RE = re.compile(r"^d_(\d+)_(\d+)\b")


def extract_pair_from_warning(text: str) -> Optional[str]:
    """Pull a canonical pair label out of a warning string, if any."""
    m = _D_KEY_RE.match(text)
    if not m:
        return None
    return pair_label(int(m.group(1)), int(m.group(2)))


# --- per-pair stats -------------------------------------------------------

@dataclass
class _PairAccumulator:
    valid: int = 0          # frames where value > 0
    drop0: int = 0          # frames where value == 0
    values: List[int] = field(default_factory=list)
    _min: Optional[int] = None
    _max: Optional[int] = None
    _sum: int = 0           # for streaming mean; std is computed at flush time

    def add(self, value: int):
        if value == 0:
            self.drop0 += 1
            return
        self.valid += 1
        self.values.append(value)
        self._sum += value
        if self._min is None or value < self._min:
            self._min = value
        if self._max is None or value > self._max:
            self._max = value


class PairStatsAggregator:
    """Streaming per-pair statistics across a whole session.

    Memory is O(valid frames per pair); we keep the raw list so the final
    summary can produce an exact median.  At typical mesh rates that's well
    under a megabyte even for hour-long runs.
    """

    def __init__(self):
        self._pairs: "OrderedDict[str, _PairAccumulator]" = OrderedDict()

    def update(self, snapshot: MatrixSnapshot):
        n = snapshot.node_count
        d = snapshot.distances
        for i in range(n):
            for j in range(i + 1, n):
                key = pair_label(i + 1, j + 1)
                if key not in self._pairs:
                    self._pairs[key] = _PairAccumulator()
                self._pairs[key].add(d[i][j])

    def rows(self) -> List[Tuple[str, int, int, Optional[int], Optional[float], Optional[int], Optional[float], Optional[float]]]:
        """Return ``(pair, valid, drop0, min, med, max, mean, std)`` per pair."""
        out = []
        for key, acc in self._pairs.items():
            if acc.valid == 0:
                out.append((key, 0, acc.drop0, None, None, None, None, None))
                continue
            mean = acc._sum / acc.valid
            med = statistics.median(acc.values)
            std = statistics.pstdev(acc.values) if acc.valid >= 2 else 0.0
            out.append((key, acc.valid, acc.drop0, acc._min, med, acc._max, mean, std))
        return out


# --- warnings -------------------------------------------------------------

class WarningCounter:
    """Counts per-pair warnings plus a single ``other`` bucket.

    A pair count is incremented when the warning text matches ``d_a_b ...``;
    everything else (e.g. ``matrix row count mismatch``) goes into ``other``.
    """

    def __init__(self):
        self._per_pair: Dict[str, int] = {}
        self._other: List[str] = []

    def add(self, warning: str):
        pair = extract_pair_from_warning(warning)
        if pair is None:
            self._other.append(warning)
            return
        self._per_pair[pair] = self._per_pair.get(pair, 0) + 1

    def add_many(self, warnings: Iterable[str]):
        for w in warnings:
            self.add(w)

    @property
    def per_pair(self) -> Dict[str, int]:
        return dict(self._per_pair)

    @property
    def other(self) -> List[str]:
        return list(self._other)

    def has_any(self) -> bool:
        return bool(self._per_pair) or bool(self._other)

    def rolling_summary(self) -> str:
        """One-line cumulative snapshot: ``1-2:4 2-3:1`` (sorted)."""
        if not self._per_pair:
            return ""
        items = sorted(self._per_pair.items(), key=_pair_sort_key)
        return " ".join(f"{p}:{c}" for p, c in items)


def _pair_sort_key(item):
    pair, _ = item
    a, b = pair.split("-")
    return (int(a), int(b))


# --- heartbeat collapsing -------------------------------------------------

@dataclass
class _HeartbeatRun:
    text: str
    first_t: float
    repeat_times: List[float]


class HeartbeatCollapser:
    """Emit first occurrences immediately and summarize consecutive repeats.

    Append-only live logs cannot both print the first occurrence immediately
    and later replace it with a collapsed line.  Therefore the first event in
    a run is emitted by ``feed`` at once.  Identical repeats are buffered and
    rendered as one ``repeated xK`` summary when the run ends.  Call ``flush``
    once at session close to drain an in-flight repeat summary.
    """

    def __init__(self, min_collapse: int = 2):
        self._min_collapse = min_collapse
        self._run: Optional[_HeartbeatRun] = None

    def feed(self, text: str, t: float) -> List[Tuple[float, str]]:
        """Return zero or more ``(t, rendered_text)`` pairs to emit immediately."""
        if self._run is None:
            self._run = _HeartbeatRun(text=text, first_t=t, repeat_times=[])
            return [(t, text)]

        if self._run.text == text:
            self._run.repeat_times.append(t)
            return []

        out = self._render_repeats(self._run)
        self._run = _HeartbeatRun(text=text, first_t=t, repeat_times=[])
        out.append((t, text))
        return out

    def flush(self) -> List[Tuple[float, str]]:
        if self._run is None:
            return []
        out = self._render_repeats(self._run)
        self._run = None
        return out

    def _render_repeats(self, r: _HeartbeatRun) -> List[Tuple[float, str]]:
        total_count = 1 + len(r.repeat_times)
        if total_count < self._min_collapse:
            return [(t, r.text) for t in r.repeat_times]
        if not r.repeat_times:
            return []

        first_repeat_t = r.repeat_times[0]
        last_repeat_t = r.repeat_times[-1]
        rendered = (
            f"{r.text} repeated x{len(r.repeat_times)} "
            f"({first_repeat_t:.2f}-{last_repeat_t:.2f})"
        )
        return [(first_repeat_t, rendered)]


# --- outliers -------------------------------------------------------------

class OutlierTracker:
    """Optional simple cm-threshold outlier detector.

    Disabled when threshold is ``None``.  When enabled, records (pair, t, val)
    triples for any value strictly greater than the threshold.
    """

    def __init__(self, threshold_cm: Optional[int] = None):
        self.threshold_cm = threshold_cm
        self._events: List[Tuple[str, float, int]] = []

    def update(self, snapshot: MatrixSnapshot, relative_time: float):
        if self.threshold_cm is None:
            return
        n = snapshot.node_count
        d = snapshot.distances
        for i in range(n):
            for j in range(i + 1, n):
                v = d[i][j]
                if v > self.threshold_cm:
                    self._events.append((pair_label(i + 1, j + 1), relative_time, v))

    @property
    def events(self) -> List[Tuple[str, float, int]]:
        return list(self._events)

    @property
    def per_pair_count(self) -> Dict[str, int]:
        out: Dict[str, int] = {}
        for pair, _, _ in self._events:
            out[pair] = out.get(pair, 0) + 1
        return out


# --- DS-TWR stage counters per node ---------------------------------------

#: uint16 wrap on the firmware side.  Computed deltas use mod-2^16 arithmetic
#: so a wrap in a long session doesn't produce a huge negative spike.
_STATS_WRAP = 1 << 16


@dataclass
class _NodeCounters:
    """Latest cumulative counters seen for one node, plus a delta tally."""
    # Initiator-side (this node sent Poll):
    poll_sent: int = 0
    ack_received: int = 0
    final_sent: int = 0
    hpdwarn_count: int = 0
    beacon_received: int = 0
    # Responder-side (this node received Poll):
    poll_received: int = 0
    ack_sent: int = 0
    final_received: int = 0
    m_broadcast_sent: int = 0
    m_received_collector: int = 0
    # Collector-side per-source 'D' accounting (interleaved firmware only).
    # Cumulative and monotonic, so the LAST value seen is the session total:
    #   m_broadcast_sent - d_rx  => this node's 'D' frames lost before the
    #                               collector (its whole matrix row each time)
    #   d_empty                  => 'D's that arrived carrying no measurements
    d_rx: int = 0
    d_empty: int = 0
    # Response-window health, measured on that node and carried in its 'D'.
    # partial_g > 0 with success UP is the partial-'G' deadline doing its job
    # (a slot degraded to a 1-pair loss instead of dying whole); empty_window
    # counts slots where no 'Q' arrived at all — a Poll-delivery problem.
    partial_g: int = 0
    empty_window: int = 0
    # Last hard fault this node recovered from (survive-reset capture).  A
    # non-zero fault_count is the smoking gun for a node that vanished then
    # came back; fault_pc maps to the faulting source line via the .map file.
    fault_pc: int = 0
    fault_count: int = 0

    # Per-event delta classification counts.
    cycles_seen: int = 0          # number of FRESH STATS lines processed for this node
    stale_repeats: int = 0        # STATS lines identical to the previous (cached
                                  # re-emit: this node's self-report / M did not
                                  # reach the collector this cycle)
    ok_cycles: int = 0            # pairwise: ΔP > 0, ΔA == ΔP, ΔF == ΔA, ΔH == 0
                                  # interleaved: ΔP > 0 and ΔF >= 1 ('G' went out)
    idle_cycles: int = 0          # ΔP == 0 (pairwise: idle; interleaved: node has
                                  # no initiator slot — expected for sink/collector)
    ack_lost_events: int = 0      # pairwise only: ΔP > ΔA (Poll TX'd, no Ack back)
    hpdwarn_events: int = 0       # ΔH > 0
    final_lost_events: int = 0    # pairwise only: ΔA > ΔF and ΔH == 0
    q_lost_events: int = 0        # interleaved only: ΔP > 0 and ΔF == 0 — the
                                  # initiator sent a Poll but no 'G' came out.
                                  # Since the partial-'G' deadline landed this
                                  # only means an EMPTY window (not one 'Q'
                                  # collected — a Poll-delivery problem), and
                                  # reads ~0 on healthy runs.  A slot degraded
                                  # to a partial 'G' still classifies as `ok`
                                  # here; the firmware's Pg counter is what
                                  # separates a partial 'G' from a clean one.
    idle_with_beacon_miss: int = 0
    idle_with_beacon_present: int = 0
    # Aggregate net increments since first seen STATS for this node:
    total_polls: int = 0
    total_acks: int = 0
    total_finals: int = 0
    total_hpdwarns: int = 0
    total_beacons: int = 0
    total_polls_rx: int = 0
    total_acks_sent: int = 0
    total_finals_rx: int = 0
    total_m_sent: int = 0
    total_m_received_collector: int = 0
    # Baseline snapshot (first sighting; total_* are deltas since).
    _baseline_seen: bool = False
    _baseline_p: int = 0
    _baseline_a: int = 0
    _baseline_f: int = 0
    _baseline_h: int = 0
    _baseline_b: int = 0
    _baseline_pr: int = 0
    _baseline_as: int = 0
    _baseline_fr: int = 0
    _baseline_mt: int = 0
    _baseline_mr: int = 0


def _delta(curr: int, prev: int) -> int:
    """Wrap-aware delta for uint16 counters.  Caps at half the modulus so a
    spurious huge jump is reported verbatim instead of being silently aliased."""
    raw = (curr - prev) & (_STATS_WRAP - 1)
    return raw


class NodeStatsAggregator:
    """Track cumulative DS-TWR stage counters per node + classify per-cycle deltas.

    Source: one ``StatsEvent`` per node per matrix cycle (the leader emits its
    own counters directly; slaves' counters arrive piggybacked on every M
    broadcast).  This class keeps per-node running state and a tally of the
    drop signatures inferred from successive deltas.

    ``interleaved`` selects the delta-classification model.  The wire format of
    the STATS line is identical in both protocols, but the counter SEMANTICS
    differ (see uart_protocol/UART_PROTOCOL.md):

      pairwise    : one P/A/F triplet per pair slot — a healthy cycle satisfies
                    ΔP == ΔA == ΔF, deviations localise the drop.
      interleaved : per initiator cycle P=1 broadcast Poll, A=one count per 'Q'
                    response collected (2..cap), F=1 'G' final — so ΔA > ΔF is
                    NORMAL and the pairwise rules would misclassify every
                    healthy cycle as final-lost.  What matters is whether the
                    'G' went out at all (ok) or the slot died collecting 'Q's
                    (q_lost).
    """

    def __init__(self, interleaved: bool = False):
        self.interleaved = interleaved
        self._nodes: "OrderedDict[int, _NodeCounters]" = OrderedDict()

    def update(self, event: StatsEvent):
        node = event.node_addr
        c = self._nodes.get(node)
        if c is None:
            c = _NodeCounters()
            # First sighting: store as baseline and current; no delta to classify yet.
            c.poll_sent        = event.poll_sent
            c.ack_received     = event.ack_received
            c.final_sent       = event.final_sent
            c.hpdwarn_count    = event.hpdwarn_count
            c.beacon_received  = event.beacon_received
            c.poll_received    = event.poll_received
            c.ack_sent         = event.ack_sent
            c.final_received   = event.final_received
            c.m_broadcast_sent = event.m_broadcast_sent
            c.m_received_collector = event.m_received_collector
            c.d_rx          = event.d_rx
            c.d_empty       = event.d_empty
            c.partial_g     = event.partial_g
            c.empty_window  = event.empty_window
            c.fault_pc      = event.fault_pc
            c.fault_count   = event.fault_count
            c._baseline_p   = event.poll_sent
            c._baseline_a   = event.ack_received
            c._baseline_f   = event.final_sent
            c._baseline_h   = event.hpdwarn_count
            c._baseline_b   = event.beacon_received
            c._baseline_pr  = event.poll_received
            c._baseline_as  = event.ack_sent
            c._baseline_fr  = event.final_received
            c._baseline_mt  = event.m_broadcast_sent
            c._baseline_mr  = event.m_received_collector
            c._baseline_seen = True
            c.cycles_seen   = 1
            self._nodes[node] = c
            return

        # Stale repeat: the collector re-emits a node's cached counters every
        # cycle, but they only change when that node's STATS delivery (the
        # leader's self-report M, or a slave's measurement M) actually reaches
        # the collector.  When all nine counters are unchanged, this line
        # carries no new information; classifying its all-zero delta as "idle"
        # invents idle cycles for a node that was in fact active (most visibly
        # the leader, whose self-report is dropped while the collector is busy
        # draining the previous matrix over UART).  Count it separately and do
        # not let it touch the per-cycle classification or the aggregate deltas.
        if (event.poll_sent        == c.poll_sent and
                event.ack_received     == c.ack_received and
                event.final_sent       == c.final_sent and
                event.hpdwarn_count    == c.hpdwarn_count and
                event.beacon_received  == c.beacon_received and
                event.poll_received    == c.poll_received and
                event.ack_sent         == c.ack_sent and
                event.final_received   == c.final_received and
                event.m_broadcast_sent == c.m_broadcast_sent):
            c.stale_repeats += 1
            return

        dP  = _delta(event.poll_sent,        c.poll_sent)
        dA  = _delta(event.ack_received,     c.ack_received)
        dF  = _delta(event.final_sent,       c.final_sent)
        dH  = _delta(event.hpdwarn_count,    c.hpdwarn_count)
        dB  = _delta(event.beacon_received,  c.beacon_received)
        dPr = _delta(event.poll_received,    c.poll_received)
        dAs = _delta(event.ack_sent,         c.ack_sent)
        dFr = _delta(event.final_received,   c.final_received)
        dMt = _delta(event.m_broadcast_sent, c.m_broadcast_sent)
        dMr = _delta(event.m_received_collector, c.m_received_collector)

        c.poll_sent        = event.poll_sent
        c.ack_received     = event.ack_received
        c.final_sent       = event.final_sent
        c.hpdwarn_count    = event.hpdwarn_count
        c.beacon_received  = event.beacon_received
        c.poll_received    = event.poll_received
        c.ack_sent         = event.ack_sent
        c.final_received   = event.final_received
        c.m_broadcast_sent = event.m_broadcast_sent
        c.m_received_collector = event.m_received_collector
        c.d_rx             = event.d_rx
        c.d_empty          = event.d_empty
        c.partial_g        = event.partial_g
        c.empty_window     = event.empty_window
        c.fault_pc         = event.fault_pc
        c.fault_count      = event.fault_count
        c.cycles_seen  += 1

        c.total_polls     += dP
        c.total_acks      += dA
        c.total_finals    += dF
        c.total_hpdwarns  += dH
        c.total_beacons   += dB
        c.total_polls_rx  += dPr
        c.total_acks_sent += dAs
        c.total_finals_rx += dFr
        c.total_m_sent    += dMt
        c.total_m_received_collector += dMr

        # Classification — order matters, each delta hits at most one bucket.
        if self.interleaved:
            # Interleaved model: ΔA (collected 'Q's) legitimately exceeds ΔF
            # (one 'G' per slot), so only "did the 'G' go out" is meaningful.
            if dP == 0 and dF == 0 and dH == 0:
                c.idle_cycles += 1      # no initiator slot ran (sink/collector)
                if dB == 0:
                    c.idle_with_beacon_miss += 1
                else:
                    c.idle_with_beacon_present += 1
            elif dH > 0:
                c.hpdwarn_events += dH
            elif dP > 0 and dF == 0:
                c.q_lost_events += 1    # slot died collecting 'Q' responses
            elif dP > 0:
                c.ok_cycles += 1        # 'G' final went out — slot succeeded
            # else: edge case (dP == 0 with dF > 0 — STATS window skew);
            # silently ignore, the aggregate totals still track truth.
        elif dP == 0 and dA == 0 and dF == 0 and dH == 0:
            c.idle_cycles += 1
            # Diagnostic: was the Beacon missed in this idle cycle?
            if dB == 0:
                c.idle_with_beacon_miss += 1
            else:
                c.idle_with_beacon_present += 1
        elif dH > 0:
            c.hpdwarn_events += dH
        elif dP > dA:
            c.ack_lost_events += (dP - dA)
        elif dA > dF and dH == 0:
            c.final_lost_events += (dA - dF)
        elif dP > 0 and dP == dA == dF:
            c.ok_cycles += 1
        # else: edge case (e.g. dP < dA from a missed earlier STATS line) —
        # silently ignore; the aggregate totals still track truth.

    def nodes(self) -> List[int]:
        return list(self._nodes.keys())

    def get(self, node_addr: int) -> Optional[_NodeCounters]:
        return self._nodes.get(node_addr)

    def has_any(self) -> bool:
        return bool(self._nodes)


# --- register dump diffing ------------------------------------------------

class RegDumpDiffer:
    """Hold the most recent reg-dump snapshot; on a new dump emit a diff line.

    A "snapshot" is just ``dict[reg_key -> value]``.  The first dump is stored
    in full; subsequent dumps yield only the keys whose values changed.
    """

    def __init__(self):
        self._last: Optional[Dict[str, str]] = None

    def update(self, current: Dict[str, str]) -> Optional[List[Tuple[str, str, str]]]:
        """Returns None on the first dump (caller should emit it in full);
        otherwise returns a list of ``(key, old_value, new_value)`` for diffs.
        """
        if self._last is None:
            self._last = dict(current)
            return None
        diffs: List[Tuple[str, str, str]] = []
        for k, v in current.items():
            old = self._last.get(k)
            if old != v:
                diffs.append((k, old if old is not None else "_", v))
        self._last = dict(current)
        return diffs
