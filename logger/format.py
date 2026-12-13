"""Formatter strategy: serial events -> log text.

Three implementations live here:

- ``VerboseFormatter`` reproduces the original BX_test_logger.py output
  (modulo the duplicate-warning fix in ``validate_matrix_snapshot``).
  Every line gets a ``[HH:MM:SS.mmm]`` wall-clock stamp derived from its
  monotonic UART receive time; reg dumps and matrices are echoed line-by-line
  / one frame at a time.

- ``CompactFormatter`` produces the LLM-friendly compact log: session-relative
  timestamps, packed register dumps with diffs on re-dump, collapsed
  heartbeats, a single ranging-matrix header followed by bare numeric rows,
  rolling warning summaries, and a per-pair distance summary on close.
  See FORMAT.md for the on-disk format spec.

- ``RawFormatter`` writes each line verbatim with a session-relative stamp:
  a thin debug option that's still file-friendly.

All formatters write through a ``LogSink`` so console and log file share one
lock.
"""

from __future__ import annotations

import time
import sys
from abc import ABC, abstractmethod
from datetime import datetime
from typing import Dict, List, Optional

from .events import (
    LineClassifier,
    MatrixErrorEvent,
    MatrixExportBacklogOverflowEvent,
    RegDumpLine,
    StatsEvent,
    SystemEvent,
)
from .parser import MatrixSnapshot, PartialMatrixSnapshot, validate_matrix_snapshot
from .sink import LogSink
from .stats import (
    HeartbeatCollapser,
    NodeStatsAggregator,
    OutlierTracker,
    PairStatsAggregator,
    RegDumpDiffer,
    WarningCounter,
    pair_label,
    upper_triangle_pairs,
)


class Formatter(ABC):
    """A formatter owns the textual representation of one session."""

    def __init__(self, sink: LogSink, session_start: Optional[float] = None,
                 clock=None):
        self.sink = sink
        self._clock = clock if clock is not None else time.monotonic
        self.session_start = session_start if session_start is not None else self._clock()

    def now_relative(self, received_at: Optional[float] = None) -> float:
        timestamp = self._clock() if received_at is None else received_at
        return timestamp - self.session_start

    @abstractmethod
    def on_session_open(self, *, session_name: str, port: Optional[str] = None,
                        baud: Optional[int] = None): ...

    @abstractmethod
    def on_raw_line(self, line: str, received_at: Optional[float] = None): ...

    @abstractmethod
    def on_matrix(self, snapshot: MatrixSnapshot): ...

    @abstractmethod
    def on_partial_matrix(self, snapshot: PartialMatrixSnapshot): ...

    @abstractmethod
    def on_session_close(self): ...


class ResilientFormatter(Formatter):
    """Contain per-item formatter failures without ending the log session.

    Runtime callbacks are guarded individually.  Diagnostics bypass the
    wrapped formatter and go straight to its shared sink, so a formatter bug
    cannot recursively fail while trying to report itself. Session-open and
    session-close callbacks are intentionally unguarded so lifecycle failures
    remain visible to the caller.
    """

    _INPUT_LIMIT = 200

    def __init__(self, formatter: Formatter):
        self.formatter = formatter
        super().__init__(
            formatter.sink,
            session_start=formatter.session_start,
            clock=formatter._clock,
        )

    def on_session_open(self, *, session_name: str, port: Optional[str] = None,
                        baud: Optional[int] = None):
        self.formatter.on_session_open(
            session_name=session_name,
            port=port,
            baud=baud,
        )

    def on_raw_line(self, line: str, received_at: Optional[float] = None):
        args = (line,) if received_at is None else (line, received_at)
        self._guard("on_raw_line", line, self.formatter.on_raw_line, *args)

    def on_matrix(self, snapshot: MatrixSnapshot):
        detail = (
            f"MatrixSnapshot(iteration={snapshot.iteration},"
            f" nodes={snapshot.node_count})"
        )
        self._guard("on_matrix", detail, self.formatter.on_matrix, snapshot)

    def on_partial_matrix(self, snapshot: PartialMatrixSnapshot):
        detail = f"PartialMatrixSnapshot(nodes={snapshot.node_count})"
        self._guard(
            "on_partial_matrix",
            detail,
            self.formatter.on_partial_matrix,
            snapshot,
        )

    def on_session_close(self):
        self.formatter.on_session_close()

    def report_error(self, stage: str, input_value, exc: Exception):
        """Write a non-recursive fallback diagnostic for an external stage."""
        detail = self._safe_detail(input_value)
        message = self._safe_detail(str(exc))
        line = (
            f"# LOGGER_ERROR t={self.now_relative():.2f} stage={stage} "
            f"exception={type(exc).__name__}: {message} input={detail}"
        )
        try:
            self.sink.write_line(line)
        except Exception as sink_exc:
            print(
                f"[!] logger error reporting failed: {sink_exc}; original: {line}",
                file=sys.stderr,
            )

    def _guard(self, stage: str, input_value, callback, *args):
        try:
            callback(*args)
        except Exception as exc:
            self.report_error(stage, input_value, exc)

    @classmethod
    def _safe_detail(cls, value) -> str:
        text = str(value).replace("\r", "\\r").replace("\n", "\\n")
        if len(text) > cls._INPUT_LIMIT:
            text = text[: cls._INPUT_LIMIT - 3] + "..."
        return repr(text)


# --------------------------------------------------------------------------
#  Verbose (legacy mirror)
# --------------------------------------------------------------------------

class VerboseFormatter(Formatter):
    """Lossless mirror with a clock stamp on every line."""

    def __init__(
        self,
        sink: LogSink,
        session_start: Optional[float] = None,
        clock=None,
        wall_clock=None,
    ):
        super().__init__(sink, session_start=session_start, clock=clock)
        wall_clock = wall_clock if wall_clock is not None else time.time
        self._wall_time_offset = wall_clock() - self._clock()

    def on_session_open(self, *, session_name: str, port: Optional[str] = None,
                        baud: Optional[int] = None):
        pass

    def on_raw_line(self, line: str, received_at: Optional[float] = None):
        monotonic_timestamp = (
            self._clock() if received_at is None else received_at
        )
        wall_timestamp = monotonic_timestamp + self._wall_time_offset
        ts = datetime.fromtimestamp(wall_timestamp).strftime("%H:%M:%S.%f")[:-3]
        self.sink.write_line(f"[{ts}] {line}")

    def on_matrix(self, snapshot: MatrixSnapshot):
        for warning in validate_matrix_snapshot(snapshot):
            self.on_raw_line(f"[MATRIX WARNING] {warning}")

        parts = [f"MTX[{snapshot.node_count}]:"]
        for r in range(snapshot.node_count):
            for c in range(r + 1, snapshot.node_count):
                parts.append(f"{r + 1}-{c + 1}={snapshot.distances[r][c]}cm")
        self.on_raw_line(" ".join(parts))

    def on_partial_matrix(self, snapshot: PartialMatrixSnapshot):
        self.on_raw_line(_partial_matrix_inline(snapshot))

    def on_session_close(self):
        pass


# --------------------------------------------------------------------------
#  Raw (relative-stamped verbatim mirror)
# --------------------------------------------------------------------------

class RawFormatter(Formatter):
    """Each line verbatim with a relative-time prefix; no aggregation."""

    def on_session_open(self, *, session_name: str, port: Optional[str] = None,
                        baud: Optional[int] = None):
        self.sink.write_line(f"# {session_name} -- raw mirror")
        self.sink.write_line("# t = seconds from logger start")

    def on_raw_line(self, line: str, received_at: Optional[float] = None):
        self.sink.write_line(f"{self.now_relative(received_at):7.2f}  {line}")

    def on_matrix(self, snapshot: MatrixSnapshot):
        t = self.now_relative()
        parts = [f"MTX[{snapshot.node_count}]:"] 
        for r in range(snapshot.node_count):
            for c in range(r + 1, snapshot.node_count):
                parts.append(f"{r + 1}-{c + 1}={snapshot.distances[r][c]}cm")
        self.sink.write_line(f"{t:7.2f}  " + " ".join(parts))

    def on_partial_matrix(self, snapshot: PartialMatrixSnapshot):
        t = self.now_relative()
        self.sink.write_line(f"{t:7.2f}  " + _partial_matrix_inline(snapshot))

    def on_session_close(self):
        pass


# --------------------------------------------------------------------------
#  Compact (LLM-friendly)
# --------------------------------------------------------------------------

_TIME_WIDTH = 6   # produces e.g. " 14.63"
_PAIR_COL_WIDTH = 5


def _partial_matrix_rows(snapshot: PartialMatrixSnapshot) -> List[str]:
    cells: List[str] = []
    n = snapshot.node_count
    d = snapshot.distances

    for r in range(n):
        for c in range(r + 1, n):
            value = d[r][c]
            cell = "XXX" if value == 0 else str(value)
            cells.append(f"{cell:>{_PAIR_COL_WIDTH}}")

    if not cells:
        cells.append(f"{'XXX':>{_PAIR_COL_WIDTH}}")

    return ["".join(cells)]


def _partial_matrix_inline(snapshot: PartialMatrixSnapshot) -> str:
    return "".join(_partial_matrix_rows(snapshot))


class CompactFormatter(Formatter):
    """Streaming compact format -- see FORMAT.md.

    Output layout while a session is live:
        Header (#) lines
        ## TIMELINE / EVENTS                (lazy on first system event)
        <event lines>
        ## REGISTER DUMP                    (block on first reg flush)
        <packed reg lines>
        ## RANGING MATRIX TIME SERIES       (lazy on first matrix)
        t       1-2  1-3  ...
        <row per matrix>
        # warnings @t=...: 1-2:N ...        (rolling, every N matrices)
        ...

    On close: heartbeat / reg buffers are drained.  The richer ``## NOTABLE``
    / ``## MATRIX WARNING SUMMARY`` / ``## PER-PAIR DISTANCE STATS`` sections
    are emitted by Step F (still pending) so this class only flushes pending
    buffers in ``on_session_close``.
    """

    REGS_PER_LINE = 5

    def __init__(
        self,
        sink: LogSink,
        session_start: Optional[float] = None,
        *,
        warning_flush_interval: int = 50,
        outlier_threshold_cm: Optional[int] = None,
        heartbeat_min_collapse: int = 2,
        interleaved: bool = False,
        clock=None,
    ):
        super().__init__(sink, session_start, clock=clock)
        self.warning_flush_interval = warning_flush_interval
        # Interleaved DS-TWR firmware: the STATS wire format is identical but
        # the counter semantics differ, so classification and the closing
        # inference sections render differently (see NodeStatsAggregator).
        self.interleaved = interleaved

        self._classifier = LineClassifier()

        # Reg-dump buffering
        self._reg_buffer: List[RegDumpLine] = []
        self._reg_differ = RegDumpDiffer()
        self._reg_section_opened = False

        # Event section state
        self._events_section_opened = False
        self._heartbeat = HeartbeatCollapser(min_collapse=heartbeat_min_collapse)

        # Matrix section state
        self._matrix_pairs: Optional[List[str]] = None
        self._matrix_node_count: Optional[int] = None
        self._matrix_section_opened = False
        self._matrix_count = 0
        self._first_matrix_t: Optional[float] = None
        self._last_matrix_t: Optional[float] = None
        self._pending_partial_matrix: Optional[PartialMatrixSnapshot] = None

        # Cycle reconciliation: a failed cycle never produces a matrix, so it is
        # counted here from ERR_MATRIX_* lines.  Lets the summary close the gap
        # total = complete (matrix count) + incomplete + empty.
        self._cycle_incomplete = 0
        self._cycle_empty = 0
        self._cycle_export_overflow = 0
        self._export_overflow_firmware_count: Optional[int] = None
        self._missing_pairs: Dict[str, int] = {}

        # Aggregators
        self._warnings = WarningCounter()
        self._stats = PairStatsAggregator()
        self._outliers = OutlierTracker(threshold_cm=outlier_threshold_cm)
        self._node_stats = NodeStatsAggregator(interleaved=interleaved)

        # Session metadata, captured at open
        self._session_name = "murmur_mesh"
        self._port: Optional[str] = None
        self._baud: Optional[int] = None

    # --- Formatter API ----------------------------------------------------

    def on_session_open(self, *, session_name: str, port: Optional[str] = None,
                        baud: Optional[int] = None):
        self._session_name = session_name
        self._port = port
        self._baud = baud

        wall = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        self.sink.write_line(f"# {session_name} -- compact log")
        meta = []
        if port:
            meta.append(f"port={port}")
        if baud:
            meta.append(f"baud={baud}")
        meta.append(f"start={wall}")
        self.sink.write_line(f"# {' '.join(meta)}")
        self.sink.write_line("# t = seconds from logger start")

    def on_raw_line(self, line: str, received_at: Optional[float] = None):
        event = self._classifier.classify(line, self.now_relative(received_at))
        if event is None:
            return

        if isinstance(event, RegDumpLine):
            self._reg_buffer.append(event)
            return

        # Any non-reg input flushes a pending reg block first.
        if self._reg_buffer:
            self._flush_reg_block()

        if isinstance(event, StatsEvent):
            # STATS lines are aggregated silently; they're emitted as a single
            # ## DS-TWR STAGE COUNTERS section at session close.
            self._node_stats.update(event)
            return

        if isinstance(event, MatrixExportBacklogOverflowEvent):
            self._cycle_export_overflow += 1
            self._export_overflow_firmware_count = event.count
            self._handle_event_text(
                "ERR_MATRIX_EXPORT_BACKLOG_OVERFLOW "
                f"count={event.count} dropped_cycle=true",
                event.relative_time,
            )
            return

        if isinstance(event, MatrixErrorEvent):
            # A failed cycle: count it for the reconciliation summary, then keep
            # it visible inline in the timeline.
            if event.kind == "EMPTY":
                self._cycle_empty += 1
            else:
                self._cycle_incomplete += 1
                for p in event.missing_pairs:
                    self._missing_pairs[p] = self._missing_pairs.get(p, 0) + 1
            label = "ERR_MATRIX_" + event.kind
            if event.missing_pairs:
                label += " missing=" + ",".join(event.missing_pairs)
            self._handle_event_text(label, event.relative_time)
            self._drain_heartbeat()
            self._emit_pending_partial_matrix(event.relative_time)
            return

        if isinstance(event, SystemEvent):
            self._handle_event_text(event.text, event.relative_time)
        else:
            # UnknownLine -- still preserve verbatim under the events section
            self._handle_event_text(event.text, event.relative_time)

    def on_matrix(self, snapshot: MatrixSnapshot):
        t = self.now_relative()

        # Pending non-matrix buffers go out before the matrix series resumes.
        if self._reg_buffer:
            self._flush_reg_block()
        self._drain_heartbeat()

        if not self._matrix_section_opened:
            self._open_matrix_section(snapshot.node_count)
            self._first_matrix_t = t

        # Validate (single-pass; counters cumulative).  We do not echo
        # per-frame warnings to the log -- they're summarized.
        for w in validate_matrix_snapshot(snapshot):
            self._warnings.add(w)

        self._stats.update(snapshot)
        self._outliers.update(snapshot, t)
        self._matrix_count += 1
        self._last_matrix_t = t

        self._emit_matrix_row(t, snapshot)

        if (self.warning_flush_interval > 0
                and self._matrix_count % self.warning_flush_interval == 0
                and self._warnings.has_any()):
            self._emit_rolling_warning_summary(t)

    def on_partial_matrix(self, snapshot: PartialMatrixSnapshot):
        self._pending_partial_matrix = snapshot

    def on_session_close(self):
        if self._reg_buffer:
            self._flush_reg_block()
        self._drain_heartbeat()
        self._emit_warning_summary()
        self._emit_node_stats()
        self._emit_pair_stats()
        self._emit_notable()

    # --- internal helpers -------------------------------------------------

    def _open_events_section(self):
        if self._events_section_opened:
            return
        self.sink.write_line("")
        self.sink.write_line("## TIMELINE / EVENTS")
        self._events_section_opened = True

    def _open_matrix_section(self, node_count: int):
        # Closing any open reg / event run is the caller's job.
        if self._matrix_section_opened:
            return
        pairs = upper_triangle_pairs(node_count)
        self._matrix_pairs = pairs
        self._matrix_node_count = node_count
        self.sink.write_line("")
        self.sink.write_line("## RANGING MATRIX TIME SERIES")
        self.sink.write_line(
            f"# nodes={node_count}; value=cm; 0=no measurement that frame"
        )
        header = " " * (_TIME_WIDTH - 1) + "t" + "".join(
            f"{p:>{_PAIR_COL_WIDTH}}" for p in pairs
        )
        self.sink.write_line(header)
        self._matrix_section_opened = True

    def _emit_matrix_row(self, t: float, snapshot: MatrixSnapshot):
        # Generic over N: we render pairs in the same upper-triangle order the
        # header advertised.  If the snapshot's N differs from the section's
        # frozen N, we pad with '.' for missing pairs.
        assert self._matrix_pairs is not None
        present: Dict[str, int] = {}
        n = snapshot.node_count
        d = snapshot.distances
        for i in range(n):
            for j in range(i + 1, n):
                present[pair_label(i + 1, j + 1)] = d[i][j]

        cells = []
        for p in self._matrix_pairs:
            if p in present:
                cells.append(f"{present[p]:>{_PAIR_COL_WIDTH}}")
            else:
                cells.append(f"{'.':>{_PAIR_COL_WIDTH}}")
        self.sink.write_line(f"{t:{_TIME_WIDTH}.2f}" + "".join(cells))

    def _emit_rolling_warning_summary(self, t: float):
        line = self._warnings.rolling_summary()
        if not line:
            return
        self.sink.write_line(f"# warnings @t={t:.2f}: {line}")

    def _handle_event_text(self, text: str, t: float):
        self._open_events_section()
        for out_t, out_text in self._heartbeat.feed(text, t):
            self._emit_event_line(out_t, out_text)

    def _emit_event_line(self, t: float, text: str):
        self.sink.write_line(f"{t:{_TIME_WIDTH}.2f}  {text}")

    def _emit_pending_partial_matrix(self, t: float):
        if self._pending_partial_matrix is None:
            return

        self.sink.write_line(
            f"{t:{_TIME_WIDTH}.2f}{_partial_matrix_inline(self._pending_partial_matrix)} (PARTIAL)"
        )
        self._pending_partial_matrix = None

    def _drain_heartbeat(self):
        for out_t, out_text in self._heartbeat.flush():
            # Even if no events have been written before, opening the section
            # here keeps the layout consistent.
            self._open_events_section()
            self._emit_event_line(out_t, out_text)

    def _flush_reg_block(self):
        if not self._reg_buffer:
            return

        # Build the canonical snapshot for diffing.  Later duplicates of the
        # same key overwrite earlier ones, which matches the firmware's
        # rewriting behavior across re-dumps.
        snapshot: Dict[str, str] = {}
        for entry in self._reg_buffer:
            snapshot[entry.reg_key] = entry.value

        t = self._reg_buffer[-1].relative_time

        if not self._reg_section_opened:
            self.sink.write_line("")
            self.sink.write_line("## REGISTER DUMP")
            self._reg_differ.update(snapshot)  # mark as seen, no diff line
            self._write_reg_block(snapshot)
            self._reg_section_opened = True
        else:
            diffs = self._reg_differ.update(snapshot)
            if diffs is None or not diffs:
                # No changes vs. previous dump -- emit nothing.
                pass
            else:
                tokens = " ".join(
                    f"{k}:{old}->{new}" for k, old, new in diffs
                )
                self.sink.write_line(f"reg diff @t={t:.2f}: {tokens}")

        self._reg_buffer = []

    def _write_reg_block(self, snapshot: Dict[str, str]):
        # Preserve the order regs arrived in (Python dicts are insertion-ordered).
        items = list(snapshot.items())
        for i in range(0, len(items), self.REGS_PER_LINE):
            chunk = items[i : i + self.REGS_PER_LINE]
            self.sink.write_line(" ".join(f"{k}={v}" for k, v in chunk))

    # --- final-summary sections (emitted by on_session_close) -------------

    def _emit_warning_summary(self):
        if not self._warnings.has_any():
            return
        self.sink.write_line("")
        per_pair = self._warnings.per_pair
        other = self._warnings.other
        total = sum(per_pair.values()) + len(other)
        self.sink.write_line(f"## MATRIX WARNING SUMMARY ({total} events)")
        for pair, count in sorted(per_pair.items(),
                                  key=lambda kv: (int(kv[0].split('-')[0]),
                                                  int(kv[0].split('-')[1]))):
            self.sink.write_line(f"  {pair}: {count}")
        if other:
            self.sink.write_line(f"  other: {len(other)}")
            for line in other[:5]:
                self.sink.write_line(f"    - {line}")
            if len(other) > 5:
                self.sink.write_line(f"    ... and {len(other) - 5} more")

    def _emit_node_stats(self):
        """## DS-TWR STAGE COUNTERS — per-node cumulative + classified deltas.

        Two views per node, computed from successive STATS lines:
          P/A/F/H : latest cumulative values reported (uint16 wrap-aware)
          ok/idle/ack-lost/hpdwarn/final-lost : per-cycle delta classification

        Classification rules (see NodeStatsAggregator):
          ΔP==0                  → idle  (this node has no initiator slot)
          ΔH>0                   → hpdwarn (Final TX rejected as too late)
          ΔP>ΔA                  → ack-lost (Poll sent, no Ack received)
          ΔA>ΔF and ΔH==0        → final-lost (rare; Final TX failed silently)
          ΔP>0 and ΔP==ΔA==ΔF    → ok
        """
        if not self._node_stats.has_any():
            return

        self.sink.write_line("")
        self.sink.write_line("## DS-TWR STAGE COUNTERS")
        if self.interleaved:
            self.sink.write_line(
                "# interleaved semantics: P=broadcast Poll  A='Q' responses collected  "
                "F='G' final sent  Mt='D' reports sent  Mr='D' received at collector"
            )
            self.sink.write_line(
                "#   Pg='G' sent with a PARTIAL mask (deadline hit, some 'Q' missing "
                "— slot saved minus those pairs); Ew=window closed with no 'Q' at all"
            )
            self.sink.write_line("# Initiator side (this node sent the broadcast Poll):")
            self.sink.write_line(
                "# N  cycles  stale  P_last  A_last  F_last  H_last  B_last    ok  no-slot  q-lost  hpdwarn  Pg  Ew  noslot/bcn-miss  noslot/bcn-rx"
            )
        else:
            self.sink.write_line("# Initiator side (this node sent Poll):")
            self.sink.write_line(
                "# N  cycles  stale  P_last  A_last  F_last  H_last  B_last    ok  idle  ack-lost  hpdwarn  final-lost  idle/bcn-miss  idle/bcn-rx"
            )
        self.sink.write_line(
            "#   ('stale' = STATS line identical to previous: this node's self-report/M did not reach the collector that cycle)"
        )
        for node in self._node_stats.nodes():
            c = self._node_stats.get(node)
            if c is None:
                continue
            if self.interleaved:
                self.sink.write_line(
                    f"  {node}  {c.cycles_seen:>6}  {c.stale_repeats:>5}  "
                    f"{c.poll_sent:>6}  {c.ack_received:>6}  "
                    f"{c.final_sent:>6}  {c.hpdwarn_count:>6}  "
                    f"{c.beacon_received:>6}  "
                    f"{c.ok_cycles:>4}  {c.idle_cycles:>7}  "
                    f"{c.q_lost_events:>6}  {c.hpdwarn_events:>7}  "
                    f"{c.partial_g:>2}  {c.empty_window:>2}  "
                    f"{c.idle_with_beacon_miss:>15}  {c.idle_with_beacon_present:>13}"
                )
            else:
                self.sink.write_line(
                    f"  {node}  {c.cycles_seen:>6}  {c.stale_repeats:>5}  "
                    f"{c.poll_sent:>6}  {c.ack_received:>6}  "
                    f"{c.final_sent:>6}  {c.hpdwarn_count:>6}  "
                    f"{c.beacon_received:>6}  "
                    f"{c.ok_cycles:>4}  {c.idle_cycles:>4}  "
                    f"{c.ack_lost_events:>8}  {c.hpdwarn_events:>7}  "
                    f"{c.final_lost_events:>10}  "
                    f"{c.idle_with_beacon_miss:>13}  {c.idle_with_beacon_present:>11}"
                )

        self.sink.write_line("")
        self.sink.write_line("# Responder side (this node received Poll):")
        self.sink.write_line(
            "# N  Pr_last  As_last  Fr_last  Mt_last   tot_Pr  tot_As  tot_Fr  tot_Mt"
        )
        for node in self._node_stats.nodes():
            c = self._node_stats.get(node)
            if c is None:
                continue
            self.sink.write_line(
                f"  {node}  {c.poll_received:>7}  {c.ack_sent:>7}  "
                f"{c.final_received:>7}  {c.m_broadcast_sent:>7}   "
                f"{c.total_polls_rx:>6}  {c.total_acks_sent:>6}  "
                f"{c.total_finals_rx:>6}  {c.total_m_sent:>6}"
            )

        self.sink.write_line("")
        nodes = self._node_stats.nodes()
        all_polls_tx = sum(self._node_stats.get(n).total_polls    for n in nodes)
        all_polls_rx = sum(self._node_stats.get(n).total_polls_rx for n in nodes)
        all_acks_tx  = sum(self._node_stats.get(n).total_acks_sent for n in nodes)
        all_acks_rx  = sum(self._node_stats.get(n).total_acks      for n in nodes)
        all_final_tx = sum(self._node_stats.get(n).total_finals    for n in nodes)
        all_final_rx = sum(self._node_stats.get(n).total_finals_rx for n in nodes)
        all_m_tx     = sum(self._node_stats.get(n).total_m_sent    for n in nodes)
        total_stale  = sum(self._node_stats.get(n).stale_repeats  for n in nodes)
        collector_m_rx = sum(
            self._node_stats.get(n).total_m_received_collector for n in nodes
        )

        if self.interleaved:
            # Broadcast frames are heard by MULTIPLE receivers, so the pairwise
            # TX-vs-RX subtraction is meaningless here (it goes negative).  Only
            # legs with a 1:1 TX/RX relationship support a loss claim:
            #   'Q' responses  — unicast to the initiator (As sent vs A collected)
            #   'D' reports    — counted once at the collector  (Mt vs Mr)
            self.sink.write_line(
                "# Cross-node delivery (interleaved; broadcast legs carry no loss inference):"
            )
            if total_stale > 0:
                self.sink.write_line(
                    f"# NOTE: sums skewed by {total_stale} stale STATS repeats "
                    f"(undelivered counters) — treat ratios as approximate."
                )
            q_ratio = (all_acks_rx / all_acks_tx * 100.0) if all_acks_tx else None
            q_txt = f"{q_ratio:.1f}%" if q_ratio is not None else "N/A"
            self.sink.write_line(
                f"#   Q responses: sent={all_acks_tx}  collected by initiators={all_acks_rx}  delivery={q_txt}"
            )
            self.sink.write_line(
                f"#   Poll broadcasts sent={all_polls_tx}; poll-RX events={all_polls_rx} "
                f"(each Poll is heard by several responders)"
            )
            self.sink.write_line(
                f"#   G finals sent={all_final_tx}; 'G' RX events={all_final_rx} "
                f"(includes overhears of other initiators' slots)"
            )
            d_cov = (collector_m_rx / all_m_tx * 100.0) if all_m_tx else None
            if d_cov is None:
                self.sink.write_line(
                    f"#   D reports at collector: received={collector_m_rx} sent=N/A coverage=N/A"
                )
            else:
                self.sink.write_line(
                    f"#   D reports at collector: received={collector_m_rx} sent={all_m_tx} "
                    f"coverage={d_cov:.1f}% ({100.0 - d_cov:.1f}% lost; one lost 'D' = that node's whole row)"
                )
            self._emit_d_row_delivery()
            self._emit_fault_report()
            return

        self.sink.write_line("# Cross-node air-loss inference (sum of net deltas across the session):")

        # The inference assumes every node's TX/RX deltas are complete.  They are
        # not when a node's STATS arrive stale (its self-report/M was dropped),
        # which undercounts that node's TX side and skews the cross-node sums —
        # the tell is a physically impossible negative 'lost-on-air'.  Flag it
        # rather than presenting a corrupt number as fact.
        poll_lost  = all_polls_tx - all_polls_rx
        ack_lost   = all_acks_tx  - all_acks_rx
        final_lost = all_final_tx - all_final_rx
        if total_stale > 0 or poll_lost < 0 or ack_lost < 0 or final_lost < 0:
            self.sink.write_line(
                f"# NOTE: inference UNRELIABLE ({total_stale} stale STATS repeats; "
                f"negative 'lost' = undercounted TX from undelivered counters). "
                f"Trust per-node ack-lost over these sums."
            )

        cycle_count = (
            self._matrix_count
            + self._cycle_incomplete
            + self._cycle_empty
            + self._cycle_export_overflow
        )
        node_count = self._infer_node_count()
        m_theoretical: Optional[int] = None
        coverage_pct: Optional[float] = None

        if node_count is not None:
            pairs_per_cycle = (node_count * (node_count - 1)) // 2
            m_theoretical = cycle_count * pairs_per_cycle
            if m_theoretical > 0:
                coverage_pct = (collector_m_rx / m_theoretical) * 100.0
        self.sink.write_line(
            f"#   Poll  TX={all_polls_tx}  RX={all_polls_rx}  lost-on-air={poll_lost}"
        )
        self.sink.write_line(
            f"#   Ack   TX={all_acks_tx}   RX={all_acks_rx}   lost-on-air={ack_lost}"
        )
        self.sink.write_line(
            f"#   Final TX={all_final_tx}  RX={all_final_rx}  lost-on-air={final_lost}"
        )
        self.sink.write_line(
            f"#   M_broadcast TX (responder-side)={all_m_tx} — compare to leader-side d_X_Y == 0 count to infer M-on-air loss"
        )

        if m_theoretical is None or m_theoretical == 0:
            self.sink.write_line(
                f"#   M received at collector: practical={collector_m_rx} theoretical=N/A coverage=N/A"
            )
        else:
            self.sink.write_line(
                f"#   M received at collector: practical={collector_m_rx} theoretical={m_theoretical} coverage={coverage_pct:.1f}% ({100.0 - coverage_pct:.1f}% lost)"
            )

    def _emit_d_row_delivery(self):
        """Per-source 'D' row delivery — WHICH node's row goes missing, and why.

        The aggregate coverage line says how many 'D's were lost but not whose,
        and a node's 'D' carries only the pairs it measured as a RESPONDER, so
        one lost 'D' removes that node's whole row from the matrix.  Dr/De come
        from the collector and split the two ways a row can disappear:

            lost = Mt - Dr > 0  ->  the frame never reached the collector
            De > 0              ->  it arrived, but the node had measured
                                    nothing (missed the 'G's, or its bit was
                                    clear in the initiator's valid_mask)

        Emitted only when the firmware reports Dr/De (interleaved builds).
        """
        counters = [
            (node, c)
            for node in self._node_stats.nodes()
            for c in (self._node_stats.get(node),)
            if c is not None
        ]
        # Firmware older than the Dr/De fields reports neither, and every node
        # would then read as 100% lost.  Take a single Dr/De sighting anywhere
        # as proof the build supports them; without one, say nothing.
        if not any(c.d_rx or c.d_empty for _, c in counters):
            return

        # Keep nodes that SENT 'D's even when none arrived — a row lost 100% of
        # the time is the loudest signal here and must not filter itself out.
        rows = [(n, c) for n, c in counters if c.m_broadcast_sent or c.d_rx]
        if not rows:
            return

        self.sink.write_line(
            "#   Per-source 'D' rows (Mt='D' sent by that node, "
            "Dr=received at collector, De=arrived empty):"
        )
        self.sink.write_line("#      N  Mt_last   Dr   De  lost  lost%")
        for node, c in rows:
            lost = c.m_broadcast_sent - c.d_rx
            pct = (lost / c.m_broadcast_sent * 100.0) if c.m_broadcast_sent else 0.0
            self.sink.write_line(
                f"#    {node:>3}  {c.m_broadcast_sent:>7}  {c.d_rx:>4}  "
                f"{c.d_empty:>3}  {lost:>4}  {pct:>5.1f}"
            )

    def _emit_fault_report(self):
        """Nodes that hit a hard fault and recovered via the survive-reset path.

        A non-zero fault_count means that node's MCU faulted, stashed the
        faulting PC in a backup register, and reset — so a node that seemed to
        "vanish then reappear" in the matrix was actually rebooting.  fault_pc
        maps to the exact source line via the build's .map file; a climbing
        fault_count across the run means it is reset-looping, not one-shot.

        Silent unless some node reports a fault, so clean runs stay clean.
        """
        faulted = []
        for node in self._node_stats.nodes():
            c = self._node_stats.get(node)
            if c is not None and c.fault_count:
                faulted.append((node, c))
        if not faulted:
            return

        self.sink.write_line("")
        self.sink.write_line(
            "## HARD FAULTS  (node reset itself and rejoined — see .map for the PC)"
        )
        self.sink.write_line("#    N  faults  faulting_PC")
        for node, c in faulted:
            self.sink.write_line(
                f"#  {node:>3}  {c.fault_count:>6}  0x{c.fault_pc:08X}"
            )

    def _emit_pair_stats(self):
        rows = self._stats.rows()
        if not rows:
            return
        self.sink.write_line("")
        self.sink.write_line("## PER-PAIR DISTANCE STATS (cm; 0 excluded from min/med/max/mean)")
        self.sink.write_line("# pair  valid  drop0  min  med  max  mean   std")
        for pair, valid, drop0, vmin, vmed, vmax, vmean, vstd in rows:
            if valid == 0:
                self.sink.write_line(
                    f"  {pair}   {valid:>4}   {drop0:>4}    -    -    -     -      -"
                )
                continue
            self.sink.write_line(
                f"  {pair}   {valid:>4}   {drop0:>4}   "
                f"{vmin:>3}  {vmed:>3.0f}  {vmax:>3}  {vmean:>4.1f}  {vstd:>5.1f}"
            )

    def _emit_notable(self):
        bullets: List[str] = []

        # Stability summary.
        if self._matrix_count > 0 and self._first_matrix_t is not None:
            span = self._last_matrix_t - self._first_matrix_t
            bullets.append(
                f"Run: {self._matrix_count} matrices over ~{span:.1f}s"
                + (f" ({self._matrix_count / span:.1f} matrices/s)" if span > 0 else "")
            )

        # Cycle reconciliation: failed cycles produce no matrix, so close the
        # gap explicitly.  Only shown when failures occurred.
        if (self._cycle_incomplete
                or self._cycle_empty
                or self._cycle_export_overflow):
            total = (
                self._matrix_count
                + self._cycle_incomplete
                + self._cycle_empty
                + self._cycle_export_overflow
            )
            success_pct = (self._matrix_count / total) * 100.0
            failure_pct = 100.0 - success_pct
            bullets.append(
                f"Cycles: {total} total = {self._matrix_count} complete"
                f" + {self._cycle_incomplete} incomplete + {self._cycle_empty} empty"
                f" + {self._cycle_export_overflow} export-overflow"
                f"; success={success_pct:.1f}% ({failure_pct:.1f}% failed)"
            )
            if self._missing_pairs:
                desc = ", ".join(
                    f"{p}={c}" for p, c in sorted(
                        self._missing_pairs.items(),
                        key=lambda kv: (int(kv[0].split('-')[0]), int(kv[0].split('-')[1]))
                    )
                )
                bullets.append(f"Incomplete missing-pair breakdown: {desc}")

        # Hard-fault recoveries — a node that reset itself mid-run. This is the
        # difference between "lossy" and "a node was rebooting", so it leads.
        if self._node_stats.has_any():
            faulted = [
                (n, self._node_stats.get(n))
                for n in self._node_stats.nodes()
                if self._node_stats.get(n) is not None
                and self._node_stats.get(n).fault_count
            ]
            if faulted:
                desc = ", ".join(
                    f"N{n} x{c.fault_count} @0x{c.fault_pc:08X}" for n, c in faulted
                )
                bullets.append(f"HARD FAULTS (node reset + rejoined): {desc}")

        if self._cycle_export_overflow:
            bullets.append(
                "Matrix export backlog: "
                f"{self._cycle_export_overflow} dropped cycles observed; "
                "firmware cumulative count="
                f"{self._export_overflow_firmware_count}"
            )

        # Per-pair drops.
        rows = self._stats.rows()
        dropped = [(pair, drop0) for pair, _v, drop0, *_ in rows if drop0 > 0]
        if dropped:
            descs = ", ".join(f"{p}={d}" for p, d in dropped)
            bullets.append(f"Dropouts (0cm frames) per pair: {descs}")
        else:
            bullets.append("No 0cm dropouts.")

        # DS-TWR stage drop highlights — signature set depends on the protocol.
        if self._node_stats.has_any():
            hpdwarn = sum(self._node_stats.get(n).hpdwarn_events for n in self._node_stats.nodes())
            if self.interleaved:
                q_lost = sum(self._node_stats.get(n).q_lost_events for n in self._node_stats.nodes())
                if q_lost or hpdwarn:
                    parts = []
                    if q_lost:
                        parts.append(f"{q_lost} q-lost (dead slots: no 'G' after Poll)")
                    if hpdwarn:
                        parts.append(f"{hpdwarn} hpdwarn")
                    bullets.append("DS-TWR drop signatures: " + ", ".join(parts))
                else:
                    bullets.append("DS-TWR drop signatures: none (no q-lost / hpdwarn).")
            else:
                ack_lost  = sum(self._node_stats.get(n).ack_lost_events  for n in self._node_stats.nodes())
                final_lost = sum(self._node_stats.get(n).final_lost_events for n in self._node_stats.nodes())
                if ack_lost or hpdwarn or final_lost:
                    parts = []
                    if ack_lost:
                        parts.append(f"{ack_lost} ack-lost")
                    if hpdwarn:
                        parts.append(f"{hpdwarn} hpdwarn")
                    if final_lost:
                        parts.append(f"{final_lost} final-lost")
                    bullets.append("DS-TWR drop signatures: " + ", ".join(parts))
                else:
                    bullets.append("DS-TWR drop signatures: none (no ack-lost / hpdwarn / final-lost).")

        # Outliers.
        if self._outliers.threshold_cm is not None:
            counts = self._outliers.per_pair_count
            if counts:
                desc = ", ".join(
                    f"{p}={c}" for p, c in sorted(counts.items(),
                                                  key=lambda kv: (int(kv[0].split('-')[0]),
                                                                  int(kv[0].split('-')[1])))
                )
                bullets.append(
                    f"Outliers (>{self._outliers.threshold_cm}cm): {desc}"
                )
            else:
                bullets.append(
                    f"No outliers above {self._outliers.threshold_cm}cm."
                )

        if not bullets:
            return

        self.sink.write_line("")
        self.sink.write_line("## NOTABLE")
        for b in bullets:
            self.sink.write_line(f"- {b}")

    def _infer_node_count(self) -> Optional[int]:
        if self._matrix_node_count is not None:
            return self._matrix_node_count
        nodes = self._node_stats.nodes()
        if not nodes:
            return None
        return max(nodes)

    # --- read-only handles ------------------------------------------------

    @property
    def matrix_count(self) -> int:
        return self._matrix_count

    @property
    def matrix_time_range(self) -> Optional[tuple]:
        if self._first_matrix_t is None:
            return None
        return (self._first_matrix_t, self._last_matrix_t)

    @property
    def warnings(self) -> WarningCounter:
        return self._warnings

    @property
    def stats(self) -> PairStatsAggregator:
        return self._stats

    @property
    def outliers(self) -> OutlierTracker:
        return self._outliers

    @property
    def node_stats(self) -> NodeStatsAggregator:
        return self._node_stats
