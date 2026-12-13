"""Unit + end-to-end tests for the compact logger pipeline.

Run with:  pytest tests/
"""

from __future__ import annotations

import io
from datetime import datetime
from pathlib import Path

import pytest

from logger.events import LineClassifier, RegDumpLine, SystemEvent, UnknownLine
from logger.format import (
    CompactFormatter,
    RawFormatter,
    ResilientFormatter,
    VerboseFormatter,
)
from logger.parser import (
    LeaderMatrixParser,
    MatrixSnapshot,
    PartialMatrixSnapshot,
    validate_matrix_snapshot,
)
from logger.sink import LogSink
from logger.stats import (
    HeartbeatCollapser,
    PairStatsAggregator,
    RegDumpDiffer,
    WarningCounter,
    extract_pair_from_warning,
    pair_label,
    upper_triangle_pairs,
)


FIXTURES = Path(__file__).parent / "fixtures"


class VClock:
    """Deterministic monotonic clock for tests."""

    def __init__(self, step: float = 0.1):
        self.t = 0.0
        self.step = step

    def __call__(self) -> float:
        self.t += self.step
        return self.t


def _replay(raw_lines, fmt):
    parser = LeaderMatrixParser(on_matrix_ready=fmt.on_matrix)
    in_matrix = False
    for line in raw_lines:
        s = line.strip()
        if s.startswith("BEGIN_MATRIX"):
            in_matrix = True
            parser.feed(line)
            continue
        if s.startswith("END_MATRIX"):
            parser.feed(line)
            in_matrix = False
            continue
        if in_matrix:
            parser.feed(line)
            continue
        fmt.on_raw_line(line)


def _new_compact(**kwargs):
    buf = io.StringIO()
    sink = LogSink(log_file=buf, console=io.StringIO())
    fmt = CompactFormatter(sink, session_start=0.0, clock=VClock(0.1), **kwargs)
    return fmt, buf


# ---------------------------------------------------------------------------
# stats / classifier basics
# ---------------------------------------------------------------------------


def test_pair_label_is_canonical():
    assert pair_label(2, 1) == "1-2"
    assert pair_label(3, 5) == "3-5"


def test_upper_triangle_pairs_n3():
    assert upper_triangle_pairs(3) == ["1-2", "1-3", "2-3"]


def test_upper_triangle_pairs_n6_size():
    assert len(upper_triangle_pairs(6)) == 15


def test_extract_pair_from_warning():
    assert extract_pair_from_warning("d_2_3 is missing or zero") == "2-3"
    assert extract_pair_from_warning("d_3_1 is negative: -5") == "1-3"
    assert extract_pair_from_warning("matrix row count mismatch") is None


def test_classifier_reg_single():
    c = LineClassifier()
    e = c.classify("reg[0F]=0000800002", 1.0)
    assert isinstance(e, RegDumpLine)
    assert e.reg_key == "0F" and e.value == "0000800002" and not e.is_sub


def test_classifier_reg_sub():
    e = LineClassifier().classify("reg[21:00]=98FFFC10", 1.0)
    assert isinstance(e, RegDumpLine)
    assert e.reg_key == "21:00" and e.value == "98FFFC10" and e.is_sub


def test_classifier_event_vs_unknown():
    c = LineClassifier()
    assert isinstance(c.classify("Node init: addr=0x0001", 0.0), SystemEvent)
    assert isinstance(c.classify("some random debug noise", 0.0), UnknownLine)


def test_classifier_blank_returns_none():
    assert LineClassifier().classify("   ", 0.0) is None


def test_compact_export_backlog_overflow_is_visible_and_reconciled():
    fmt, buf = _new_compact()
    fmt.on_session_open(session_name="overflow", port="SIM", baud=460800)

    fmt.on_raw_line("ERR_MATRIX_EXPORT_BACKLOG_OVERFLOW,count=17")
    fmt.on_session_close()

    out = buf.getvalue()
    assert "ERR_MATRIX_EXPORT_BACKLOG_OVERFLOW count=17 dropped_cycle=true" in out
    assert "1 export-overflow" in out
    assert (
        "Matrix export backlog: 1 dropped cycles observed; "
        "firmware cumulative count=17"
    ) in out


def test_compact_multiple_export_overflows_track_observed_and_firmware_counts():
    fmt, buf = _new_compact()
    fmt.on_session_open(session_name="overflow", port="SIM", baud=460800)

    fmt.on_raw_line("ERR_MATRIX_EXPORT_BACKLOG_OVERFLOW,count=17")
    fmt.on_raw_line("ERR_MATRIX_EXPORT_BACKLOG_OVERFLOW,count=18")
    fmt.on_raw_line("ERR_MATRIX_EXPORT_BACKLOG_OVERFLOW,count=21")
    fmt.on_session_close()

    out = buf.getvalue()
    assert out.count("dropped_cycle=true") == 3
    assert "3 export-overflow" in out
    assert (
        "Matrix export backlog: 3 dropped cycles observed; "
        "firmware cumulative count=21"
    ) in out


def test_resilient_formatter_records_one_failure_and_continues():
    class FlakyFormatter(RawFormatter):
        def __init__(self, sink):
            super().__init__(sink, session_start=0.0, clock=lambda: 1.25)
            self.seen = []

        def on_raw_line(self, line):
            if line == "bad":
                raise ValueError("one bad line")
            self.seen.append(line)

    buf = io.StringIO()
    base = FlakyFormatter(LogSink(log_file=buf, console=io.StringIO()))
    fmt = ResilientFormatter(base)

    fmt.on_raw_line("bad")
    fmt.on_raw_line("good")

    out = buf.getvalue()
    assert "# LOGGER_ERROR t=1.25 stage=on_raw_line" in out
    assert "exception=ValueError: 'one bad line'" in out
    assert "input='bad'" in out
    assert base.seen == ["good"]


def test_resilient_formatter_contains_matrix_and_partial_failures():
    class FlakyFormatter(RawFormatter):
        def on_matrix(self, snapshot):
            raise RuntimeError("matrix render failed")

        def on_partial_matrix(self, snapshot):
            raise RuntimeError("partial render failed")

    buf = io.StringIO()
    base = FlakyFormatter(
        LogSink(log_file=buf, console=io.StringIO()),
        session_start=0.0,
        clock=lambda: 2.5,
    )
    fmt = ResilientFormatter(base)
    matrix = MatrixSnapshot(
        iteration=7,
        node_count=2,
        distances=[[0, 10], [10, 0]],
        timestamp=0.0,
    )
    partial = PartialMatrixSnapshot(
        node_count=2,
        distances=[[0, 0], [0, 0]],
        timestamp=0.0,
    )

    fmt.on_matrix(matrix)
    fmt.on_partial_matrix(partial)

    out = buf.getvalue()
    assert "stage=on_matrix exception=RuntimeError" in out
    assert "MatrixSnapshot(iteration=7, nodes=2)" in out
    assert "stage=on_partial_matrix exception=RuntimeError" in out
    assert "PartialMatrixSnapshot(nodes=2)" in out


# ---------------------------------------------------------------------------
# warning de-duplication (the bug fix in validate_matrix_snapshot)
# ---------------------------------------------------------------------------


def test_validate_matrix_snapshot_dedupes_symmetric_zero():
    snap = MatrixSnapshot(
        iteration=1, node_count=3,
        distances=[[0, 54, 64], [54, 0, 0], [64, 0, 0]],
        timestamp=0.0,
    )
    warnings = validate_matrix_snapshot(snap)
    missing = [w for w in warnings if "missing or zero" in w]
    assert missing == ["d_2_3 is missing or zero"], warnings


def test_validate_matrix_snapshot_clean():
    snap = MatrixSnapshot(
        iteration=1, node_count=3,
        distances=[[0, 54, 64], [54, 0, 98], [64, 98, 0]],
        timestamp=0.0,
    )
    assert validate_matrix_snapshot(snap) == []


# ---------------------------------------------------------------------------
# warning counter
# ---------------------------------------------------------------------------


def test_warning_counter_per_pair():
    wc = WarningCounter()
    wc.add("d_2_3 is missing or zero")
    wc.add("d_2_3 is missing or zero")
    wc.add("d_1_2 is missing or zero")
    wc.add("matrix row count mismatch")
    assert wc.per_pair == {"2-3": 2, "1-2": 1}
    assert wc.other == ["matrix row count mismatch"]
    assert wc.has_any()


# ---------------------------------------------------------------------------
# heartbeat collapser
# ---------------------------------------------------------------------------


def test_heartbeat_collapses_consecutive_identical():
    hb = HeartbeatCollapser(min_collapse=2)
    out = []
    out += hb.feed("RX watchdog", 0.0)
    out += hb.feed("RX watchdog", 0.5)
    out += hb.feed("RX watchdog", 1.0)
    out += hb.feed("other event", 2.0)   # flushes the run
    out += hb.flush()                    # flushes "other event" singleton

    # The first occurrence is live, two repeats become one summary, and the
    # different event is also emitted immediately.
    assert len(out) == 3
    t0, text0 = out[0]
    assert t0 == 0.0
    assert text0 == "RX watchdog"
    t1, text1 = out[1]
    assert t1 == 0.5
    assert "repeated x2" in text1 and "0.50-1.00" in text1
    assert out[2] == (2.0, "other event")


def test_heartbeat_singleton_not_collapsed():
    hb = HeartbeatCollapser(min_collapse=2)
    out = hb.feed("a", 0.0) + hb.feed("b", 1.0) + hb.flush()
    assert out == [(0.0, "a"), (1.0, "b")]


def test_heartbeat_first_occurrence_is_emitted_immediately():
    hb = HeartbeatCollapser(min_collapse=2)

    assert hb.feed("LISTEN", 5.04) == [(5.04, "LISTEN")]


def test_heartbeat_flushes_in_flight_repeats():
    hb = HeartbeatCollapser(min_collapse=2)

    assert hb.feed("RX watchdog", 0.0) == [(0.0, "RX watchdog")]
    assert hb.feed("RX watchdog", 0.5) == []
    assert hb.feed("RX watchdog", 1.0) == []

    assert hb.flush() == [
        (0.5, "RX watchdog repeated x2 (0.50-1.00)"),
    ]
    assert hb.flush() == []


# ---------------------------------------------------------------------------
# reg dump differ
# ---------------------------------------------------------------------------


def test_reg_dump_differ_first_returns_none():
    rd = RegDumpDiffer()
    assert rd.update({"00": "AAAA", "01": "BBBB"}) is None


def test_reg_dump_differ_diff():
    rd = RegDumpDiffer()
    rd.update({"00": "AAAA", "01": "BBBB"})
    diffs = rd.update({"00": "AAAA", "01": "CCCC", "02": "DDDD"})
    # No diff for "00", one change for "01", and "02" is a new key.
    keys = {k for k, _, _ in diffs}
    assert keys == {"01", "02"}


# ---------------------------------------------------------------------------
# stats aggregator
# ---------------------------------------------------------------------------


def test_pair_stats_basic():
    agg = PairStatsAggregator()
    snaps = [
        MatrixSnapshot(1, 3, [[0, 10, 20], [10, 0, 30], [20, 30, 0]], 0.0),
        MatrixSnapshot(2, 3, [[0, 12, 22], [12, 0, 32], [22, 32, 0]], 0.0),
        MatrixSnapshot(3, 3, [[0, 0, 24], [0, 0, 0], [24, 0, 0]], 0.0),
    ]
    for s in snaps:
        agg.update(s)
    rows = {row[0]: row for row in agg.rows()}
    assert rows["1-2"][1] == 2 and rows["1-2"][2] == 1   # valid, drop0
    assert rows["1-3"][1] == 3 and rows["1-3"][2] == 0
    assert rows["2-3"][1] == 2 and rows["2-3"][2] == 1


# ---------------------------------------------------------------------------
# end-to-end via the sample fixture
# ---------------------------------------------------------------------------


@pytest.fixture
def sample_raw_lines():
    return (FIXTURES / "sample_raw.txt").read_text(encoding="utf-8").splitlines()


def test_compact_end_to_end_structure(sample_raw_lines):
    fmt, buf = _new_compact(warning_flush_interval=2)
    fmt.on_session_open(session_name="sample", port="SIM", baud=460800)
    _replay(sample_raw_lines, fmt)
    fmt.on_session_close()
    out = buf.getvalue()

    # All major sections present.
    assert "## REGISTER DUMP" in out
    assert "## TIMELINE / EVENTS" in out
    assert "## RANGING MATRIX TIME SERIES" in out
    assert "## MATRIX WARNING SUMMARY" in out
    assert "## PER-PAIR DISTANCE STATS" in out
    assert "## NOTABLE" in out


def test_compact_warning_count_matches_zero_pairs(sample_raw_lines):
    """Spec acceptance: assert warning count == number of zero pairs in fixture."""
    fmt, buf = _new_compact(warning_flush_interval=0)
    fmt.on_session_open(session_name="sample", port="SIM", baud=460800)
    _replay(sample_raw_lines, fmt)
    fmt.on_session_close()

    # Fixture has 4 zero pairs across 5 matrices:
    #   matrix 3:  d_1_2 = 0
    #   matrix 4:  d_1_3 = 0  and  d_2_3 = 0  (-> 2 warnings)
    #   matrix 5:  none
    # ...also matrix 3 reports d_1_2=0 only; so total = 1 + 2 = 3.
    counts = fmt.warnings.per_pair
    total = sum(counts.values())
    assert total == 3, counts
    assert counts == {"1-2": 1, "1-3": 1, "2-3": 1}


def test_compact_matrix_rows_round_trip(sample_raw_lines):
    """Generated compact log -> minimal parser -> matches firmware values."""
    fmt, buf = _new_compact(warning_flush_interval=0)
    fmt.on_session_open(session_name="sample", port="SIM", baud=460800)
    _replay(sample_raw_lines, fmt)
    fmt.on_session_close()

    pairs, rows = _parse_matrix_series(buf.getvalue())
    assert pairs == ["1-2", "1-3", "2-3"]

    # Expected pair values per matrix (from the fixture).
    expected = [
        {"1-2": 54, "1-3": 64, "2-3": 98},
        {"1-2": 55, "1-3": 63, "2-3": 94},
        {"1-2": 0,  "1-3": 60, "2-3": 95},
        {"1-2": 52, "1-3": 0,  "2-3": 0},
        {"1-2": 53, "1-3": 61, "2-3": 99},
    ]
    assert len(rows) == len(expected)
    for (_t, got), want in zip(rows, expected):
        assert got == want


def test_compact_replay_continues_across_export_overflow():
    fmt, buf = _new_compact(warning_flush_interval=0)
    fmt.on_session_open(session_name="overflow-replay", port="SIM", baud=460800)

    _replay([
        "BEGIN_MATRIX,2",
        "D,1,2,10",
        "END_MATRIX",
        "ERR_MATRIX_EXPORT_BACKLOG_OVERFLOW,count=1",
        "BEGIN_MATRIX,2",
        "D,1,2,20",
        "END_MATRIX",
    ], fmt)
    fmt.on_session_close()

    out = buf.getvalue()
    assert fmt.matrix_count == 2
    assert "ERR_MATRIX_EXPORT_BACKLOG_OVERFLOW count=1 dropped_cycle=true" in out
    assert "  10" in out
    assert "  20" in out


def test_verbose_format_matches_legacy_shape(sample_raw_lines):
    buf = io.StringIO()
    sink = LogSink(log_file=buf, console=io.StringIO())
    fmt = VerboseFormatter(sink, session_start=0.0, clock=VClock(0.1))
    fmt.on_session_open(session_name="sample", port="SIM", baud=460800)
    _replay(sample_raw_lines, fmt)
    fmt.on_session_close()

    out_lines = [line for line in buf.getvalue().splitlines() if line]
    # Every emitted line should bear a [HH:MM:SS.mmm] stamp.
    assert all(line.startswith("[") and "]" in line for line in out_lines), out_lines[:3]
    # Five matrices -> five MTX[3]: lines.
    mtx_lines = [line for line in out_lines if "MTX[3]:" in line]
    assert len(mtx_lines) == 5


def test_verbose_format_uses_explicit_uart_receive_time():
    buf = io.StringIO()
    sink = LogSink(log_file=buf, console=io.StringIO())
    wall_times = [datetime(2026, 1, 2, 3, 4, 5, 600000).timestamp()]
    fmt = VerboseFormatter(
        sink,
        session_start=100.0,
        clock=lambda: 100.0,
        wall_clock=lambda: wall_times.pop(0),
    )

    fmt.on_raw_line("received", received_at=102.25)

    assert wall_times == []
    assert buf.getvalue() == "[03:04:07.850] received\n"


def test_raw_format_relative_stamped(sample_raw_lines):
    buf = io.StringIO()
    sink = LogSink(log_file=buf, console=io.StringIO())
    fmt = RawFormatter(sink, session_start=0.0, clock=VClock(0.1))
    fmt.on_session_open(session_name="sample", port="SIM", baud=460800)
    _replay(sample_raw_lines, fmt)
    fmt.on_session_close()

    body = [
        line
        for line in buf.getvalue().splitlines()
        if line and not line.startswith("#")
    ]
    # Every body line starts with a numeric relative timestamp.
    for line in body:
        head = line.split()[0]
        float(head)   # would raise on a non-numeric prefix


def test_raw_format_uses_explicit_uart_receive_time():
    buf = io.StringIO()
    sink = LogSink(log_file=buf, console=io.StringIO())
    fmt = RawFormatter(
        sink,
        session_start=100.0,
        clock=lambda: (_ for _ in ()).throw(AssertionError("clock was consulted")),
    )

    fmt.on_raw_line("received", received_at=103.63)

    assert buf.getvalue() == "   3.63  received\n"


def test_compact_format_uses_explicit_uart_receive_time():
    buf = io.StringIO()
    sink = LogSink(log_file=buf, console=io.StringIO())
    fmt = CompactFormatter(
        sink,
        session_start=100.0,
        clock=lambda: (_ for _ in ()).throw(AssertionError("clock was consulted")),
    )

    fmt.on_raw_line("Mesh mode: collector", received_at=103.63)

    assert "  3.63  Mesh mode: collector\n" in buf.getvalue()


def test_compact_startup_events_are_visible_without_a_later_event():
    buf = io.StringIO()
    sink = LogSink(log_file=buf, console=io.StringIO())
    fmt = CompactFormatter(sink, session_start=0.0, clock=lambda: 99.0)

    fmt.on_raw_line("Mesh mode: collector", received_at=1.39)
    assert "  1.39  Mesh mode: collector\n" in buf.getvalue()

    fmt.on_raw_line("[N255] LISTEN ready for triggers", received_at=5.04)
    assert "  5.04  [N255] LISTEN ready for triggers\n" in buf.getvalue()


def test_relative_default_clock_is_monotonic(monkeypatch):
    monotonic_values = iter([50.0, 52.0])
    monkeypatch.setattr("logger.format.time.monotonic", lambda: next(monotonic_values))
    monkeypatch.setattr(
        "logger.format.time.time",
        lambda: (_ for _ in ()).throw(AssertionError("wall clock was consulted")),
    )
    buf = io.StringIO()
    sink = LogSink(log_file=buf, console=io.StringIO())
    fmt = RawFormatter(sink)

    fmt.on_raw_line("after wall-clock correction")

    assert buf.getvalue() == "   2.00  after wall-clock correction\n"


# ---------------------------------------------------------------------------
# minimal parser (the one promised by FORMAT.md)
# ---------------------------------------------------------------------------


def _parse_matrix_series(text):
    rows, pairs, in_series = [], None, False
    for s in text.splitlines():
        if s.startswith("## RANGING MATRIX"):
            in_series = True
            continue
        if s.startswith("##"):
            in_series = False
            continue
        if not in_series or not s.strip() or s.startswith("#"):
            continue
        toks = s.split()
        if pairs is None:
            pairs = toks[1:]
            continue
        t = float(toks[0])
        vals = [None if v == "." else int(v) for v in toks[1:]]
        rows.append((t, dict(zip(pairs, vals))))
    return pairs, rows
