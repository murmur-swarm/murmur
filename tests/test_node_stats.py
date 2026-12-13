"""Tests for NodeStatsAggregator, focused on the stale-repeat fix.

The collector re-emits each node's cached counters every cycle; they only
change when that node's STATS delivery (leader self-report M / slave M) reaches
the collector.  An unchanged line must NOT be classified as an idle cycle --
that invented hundreds of fake idles for the leader (whose self-report is
dropped while the collector drains UART).  These tests pin the distinction
between a genuine idle (initiator delta 0 but responder counters moved) and a
stale repeat (all nine counters identical).
"""

from __future__ import annotations

import io

from logger.events import StatsEvent
from logger.format import CompactFormatter
from logger.sink import LogSink
from logger.stats import NodeStatsAggregator


class _VClock:
    def __init__(self, step=0.1):
        self.t = 0.0
        self.step = step

    def __call__(self):
        self.t += self.step
        return self.t


def _stats_line(node, p, a, f, h=0, b=0, pr=0, ack_sent=0, fr=0, mt=0, mr=None,
                dr=None, de=0, pg=0, ew=0, fp=0, fn=0):
    line = (f"STATS,N={node},P={p},A={a},F={f},H={h},B={b},"
            f"Pr={pr},As={ack_sent},Fr={fr},Mt={mt}")
    if mr is not None:
        line += f",Mr={mr}"
    if dr is not None:
        line += f",Dr={dr},De={de},Pg={pg},Ew={ew},Fp={fp},Fn={fn}"
    return line


def ev(node, p=0, a=0, f=0, h=0, b=0, pr=0, ack_sent=0, fr=0, mt=0, mr=0, t=0.0):
    return StatsEvent(
        node_addr=node,
        poll_sent=p,
        ack_received=a,
        final_sent=f,
        hpdwarn_count=h,
        beacon_received=b,
        poll_received=pr,
        ack_sent=ack_sent,
        final_received=fr,
        m_broadcast_sent=mt,
        m_received_collector=mr,
        relative_time=t,
    )


def feed(agg, events):
    for e in events:
        agg.update(e)


# ---------------------------------------------------------------------------
# baseline
# ---------------------------------------------------------------------------


def test_first_event_is_baseline_only():
    agg = NodeStatsAggregator()
    agg.update(ev(1, p=100, a=99, f=99))
    c = agg.get(1)
    assert c.cycles_seen == 1
    assert c.ok_cycles == 0
    assert c.ack_lost_events == 0
    assert c.idle_cycles == 0
    assert c.stale_repeats == 0


# ---------------------------------------------------------------------------
# stale repeat (the fix)
# ---------------------------------------------------------------------------


def test_identical_line_is_stale_not_idle():
    agg = NodeStatsAggregator()
    feed(agg, [ev(1, p=100, a=100, f=100), ev(1, p=100, a=100, f=100)])
    c = agg.get(1)
    assert c.stale_repeats == 1
    assert c.idle_cycles == 0          # the bug: this used to be 1
    assert c.cycles_seen == 1          # stale line is not a counted cycle


def test_leader_polling_every_cycle_but_mostly_stale():
    # Leader sends 5 polls/cycle; its self-report reaches the collector only on
    # cycle 1 (fresh) and cycle 4 (fresh); cycles 2,3,5 are stale re-emits.
    agg = NodeStatsAggregator()
    feed(agg, [
        ev(1, p=5,  a=5,  f=5),    # baseline
        ev(1, p=5,  a=5,  f=5),    # stale
        ev(1, p=5,  a=5,  f=5),    # stale
        ev(1, p=20, a=20, f=20),   # fresh (covers 3 missed cycles): ok-ish
        ev(1, p=20, a=20, f=20),   # stale
    ])
    c = agg.get(1)
    assert c.stale_repeats == 3
    assert c.idle_cycles == 0          # never falsely idle
    assert c.ok_cycles == 1            # the one fresh delta classified


# ---------------------------------------------------------------------------
# genuine idle must survive (NOT be swallowed as stale)
# ---------------------------------------------------------------------------


def test_genuine_idle_when_only_responder_counters_move():
    # N6-like: never initiates (dP=0), but responds every cycle (Pr/As/Fr/Mt
    # increase).  The line is NOT identical -> must classify as a real idle.
    agg = NodeStatsAggregator()
    feed(agg, [
        ev(6, pr=10, ack_sent=10, fr=10, mt=10),
        ev(6, pr=15, ack_sent=15, fr=15, mt=15),
        ev(6, pr=20, ack_sent=20, fr=20, mt=20),
    ])
    c = agg.get(6)
    assert c.stale_repeats == 0
    assert c.idle_cycles == 2          # two fresh lines, both initiator-idle
    assert c.cycles_seen == 3


def test_idle_beacon_present_vs_miss():
    agg = NodeStatsAggregator()
    feed(agg, [
        ev(3, p=0, b=0,  pr=5,  ack_sent=5),
        ev(3, p=0, b=0,  pr=10, ack_sent=10),   # idle, beacon delta 0 -> miss
        ev(3, p=0, b=1,  pr=15, ack_sent=15),   # idle, beacon delta 1 -> present
    ])
    c = agg.get(3)
    assert c.idle_with_beacon_miss == 1
    assert c.idle_with_beacon_present == 1


# ---------------------------------------------------------------------------
# classification still correct on fresh deltas
# ---------------------------------------------------------------------------


def test_ok_cycle():
    agg = NodeStatsAggregator()
    feed(agg, [ev(2, p=10, a=10, f=10), ev(2, p=15, a=15, f=15)])
    c = agg.get(2)
    assert c.ok_cycles == 1
    assert c.ack_lost_events == 0


def test_ack_lost_counts_difference():
    agg = NodeStatsAggregator()
    feed(agg, [ev(2, p=10, a=10, f=10), ev(2, p=15, a=13, f=13)])
    c = agg.get(2)
    assert c.ack_lost_events == 2       # dP=5, dA=3
    assert c.ok_cycles == 0


def test_hpdwarn_takes_precedence():
    agg = NodeStatsAggregator()
    feed(agg, [ev(2, p=10, a=10, f=10, h=0), ev(2, p=15, a=14, f=14, h=1)])
    c = agg.get(2)
    assert c.hpdwarn_events == 1
    assert c.ack_lost_events == 0       # hpdwarn branch wins


def test_final_lost():
    agg = NodeStatsAggregator()
    feed(agg, [ev(2, p=10, a=10, f=10), ev(2, p=15, a=15, f=13)])
    c = agg.get(2)
    assert c.final_lost_events == 2     # dA=5, dF=3, dH=0
    assert c.ack_lost_events == 0


def test_stale_then_fresh_resumes_against_last_value():
    # After stale repeats, the next fresh delta is measured against the last
    # stored value (unchanged by stale lines), so the delta is correct.
    agg = NodeStatsAggregator()
    feed(agg, [
        ev(2, p=10, a=10, f=10),   # baseline
        ev(2, p=10, a=10, f=10),   # stale
        ev(2, p=14, a=14, f=14),   # fresh: dP=4 vs the baseline 10, ok
    ])
    c = agg.get(2)
    assert c.stale_repeats == 1
    assert c.ok_cycles == 1
    assert c.total_polls == 4


def test_aggregate_totals_unaffected_by_stale():
    agg = NodeStatsAggregator()
    feed(agg, [
        ev(2, p=10, a=10, f=10, pr=10, ack_sent=10, fr=10, mt=10),
        ev(2, p=10, a=10, f=10, pr=10, ack_sent=10, fr=10, mt=10),  # stale
        ev(2, p=12, a=12, f=12, pr=12, ack_sent=12, fr=12, mt=12),
    ])
    c = agg.get(2)
    assert c.total_polls == 2
    assert c.total_m_sent == 2
    assert c.stale_repeats == 1


# ---------------------------------------------------------------------------
# rendering: stale column + unreliable-inference note (CompactFormatter)
# ---------------------------------------------------------------------------


def _render_session(stats_lines, interleaved=False):
    buf = io.StringIO()
    fmt = CompactFormatter(LogSink(log_file=buf, console=io.StringIO()),
                           session_start=0.0, clock=_VClock(),
                           interleaved=interleaved)
    fmt.on_session_open(session_name="t", port="SIM", baud=460800)
    for line in stats_lines:
        fmt.on_raw_line(line)
    fmt.on_session_close()
    return buf.getvalue()


def test_render_shows_stale_column_not_fake_idle():
    out = _render_session([
        _stats_line(2, 5, 5, 5),     # baseline
        _stats_line(2, 5, 5, 5),     # stale
        _stats_line(2, 10, 10, 10),  # fresh ok
    ])
    assert "stale" in out                       # new column header present
    # The stale repeat is reported as stale, not as a fabricated idle cycle.
    assert "STAGE COUNTERS" in out


def test_render_flags_unreliable_inference_on_stale():
    out = _render_session([
        _stats_line(1, 5, 5, 5),
        _stats_line(1, 5, 5, 5),     # stale -> total_stale > 0
    ])
    assert "UNRELIABLE" in out


def test_render_no_unreliable_note_when_clean():
    # Fresh, self-consistent deltas: no stale, no negative lost -> no warning.
    out = _render_session([
        _stats_line(2, 0, 0, 0, pr=0, ack_sent=0),
        _stats_line(2, 5, 5, 5, pr=5, ack_sent=5),
    ])
    assert "UNRELIABLE" not in out


# ---------------------------------------------------------------------------
# interleaved mode (USE_INTERLEAVED_DSTWR firmware; identical STATS wire
# format, different counter semantics — see uart_protocol/UART_PROTOCOL.md §3.3)
# ---------------------------------------------------------------------------


def test_interleaved_healthy_cycle_is_ok_not_final_lost():
    # dP=1, dA=3 (three 'Q's collected), dF=1 (one 'G') — the pairwise rules
    # would call this final-lost; the interleaved model must call it ok.
    agg = NodeStatsAggregator(interleaved=True)
    agg.update(ev(1, p=10, a=30, f=10))
    agg.update(ev(1, p=11, a=33, f=11))
    c = agg.get(1)
    assert c.ok_cycles == 1
    assert c.final_lost_events == 0
    assert c.q_lost_events == 0


def test_interleaved_dead_slot_is_q_lost():
    # Poll went out but no 'G' followed: the initiator never collected every
    # 'Q', so the whole slot died — the signature of the missing-'Q' gap.
    agg = NodeStatsAggregator(interleaved=True)
    agg.update(ev(1, p=10, a=30, f=10))
    agg.update(ev(1, p=11, a=31, f=10))
    c = agg.get(1)
    assert c.q_lost_events == 1
    assert c.ok_cycles == 0
    assert c.ack_lost_events == 0
    assert c.final_lost_events == 0


def test_interleaved_sink_counts_no_slot_not_failure():
    # The sink never initiates: responder counters move, dP == dF == 0.
    agg = NodeStatsAggregator(interleaved=True)
    agg.update(ev(6, pr=10, ack_sent=10, b=5))
    agg.update(ev(6, pr=15, ack_sent=15, fr=5, b=6))
    c = agg.get(6)
    assert c.idle_cycles == 1                 # rendered as "no-slot"
    assert c.idle_with_beacon_present == 1
    assert c.q_lost_events == 0
    assert c.ok_cycles == 0


def test_interleaved_hpdwarn_takes_precedence_over_q_lost():
    agg = NodeStatsAggregator(interleaved=True)
    agg.update(ev(2, p=10, f=10))
    agg.update(ev(2, p=11, f=10, h=1))
    c = agg.get(2)
    assert c.hpdwarn_events == 1
    assert c.q_lost_events == 0


def test_interleaved_stale_detection_still_works():
    agg = NodeStatsAggregator(interleaved=True)
    agg.update(ev(1, p=10, a=30, f=10))
    agg.update(ev(1, p=10, a=30, f=10))       # identical -> stale, unclassified
    c = agg.get(1)
    assert c.stale_repeats == 1
    assert c.ok_cycles == 0
    assert c.q_lost_events == 0


def test_render_interleaved_semantics_columns_and_d_coverage():
    out = _render_session([
        _stats_line(1, 10, 30, 10, mt=5, mr=100),
        _stats_line(1, 11, 33, 11, mt=6, mr=101),   # ok cycle + one 'D' delivered
    ], interleaved=True)
    assert "# interleaved semantics:" in out
    assert "q-lost" in out
    assert "no-slot" in out
    assert "D reports at collector" in out
    assert "coverage=100.0%" in out
    # Pairwise-only artifacts must NOT appear:
    assert "lost-on-air" not in out
    assert "final-lost" not in out
    assert "theoretical" not in out


def test_render_interleaved_preserves_hard_fault_and_export_backlog_diagnostics():
    out = _render_session([
        _stats_line(2, 10, 30, 10, mt=5, mr=100,
                    dr=5, pg=2, fp=0x08001234, fn=1),
        "ERR_MATRIX_EXPORT_BACKLOG_OVERFLOW,count=7",
    ], interleaved=True)

    assert "HARD FAULTS (node reset + rejoined): N2 x1 @0x08001234" in out
    assert "Matrix export backlog: 1 dropped cycles observed" in out
    assert "firmware cumulative count=7" in out
    assert "1 export-overflow" in out


def test_render_pairwise_output_unchanged_by_feature():
    out = _render_session([
        _stats_line(2, 0, 0, 0),
        _stats_line(2, 5, 5, 5),
    ])
    assert "lost-on-air" in out               # pairwise inference intact
    assert "# interleaved semantics:" not in out
    assert "q-lost" not in out
