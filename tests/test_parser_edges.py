"""Edge-case characterization tests for LeaderMatrixParser.

Pins current behavior before the Phase-2 robustness changes. Tests marked
"characterization" intentionally assert today's behavior; the Phase-2 commit
flips the marked assertions together with the code.
"""

from __future__ import annotations

import pytest

from logger.parser import LeaderMatrixParser


def collect(lines):
    snapshots = []
    parser = LeaderMatrixParser(snapshots.append)
    for line in lines:
        parser.feed(line)
    return snapshots


def test_basic_matrix_roundtrip():
    snaps = collect([
        "BEGIN_MATRIX,3",
        "D,1,2,54",
        "D,1,3,64",
        "D,2,3,98",
        "END_MATRIX",
    ])
    assert len(snaps) == 1
    s = snaps[0]
    assert s.node_count == 3
    assert s.distances[0][1] == s.distances[1][0] == 54
    assert s.distances[1][2] == s.distances[2][1] == 98
    assert s.distances[0][0] == 0


def test_d_lines_outside_matrix_ignored():
    snaps = collect(["D,1,2,54", "END_MATRIX"])
    assert snaps == []


def test_garbage_and_firmware_chatter_ignored():
    snaps = collect([
        "reg[00]=00DECA0130",
        "[N1] RX watchdog refreshing radio",
        "",
        "BEGIN_MATRIX,2",
        "not,a,d,line,at,all",
        "D,1,2,77",
        "END_MATRIX",
    ])
    assert len(snaps) == 1
    assert snaps[0].distances[0][1] == 77


def test_malformed_begin_resets_state():
    snaps = collect([
        "BEGIN_MATRIX,abc",
        "D,1,2,54",
        "END_MATRIX",
    ])
    assert snaps == []


def test_begin_with_zero_nodes_rejected():
    snaps = collect(["BEGIN_MATRIX,0", "END_MATRIX"])
    assert snaps == []


def test_double_begin_restarts_matrix():
    snaps = collect([
        "BEGIN_MATRIX,2",
        "D,1,2,11",
        "BEGIN_MATRIX,2",        # firmware restarted mid-matrix
        "D,1,2,22",
        "END_MATRIX",
    ])
    assert len(snaps) == 1
    assert snaps[0].distances[0][1] == 22


def test_out_of_range_node_ignored():
    snaps = collect([
        "BEGIN_MATRIX,2",
        "D,1,3,55",              # node 3 does not exist in a 2-node matrix
        "D,1,2,44",
        "END_MATRIX",
    ])
    assert len(snaps) == 1
    assert snaps[0].distances[0][1] == 44


def test_negative_distance_currently_stored():
    # Characterization: the wire never carries negatives today (uint16), but
    # the parser itself accepts them and the validator flags them.
    snaps = collect([
        "BEGIN_MATRIX,2",
        "D,1,2,-5",
        "END_MATRIX",
    ])
    assert snaps[0].distances[0][1] == -5


def test_diagonal_entry_rejected():
    # Fix 9: D,a,a is never emitted by firmware; the parser must not let it
    # corrupt the zero diagonal.
    snaps = collect([
        "BEGIN_MATRIX,2",
        "D,2,2,42",
        "D,1,2,33",
        "END_MATRIX",
    ])
    assert snaps[0].distances[1][1] == 0
    assert snaps[0].distances[0][1] == 33


def test_iteration_counter_increments_across_matrices():
    snaps = collect([
        "BEGIN_MATRIX,2", "D,1,2,10", "END_MATRIX",
        "BEGIN_MATRIX,2", "D,1,2,20", "END_MATRIX",
    ])
    assert [s.iteration for s in snaps] == [1, 2]


def test_complete_callback_failure_does_not_poison_next_matrix():
    snapshots = []
    calls = 0

    def flaky(snapshot):
        nonlocal calls
        calls += 1
        if calls == 1:
            raise RuntimeError("first complete callback failed")
        snapshots.append(snapshot)

    parser = LeaderMatrixParser(on_matrix_ready=flaky)
    parser.feed("BEGIN_MATRIX,2")
    parser.feed("D,1,2,10")
    with pytest.raises(RuntimeError):
        parser.feed("END_MATRIX")

    parser.feed("BEGIN_MATRIX,2")
    parser.feed("D,1,2,20")
    parser.feed("END_MATRIX")

    assert len(snapshots) == 1
    assert snapshots[0].iteration == 2
    assert snapshots[0].distances[0][1] == 20


def test_partial_callback_failure_does_not_poison_next_block():
    snapshots = []
    calls = 0

    def flaky(snapshot):
        nonlocal calls
        calls += 1
        if calls == 1:
            raise RuntimeError("first partial callback failed")
        snapshots.append(snapshot)

    parser = LeaderMatrixParser(on_partial_matrix_ready=flaky)
    parser.feed("BEGIN_PARTIAL_MATRIX,2")
    parser.feed("D,1,2,10")
    with pytest.raises(RuntimeError):
        parser.feed("END_PARTIAL_MATRIX")

    parser.feed("BEGIN_PARTIAL_MATRIX,2")
    parser.feed("D,1,2,20")
    parser.feed("END_PARTIAL_MATRIX")

    assert len(snapshots) == 1
    assert snapshots[0].distances[0][1] == 20
