"""Tests for logger.pipeline — SnapshotPipeline, queue handoff, consumer loop."""

from __future__ import annotations

import queue
import threading
import time


from logger.parser import MatrixSnapshot
from logger.pipeline import (
    SnapshotPipeline,
    enqueue_snapshot,
    matrix_consumer_loop,
)


class FakeFormatter:
    def __init__(self):
        self.matrices = []
        self.raw_lines = []

    def on_matrix(self, snapshot):
        self.matrices.append(snapshot)

    def on_raw_line(self, line):
        self.raw_lines.append(line)


def snap(distances, iteration=1):
    return MatrixSnapshot(
        iteration=iteration,
        node_count=len(distances),
        distances=distances,
        timestamp=1_700_000_000.0,
    )


def triangle(d12=300, d13=400, d23=500):
    return [
        [0, d12, d13],
        [d12, 0, d23],
        [d13, d23, 0],
    ]


def make_pipeline(tmp_path, **kwargs):
    fmt = FakeFormatter()
    pipeline = SnapshotPipeline(
        distance_csv=tmp_path / "dist.csv",
        mds_csv=tmp_path / "mds.csv",
        formatter=fmt,
        **kwargs,
    )
    return pipeline, fmt


# ---------------------------------------------------------------------------
# SnapshotPipeline.process
# ---------------------------------------------------------------------------


def test_process_writes_both_csvs_and_notifies_formatter(tmp_path):
    pipeline, fmt = make_pipeline(tmp_path)
    pipeline.process(snap(triangle()))

    assert pipeline.distance_csv.exists()
    assert pipeline.mds_csv.exists()
    assert len(fmt.matrices) == 1

    mds_lines = pipeline.mds_csv.read_text().splitlines()
    assert mds_lines[0] == "node,x_cm,y_cm"
    assert len(mds_lines) == 4          # header + 3 nodes


def test_disable_mds_skips_positions_csv(tmp_path):
    pipeline, _ = make_pipeline(tmp_path, enable_mds=False)
    pipeline.process(snap(triangle()))

    assert pipeline.distance_csv.exists()
    assert not pipeline.mds_csv.exists()


def test_unpatchable_outlier_skips_frame_but_keeps_raw_csv(tmp_path, capsys):
    pipeline, _ = make_pipeline(tmp_path, outlier_cm=50_000)

    pipeline.process(snap(triangle(), iteration=1))
    good_positions = pipeline.mds_csv.read_text()

    # Next frame: unpatchable outlier (previous value differs but is good, so
    # patching works... make it unpatchable by feeding TWO outlier frames).
    pipeline.process(snap(triangle(d13=65_531), iteration=2))
    after_patched = pipeline.mds_csv.read_text()
    # First outlier frame is patchable from frame 1 -> positions updated
    # (repaired matrix equals frame 1, so content matches).
    assert after_patched == good_positions

    # Now break continuity: a fresh pipeline with no previous frame at all.
    pipeline2, _ = make_pipeline(tmp_path / "p2", outlier_cm=50_000)
    pipeline2.distance_csv.parent.mkdir(exist_ok=True)
    pipeline2.process(snap(triangle(d13=65_531)))

    assert not pipeline2.mds_csv.exists()            # frame skipped
    assert pipeline2.distance_csv.exists()           # raw truth still recorded
    assert "65531" in pipeline2.distance_csv.read_text()
    assert "frame skipped" in capsys.readouterr().out


def test_outlier_gate_off_by_default_lets_garbage_through(tmp_path):
    # Documents the default: without --outlier-cm the gate is off and the
    # wrapped value reaches the MDS solve (firmware clamp is the other guard).
    pipeline, _ = make_pipeline(tmp_path)
    pipeline.process(snap(triangle(d13=65_531)))
    assert pipeline.mds_csv.exists()


def test_raw_distance_csv_never_patched(tmp_path):
    pipeline, _ = make_pipeline(tmp_path, outlier_cm=50_000)
    pipeline.process(snap(triangle(), iteration=1))
    pipeline.process(snap(triangle(d13=65_531), iteration=2))

    rows = pipeline.distance_csv.read_text().splitlines()
    assert "65531" in rows[2]           # iteration 2 row keeps the raw outlier


def test_verbose_emits_pos_line(tmp_path):
    pipeline, fmt = make_pipeline(tmp_path, verbose=True)
    pipeline.process(snap(triangle()))

    pos_lines = [line for line in fmt.raw_lines if line.startswith("POS: ")]
    assert len(pos_lines) == 1
    # Note: y of gauge nodes can format as -0.0 after a reflection flip, so
    # only pin the stable parts (node labels and N2's x = d12).
    assert "N1=(0.0," in pos_lines[0]
    assert "N2=(300.0," in pos_lines[0]
    assert "N3=(" in pos_lines[0]


def test_on_mds_written_hook(tmp_path):
    calls = []
    pipeline, _ = make_pipeline(tmp_path, on_mds_written=lambda: calls.append(1))
    pipeline.process(snap(triangle()))
    assert calls == [1]


def test_on_mds_written_not_called_when_mds_disabled(tmp_path):
    calls = []
    pipeline, _ = make_pipeline(
        tmp_path, enable_mds=False, on_mds_written=lambda: calls.append(1)
    )
    pipeline.process(snap(triangle()))
    assert calls == []


def test_on_mds_written_not_called_for_skipped_frame(tmp_path):
    calls = []
    pipeline, _ = make_pipeline(
        tmp_path, outlier_cm=50_000, on_mds_written=lambda: calls.append(1)
    )
    pipeline.process(snap(triangle(d13=65_531)))    # no previous -> skipped
    assert calls == []


def test_mds_compute_failure_is_contained(tmp_path, monkeypatch, capsys):
    def boom(snapshot):
        raise ValueError("eigh exploded")

    monkeypatch.setattr("logger.pipeline.compute_mds_positions", boom)

    pipeline, _ = make_pipeline(tmp_path)
    pipeline.process(snap(triangle()))              # must not raise

    assert "failed to compute positions" in capsys.readouterr().out
    assert not pipeline.mds_csv.exists()


def test_mds_csv_write_failure_is_contained(tmp_path, monkeypatch, capsys):
    def boom(positions, path):
        raise OSError("disk full")

    monkeypatch.setattr("logger.pipeline.write_mds_positions_csv", boom)

    calls = []
    pipeline, _ = make_pipeline(tmp_path, on_mds_written=lambda: calls.append(1))
    pipeline.process(snap(triangle()))              # must not raise

    assert "failed to write CSV" in capsys.readouterr().out
    assert calls == [1]            # launcher hook still runs (current semantics)


def test_consumer_idles_on_empty_queue_until_stopped():
    q = queue.Queue()
    stop = threading.Event()

    consumer = threading.Thread(target=matrix_consumer_loop, args=(q, stop, lambda s: None))
    consumer.start()
    time.sleep(0.3)                # let it hit at least one empty-queue timeout
    stop.set()
    consumer.join(timeout=5.0)

    assert not consumer.is_alive()


def test_distance_csv_failure_is_contained(tmp_path, monkeypatch, capsys):
    def boom(snapshot, path):
        raise OSError("disk on fire")

    monkeypatch.setattr("logger.pipeline.write_distance_matrix_csv", boom)

    pipeline, _ = make_pipeline(tmp_path)
    pipeline.process(snap(triangle()))              # must not raise

    assert "failed to write distance CSV" in capsys.readouterr().out
    assert pipeline.mds_csv.exists()                # rest of the chain ran


# ---------------------------------------------------------------------------
# queue handoff + consumer loop
# ---------------------------------------------------------------------------


def test_enqueue_drops_explicitly_when_full(capsys):
    q = queue.Queue(maxsize=1)
    enqueue_snapshot(q, snap(triangle()))
    enqueue_snapshot(q, snap(triangle()))           # full -> dropped, no raise

    assert q.qsize() == 1
    assert "dropped one display frame" in capsys.readouterr().out


def test_consumer_drains_queue_after_stop_before_exiting():
    q = queue.Queue()
    for i in range(3):
        q.put(snap(triangle(), iteration=i + 1))

    stop = threading.Event()
    stop.set()                                      # stop already requested

    processed = []
    matrix_consumer_loop(q, stop, processed.append)

    assert [s.iteration for s in processed] == [1, 2, 3]
    assert q.empty()


def test_consumer_survives_processing_errors(capsys):
    q = queue.Queue()
    q.put(snap(triangle(), iteration=1))
    q.put(snap(triangle(), iteration=2))

    stop = threading.Event()
    stop.set()

    processed = []

    def flaky(snapshot):
        if snapshot.iteration == 1:
            raise ValueError("bad frame")
        processed.append(snapshot)

    matrix_consumer_loop(q, stop, flaky)

    assert [s.iteration for s in processed] == [2]
    assert "processing failed" in capsys.readouterr().out


def test_consumer_thread_end_to_end(tmp_path):
    pipeline, _ = make_pipeline(tmp_path)
    q = queue.Queue()
    stop = threading.Event()

    consumer = threading.Thread(
        target=matrix_consumer_loop, args=(q, stop, pipeline.process)
    )
    consumer.start()

    enqueue_snapshot(q, snap(triangle(), iteration=1))
    enqueue_snapshot(q, snap(triangle(d23=501), iteration=2))
    stop.set()
    consumer.join(timeout=5.0)

    assert not consumer.is_alive()
    rows = pipeline.distance_csv.read_text().splitlines()
    assert len(rows) == 3                           # header + 2 iterations
