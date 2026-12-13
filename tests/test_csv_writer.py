"""Tests for logger.csv_writer — header handling and the Windows replace retry."""

from __future__ import annotations

from pathlib import Path

from logger.csv_writer import write_distance_matrix_csv, write_mds_positions_csv
from logger.parser import MatrixSnapshot


def snap(iteration=1):
    return MatrixSnapshot(
        iteration=iteration,
        node_count=2,
        distances=[[0, 42], [42, 0]],
        timestamp=1_700_000_000.0,
    )


def test_distance_csv_header_written_once(tmp_path):
    path = tmp_path / "dist.csv"
    write_distance_matrix_csv(snap(1), path)
    write_distance_matrix_csv(snap(2), path)

    lines = path.read_text().splitlines()
    assert len(lines) == 3
    assert lines[0].startswith("iteration,timestamp_iso,node_count")
    assert lines[1].startswith("1,")
    assert lines[2].startswith("2,")


def test_mds_csv_atomic_write_content(tmp_path):
    path = tmp_path / "mds.csv"
    write_mds_positions_csv([(0.0, 0.0), (250.0, 0.0)], path)

    lines = path.read_text().splitlines()
    assert lines == [
        "node,x_cm,y_cm",
        "1,0.000000,0.000000",
        "2,250.000000,0.000000",
    ]
    assert not path.with_suffix(".tmp").exists()    # tmp consumed by replace


def test_mds_csv_replace_retries_then_succeeds(tmp_path, monkeypatch):
    path = tmp_path / "mds.csv"

    real_replace = Path.replace
    attempts = {"n": 0}

    def flaky_replace(self, target):
        attempts["n"] += 1
        if attempts["n"] <= 2:
            raise PermissionError("file is locked by a reader")
        return real_replace(self, target)

    monkeypatch.setattr(Path, "replace", flaky_replace)
    monkeypatch.setattr("logger.csv_writer.time.sleep", lambda s: None)

    write_mds_positions_csv([(1.0, 2.0)], path)

    assert attempts["n"] == 3
    assert path.exists()
    assert "1.000000,2.000000" in path.read_text()


def test_mds_csv_replace_gives_up_with_message(tmp_path, monkeypatch, capsys):
    path = tmp_path / "mds.csv"

    def always_locked(self, target):
        raise PermissionError("file is locked by a reader")

    monkeypatch.setattr(Path, "replace", always_locked)
    monkeypatch.setattr("logger.csv_writer.time.sleep", lambda s: None)

    write_mds_positions_csv([(1.0, 2.0)], path)     # must not raise

    assert "failed to replace" in capsys.readouterr().out
    assert not path.exists()
    assert path.with_suffix(".tmp").exists()        # data preserved in tmp
