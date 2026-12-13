from __future__ import annotations

import _ctypes
import ctypes
import os
import re
import shutil
import subprocess
import sys
import uuid
from pathlib import Path
from typing import Iterator

import pytest


ILV_SCHEDULE_OK = 0
ILV_SCHEDULE_INVALID_ARGUMENT = 1
ILV_SCHEDULE_INVALID_TABLE = 2
REPO_ROOT = Path(__file__).resolve().parents[1]
FIRMWARE_HEADER = (
    REPO_ROOT / "BPHero_UWB_BP400_Location" / "BP-UWB_LIB" / "Src" / "bphero_uwb.h"
)


def _load_max_nodes() -> int:
    header = FIRMWARE_HEADER.read_text(encoding="utf-8")
    match = re.search(r"^\s*#define\s+MAX_NODES\s+(\d+)\s*$", header, re.MULTILINE)
    if match is None:
        raise RuntimeError(f"MAX_NODES integer define not found in {FIRMWARE_HEADER}")

    max_nodes = int(match.group(1))
    if not 2 <= max_nodes <= 255:
        raise RuntimeError(f"invalid MAX_NODES value in {FIRMWARE_HEADER}: {max_nodes}")
    return max_nodes


MAX_NODES = _load_max_nodes()


@pytest.fixture(scope="module")
def schedule_library() -> Iterator[ctypes.CDLL]:
    compiler = shutil.which("gcc")
    assert compiler is not None, "gcc is required for the native schedule tests"

    source_dir = (
        REPO_ROOT / "BPHero_UWB_BP400_Location" / "BP-UWB_LIB" / "Src"
    )
    output_dir = (
        REPO_ROOT
        / ".pytest-runtime-cache"
        / f"ilv-schedule-native-{os.getpid()}-{uuid.uuid4().hex}"
    )
    output_dir.mkdir(parents=True)
    library_name = "ilv_schedule.dll" if sys.platform == "win32" else "libilv_schedule.so"
    library_path = output_dir / library_name
    source_relative = source_dir.relative_to(REPO_ROOT)
    library_relative = library_path.relative_to(REPO_ROOT)

    completed = subprocess.run(
        [
            compiler,
            "-shared",
            "-std=c99",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-O2",
            str(source_relative / "ilv_schedule.c"),
            "-I",
            str(source_relative),
            "-o",
            str(library_relative),
        ],
        cwd=REPO_ROOT,
        capture_output=True,
        text=True,
    )
    assert completed.returncode == 0, completed.stderr

    library = ctypes.CDLL(str(library_path))
    byte_pointer = ctypes.POINTER(ctypes.c_uint8)
    arguments = [
        ctypes.c_uint8,
        byte_pointer,
        ctypes.c_size_t,
        ctypes.c_uint8,
        byte_pointer,
        ctypes.c_size_t,
    ]
    library.ilv_schedule_build.argtypes = arguments
    library.ilv_schedule_build.restype = ctypes.c_int
    library.ilv_schedule_validate.argtypes = arguments
    library.ilv_schedule_validate.restype = ctypes.c_int
    yield library
    if sys.platform == "win32":
        _ctypes.FreeLibrary(library._handle)
    else:
        _ctypes.dlclose(library._handle)
    shutil.rmtree(output_dir)


def _build(
    library: ctypes.CDLL, node_count: int
) -> tuple[ctypes.Array[ctypes.c_uint8], int]:
    cap = (node_count + 1) // 2
    row_width = 2 + cap
    table = (ctypes.c_uint8 * ((node_count - 1) * row_width))()
    scratch = (ctypes.c_uint8 * (node_count * node_count))()

    status = library.ilv_schedule_build(
        node_count,
        table,
        ctypes.sizeof(table),
        row_width,
        scratch,
        ctypes.sizeof(scratch),
    )
    assert status == ILV_SCHEDULE_OK
    assert (
        library.ilv_schedule_validate(
            node_count,
            table,
            ctypes.sizeof(table),
            row_width,
            scratch,
            ctypes.sizeof(scratch),
        )
        == ILV_SCHEDULE_OK
    )
    return table, row_width


@pytest.mark.parametrize("node_count", range(2, MAX_NODES + 1))
def test_schedule_is_a_balanced_complete_cover(
    schedule_library: ctypes.CDLL, node_count: int
) -> None:
    table, row_width = _build(schedule_library, node_count)
    cap = (node_count + 1) // 2
    seen_pairs: set[tuple[int, int]] = set()

    assert len(table) == (node_count - 1) * row_width
    for slot in range(node_count - 1):
        row = list(table[slot * row_width : (slot + 1) * row_width])
        initiator, count = row[:2]
        responders = row[2 : 2 + count]

        assert initiator == slot + 1
        assert 1 <= count <= cap
        assert responders == sorted(responders)
        assert row[2 + count :] == [0] * (cap - count)
        assert initiator != node_count

        for responder in responders:
            assert responder != initiator
            pair = tuple(sorted((initiator, responder)))
            assert pair not in seen_pairs
            seen_pairs.add(pair)

    expected_pairs = {
        (first, second)
        for first in range(1, node_count + 1)
        for second in range(first + 1, node_count + 1)
    }
    assert seen_pairs == expected_pairs


@pytest.mark.parametrize(
    ("node_count", "expected_rows"),
    [
        (3, [[1, 2, 2, 3], [2, 1, 3, 0]]),
        (
            6,
            [
                [1, 3, 2, 3, 6],
                [2, 3, 3, 4, 6],
                [3, 3, 4, 5, 6],
                [4, 3, 1, 5, 6],
                [5, 3, 1, 2, 6],
            ],
        ),
    ],
)
def test_schedule_matches_existing_firmware_tables(
    schedule_library: ctypes.CDLL,
    node_count: int,
    expected_rows: list[list[int]],
) -> None:
    table, row_width = _build(schedule_library, node_count)
    actual_rows = [
        list(table[offset : offset + row_width])
        for offset in range(0, len(table), row_width)
    ]
    assert actual_rows == expected_rows


def test_builder_rejects_invalid_arguments(schedule_library: ctypes.CDLL) -> None:
    table = (ctypes.c_uint8 * 20)()
    scratch = (ctypes.c_uint8 * 36)()

    assert (
        schedule_library.ilv_schedule_build(1, table, 20, 5, scratch, 36)
        == ILV_SCHEDULE_INVALID_ARGUMENT
    )
    assert (
        schedule_library.ilv_schedule_build(6, None, 20, 5, scratch, 36)
        == ILV_SCHEDULE_INVALID_ARGUMENT
    )
    assert (
        schedule_library.ilv_schedule_build(6, table, 20, 4, scratch, 36)
        == ILV_SCHEDULE_INVALID_ARGUMENT
    )
    assert (
        schedule_library.ilv_schedule_build(6, table, 19, 5, scratch, 36)
        == ILV_SCHEDULE_INVALID_ARGUMENT
    )
    assert (
        schedule_library.ilv_schedule_build(6, table, 20, 5, scratch, 35)
        == ILV_SCHEDULE_INVALID_ARGUMENT
    )


def test_validator_detects_corrupt_table(schedule_library: ctypes.CDLL) -> None:
    table, row_width = _build(schedule_library, 6)
    scratch = (ctypes.c_uint8 * 36)()
    table[1] = 4

    assert (
        schedule_library.ilv_schedule_validate(
            6,
            table,
            ctypes.sizeof(table),
            row_width,
            scratch,
            ctypes.sizeof(scratch),
        )
        == ILV_SCHEDULE_INVALID_TABLE
    )


def _rotational_reference(node_count: int) -> list[list[int]]:
    """Independent Python model of the paper's rotational construction."""
    n = node_count - 1
    reach = (n - 1) // 2 if n % 2 else n // 2 - 1
    rows = []
    for i in range(1, n + 1):
        responders = {node_count}
        responders.update((i - 1 + s) % n + 1 for s in range(1, reach + 1))
        if n % 2 == 0:
            opposite = (i - 1 + n // 2) % n + 1
            if i < opposite:
                responders.add(opposite)
        rows.append([i, *sorted(responders)])
    return rows


@pytest.mark.parametrize("node_count", range(2, 65))
def test_builder_is_the_rotational_construction(
    schedule_library: ctypes.CDLL, node_count: int
) -> None:
    """Firmware schedule == the construction proved optimal in the paper.

    Covers N well beyond MAX_NODES so the proof/code correspondence does not
    depend on the deployed swarm size.  The busiest initiator must also meet
    the lower bound ceil(N/2) exactly (Proposition "Balanced schedule").
    """
    table, row_width = _build(schedule_library, node_count)
    actual = []
    for slot in range(node_count - 1):
        row = list(table[slot * row_width : (slot + 1) * row_width])
        actual.append([row[0], *row[2 : 2 + row[1]]])

    assert actual == _rotational_reference(node_count)
    assert max(len(row) - 1 for row in actual) == (node_count + 1) // 2


@pytest.mark.parametrize("node_count", range(2, 65))
def test_simulator_schedule_matches_firmware(
    schedule_library: ctypes.CDLL, node_count: int
) -> None:
    """simulator/core/uwb_protocol.balanced_schedule == the firmware builder."""
    from simulator.core.uwb_protocol import balanced_schedule

    table, row_width = _build(schedule_library, node_count)
    firmware = []
    for slot in range(node_count - 1):
        row = list(table[slot * row_width : (slot + 1) * row_width])
        firmware.append((row[0], row[2 : 2 + row[1]]))
    assert balanced_schedule(node_count) == firmware
