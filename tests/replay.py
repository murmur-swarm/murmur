"""Replay helper -- turn a captured verbose ``.log`` back into a raw UART stream.

Used both by the smoke test and by the unit tests as a synthetic fixture
source.  The current production logs use a ``[HH:MM:SS.mmm] <line>`` mirror
where matrix snapshots have already been cooked to ``MTX[N]: ...``.  This
helper reverses that cooking so the new logger sees the bytes its parser
would have received off the wire.

Conversions:

    [HH:MM:SS.mmm] reg[XX]=VAL              ->  reg[XX]=VAL
    [HH:MM:SS.mmm] reg[XX:YY]=VAL           ->  reg[XX:YY]=VAL
    [HH:MM:SS.mmm] MTX[N]: a-b=Vcm ...      ->  BEGIN_MATRIX,N
                                                D,a,b,V (for each pair)
                                                END_MATRIX
    [HH:MM:SS.mmm] [MATRIX WARNING] ...     ->  (dropped -- regenerated)
    [HH:MM:SS.mmm] <other>                  ->  <other>
    <untimestamped>                          ->  <untimestamped>
"""

from __future__ import annotations

import re
from pathlib import Path
from typing import Iterable, Iterator

_STAMP_RE = re.compile(r"^\[\d{2}:\d{2}:\d{2}\.\d{3}\]\s?")
_MTX_RE = re.compile(r"^MTX\[(\d+)\]:\s*(.*)$")
_PAIR_RE = re.compile(r"(\d+)-(\d+)=(-?\d+)cm")


def reverse_replay(verbose_log_path: Path) -> Iterator[str]:
    with verbose_log_path.open("r", encoding="utf-8", errors="replace") as f:
        for raw in f:
            line = raw.rstrip("\r\n")
            line = _STAMP_RE.sub("", line)

            if not line:
                continue

            if line.startswith("[MATRIX WARNING]"):
                continue

            m = _MTX_RE.match(line)
            if m:
                n = int(m.group(1))
                yield f"BEGIN_MATRIX,{n}"
                for pm in _PAIR_RE.finditer(m.group(2)):
                    a, b, v = pm.group(1), pm.group(2), pm.group(3)
                    yield f"D,{a},{b},{v}"
                yield "END_MATRIX"
                continue

            yield line


def lines_to_bytes(lines: Iterable[str]) -> bytes:
    return "\n".join(lines).encode("utf-8") + b"\n"
