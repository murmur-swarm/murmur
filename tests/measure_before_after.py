"""Replay an existing verbose ``.log`` through both formatters and report sizes.

Usage:
    python tests/measure_before_after.py [path/to/verbose.log ...]

If no paths are given, the script measures all ``*.log`` files at the repo
root.  Each file is reverse-replayed back into a raw UART stream, then fed
through both ``VerboseFormatter`` and ``CompactFormatter``.  The script
prints byte counts and a rough token estimate (chars/4) for an apples-to-
apples comparison.
"""

# ruff: noqa: E402

from __future__ import annotations

import io
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from logger.format import CompactFormatter, VerboseFormatter
from logger.parser import LeaderMatrixParser
from logger.sink import LogSink
from tests.replay import reverse_replay


class VClock:
    def __init__(self, step=0.005):
        self.t = 0.0
        self.step = step

    def __call__(self) -> float:
        self.t += self.step
        return self.t


def _format(raw_lines, fmt):
    parser = LeaderMatrixParser(on_matrix_ready=fmt.on_matrix)
    suppressing = False
    for line in raw_lines:
        s = line.strip()
        if s.startswith("BEGIN_MATRIX"):
            suppressing = True
            parser.feed(line)
            continue
        if s.startswith("END_MATRIX"):
            parser.feed(line)
            suppressing = False
            continue
        if suppressing:
            parser.feed(line)
            continue
        fmt.on_raw_line(line)


def measure(path: Path):
    raw = list(reverse_replay(path))
    orig_bytes = path.stat().st_size

    # Compact (default settings -- same flags BX_test_logger.py uses by default)
    buf_c = io.StringIO()
    sink_c = LogSink(log_file=buf_c, console=io.StringIO())
    fmt_c = CompactFormatter(
        sink_c, session_start=0.0, clock=VClock(0.005),
        warning_flush_interval=50, outlier_threshold_cm=None,
    )
    fmt_c.on_session_open(session_name=path.stem, port="REPLAY", baud=460800)
    _format(raw, fmt_c)
    fmt_c.on_session_close()
    compact_bytes = len(buf_c.getvalue().encode("utf-8"))

    # Verbose (apples-to-apples: new logger driven by same raw stream).
    buf_v = io.StringIO()
    sink_v = LogSink(log_file=buf_v, console=io.StringIO())
    fmt_v = VerboseFormatter(sink_v, session_start=0.0, clock=VClock(0.005))
    fmt_v.on_session_open(session_name=path.stem, port="REPLAY", baud=460800)
    _format(raw, fmt_v)
    fmt_v.on_session_close()
    verbose_bytes = len(buf_v.getvalue().encode("utf-8"))

    return {
        "file": path.name,
        "orig": orig_bytes,
        "verbose": verbose_bytes,
        "compact": compact_bytes,
        "matrices": sum(1 for line in raw if line.startswith("BEGIN_MATRIX")),
    }


def fmt_row(r):
    ratio_orig_compact = r["orig"] / r["compact"] if r["compact"] else 0
    ratio_v_compact = r["verbose"] / r["compact"] if r["compact"] else 0
    # Rough token estimate: ~4 chars/token (English-ish text).
    tok_orig = r["orig"] // 4
    tok_compact = r["compact"] // 4
    return (
        f"  {r['file']:<22}  "
        f"matrices={r['matrices']:>5}  "
        f"orig={r['orig']:>7}B  "
        f"verbose={r['verbose']:>7}B  "
        f"compact={r['compact']:>7}B  "
        f"orig/compact={ratio_orig_compact:>4.2f}x  "
        f"verbose/compact={ratio_v_compact:>4.2f}x  "
        f"tokens~{tok_orig}->{tok_compact}"
    )


def main(argv):
    if argv:
        paths = [Path(p) for p in argv]
    else:
        # logs/ is the canonical output location since 2026-05-25; fall back
        # to repo root for historical artifacts.
        paths = sorted((ROOT / "logs").glob("*.log")) + sorted(ROOT.glob("*.log"))

    if not paths:
        print("No .log files to measure.")
        return 1

    print("=" * 80)
    print("BX_test_logger: verbose vs compact size comparison")
    print("=" * 80)
    for p in paths:
        try:
            r = measure(p)
        except Exception as e:
            print(f"  {p.name}: FAILED ({e})")
            continue
        print(fmt_row(r))
    print()
    print("Notes:")
    print("  orig    = the on-disk file from the OLD logger (with [HH:MM:SS.mmm] stamps).")
    print("  verbose = the new VerboseFormatter on the same replayed raw stream.")
    print("  compact = the new CompactFormatter, default flags.")
    print("  tokens  = rough chars/4 estimate; real LLM tokens vary by tokenizer.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
