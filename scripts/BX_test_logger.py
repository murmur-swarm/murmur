#!/usr/bin/env python3
# ruff: noqa: E402
"""
BX_test_logger.py - UART bridge for the leader node (Murmur Test Framework).

Reads serial output from the leader (N1), parses the BEGIN_MATRIX/D/END_MATRIX
protocol, writes the canonical CSV outputs, computes MDS positions, and mirrors
the (filtered) serial stream to a session log file through a pluggable
``Formatter`` (compact / verbose / raw).

Usage:
    python BX_test_logger.py --port COM7
    python BX_test_logger.py --port COM7 --session run01
    python BX_test_logger.py --log-format verbose            # old behavior
    python BX_test_logger.py --raw-capture run01.raw         # tee raw bytes

This file is a thin CLI; all parsing/MDS/formatting lives in the shared
``logger`` package at the project root.

CLI options:
  --port PORT          Serial port (auto-detected if omitted).
  --baud BAUD          Default 460800.
  --log FILE           Explicit log file path (defaults to <session>.log).
  --output-dir DIR     Where output files are written.
  --session NAME       Prefix for {session}_distance_matrices.csv,
                       {session}_mds_positions.csv, {session}.log.
  --overwrite          Allow overwriting existing output files.
  --mds / --no-mds     Toggle MDS estimation (default: on).
  --plot / --no-plot   Launch the live matplotlib position viewer
                       (logger/live_view.py; default: off). --matlab is kept
                       as a deprecated alias.
  --outlier-cm N       Outlier gate: flagged in the compact log AND
                       repaired/skipped before MDS (default: off).
  --smooth-alpha A     Display-only EMA on MDS positions, 0 < A <= 1
                       (default: off).
  --verbose            Print extra MDS / validation detail (does NOT change
                       log-format; for that use --log-format).
  --log-format {compact,verbose,raw}
                       Log file format (default: compact).
  --raw-capture FILE   Tee untouched serial bytes to FILE in parallel.
  --warning-flush N    Emit a rolling warning summary every N matrices in
                       compact mode (default 50; 0 disables the rolling line).
  --outlier-cm N       Treat any pair distance > N cm as an outlier (default:
                       off).
"""

from __future__ import annotations

import argparse
import queue
import re
import subprocess
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Optional

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import serial

from logger.format import (
    CompactFormatter,
    Formatter,
    RawFormatter,
    ResilientFormatter,
    VerboseFormatter,
)
from logger.parser import LeaderMatrixParser
from logger.pipeline import (
    MATRIX_QUEUE_SIZE,
    SnapshotPipeline,
    enqueue_snapshot,
    matrix_consumer_loop,
)
from logger.sink import LogSink
from logger.source import auto_detect_port, reader_thread


BASE_DIR = SCRIPT_DIR
DEFAULT_OUTPUT_DIR = PROJECT_ROOT / "logs"
FIRMWARE_HEADER = (
    PROJECT_ROOT / "BPHero_UWB_BP400_Location" / "BP-UWB_LIB" / "Src" / "bphero_uwb.h"
)
DEBUG_MODE_RE = re.compile(r"^\s*#define\s+DEBUG_MODE\s+([01])\b", re.MULTILINE)
USE_INTERLEAVED_DSTWR_RE = re.compile(
    r"^\s*#define\s+USE_INTERLEAVED_DSTWR\s+([01])\b", re.MULTILINE
)

# ===========================================================================
# DEBUG MODE
# ---------------------------------------------------------------------------
# Read automatically from the shared firmware header so logger parsing stays
# aligned with the source configuration used for the flashed firmware.
# At the moment this script does not branch on DEBUG_MODE directly; the value is
# loaded here mainly as a synchronized reference and possible future extension.
#
#   0 = production:
#       - Firmware emits only BEGIN_MATRIX / D / END_MATRIX lines.
#       - No STATS lines, so the ## DS-TWR STAGE COUNTERS section will be
#         absent from the compact log.
#       - Use when shipping a known-good build.
#
#   1 = diagnostics:
#       - Firmware emits STATS,N=k,P=,A=,F=,H=,B=,Pr=,As=,Fr=,Mt= after each
#         matrix.  Aggregator builds the ## DS-TWR STAGE COUNTERS table
#         and the cross-node air-loss inference at session close.
#       - Use when tuning slot/guard, hunting drop sources, or comparing
#         RF environments.
# ===========================================================================
def load_debug_mode(header_path: Path = FIRMWARE_HEADER) -> int:
    """Best-effort sync with the firmware header.

    The value is informational (the parser accepts whatever the firmware
    sends), so a missing or odd header must not abort a logging session.
    """
    try:
        match = DEBUG_MODE_RE.search(header_path.read_text(encoding="utf-8"))
        if match is not None:
            return int(match.group(1))
        print(f"[!] DEBUG_MODE not found in {header_path}; assuming 1",
              file=sys.stderr)
    except OSError as exc:
        print(f"[!] cannot read firmware header ({exc}); assuming DEBUG_MODE=1",
              file=sys.stderr)
    return 1


DEBUG_MODE = load_debug_mode()


# ===========================================================================
# INTERLEAVED MODE
# ---------------------------------------------------------------------------
# The interleaved DS-TWR firmware (USE_INTERLEAVED_DSTWR=1) keeps the STATS
# wire format identical but changes the counter SEMANTICS (P=broadcast Poll,
# A='Q' responses collected, F='G' final, Mt='D' reports) — see
# uart_protocol/UART_PROTOCOL.md.  The compact formatter must know which model the
# firmware ran, or its per-cycle classification and air-loss inference draw
# wrong conclusions (e.g. every healthy interleaved cycle reads "final-lost").
# There is no on-wire indicator, so the mode is synced from the header like
# DEBUG_MODE, with a CLI override for analysing foreign captures.
# ===========================================================================
def load_interleaved_mode(header_path: Path = FIRMWARE_HEADER) -> int:
    """Best-effort sync with the firmware header.

    Missing flag or unreadable header must not abort a logging session; the
    pairwise model (0) is the safe default for old firmware.
    """
    try:
        match = USE_INTERLEAVED_DSTWR_RE.search(
            header_path.read_text(encoding="utf-8"))
        if match is not None:
            return int(match.group(1))
        print(f"[!] USE_INTERLEAVED_DSTWR not found in {header_path}; assuming 0",
              file=sys.stderr)
    except OSError as exc:
        print(f"[!] cannot read firmware header ({exc}); assuming USE_INTERLEAVED_DSTWR=0",
              file=sys.stderr)
    return 0


INTERLEAVED_MODE = load_interleaved_mode()

_viewer_process = None


def ensure_viewer_started(enable_plot: bool, mds_csv: Path):
    """Launch the live position viewer once per session.

    The viewer is a separate process so a GUI hiccup can never stall the
    logger; its window IS the liveness signal (no heartbeat lock file).  The
    legacy MATLAB watcher (watch_mds_positions.m) remains in the repo for
    manual use but is no longer launched from here.
    """
    global _viewer_process

    if not enable_plot:
        return
    if _viewer_process is not None and _viewer_process.poll() is None:
        return

    try:
        _viewer_process = subprocess.Popen(
            [sys.executable, "-m", "logger.live_view", str(mds_csv)],
            cwd=str(PROJECT_ROOT),
        )
    except OSError as e:
        print(f"[MDS] could not start viewer: {e}")


def make_session_paths(args):
    output_dir = Path(args.output_dir).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    if args.session:
        session_name = args.session
    else:
        session_name = datetime.now().strftime("bx_%Y-%m-%d_%H%M%S")

    distance_csv = output_dir / f"{session_name}_distance_matrices.csv"
    mds_csv = output_dir / f"{session_name}_mds_positions.csv"
    log_path = output_dir / f"{session_name}.log" if args.log is None else Path(args.log)

    if not args.overwrite:
        for path in [distance_csv, mds_csv, log_path]:
            if path.exists():
                raise FileExistsError(
                    f"{path} already exists. Use --overwrite or choose another --session."
                )
    else:
        # If --overwrite is set, remove any existing data in distance_csv so that the new session starts fresh.
        distance_csv.unlink(missing_ok=True)

    return session_name, distance_csv, mds_csv, log_path


def make_formatter(log_format: str, sink: LogSink, *,
                   warning_flush: int,
                   outlier_cm: Optional[int],
                   interleaved: bool = False) -> Formatter:
    if log_format == "compact":
        formatter = CompactFormatter(
            sink,
            warning_flush_interval=warning_flush,
            outlier_threshold_cm=outlier_cm,
            interleaved=interleaved,
        )
    elif log_format == "verbose":
        formatter = VerboseFormatter(sink)
    elif log_format == "raw":
        formatter = RawFormatter(sink)
    else:
        raise ValueError(f"unknown log-format: {log_format}")
    return ResilientFormatter(formatter)


def writer_loop(ser: serial.Serial):
    print("Type 't1'..'t9' to trigger a phase, or 'quit' to exit.")
    while True:
        try:
            cmd = input("> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return

        if not cmd:
            continue
        if cmd.lower() in ("quit", "exit", "q"):
            return

        try:
            ser.write((cmd + "\n").encode("ascii"))
        except serial.SerialException as e:
            print(f"[!] serial write error: {e}", file=sys.stderr)
            return
        except UnicodeEncodeError:
            print("[!] command must contain ASCII characters only", file=sys.stderr)


def ask_retry_uart_detection() -> bool:
    answer = input(
        "No UART was found. Connect the UART and press Enter to search again, "
        "or type Q to quit: "
    ).strip().lower()
    return answer not in ("q", "quit", "exit")


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description="Leader UART bridge for Murmur tests.")
    ap.add_argument("--port", default=None, help="Serial port (e.g. COM7 or /dev/ttyUSB0)")
    ap.add_argument("--baud", type=int, default=460800, help="Baud rate (default 460800)")
    ap.add_argument("--log", default=None, help="Optional log file path")

    ap.add_argument("--output-dir", default=str(DEFAULT_OUTPUT_DIR),
                    help="Directory for output files (default: logs/ in the project root)")
    ap.add_argument("--session", default=None, help="Session name prefix for output files")
    ap.add_argument("--overwrite", action="store_true", help="Allow overwriting existing output files")

    ap.add_argument("--mds", dest="enable_mds", action="store_true", default=True)
    ap.add_argument("--no-mds", dest="enable_mds", action="store_false")

    ap.add_argument("--plot", dest="enable_plot", action="store_true", default=False,
                    help="Launch the live matplotlib position viewer")
    ap.add_argument("--no-plot", dest="enable_plot", action="store_false")
    ap.add_argument("--matlab", dest="enable_plot", action="store_true",
                    help="Deprecated alias for --plot")
    ap.add_argument("--no-matlab", dest="enable_plot", action="store_false",
                    help=argparse.SUPPRESS)

    ap.add_argument("--verbose", action="store_true",
                    help="Print extra MDS / validation detail (independent of --log-format)")

    ap.add_argument("--log-format", choices=("compact", "verbose", "raw"),
                    default="compact",
                    help="Log file format (default: compact)")
    ap.add_argument("--raw-capture", default=None,
                    help="Tee untouched serial bytes to this file in parallel")
    ap.add_argument("--warning-flush", type=int, default=50,
                    help="Compact-mode rolling warning interval in matrices (0 disables)")
    ap.add_argument("--outlier-cm", type=int, default=None,
                    help="Pair distance above N cm is an outlier: flagged in the "
                         "compact log AND repaired/skipped before MDS (off by default)")
    ap.add_argument("--smooth-alpha", type=float, default=None,
                    help="EMA display smoothing on MDS positions, 0 < A <= 1 "
                         "(lower = smoother/laggier; off by default). Affects only "
                         "the positions CSV/viewer, never distance_matrices.csv")
    ap.add_argument("--interleaved", choices=("auto", "0", "1"), default="auto",
                    help="STATS counter semantics: interleaved DS-TWR firmware "
                         "(1) vs pairwise (0). Default 'auto' reads "
                         "USE_INTERLEAVED_DSTWR from the firmware header; "
                         "override when analysing a capture from other firmware")

    args = ap.parse_args(argv)

    if args.interleaved == "auto":
        args.interleaved = bool(INTERLEAVED_MODE)
    else:
        args.interleaved = args.interleaved == "1"

    if args.smooth_alpha is not None and not (0.0 < args.smooth_alpha <= 1.0):
        ap.error("--smooth-alpha must be in (0, 1]")

    return args


def main(argv=None):
    args = parse_args(argv)

    try:
        session_name, distance_csv, mds_csv, log_path = make_session_paths(args)
    except FileExistsError as e:
        print(f"[!] {e}", file=sys.stderr)
        return 1

    if args.port is None:
        while True:
            args.port = auto_detect_port()
            if args.port is not None:
                print(f"Auto-detected UART port: {args.port}")
                break
            if not ask_retry_uart_detection():
                print("No UART selected. Exiting.")
                return 1

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.1)
    except serial.SerialException as e:
        print(f"[!] cannot open {args.port}: {e}", file=sys.stderr)
        return 1

    log_file = open(log_path, "w", encoding="utf-8")
    sink = LogSink(log_file=log_file)
    formatter = make_formatter(
        args.log_format, sink,
        warning_flush=args.warning_flush,
        outlier_cm=args.outlier_cm,
        interleaved=args.interleaved,
    )
    formatter.on_session_open(
        session_name=session_name, port=args.port, baud=args.baud,
    )

    raw_capture = None
    if args.raw_capture:
        raw_capture = open(args.raw_capture, "wb")

    print(f"Distance matrices CSV: {distance_csv}")
    print(f"MDS positions CSV:     {mds_csv}")
    print(f"Log file:              {log_path}  (format={args.log_format})")
    print(f"STATS semantics:       {'interleaved' if args.interleaved else 'pairwise'}"
          f" (USE_INTERLEAVED_DSTWR={INTERLEAVED_MODE} in header)")
    if raw_capture is not None:
        print(f"Raw capture:           {args.raw_capture}")
    print(f"Opened {args.port} at {args.baud} baud")
    print("=" * 60)

    # The reader thread only enqueues snapshots; the consumer thread runs the
    # heavy chain (CSV writes, MDS, plotter launch) so serial intake never
    # blocks on disk or GUI latency.
    matrix_q: "queue.Queue" = queue.Queue(maxsize=MATRIX_QUEUE_SIZE)
    pipeline = SnapshotPipeline(
        distance_csv=distance_csv,
        mds_csv=mds_csv,
        formatter=formatter,
        enable_mds=args.enable_mds,
        verbose=args.verbose,
        outlier_cm=args.outlier_cm,
        smooth_alpha=args.smooth_alpha,
        on_mds_written=lambda: ensure_viewer_started(args.enable_plot, mds_csv),
    )
    parser = LeaderMatrixParser(
        on_matrix_ready=lambda snapshot: enqueue_snapshot(matrix_q, snapshot),
        on_partial_matrix_ready=formatter.on_partial_matrix,
    )

    stop_event = threading.Event()
    t = threading.Thread(
        target=reader_thread,
        args=(
            ser,
            stop_event,
            formatter.on_raw_line,
            parser,
            raw_capture,
            formatter.report_error,
        ),
        daemon=False,
    )
    t.start()

    consumer = threading.Thread(
        target=matrix_consumer_loop,
        args=(matrix_q, stop_event, pipeline.process),
        daemon=False,
    )
    consumer.start()

    try:
        writer_loop(ser)
    finally:
        # Tell the firmware to stop any auto-ranging (phase 4) before we drop
        # the UART; idempotent and safe even if phase 4 is not running.  The
        # reader_thread is still active here, so the firmware's response (final
        # matrix, STATS, etc.) is captured into the log.
        try:
            ser.write(b"t0\n")
            time.sleep(0.3)
        except (serial.SerialException, OSError):
            pass

        stop_event.set()
        ser.close()
        t.join(timeout=1.0)
        # Consumer drains queued frames after stop, and it is the last user of
        # the formatter — join it before closing the session/log.
        consumer.join(timeout=3.0)
        try:
            formatter.on_session_close()
        except Exception as e:
            print(f"[!] formatter close failed: {e}", file=sys.stderr)
        sink.close()
        log_file.close()
        if raw_capture is not None:
            raw_capture.close()
        print("Closed.")


if __name__ == "__main__":
    sys.exit(main())
