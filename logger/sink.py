"""Thread-safe log sink: console + optional file mirror.

Replaces the old free-function ``log_line`` so that any module/formatter can
share a single lock around stdout and the file.  Behavior of the default
``write_with_clock_stamp`` is byte-identical to the old function so callers
that have not yet migrated to a Formatter keep working unchanged.
"""

from __future__ import annotations

import sys
import threading
from datetime import datetime
from typing import IO, Optional


class LogSink:
    def __init__(self, log_file: Optional[IO[str]] = None, console: Optional[IO[str]] = None):
        self._log_file = log_file
        self._console = console if console is not None else sys.stdout
        self._lock = threading.Lock()

    def write_raw(self, text: str):
        """Write *text* verbatim to console and log file (newline-terminated by caller)."""
        with self._lock:
            self._console.write(text)
            self._console.flush()
            if self._log_file is not None:
                self._log_file.write(text)
                self._log_file.flush()

    def write_line(self, line: str):
        """Write a single line (no newline expected) to console and log file."""
        self.write_raw(line + "\n")

    def write_with_clock_stamp(self, line: str):
        """Legacy formatting: ``[HH:MM:SS.mmm] <line>``.

        Kept for callers/Formatters that explicitly want the verbose mirror.
        """
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        self.write_line(f"[{ts}] {line}")

    def close(self):
        with self._lock:
            if self._log_file is not None:
                try:
                    self._log_file.flush()
                except Exception:
                    pass
