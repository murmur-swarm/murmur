"""Serial input: line reader thread + COM port auto-detection.

The reader thread is the only producer of input lines.  Each line is fed to
the matrix parser, and (after optional matrix suppression) handed to a
``on_line`` callback which today maps to ``LogSink.write_with_clock_stamp``
but in Step C will be a ``Formatter.format_line``.
"""

from __future__ import annotations

import re
import sys
import threading
import time
from typing import BinaryIO, Callable, Optional

import serial
from serial.tools import list_ports

from .parser import LeaderMatrixParser


LineCallback = Callable[[str, float], None]
ErrorCallback = Callable[[str, str, Exception], None]


def reader_thread(
    ser: serial.Serial,
    stop_event: threading.Event,
    on_line: LineCallback,
    parser: Optional[LeaderMatrixParser] = None,
    raw_capture: Optional[BinaryIO] = None,
    on_error: Optional[ErrorCallback] = None,
    clock: Callable[[], float] = time.monotonic,
):
    """Read serial bytes; timestamp each complete line, then dispatch it.

    ``on_line`` receives the decoded text and its absolute monotonic receive
    timestamp.  The timestamp is captured before parser or sink processing so
    downstream contention cannot change the recorded UART arrival time.

    Matrix-payload lines (BEGIN_MATRIX..END_MATRIX) are not echoed to ``on_line``;
    the parser owns those (it builds the MatrixSnapshot, which is rendered
    separately by the formatter).

    If ``raw_capture`` is provided, every received byte is tee'd to it before
    decoding, so a verbatim record of the wire stream is always preserved.

    If ``on_error`` is provided, unexpected parser/callback exceptions are
    reported per line and intake continues.  Without it, failures are printed
    to stderr and are still contained.
    """
    buf = bytearray()
    suppress_matrix_print = False

    while not stop_event.is_set():
        try:
            chunk = ser.read(64)
        except serial.SerialException as e:
            print(f"[!] serial read error: {e}", file=sys.stderr)
            return

        if not chunk:
            continue

        if raw_capture is not None:
            try:
                raw_capture.write(chunk)
                raw_capture.flush()
            except Exception:
                pass

        buf.extend(chunk)

        while True:
            nl = buf.find(b"\n")
            if nl < 0:
                break
            line = bytes(buf[:nl]).rstrip(b"\r").decode("utf-8", errors="replace")
            del buf[: nl + 1]
            received_at = clock()

            if parser is not None:
                stripped = line.strip()
                try:
                    parser.feed(line)
                except Exception as e:
                    if on_error is not None:
                        on_error("parser.feed", line, e)
                    else:
                        print(f"[!] parser failed for line {line!r}: {e}",
                              file=sys.stderr)

                # Framing suppression is wire-driven, not callback-driven.
                # Always update it even when parser/user code failed.
                if (stripped.startswith("BEGIN_MATRIX")
                        or stripped.startswith("BEGIN_PARTIAL_MATRIX")):
                    suppress_matrix_print = True

                if suppress_matrix_print:
                    if (stripped.startswith("END_MATRIX")
                            or stripped.startswith("END_PARTIAL_MATRIX")):
                        suppress_matrix_print = False
                    continue

            try:
                on_line(line, received_at)
            except Exception as e:
                if on_error is not None:
                    on_error("on_raw_line", line, e)
                else:
                    print(f"[!] line callback failed for {line!r}: {e}",
                          file=sys.stderr)


def auto_detect_port() -> Optional[str]:
    matches = []

    for p in list_ports.comports():
        text = " ".join(
            str(x or "") for x in [p.device, p.description, p.manufacturer, p.hwid]
        ).lower()

        is_ch340 = p.vid == 0x1A86 and p.pid == 0x7523
        contains_uart = "uart" in text

        if is_ch340 or contains_uart:
            matches.append(p)

    if not matches:
        return None

    if len(matches) == 1:
        return matches[0].device

    def com_number(port):
        m = re.fullmatch(r"COM(\d+)", port.device.upper())
        return int(m.group(1)) if m else None

    com_ports = []
    fallback_ports = []

    for p in matches:
        n = com_number(p)
        if n is None:
            fallback_ports.append(p)
        else:
            com_ports.append((n, p))

    com_ports.sort(key=lambda x: x[0])

    choices = {}
    print("Detected more than one UART COM port:")

    for n, p in com_ports:
        choices[n] = p.device
        print(f"{n}. {p.device} - {p.description}")

    next_index = 1
    used_numbers = set(choices.keys())

    for p in fallback_ports:
        while next_index in used_numbers:
            next_index += 1
        choices[next_index] = p.device
        used_numbers.add(next_index)
        print(f"{next_index}. {p.device} - {p.description}")

    while True:
        choice = input("Choose UART COM number: ").strip()

        if choice.isdigit():
            index = int(choice)
            if index in choices:
                return choices[index]

        print("Invalid choice. Try again.")
