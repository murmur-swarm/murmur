"""Failure-containment tests for the serial reader."""

from __future__ import annotations

import sys
import threading
import types

# Keep this unit test independent of the optional hardware dependency.
if "serial" not in sys.modules:
    serial_module = types.ModuleType("serial")
    serial_module.Serial = object
    serial_module.SerialException = OSError
    tools_module = types.ModuleType("serial.tools")
    list_ports_module = types.ModuleType("serial.tools.list_ports")
    list_ports_module.comports = lambda: []
    tools_module.list_ports = list_ports_module
    serial_module.tools = tools_module
    sys.modules["serial"] = serial_module
    sys.modules["serial.tools"] = tools_module
    sys.modules["serial.tools.list_ports"] = list_ports_module

from logger.source import reader_thread


class FakeSerial:
    def __init__(self, chunks, stop_event):
        self._chunks = list(chunks)
        self._stop_event = stop_event

    def read(self, _size):
        if self._chunks:
            return self._chunks.pop(0)
        self._stop_event.set()
        return b""


def test_reader_continues_after_one_line_callback_failure():
    stop_event = threading.Event()
    serial = FakeSerial([b"bad\ngood\n"], stop_event)
    seen = []
    errors = []

    def flaky(line, _received_at):
        if line == "bad":
            raise ValueError("bad callback input")
        seen.append(line)

    reader_thread(
        serial,
        stop_event,
        flaky,
        on_error=lambda stage, line, exc: errors.append(
            (stage, line, type(exc).__name__)
        ),
    )

    assert seen == ["good"]
    assert errors == [("on_raw_line", "bad", "ValueError")]


def test_reader_ends_matrix_suppression_even_when_parser_raises_on_end():
    stop_event = threading.Event()
    serial = FakeSerial(
        [b"BEGIN_MATRIX,2\nD,1,2,10\nEND_MATRIX\nafter\n"],
        stop_event,
    )
    seen = []
    errors = []

    class ExplodingParser:
        def feed(self, line):
            if line == "END_MATRIX":
                raise RuntimeError("end callback failed")

    reader_thread(
        serial,
        stop_event,
        lambda line, _received_at: seen.append(line),
        parser=ExplodingParser(),
        on_error=lambda stage, line, exc: errors.append(
            (stage, line, type(exc).__name__)
        ),
    )

    assert seen == ["after"]
    assert errors == [("parser.feed", "END_MATRIX", "RuntimeError")]


def test_reader_passes_line_receive_time_before_callback_processing():
    stop_event = threading.Event()
    serial = FakeSerial([b"first\nsecond\n"], stop_event)
    received = []
    timestamps = iter([101.25, 103.75])

    reader_thread(
        serial,
        stop_event,
        lambda line, received_at: received.append((line, received_at)),
        clock=lambda: next(timestamps),
    )

    assert received == [("first", 101.25), ("second", 103.75)]
