"""Tests for BX_test_logger CLI helpers (review fix 6 — soft DEBUG_MODE load)."""

from __future__ import annotations

import sys
import types

if "serial" not in sys.modules:
    serial_mod = types.ModuleType("serial")
    serial_tools_mod = types.ModuleType("serial.tools")
    serial_list_ports_mod = types.ModuleType("serial.tools.list_ports")
    serial_list_ports_mod.comports = lambda: []
    serial_tools_mod.list_ports = serial_list_ports_mod
    serial_mod.tools = serial_tools_mod
    sys.modules["serial"] = serial_mod
    sys.modules["serial.tools"] = serial_tools_mod
    sys.modules["serial.tools.list_ports"] = serial_list_ports_mod

import BX_test_logger as bx


def test_load_debug_mode_reads_value(tmp_path):
    header = tmp_path / "bphero_uwb.h"
    header.write_text("#define DEBUG_MODE 0\n", encoding="utf-8")
    assert bx.load_debug_mode(header) == 0

    header.write_text("/* comment */\n#define DEBUG_MODE 1\n", encoding="utf-8")
    assert bx.load_debug_mode(header) == 1


def test_load_debug_mode_missing_file_warns_and_defaults(tmp_path, capsys):
    missing = tmp_path / "nope.h"
    assert bx.load_debug_mode(missing) == 1
    assert "assuming DEBUG_MODE=1" in capsys.readouterr().err


def test_load_debug_mode_define_absent_warns_and_defaults(tmp_path, capsys):
    header = tmp_path / "bphero_uwb.h"
    header.write_text("#define NODE_COUNT 6\n", encoding="utf-8")
    assert bx.load_debug_mode(header) == 1
    assert "DEBUG_MODE not found" in capsys.readouterr().err
