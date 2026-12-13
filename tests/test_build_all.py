"""Tests for startup-file preflight handling in build_all."""

from __future__ import annotations

import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

import build_all


def test_module_import_does_not_require_winreg():
    script = """
import builtins

original_import = builtins.__import__

def import_without_winreg(name, *args, **kwargs):
    if name == "winreg":
        raise ModuleNotFoundError("No module named 'winreg'")
    return original_import(name, *args, **kwargs)

builtins.__import__ = import_without_winreg

import build_all

assert build_all.winreg is None
assert build_all.KEIL_UV4 is None
"""

    result = subprocess.run(
        [sys.executable, "-c", script],
        cwd=build_all.SCRIPT_DIR,
        capture_output=True,
        text=True,
    )

    assert result.returncode == 0, result.stderr


def test_select_startup_file_prefers_primary_and_falls_back(tmp_path):
    primary = tmp_path / "pack" / build_all.STARTUP_FILE_NAME
    fallback = tmp_path / "RTE" / build_all.STARTUP_FILE_NAME
    primary.parent.mkdir()
    fallback.parent.mkdir()
    primary.write_text("primary", encoding="utf-8")
    fallback.write_text("fallback", encoding="utf-8")

    assert build_all.select_startup_file(primary, fallback) == primary

    primary.unlink()

    assert build_all.select_startup_file(primary, fallback) == fallback


def test_sync_temp_project_retargets_startup_without_changing_base(
    tmp_path,
    monkeypatch,
):
    base_contents = build_all.PROJECT_FILE.read_bytes()
    temp_project = tmp_path / "Murmur.temp.uvprojx"
    monkeypatch.setattr(build_all, "get_node_count", lambda: 1)

    targets = build_all.sync_temp_project(
        build_all.PROJECT_FILE,
        temp_project,
        str(build_all.RTE_STARTUP_PROJECT_PATH),
    )

    root = ET.parse(temp_project).getroot()
    startup_paths = {
        file_node.findtext("FilePath")
        for file_node in root.findall(".//File")
        if file_node.findtext("FileName") == build_all.STARTUP_FILE_NAME
    }

    assert targets == ["BX1", "BX255"]
    assert startup_paths == {str(build_all.RTE_STARTUP_PROJECT_PATH)}
    assert build_all.PROJECT_FILE.read_bytes() == base_contents


def test_build_all_stops_before_side_effects_when_startup_is_missing(
    tmp_path,
    monkeypatch,
    capsys,
):
    existing_tool = tmp_path / "UV4.exe"
    existing_header = tmp_path / "bphero_uwb.h"
    existing_project = tmp_path / "Murmur.uvprojx"
    for path in (existing_tool, existing_header, existing_project):
        path.write_text("", encoding="utf-8")

    primary = tmp_path / "missing-pack" / build_all.STARTUP_FILE_NAME
    fallback = tmp_path / "missing-rte" / build_all.STARTUP_FILE_NAME
    temp_project = tmp_path / "Murmur.build_all.temp.uvprojx"
    output_dir = tmp_path / "output"

    monkeypatch.setattr(build_all, "KEIL_UV4", existing_tool)
    monkeypatch.setattr(build_all, "HEADER", existing_header)
    monkeypatch.setattr(build_all, "PROJECT_FILE", existing_project)
    monkeypatch.setattr(build_all, "TEMP_PROJECT_FILE", temp_project)
    monkeypatch.setattr(build_all, "KEIL_STARTUP_FILE", primary)
    monkeypatch.setattr(build_all, "RTE_STARTUP_FILE", fallback)

    assert build_all.build_all("-b", output_dir) is False

    output = capsys.readouterr().out
    assert str(primary) in output
    assert str(fallback) in output
    assert not temp_project.exists()
    assert not output_dir.exists()


def test_main_stops_before_prompts_when_keil_is_missing(monkeypatch, capsys):
    def raise_missing_keil():
        raise FileNotFoundError("UV4.exe is unavailable")

    def fail_if_called(*args, **kwargs):
        pytest.fail("interactive flow started before the Keil preflight completed")

    monkeypatch.setattr(build_all, "get_keil_uv4", raise_missing_keil)
    monkeypatch.setattr(build_all, "print_header_compile_flags", fail_if_called)
    monkeypatch.setattr(build_all, "ask_build_mode", fail_if_called)
    monkeypatch.setattr(build_all, "resolve_output_directory", fail_if_called)

    assert build_all.main() == 1
    assert "ERROR: UV4.exe is unavailable" in capsys.readouterr().out


def test_main_stops_before_prompts_when_startup_is_missing(
    tmp_path,
    monkeypatch,
    capsys,
):
    primary = tmp_path / "missing-pack" / build_all.STARTUP_FILE_NAME
    fallback = tmp_path / "missing-rte" / build_all.STARTUP_FILE_NAME

    def fail_if_called(*args, **kwargs):
        pytest.fail("interactive flow started before the startup preflight completed")

    monkeypatch.setattr(build_all, "get_keil_uv4", lambda: tmp_path / "UV4.exe")
    monkeypatch.setattr(build_all, "KEIL_STARTUP_FILE", primary)
    monkeypatch.setattr(build_all, "RTE_STARTUP_FILE", fallback)
    monkeypatch.setattr(build_all, "print_header_compile_flags", fail_if_called)
    monkeypatch.setattr(build_all, "ask_build_mode", fail_if_called)
    monkeypatch.setattr(build_all, "resolve_output_directory", fail_if_called)

    assert build_all.main() == 1

    output = capsys.readouterr().out
    assert build_all.STARTUP_FILE_NAME in output
    assert str(primary) in output
    assert str(fallback) in output


def test_main_runs_interactive_flow_after_successful_preflight(
    tmp_path,
    monkeypatch,
):
    calls = []
    primary = tmp_path / "missing-pack" / build_all.STARTUP_FILE_NAME
    fallback = tmp_path / "RTE" / build_all.STARTUP_FILE_NAME
    fallback.parent.mkdir()
    fallback.write_text("startup", encoding="utf-8")

    def get_keil_uv4():
        calls.append("keil")
        return tmp_path / "UV4.exe"

    def print_header_compile_flags():
        calls.append("flags")

    def ask_build_mode():
        calls.append("mode")
        return "-b"

    def resolve_output_directory(default_output_dir):
        calls.append("output")
        return None

    monkeypatch.setattr(build_all, "get_keil_uv4", get_keil_uv4)
    monkeypatch.setattr(build_all, "KEIL_STARTUP_FILE", primary)
    monkeypatch.setattr(build_all, "RTE_STARTUP_FILE", fallback)
    monkeypatch.setattr(build_all, "print_header_compile_flags", print_header_compile_flags)
    monkeypatch.setattr(build_all, "ask_build_mode", ask_build_mode)
    monkeypatch.setattr(build_all, "resolve_output_directory", resolve_output_directory)

    assert build_all.main() == 0
    assert calls == ["keil", "flags", "mode", "output"]


def test_set_startup_file_path_rejects_missing_project_entry():
    target = ET.fromstring(
        """
        <Target>
          <Groups>
            <Group>
              <Files />
            </Group>
          </Groups>
        </Target>
        """
    )

    with pytest.raises(RuntimeError, match=build_all.STARTUP_FILE_NAME):
        build_all.set_startup_file_path(target, "RTE\\startup.s")


def test_retarget_keil_target_rejects_missing_target_name():
    target = ET.fromstring("<Target />")

    with pytest.raises(RuntimeError, match="TargetName"):
        build_all.retarget_keil_target(target, addr=1, base_define="")
