"""Tests for interactive ST-Link recovery in flash_all."""

from __future__ import annotations

import base64
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import flash_all


def completed(returncode: int = 0, stdout: str = "", stderr: str = ""):
    return subprocess.CompletedProcess([], returncode, stdout, stderr)


def pnputil_xml(*devices: dict[str, str], encoding: str = "utf-8") -> bytes:
    root = ET.Element("PnpUtil")
    for values in devices:
        node = ET.SubElement(root, "Device", InstanceId=values["instance_id"])
        for key, tag in (
            ("description", "DeviceDescription"),
            ("manufacturer", "ManufacturerName"),
            ("status", "Status"),
            ("parent", "Parent"),
        ):
            ET.SubElement(node, tag).text = values.get(key, "")
    return ET.tostring(root, encoding=encoding, xml_declaration=True)


def device(number: int) -> flash_all.StlinkDevice:
    return flash_all.StlinkDevice(
        name=f"ST-Link {number}",
        debug_instance_id=rf"USB\VID_0483&PID_374B&MI_00\DEBUG{number}",
        usb_instance_id=rf"USB\VID_0483&PID_374B\SERIAL{number}",
        serial_number=f"SERIAL{number}",
    )


def test_parse_pnputil_devices_accepts_bom_and_utf16():
    values = {
        "description": "ST-Link Debug",
        "manufacturer": "STMicroelectronics",
        "instance_id": r"USB\VID_0483&PID_374B&MI_00\DEBUG",
        "parent": r"USB\VID_0483&PID_374B\SERIAL",
        "status": "Started",
    }

    utf8_bom = b"\xef\xbb\xbf" + pnputil_xml(values)
    utf16 = pnputil_xml(values, encoding="utf-16")

    assert flash_all._parse_pnputil_devices(utf8_bom)[0]["instance_id"] == values[
        "instance_id"
    ]
    assert flash_all._parse_pnputil_devices(utf16)[0]["instance_id"] == values[
        "instance_id"
    ]


def test_parse_pnputil_devices_distinguishes_empty_results_from_invalid_xml():
    assert flash_all._parse_pnputil_devices(pnputil_xml()) == []
    assert flash_all._parse_pnputil_devices(b"<PnpUtil>") is None


def test_discover_stlink_devices_parses_and_deduplicates(monkeypatch):
    payload = pnputil_xml(
        {
            "description": "STM32 STLink",
            "manufacturer": "STMicroelectronics",
            "instance_id": r"USB\VID_0483&PID_374B\ABC",
            "parent": r"USB\ROOT_HUB30\ROOT",
            "status": "Started",
        },
        {
            "description": "ST-Link Debug",
            "manufacturer": "STMicroelectronics",
            "instance_id": r"USB\VID_0483&PID_374B&MI_00\DEBUG",
            "parent": r"usb\vid_0483&pid_374b\abc",
            "status": "Started",
        },
        {
            "description": "STM32 Bootloader",
            "manufacturer": "STMicroelectronics",
            "instance_id": r"USB\VID_0483&PID_DF11\DFU",
            "parent": r"USB\ROOT_HUB30\ROOT",
            "status": "Started",
        },
    )
    payload = payload.replace(b"STM32 Bootloader", b"STM32 \xff Bootloader")
    monkeypatch.setattr(flash_all.sys, "platform", "win32")
    monkeypatch.setattr(
        flash_all.subprocess,
        "run",
        lambda *args, **kwargs: completed(stdout=payload),
    )

    assert flash_all.discover_stlink_devices() == [
        flash_all.StlinkDevice(
                name="ST-Link Debug",
                debug_instance_id=r"USB\VID_0483&PID_374B&MI_00\DEBUG",
                usb_instance_id=r"usb\vid_0483&pid_374b\abc",
                serial_number="abc",
        )
    ]


def test_discover_stlink_devices_accepts_known_pid_with_generic_driver(monkeypatch):
    payload = pnputil_xml(
        {
            "description": "WinUsb Device",
            "manufacturer": "Generic USB Vendor",
            "instance_id": r"USB\VID_0483&PID_374F&MI_00\DEBUG",
            "parent": r"USB\VID_0483&PID_374F\SERIAL",
            "status": "Started",
        }
    )
    monkeypatch.setattr(flash_all.sys, "platform", "win32")
    monkeypatch.setattr(
        flash_all.subprocess,
        "run",
        lambda *args, **kwargs: completed(stdout=payload),
    )

    assert flash_all.discover_stlink_devices()[0].name == "WinUsb Device"


def test_discover_stlink_devices_prefers_mi_00_over_named_interface(monkeypatch):
    parent = r"USB\VID_0483&PID_374B\SERIAL"
    payload = pnputil_xml(
        {
            "description": "ST-Link Debug-like Auxiliary Interface",
            "manufacturer": "STMicroelectronics",
            "instance_id": r"USB\VID_0483&PID_374B&MI_01\AUX",
            "parent": parent,
            "status": "Started",
        },
        {
            "description": "WinUsb Device",
            "manufacturer": "Generic USB Vendor",
            "instance_id": r"USB\VID_0483&PID_374B&MI_00\DEBUG",
            "parent": parent,
            "status": "Started",
        },
    )
    monkeypatch.setattr(flash_all.sys, "platform", "win32")
    monkeypatch.setattr(
        flash_all.subprocess,
        "run",
        lambda *args, **kwargs: completed(stdout=payload),
    )

    assert flash_all.discover_stlink_devices()[0].debug_instance_id.endswith(
        r"&MI_00\DEBUG"
    )


def test_discovery_is_safe_to_call_outside_windows(monkeypatch, capsys):
    def unexpected_run(*args, **kwargs):
        raise AssertionError("subprocess.run should not be called outside Windows")

    monkeypatch.setattr(flash_all.sys, "platform", "linux")
    monkeypatch.setattr(flash_all.subprocess, "run", unexpected_run)

    assert flash_all.discover_stlink_devices() == []
    assert "only on Windows" in capsys.readouterr().out


def test_choose_stlink_device_selects_the_only_device(monkeypatch):
    expected = device(1)
    monkeypatch.setattr(flash_all, "discover_stlink_devices", lambda: [expected])

    assert flash_all.choose_stlink_device() == expected


def test_choose_stlink_device_reprompts_for_multiple_devices(monkeypatch, capsys):
    devices = [device(1), device(2)]
    answers = iter(["invalid", "3", "2"])
    monkeypatch.setattr(flash_all, "discover_stlink_devices", lambda: devices)
    monkeypatch.setattr("builtins.input", lambda _prompt: next(answers))

    assert flash_all.choose_stlink_device() == devices[1]
    assert capsys.readouterr().out.count("Invalid selection") == 2


def test_choose_stlink_device_handles_no_devices(monkeypatch, capsys):
    monkeypatch.setattr(flash_all, "discover_stlink_devices", lambda: [])

    assert flash_all.choose_stlink_device() is None
    assert "No connected ST-Link" in capsys.readouterr().out


def test_pnputil_path_prefers_sysnative(monkeypatch, tmp_path):
    sysnative = tmp_path / "Sysnative" / "pnputil.exe"
    sysnative.parent.mkdir()
    sysnative.touch()
    monkeypatch.setenv("SystemRoot", str(tmp_path))

    assert flash_all._pnputil_path() == str(sysnative)


def test_pnputil_path_falls_back_to_system32(monkeypatch, tmp_path):
    monkeypatch.setenv("SystemRoot", str(tmp_path))

    assert flash_all._pnputil_path() == str(
        tmp_path / "System32" / "pnputil.exe"
    )


def test_restart_stlink_rejects_unsafe_instance_id(monkeypatch, capsys):
    unsafe = flash_all.StlinkDevice(
        name="Untrusted ST-Link",
        debug_instance_id='USB\\VID_0483&PID_374B\\SERIAL" /remove-device',
        usb_instance_id=r"USB\VID_0483&PID_374B\SERIAL",
        serial_number="SERIAL",
    )
    monkeypatch.setattr(flash_all.sys, "platform", "win32")
    monkeypatch.setattr(
        flash_all.subprocess,
        "run",
        lambda *args, **kwargs: (_ for _ in ()).throw(
            AssertionError("unsafe instance ID must not reach subprocess.run")
        ),
    )

    assert flash_all.restart_stlink_device(unsafe) is False
    assert "unexpected device instance ID" in capsys.readouterr().out


def test_restart_stlink_handles_cancelled_uac(monkeypatch, capsys):
    monkeypatch.setattr(flash_all.sys, "platform", "win32")
    monkeypatch.setattr(
        flash_all.subprocess,
        "run",
        lambda *args, **kwargs: completed(returncode=1223),
    )

    assert flash_all.restart_stlink_device(device(1)) is False
    assert "cancelled" in capsys.readouterr().out


def test_restart_stlink_handles_elevation_helper_failure(monkeypatch, capsys):
    monkeypatch.setattr(flash_all.sys, "platform", "win32")
    monkeypatch.setattr(
        flash_all.subprocess,
        "run",
        lambda *args, **kwargs: completed(
            returncode=flash_all.STLINK_RECOVERY_HELPER_ERROR,
            stderr="Start-Process failed",
        ),
    )

    assert flash_all.restart_stlink_device(device(1)) is False
    output = capsys.readouterr().out
    assert "could not launch elevated pnputil" in output
    assert "Start-Process failed" in output


def test_restart_stlink_times_out_waiting_for_elevation(monkeypatch, capsys):
    monkeypatch.setattr(flash_all.sys, "platform", "win32")

    def run(_args, **kwargs):
        assert kwargs["timeout"] == flash_all.STLINK_ELEVATION_TIMEOUT_SECONDS
        raise subprocess.TimeoutExpired("powershell.exe", kwargs["timeout"])

    monkeypatch.setattr(flash_all.subprocess, "run", run)

    assert flash_all.restart_stlink_device(device(1)) is False
    assert "timed out waiting for administrator approval" in capsys.readouterr().out


def test_restart_stlink_handles_pnputil_failure(monkeypatch, capsys):
    monkeypatch.setattr(flash_all.sys, "platform", "win32")
    monkeypatch.setattr(
        flash_all.subprocess,
        "run",
        lambda *args, **kwargs: completed(returncode=5, stderr="access denied"),
    )

    assert flash_all.restart_stlink_device(device(1)) is False
    output = capsys.readouterr().out
    assert "exit code 5" in output
    assert "access denied" in output


def test_restart_stlink_waits_for_device_to_return(monkeypatch):
    monkeypatch.setattr(flash_all.sys, "platform", "win32")
    monkeypatch.setattr(
        flash_all.subprocess,
        "run",
        lambda *args, **kwargs: completed(),
    )
    waited_for = []
    monkeypatch.setattr(
        flash_all,
        "wait_for_stlink",
        lambda instance_id: waited_for.append(instance_id) or True,
    )

    expected = device(1)
    assert flash_all.restart_stlink_device(expected, full_reset=True) is True
    assert waited_for == [expected.usb_instance_id]


def test_fast_restart_uses_debug_interface_and_waits_until_ready(monkeypatch):
    monkeypatch.setattr(flash_all.sys, "platform", "win32")
    command = []

    def run(args, **kwargs):
        command.extend(args)
        return completed()

    monkeypatch.setattr(flash_all.subprocess, "run", run)
    monkeypatch.setattr(
        flash_all,
        "_pnputil_path",
        lambda: r"C:\Windows\Sysnative\pnputil.exe",
    )
    readiness_checks = []
    monkeypatch.setattr(
        flash_all,
        "wait_for_stlink",
        lambda instance_id, *, timeout: readiness_checks.append(
            (instance_id, timeout)
        )
        or True,
    )

    assert flash_all.restart_stlink_device(device(1)) is True
    encoded_script = command[command.index("-EncodedCommand") + 1]
    script = base64.b64decode(encoded_script).decode("utf-16le")
    assert device(1).debug_instance_id in script
    assert device(1).usb_instance_id not in script
    assert r"C:\Windows\Sysnative\pnputil.exe" in script
    assert f"exit {flash_all.STLINK_RECOVERY_HELPER_ERROR}" in script
    assert readiness_checks == [
        (device(1).debug_instance_id, flash_all.STLINK_FAST_READY_TIMEOUT_SECONDS)
    ]


def test_fast_restart_uses_fixed_settle_when_readiness_is_not_observed(monkeypatch):
    monkeypatch.setattr(flash_all.sys, "platform", "win32")
    monkeypatch.setattr(
        flash_all.subprocess,
        "run",
        lambda *args, **kwargs: completed(),
    )
    monkeypatch.setattr(flash_all, "wait_for_stlink", lambda *args, **kwargs: False)
    sleeps = []
    monkeypatch.setattr(flash_all.time, "sleep", sleeps.append)

    assert flash_all.restart_stlink_device(device(1)) is True
    assert sleeps == [flash_all.STLINK_FAST_SETTLE_SECONDS]


def test_wait_for_stlink_returns_after_device_is_ready(monkeypatch):
    ready = iter([False, False, True])
    clock = iter([0.0, 0.1, 0.2])
    sleeps = []
    monkeypatch.setattr(flash_all, "is_stlink_ready", lambda _instance_id: next(ready))
    monkeypatch.setattr(flash_all.time, "monotonic", lambda: next(clock))
    monkeypatch.setattr(flash_all.time, "sleep", sleeps.append)

    assert flash_all.wait_for_stlink("instance", timeout=1, poll_interval=0.25)
    assert sleeps == [0.25, 0.25]


def test_wait_for_stlink_times_out(monkeypatch):
    clock = iter([0.0, 0.5, 1.0])
    monkeypatch.setattr(flash_all, "is_stlink_ready", lambda _instance_id: False)
    monkeypatch.setattr(flash_all.time, "monotonic", lambda: next(clock))
    monkeypatch.setattr(flash_all.time, "sleep", lambda _seconds: None)

    assert not flash_all.wait_for_stlink("instance", timeout=1, poll_interval=0)


def test_run_flash_command_preserves_console_and_collects_log(monkeypatch):
    invocation = {}

    def fake_run(cmd, **kwargs):
        invocation["cmd"] = cmd
        invocation["kwargs"] = kwargs
        log_file = Path(cmd[cmd.index("-log") + 1])
        log_file.write_text(
            "programmer output\nST-LINK error (DEV_CONNECT_ERR)",
            encoding="utf-8",
        )
        return completed(returncode=1)

    monkeypatch.setattr(flash_all.subprocess, "run", fake_run)

    result = flash_all.run_flash_command(["programmer", "-c"])

    assert result.returncode == 1
    assert result.stdout.splitlines() == [
        "programmer output",
        "ST-LINK error (DEV_CONNECT_ERR)",
    ]
    assert result.args == invocation["cmd"]
    assert invocation["cmd"][:2] == ["programmer", "-c"]
    assert invocation["cmd"][-2] == "-log"
    assert "stdout" not in invocation["kwargs"]
    assert "stderr" not in invocation["kwargs"]


def test_dev_connect_error_detection_tolerates_case_and_spacing():
    assert flash_all.is_dev_connect_error(
        "st - link ERROR  (  dev_connect_err )"
    )
    assert not flash_all.is_dev_connect_error("ST-LINK error (DEV_TARGET_NOT_HALTED)")


def test_flash_hex_enter_retries_without_restarting(monkeypatch, tmp_path):
    def unexpected_restart(*args, **kwargs):
        raise AssertionError("restart should not be called for a plain retry")

    attempts = iter([completed(returncode=1), completed()])
    answers = iter(["", ""])
    monkeypatch.setattr(flash_all, "run_flash_command", lambda _cmd: next(attempts))
    monkeypatch.setattr("builtins.input", lambda _prompt: next(answers))
    monkeypatch.setattr(flash_all, "restart_stlink_device", unexpected_restart)

    assert flash_all.flash_hex(1, tmp_path / "BX_node1.hex") is True


def test_flash_hex_r_restarts_then_retries(monkeypatch, tmp_path):
    attempts = iter([completed(returncode=1), completed()])
    answers = iter(["", "r"])
    selected = device(1)
    restarted = []
    monkeypatch.setattr(flash_all, "run_flash_command", lambda _cmd: next(attempts))
    monkeypatch.setattr("builtins.input", lambda _prompt: next(answers))
    monkeypatch.setattr(flash_all, "choose_stlink_device", lambda: selected)
    monkeypatch.setattr(
        flash_all,
        "restart_stlink_device",
        lambda chosen, *, full_reset: restarted.append((chosen, full_reset)) or True,
    )

    assert flash_all.flash_hex(1, tmp_path / "BX_node1.hex") is True
    assert restarted == [(selected, False)]


def test_flash_hex_f_performs_full_usb_restart(monkeypatch, tmp_path):
    attempts = iter([completed(returncode=1), completed()])
    answers = iter(["", "f"])
    selected = device(1)
    restarted = []
    monkeypatch.setattr(flash_all, "run_flash_command", lambda _cmd: next(attempts))
    monkeypatch.setattr("builtins.input", lambda _prompt: next(answers))
    monkeypatch.setattr(flash_all, "choose_stlink_device", lambda: selected)
    monkeypatch.setattr(
        flash_all,
        "restart_stlink_device",
        lambda chosen, *, full_reset: restarted.append((chosen, full_reset)) or True,
    )

    assert flash_all.flash_hex(1, tmp_path / "BX_node1.hex") is True
    assert restarted == [(selected, True)]


def test_flash_hex_reuses_selected_device_after_successful_restart(
    monkeypatch, tmp_path
):
    attempts = iter(
        [completed(returncode=1), completed(returncode=1), completed()]
    )
    answers = iter(["", "r", "f"])
    selected = device(1)
    selections = []
    restarted = []
    monkeypatch.setattr(flash_all, "run_flash_command", lambda _cmd: next(attempts))
    monkeypatch.setattr("builtins.input", lambda _prompt: next(answers))
    monkeypatch.setattr(
        flash_all,
        "choose_stlink_device",
        lambda: selections.append(True) or selected,
    )
    monkeypatch.setattr(
        flash_all,
        "restart_stlink_device",
        lambda chosen, *, full_reset: restarted.append((chosen, full_reset)) or True,
    )

    assert flash_all.flash_hex(1, tmp_path / "BX_node1.hex") is True
    assert selections == [True]
    assert restarted == [(selected, False), (selected, True)]


def test_flash_hex_failed_restart_returns_to_failure_menu(monkeypatch, tmp_path):
    answers = iter(["", "r", "s"])
    selected = device(1)
    monkeypatch.setattr(
        flash_all,
        "run_flash_command",
        lambda _cmd: completed(returncode=1),
    )
    monkeypatch.setattr("builtins.input", lambda _prompt: next(answers))
    monkeypatch.setattr(flash_all, "choose_stlink_device", lambda: selected)
    monkeypatch.setattr(
        flash_all,
        "restart_stlink_device",
        lambda _device, *, full_reset: False,
    )

    assert flash_all.flash_hex(1, tmp_path / "BX_node1.hex") is False


def test_flash_hex_s_skips_node(monkeypatch, tmp_path, capsys):
    answers = iter(["", "bad", "s"])
    monkeypatch.setattr(
        flash_all,
        "run_flash_command",
        lambda _cmd: completed(returncode=1),
    )
    monkeypatch.setattr("builtins.input", lambda _prompt: next(answers))

    assert flash_all.flash_hex(1, Path(tmp_path / "BX_node1.hex")) is False
    output = capsys.readouterr().out
    assert "Invalid choice" in output
    assert "Skipping Node 1" in output


def test_flash_hex_dev_connect_restarts_and_retries_without_prompt(
    monkeypatch, tmp_path
):
    attempts = iter(
        [
            completed(returncode=1, stdout="ST-LINK error (DEV_CONNECT_ERR)\n"),
            completed(),
        ]
    )
    answers = iter([""])
    selected = device(1)
    restarted = []
    prompts = []
    monkeypatch.setattr(flash_all, "run_flash_command", lambda _cmd: next(attempts))
    monkeypatch.setattr(
        "builtins.input",
        lambda prompt: prompts.append(prompt) or next(answers),
    )
    monkeypatch.setattr(flash_all, "choose_stlink_device", lambda: selected)
    monkeypatch.setattr(
        flash_all,
        "restart_stlink_device",
        lambda chosen, *, full_reset: restarted.append((chosen, full_reset)) or True,
    )

    assert flash_all.flash_hex(1, tmp_path / "BX_node1.hex") is True
    assert restarted == [(selected, False)]
    assert len(prompts) == 1


def test_flash_hex_dev_connect_recovers_twice_and_reuses_device(
    monkeypatch, tmp_path
):
    attempts = iter(
        [
            completed(returncode=1, stdout="ST-LINK error (DEV_CONNECT_ERR)\n"),
            completed(returncode=1, stdout="ST-LINK error (DEV_CONNECT_ERR)\n"),
            completed(),
        ]
    )
    answers = iter([""])
    selected = device(1)
    selections = []
    restarted = []
    monkeypatch.setattr(flash_all, "run_flash_command", lambda _cmd: next(attempts))
    monkeypatch.setattr("builtins.input", lambda _prompt: next(answers))
    monkeypatch.setattr(
        flash_all,
        "choose_stlink_device",
        lambda: selections.append(True) or selected,
    )
    monkeypatch.setattr(
        flash_all,
        "restart_stlink_device",
        lambda chosen, *, full_reset: restarted.append((chosen, full_reset)) or True,
    )

    assert flash_all.flash_hex(1, tmp_path / "BX_node1.hex") is True
    assert selections == [True]
    assert restarted == [(selected, False), (selected, False)]


def test_flash_hex_third_dev_connect_error_returns_to_failure_menu(
    monkeypatch, tmp_path
):
    attempts = iter(
        [
            completed(returncode=1, stdout="ST-LINK error (DEV_CONNECT_ERR)\n"),
            completed(returncode=1, stdout="ST-LINK error (DEV_CONNECT_ERR)\n"),
            completed(returncode=1, stdout="ST-LINK error (DEV_CONNECT_ERR)\n"),
        ]
    )
    answers = iter(["", "s"])
    selected = device(1)
    restarted = []
    prompts = []
    monkeypatch.setattr(flash_all, "run_flash_command", lambda _cmd: next(attempts))
    monkeypatch.setattr(
        "builtins.input",
        lambda prompt: prompts.append(prompt) or next(answers),
    )
    monkeypatch.setattr(flash_all, "choose_stlink_device", lambda: selected)
    monkeypatch.setattr(
        flash_all,
        "restart_stlink_device",
        lambda chosen, *, full_reset: restarted.append((chosen, full_reset)) or True,
    )

    assert flash_all.flash_hex(1, tmp_path / "BX_node1.hex") is False
    assert restarted == [(selected, False), (selected, False)]
    assert "DEV_CONNECT_ERR detected" in prompts[1]


def test_flash_hex_enter_plain_retries_after_automatic_recoveries(
    monkeypatch, tmp_path
):
    attempts = iter(
        [
            completed(returncode=1, stdout="ST-LINK error (DEV_CONNECT_ERR)\n"),
            completed(returncode=1, stdout="ST-LINK error (DEV_CONNECT_ERR)\n"),
            completed(returncode=1, stdout="ST-LINK error (DEV_CONNECT_ERR)\n"),
            completed(),
        ]
    )
    answers = iter(["", ""])
    selected = device(1)
    restarted = []
    prompts = []
    monkeypatch.setattr(flash_all, "run_flash_command", lambda _cmd: next(attempts))
    monkeypatch.setattr(
        "builtins.input",
        lambda prompt: prompts.append(prompt) or next(answers),
    )
    monkeypatch.setattr(flash_all, "choose_stlink_device", lambda: selected)
    monkeypatch.setattr(
        flash_all,
        "restart_stlink_device",
        lambda chosen, *, full_reset: restarted.append((chosen, full_reset)) or True,
    )

    assert flash_all.flash_hex(1, tmp_path / "BX_node1.hex") is True
    assert restarted == [(selected, False), (selected, False)]
    assert "retry without restarting" in prompts[1]


def test_flash_hex_failed_automatic_recovery_returns_to_failure_menu(
    monkeypatch, tmp_path
):
    answers = iter(["", "s"])
    selected = device(1)
    prompts = []
    monkeypatch.setattr(
        flash_all,
        "run_flash_command",
        lambda _cmd: completed(
            returncode=1,
            stdout="ST-LINK error (DEV_CONNECT_ERR)\n",
        ),
    )
    monkeypatch.setattr(
        "builtins.input",
        lambda prompt: prompts.append(prompt) or next(answers),
    )
    monkeypatch.setattr(flash_all, "choose_stlink_device", lambda: selected)
    monkeypatch.setattr(
        flash_all,
        "restart_stlink_device",
        lambda _chosen, *, full_reset: False,
    )

    assert flash_all.flash_hex(1, tmp_path / "BX_node1.hex") is False
    assert "DEV_CONNECT_ERR detected" in prompts[1]


def test_flash_hex_missing_stlink_returns_to_failure_menu(monkeypatch, tmp_path):
    answers = iter(["", "s"])
    prompts = []
    monkeypatch.setattr(
        flash_all,
        "run_flash_command",
        lambda _cmd: completed(
            returncode=1,
            stdout="ST-LINK error (DEV_CONNECT_ERR)\n",
        ),
    )
    monkeypatch.setattr(
        "builtins.input",
        lambda prompt: prompts.append(prompt) or next(answers),
    )
    monkeypatch.setattr(flash_all, "choose_stlink_device", lambda: None)

    assert flash_all.flash_hex(1, tmp_path / "BX_node1.hex") is False
    assert "DEV_CONNECT_ERR detected" in prompts[1]


def test_flash_hex_missing_stlink_allows_plain_retry(monkeypatch, tmp_path):
    attempts = iter(
        [
            completed(returncode=1, stdout="ST-LINK error (DEV_CONNECT_ERR)\n"),
            completed(),
        ]
    )
    answers = iter(["", ""])
    selections = []
    monkeypatch.setattr(flash_all, "run_flash_command", lambda _cmd: next(attempts))
    monkeypatch.setattr("builtins.input", lambda _prompt: next(answers))
    monkeypatch.setattr(
        flash_all,
        "choose_stlink_device",
        lambda: selections.append(True) or None,
    )

    assert flash_all.flash_hex(1, tmp_path / "BX_node1.hex") is True
    assert selections == [True]


def test_successful_flash_does_not_recover_from_error_text(monkeypatch, tmp_path):
    def unexpected_restart(*args, **kwargs):
        raise AssertionError("successful flash must not trigger recovery")

    answers = iter([""])
    monkeypatch.setattr(
        flash_all,
        "run_flash_command",
        lambda _cmd: completed(
            returncode=0,
            stdout="ST-LINK error (DEV_CONNECT_ERR)\n",
        ),
    )
    monkeypatch.setattr("builtins.input", lambda _prompt: next(answers))
    monkeypatch.setattr(flash_all, "restart_stlink_device", unexpected_restart)

    assert flash_all.flash_hex(1, tmp_path / "BX_node1.hex") is True
