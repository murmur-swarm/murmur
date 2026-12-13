#!/usr/bin/env python3
from __future__ import annotations

import argparse
import base64
import os
import re
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional


# ===========================================================================
# Configuration
# ===========================================================================
SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent

HEADER = PROJECT_ROOT / "BPHero_UWB_BP400_Location" / "BP-UWB_LIB" / "Src" / "bphero_uwb.h"
STM32_PROGRAMMER_DIR = Path(
    r"C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin"
)
STM32_PROGRAMMER = STM32_PROGRAMMER_DIR / "STM32_Programmer_CLI.exe"
HEX_FILES_DIR = PROJECT_ROOT / "BPHero_UWB_BP400_Location" / "HEX files"

NODE_COUNT_RE = re.compile(r"^\s*#define\s+NODE_COUNT\s+(\d+)\b")
HEX_FILE_RE = re.compile(r"^BX_node(\d+)\.hex$", re.IGNORECASE)
DEV_CONNECT_ERROR_RE = re.compile(
    r"ST\s*-\s*LINK\s+error\s*\(\s*DEV_CONNECT_ERR\s*\)",
    re.IGNORECASE,
)
DEVICE_INSTANCE_ID_RE = re.compile(r"[A-Za-z0-9\\&_.\-]+")
STLINK_USB_VENDOR_ID = "VID_0483"
STLINK_USB_PRODUCT_IDS = {
    "PID_3744",
    "PID_3748",
    "PID_374B",
    "PID_374E",
    "PID_374F",
    "PID_3752",
    "PID_3753",
}
STLINK_FAST_SETTLE_SECONDS = 0.5
STLINK_FAST_READY_TIMEOUT_SECONDS = 3.0
STLINK_RESTART_TIMEOUT_SECONDS = 10.0
STLINK_RESTART_POLL_SECONDS = 0.5
STLINK_ELEVATION_TIMEOUT_SECONDS = 120
STLINK_RECOVERY_HELPER_ERROR = 125
MAX_AUTOMATIC_DEV_CONNECT_RECOVERIES = 2


@dataclass(frozen=True)
class StlinkDevice:
    name: str
    debug_instance_id: str
    usb_instance_id: str
    serial_number: str


def _powershell_literal(value: str) -> str:
    return "'" + value.replace("'", "''") + "'"


def _process_details(result: subprocess.CompletedProcess) -> str:
    output = result.stderr or result.stdout or b""
    if isinstance(output, bytes):
        return output.decode("utf-8", errors="replace").strip()
    return output.strip()


def _pnputil_path() -> str:
    system_root = Path(os.environ.get("SystemRoot", r"C:\Windows"))
    sysnative = system_root / "Sysnative" / "pnputil.exe"
    if sysnative.exists():
        return str(sysnative)
    return str(system_root / "System32" / "pnputil.exe")


def _parse_pnputil_devices(
    output: bytes | str,
) -> Optional[list[dict[str, str]]]:
    if not output:
        return None

    try:
        root = ET.fromstring(output)
    except ET.ParseError:
        if not isinstance(output, bytes):
            return None
        try:
            root = ET.fromstring(output.decode("utf-8-sig", errors="replace"))
        except ET.ParseError:
            return None

    devices = []
    for node in root.findall("Device"):
        devices.append(
            {
                "instance_id": str(node.get("InstanceId") or "").strip(),
                "description": str(node.findtext("DeviceDescription") or "").strip(),
                "manufacturer": str(node.findtext("ManufacturerName") or "").strip(),
                "status": str(node.findtext("Status") or "").strip(),
                "parent": str(node.findtext("Parent") or "").strip(),
            }
        )
    return devices


def _enumerate_usb_devices() -> Optional[list[dict[str, str]]]:
    try:
        result = subprocess.run(
            [
                _pnputil_path(),
                "/enum-devices",
                "/connected",
                "/bus",
                "USB",
                "/deviceids",
                "/relations",
                "/format",
                "xml",
            ],
            capture_output=True,
            timeout=10,
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        print(f"ERROR: could not query connected USB devices ({exc})")
        return None

    if result.returncode != 0:
        print("ERROR: could not query connected USB devices.")
        details = _process_details(result)
        if details:
            print(details)
        return None

    devices = _parse_pnputil_devices(result.stdout)
    if devices is None:
        print("ERROR: pnputil returned unrecognized device information.")
        return None
    return devices


def discover_stlink_devices() -> list[StlinkDevice]:
    if sys.platform != "win32":
        print("ERROR: ST-Link USB recovery is available only on Windows.")
        return []

    usb_devices = _enumerate_usb_devices()
    if usb_devices is None:
        return []

    devices: dict[str, StlinkDevice] = {}
    for item in usb_devices:
        debug_instance_id = item["instance_id"]
        upper_instance_id = debug_instance_id.upper()
        if STLINK_USB_VENDOR_ID not in upper_instance_id:
            continue

        name = " ".join((item["description"], item["manufacturer"])).strip()
        has_stlink_name = re.search(r"ST-?LINK", name, re.IGNORECASE) is not None
        has_stlink_pid = any(pid in upper_instance_id for pid in STLINK_USB_PRODUCT_IDS)
        if not has_stlink_name and not has_stlink_pid:
            continue

        parent_id = item["parent"]
        usb_instance_id = (
            parent_id
            if parent_id.upper().startswith(r"USB\VID_0483")
            else debug_instance_id
        )
        candidate = StlinkDevice(
            name=item["description"] or "ST-Link",
            debug_instance_id=debug_instance_id,
            usb_instance_id=usb_instance_id,
            serial_number=usb_instance_id.rsplit("\\", 1)[-1] or "unknown",
        )
        key = usb_instance_id.casefold()
        existing = devices.get(key)
        if existing is None or _is_better_debug_interface(candidate, existing):
            devices[key] = candidate

    return sorted(
        devices.values(), key=lambda device: device.usb_instance_id.casefold()
    )


def _is_better_debug_interface(
    candidate: StlinkDevice, existing: StlinkDevice
) -> bool:
    def score(device: StlinkDevice) -> tuple[bool, bool, bool]:
        instance_id = device.debug_instance_id.casefold()
        return (
            "&mi_00" in instance_id,
            "debug" in device.name.casefold(),
            "&mi_" in instance_id,
        )

    return score(candidate) > score(existing)


def choose_stlink_device() -> Optional[StlinkDevice]:
    print()
    print("Searching for connected ST-Link devices...")
    devices = discover_stlink_devices()
    if not devices:
        print("No connected ST-Link device was found.")
        return None

    if len(devices) == 1:
        device = devices[0]
        print(
            "Using ST-Link "
            f"{device.name} (serial: {device.serial_number}, "
            f"USB ID: {device.usb_instance_id})"
        )
        return device

    print("Connected ST-Link devices:")
    for index, device in enumerate(devices, start=1):
        print(
            f"  {index}. {device.name} "
            f"(serial: {device.serial_number}, USB ID: {device.usb_instance_id})"
        )

    while True:
        answer = input(
            f"Select the ST-Link to restart [1-{len(devices)}], "
            "or press Enter to cancel: "
        ).strip()
        if not answer:
            print("ST-Link restart cancelled.")
            return None

        try:
            selection = int(answer)
        except ValueError:
            selection = 0

        if 1 <= selection <= len(devices):
            return devices[selection - 1]

        print("Invalid selection. Please enter one of the displayed numbers.")


def is_stlink_ready(instance_id: str) -> bool:
    try:
        result = subprocess.run(
            [
                _pnputil_path(),
                "/enum-devices",
                "/connected",
                "/instanceid",
                instance_id,
                "/format",
                "xml",
            ],
            capture_output=True,
            timeout=5,
        )
    except (OSError, subprocess.TimeoutExpired):
        return False

    if result.returncode != 0:
        return False

    expected_id = instance_id.casefold()
    devices = _parse_pnputil_devices(result.stdout)
    if devices is None:
        return False
    return any(
        device["instance_id"].casefold() == expected_id
        and device["status"].casefold() == "started"
        for device in devices
    )


def wait_for_stlink(
    instance_id: str,
    *,
    timeout: float = STLINK_RESTART_TIMEOUT_SECONDS,
    poll_interval: float = STLINK_RESTART_POLL_SECONDS,
) -> bool:
    deadline = time.monotonic() + timeout
    while True:
        if is_stlink_ready(instance_id):
            return True
        if time.monotonic() >= deadline:
            return False
        time.sleep(poll_interval)


def restart_stlink_device(device: StlinkDevice, *, full_reset: bool = False) -> bool:
    if sys.platform != "win32":
        print("ERROR: ST-Link USB recovery is available only on Windows.")
        return False

    restart_kind = "full USB" if full_reset else "fast debug-interface"
    instance_id = device.usb_instance_id if full_reset else device.debug_instance_id
    if DEVICE_INSTANCE_ID_RE.fullmatch(instance_id) is None:
        print("ERROR: unexpected device instance ID; ST-Link restart was not attempted.")
        return False

    instance_literal = _powershell_literal(instance_id)
    pnputil_literal = _powershell_literal(_pnputil_path())
    script = rf"""
$ErrorActionPreference = 'Stop'
$instanceId = {instance_literal}
$pnputilPath = {pnputil_literal}
$quotedInstanceId = '"' + $instanceId + '"'
try {{
    $process = Start-Process `
        -FilePath $pnputilPath `
        -ArgumentList @('/restart-device', $quotedInstanceId) `
        -Verb RunAs `
        -Wait `
        -PassThru
    exit $process.ExitCode
}} catch {{
    $nativeErrorCode = $_.Exception.NativeErrorCode
    if ($null -eq $nativeErrorCode -and $null -ne $_.Exception.InnerException) {{
        $nativeErrorCode = $_.Exception.InnerException.NativeErrorCode
    }}
    Write-Error $_ -ErrorAction Continue
    if ($nativeErrorCode -eq 1223) {{
        exit 1223
    }}
    exit {STLINK_RECOVERY_HELPER_ERROR}
}}
"""
    encoded_script = base64.b64encode(script.encode("utf-16le")).decode("ascii")

    print()
    print(f"Requesting administrator approval for a {restart_kind} restart...")
    try:
        result = subprocess.run(
            [
                "powershell.exe",
                "-NoProfile",
                "-NonInteractive",
                "-EncodedCommand",
                encoded_script,
            ],
            capture_output=True,
            text=True,
            timeout=STLINK_ELEVATION_TIMEOUT_SECONDS,
        )
    except subprocess.TimeoutExpired:
        print(
            "ERROR: timed out waiting for administrator approval or ST-Link recovery."
        )
        return False
    except OSError as exc:
        print(f"ERROR: could not start ST-Link recovery ({exc})")
        return False

    if result.returncode != 0:
        if result.returncode == 1223:
            print("ST-Link restart was cancelled or administrator approval was denied.")
        elif result.returncode == STLINK_RECOVERY_HELPER_ERROR:
            print("ERROR: could not launch elevated pnputil.")
        else:
            print(f"ERROR: pnputil failed with exit code {result.returncode}.")
        details = result.stderr.strip() or result.stdout.strip()
        if details:
            print(details)
        return False

    if not full_reset:
        if not wait_for_stlink(
            device.debug_instance_id,
            timeout=STLINK_FAST_READY_TIMEOUT_SECONDS,
        ):
            time.sleep(STLINK_FAST_SETTLE_SECONDS)
        print()
        print("ST-Link debug interface restarted successfully.")
        return True

    print()
    print("Full ST-Link USB restart requested. Waiting for the device to become ready...")
    if not wait_for_stlink(device.usb_instance_id):
        print("ERROR: timed out waiting for the ST-Link USB device to become ready.")
        return False

    print()
    print("ST-Link USB device restarted successfully.")
    return True


def ask_flash_failure_action(node: int, *, dev_connect_error: bool = False) -> str:
    while True:
        if dev_connect_error:
            prompt = (
                f"Node {node}: DEV_CONNECT_ERR detected. Press Enter to retry "
                "without restarting, type R then Enter to restart the debug "
                "interface, type F then Enter for a full USB restart, or type S "
                "then Enter to skip: "
            )
        else:
            prompt = (
                f"Node {node}: press Enter to retry, type R then Enter to restart "
                "the debug interface, type F then Enter for a full USB restart, "
                "or type S then Enter to skip: "
            )

        answer = input(prompt).strip().lower()
        if answer in ("", "r", "f", "s"):
            return answer
        print("Invalid choice. Use Enter, R, F, or S.")


def _read_programmer_log(log_file: Path) -> str:
    try:
        contents = log_file.read_bytes()
    except OSError:
        return ""

    encodings = ["utf-8-sig", "cp1255", "cp437"]
    if b"\x00" in contents[:100]:
        encodings = ["utf-16", "utf-16-le", "utf-16-be", *encodings]

    for encoding in encodings:
        try:
            return contents.decode(encoding)
        except UnicodeDecodeError:
            continue

    return contents.decode("latin-1")


def run_flash_command(cmd: list[str]) -> subprocess.CompletedProcess[str]:
    with tempfile.TemporaryDirectory(prefix="murmur_stlink_") as temp_dir:
        log_file = Path(temp_dir) / "stm32_programmer.log"
        logged_cmd = [*cmd, "-log", str(log_file)]
        result = subprocess.run(
            logged_cmd,
            cwd=str(STM32_PROGRAMMER_DIR),
        )
        output = _read_programmer_log(log_file)

    return subprocess.CompletedProcess(logged_cmd, result.returncode, output)


def is_dev_connect_error(output: str) -> bool:
    return DEV_CONNECT_ERROR_RE.search(output) is not None


def get_node_count() -> int:
    for line in HEADER.read_text(encoding="utf-8").splitlines():
        match = NODE_COUNT_RE.match(line)
        if match:
            return int(match.group(1))

    raise RuntimeError("NODE_COUNT not found in bphero_uwb.h")


def get_addresses() -> list[int]:
    return list(range(1, get_node_count() + 1)) + [0x00FF]


def get_expected_hex_count() -> int:
    return len(get_addresses())


def discover_hex_files(hex_dir: Path) -> tuple[list[tuple[int, Path]], list[Path]]:
    matched: list[tuple[int, Path]] = []
    ignored: list[Path] = []

    for hex_file in sorted(hex_dir.glob("*.hex")):
        match = HEX_FILE_RE.match(hex_file.name)
        if not match:
            ignored.append(hex_file)
            continue

        node = int(match.group(1))
        matched.append((node, hex_file))

    matched.sort(key=lambda item: item[0])
    return matched, ignored


def warn_for_ignored_hex_files(ignored_files: list[Path]) -> None:
    if not ignored_files:
        return

    print()
    print("WARNING: ignoring HEX files that do not match BX_node<number>.hex:")
    for hex_file in ignored_files:
        print(f"  {hex_file.name}")


def warn_if_hex_count_differs(expected_count: int, actual_count: int) -> None:
    if expected_count == actual_count:
        return

    print()
    print("WARNING: HEX file count does not match the node count from the header.")
    print(f"  Expected from header: {expected_count}")
    print(f"  Found in folder:      {actual_count}")


def warn_if_hex_times_differ(hex_files: list[Path]) -> None:
    if len(hex_files) < 2:
        return

    modification_times = [hex_file.stat().st_mtime for hex_file in hex_files]
    time_span_seconds = max(modification_times) - min(modification_times)

    if time_span_seconds <= 5 * 60:
        return

    print()
    print("WARNING: selected HEX files were not last modified within a 5-minute window.")
    print("They may come from different build runs.")


def ask_use_existing_hex_files() -> bool:
    answer = input(
        "Flash from existing HEX files? Press Enter or type Y to continue: "
    ).strip().lower()
    return answer in ("", "y")


def choose_hex_directory() -> Optional[Path]:
    try:
        import tkinter as tk
        from tkinter import filedialog
    except Exception as exc:
        print(f"ERROR: could not open folder picker ({exc})")
        return None

    root = tk.Tk()
    root.withdraw()
    root.attributes("-topmost", True)

    try:
        selected = filedialog.askdirectory(
            parent=root,
            initialdir=str(HEX_FILES_DIR),
            title="Select folder containing BX_node*.hex files",
        )
    finally:
        root.destroy()

    if not selected:
        return None

    return Path(selected)


def flash_hex(node: int, hex_file: Path) -> bool:
    print()
    print("============================================")
    print(f"Ready to flash Node {node} using {hex_file.name}")
    print(f"HEX file: {hex_file}")
    print("============================================")

    answer = input(
        f"Is Node {node} / BX{node} connected and approved for flashing? "
        "Press Enter or type Y to continue: "
    )

    if answer.strip().lower() not in ("", "y"):
        print("Flashing cancelled by user.")
        return False

    selected_stlink: Optional[StlinkDevice] = None
    automatic_dev_connect_recoveries = 0

    while True:

        cmd = [
            str(STM32_PROGRAMMER),
            "-c",
            "port=SWD",
            "-w",
            str(hex_file),
            "-v",
            "-rst",
        ]

        print()
        print(f"Flashing BX{node}.hex...")

        result = run_flash_command(cmd)

        if result.returncode == 0:
            print(f"Successfully flashed BX{node}.hex")
            return True

        print()
        print(f"ERROR: flashing failed for BX{node}.hex")
        print("Please check the connection/programmer.")
        dev_connect_error = is_dev_connect_error(result.stdout)

        if (
            dev_connect_error
            and automatic_dev_connect_recoveries
            < MAX_AUTOMATIC_DEV_CONNECT_RECOVERIES
        ):
            recovery_number = automatic_dev_connect_recoveries + 1
            print()
            print(
                f"Node {node}: DEV_CONNECT_ERR detected. Automatically restarting "
                f"the ST-Link debug interface and retrying "
                f"({recovery_number}/{MAX_AUTOMATIC_DEV_CONNECT_RECOVERIES})..."
            )
            device = selected_stlink or choose_stlink_device()
            if device is not None and restart_stlink_device(device, full_reset=False):
                selected_stlink = device
                automatic_dev_connect_recoveries += 1
                continue
            selected_stlink = None

        while True:
            print()
            action = ask_flash_failure_action(
                node,
                dev_connect_error=dev_connect_error,
            )
            if action == "s":
                print(f"Skipping Node {node} at user request.")
                return False
            if action == "":
                break

            device = selected_stlink or choose_stlink_device()
            if device is None:
                continue
            if restart_stlink_device(device, full_reset=action == "f"):
                selected_stlink = device
                break
            selected_stlink = None


def flash_all(hex_dir: Path, *, expected_count: Optional[int] = None) -> bool:
    if not STM32_PROGRAMMER.exists():
        print("ERROR: STM32_Programmer_CLI.exe not found:")
        print(STM32_PROGRAMMER)
        return False

    if not hex_dir.exists():
        print("ERROR: HEX directory not found:")
        print(hex_dir)
        return False

    print()
    print(f"Using HEX files from: {hex_dir}")

    matched_files, ignored_files = discover_hex_files(hex_dir)
    warn_for_ignored_hex_files(ignored_files)

    if not matched_files:
        print("ERROR: no HEX files matching BX_node<number>.hex were found.")
        return False

    if expected_count is not None:
        warn_if_hex_count_differs(expected_count, len(matched_files))

    warn_if_hex_times_differ([hex_file for _, hex_file in matched_files])

    failed = []

    for node, hex_file in matched_files:
        ok = flash_hex(node, hex_file)
        if not ok:
            print(f"Skipping Node {node}, continuing to next node.")
            failed.append(node)
            continue

    print()

    if failed:
        print(f"Flashing completed with failures/cancellations for nodes: {failed}")
        return False

    print("All flashing operations completed successfully.")
    return True


def ask_run_logger() -> None:
    answer = input(
        "\nFlashing finished. Run BX_test_logger now? Press Enter or type Y to continue: "
    ).strip().lower()

    if answer not in ("", "y"):
        return

    logger_script = SCRIPT_DIR / "BX_test_logger.py"

    if not logger_script.exists():
        print("ERROR: BX_test_logger.py not found:")
        print(logger_script)
        return

    python_executable = sys.executable or "python"
    subprocess.run(
        [python_executable, str(logger_script), "--session", "full_mesh", "--overwrite"],
        cwd=str(PROJECT_ROOT),
    )


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Flash all Murmur HEX files.")
    parser.add_argument(
        "--hex-dir",
        default=None,
        help="Internal use: flash from this directory without folder selection.",
    )
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)

    expected_count: Optional[int] = None
    if args.hex_dir:
        hex_dir = Path(args.hex_dir)
        expected_count = get_expected_hex_count()
    else:
        if not ask_use_existing_hex_files():
            print("Flashing cancelled.")
            return 0

        hex_dir = choose_hex_directory()
        if hex_dir is None:
            print("No folder selected. Flashing cancelled.")
            return 0

    flash_ok = flash_all(hex_dir, expected_count=expected_count)

    if not flash_ok:
        print()
        print("Some flashing operations failed or were cancelled.")

    ask_run_logger()
    return 0 if flash_ok else 1


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print()
        print("Cancelled by user.")
        sys.exit(1)
