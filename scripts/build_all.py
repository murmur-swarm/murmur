#!/usr/bin/env python3
from __future__ import annotations

import copy
import os
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

from pathlib import Path
from typing import Optional

try:
    import winreg
except ModuleNotFoundError:
    winreg = None


# ===========================================================================
# Configuration
# ===========================================================================
SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent

HEADER = PROJECT_ROOT / "BPHero_UWB_BP400_Location" / "BP-UWB_LIB" / "Src" / "bphero_uwb.h"
NODE_TDMA_HEADER = (
    PROJECT_ROOT / "BPHero_UWB_BP400_Location" / "BP-UWB_LIB" / "Src" / "node_tdma.h"
)
UWB_SOURCE = (
    PROJECT_ROOT / "BPHero_UWB_BP400_Location" / "BP-UWB_LIB" / "Src" / "bphero_uwb.c"
)
PROJECT_FILE = PROJECT_ROOT / "BPHero_UWB_BP400_Location" / "STM32F1_UWB" / "MDK-ARM" / "Murmur.uvprojx"
TEMP_PROJECT_FILE = PROJECT_FILE.with_name("Murmur.build_all.temp.uvprojx")

STARTUP_FILE_NAME = "startup_stm32f10x_ld.s"
KEIL_STARTUP_FILE = Path(
    r"C:\Keil_v5\ARM\PACK\Keil\STM32F1xx_DFP\2.4.1\Device\Source\ARM"
) / STARTUP_FILE_NAME
RTE_STARTUP_PROJECT_PATH = (
    Path("RTE") / "Device" / "STM32F103C6" / STARTUP_FILE_NAME
)
RTE_STARTUP_FILE = PROJECT_FILE.parent / RTE_STARTUP_PROJECT_PATH

OUTPUT_DIR = PROJECT_ROOT / "BPHero_UWB_BP400_Location" / "HEX files" / "build_all"
CACHE_ROOT = PROJECT_ROOT / "BPHero_UWB_BP400_Location" / "HEX files" / "keil_cache"

LCD_ADDRESSES = [0x00FF]  # Nodes with LCD enabled (including collector)

NODE_COUNT_RE = re.compile(r"^\s*#define\s+NODE_COUNT\s+(\d+)\b")
DEBUG_MODE_RE = re.compile(r"^\s*#define\s+DEBUG_MODE\s+(\d+)\b")
USE_DISTANCE_FILTER_RE = re.compile(r"^\s*#define\s+USE_DISTANCE_FILTER\s+(\d+)\b")
USE_INTERLEAVED_DSTWR_RE = re.compile(r"^\s*#define\s+USE_INTERLEAVED_DSTWR\s+(\d+)\b")
NODE_TDMA_SLOT_MS_RE = re.compile(
    r"^\s*#define\s+NODE_TDMA_SLOT_MS\s+(\d+)[uUlL]*\b",
    re.MULTILINE,
)
NODE_TDMA_GUARD_MS_RE = re.compile(
    r"^\s*#define\s+NODE_TDMA_GUARD_MS\s+(\d+)[uUlL]*\b",
    re.MULTILINE,
)
NODE_TDMA_DEBUG_BLOCK_RE = re.compile(
    r"^\s*#if\s+DEBUG_MODE\b(?P<debug>.*?)^\s*#else\b(?P<production>.*?)^\s*#endif\b",
    re.MULTILINE | re.DOTALL,
)
DATA_RATE_RE = re.compile(
    r"^\s*(DWT_BR_(?:110K|850K|6M8))\s*,",
    re.MULTILINE,
)


# ===========================================================================
# Tool discovery
# ===========================================================================
def find_keil_uv4() -> Path:
    uv4_from_path = shutil.which("UV4.exe")
    if uv4_from_path:
        return Path(uv4_from_path)

    registry_keys = [
        r"SOFTWARE\Keil\Products\MDK",
        r"SOFTWARE\WOW6432Node\Keil\Products\MDK",
    ]

    if winreg is not None:
        for key_path in registry_keys:
            try:
                with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, key_path) as key:
                    install_dir, _ = winreg.QueryValueEx(key, "Path")
                    uv4 = Path(install_dir) / "UV4" / "UV4.exe"
                    if uv4.exists():
                        return uv4
            except FileNotFoundError:
                pass

    common_paths = [
        Path(r"C:\Keil_v5\UV4\UV4.exe"),
        Path.home() / "AppData" / "Local" / "Keil_v5" / "UV4" / "UV4.exe",
        Path(os.environ.get("ProgramFiles", r"C:\Program Files")) / "Keil_v5" / "UV4" / "UV4.exe",
        Path(os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)")) / "Keil_v5" / "UV4" / "UV4.exe",
    ]

    for uv4 in common_paths:
        if uv4.exists():
            return uv4

    raise FileNotFoundError(
        "UV4.exe not found. Please install Keil MDK or add UV4.exe to PATH."
    )


KEIL_UV4: Optional[Path] = None


def get_keil_uv4() -> Path:
    global KEIL_UV4

    if KEIL_UV4 is None:
        KEIL_UV4 = find_keil_uv4()

    return KEIL_UV4


def get_node_count() -> int:
    for line in HEADER.read_text(encoding="utf-8").splitlines():
        match = NODE_COUNT_RE.match(line)
        if match:
            return int(match.group(1))

    raise RuntimeError("NODE_COUNT not found in bphero_uwb.h")


def get_header_flag(pattern: re.Pattern[str], name: str) -> str:
    for line in HEADER.read_text(encoding="utf-8").splitlines():
        match = pattern.match(line)
        if match:
            return match.group(1)

    raise RuntimeError(f"{name} not found in bphero_uwb.h")


def get_node_tdma_slot_ms(debug_mode: str) -> str:
    text = NODE_TDMA_HEADER.read_text(encoding="utf-8")
    block_match = NODE_TDMA_DEBUG_BLOCK_RE.search(text)
    if block_match is None:
        raise RuntimeError(
            "NODE_TDMA_SLOT_MS DEBUG_MODE block not found in node_tdma.h"
        )

    branch = "debug" if int(debug_mode) != 0 else "production"
    slot_match = NODE_TDMA_SLOT_MS_RE.search(block_match.group(branch))
    if slot_match is None:
        raise RuntimeError(
            f"NODE_TDMA_SLOT_MS not found in the {branch} branch of node_tdma.h"
        )

    return slot_match.group(1)


def get_source_flag(path: Path, pattern: re.Pattern[str], name: str) -> str:
    match = pattern.search(path.read_text(encoding="utf-8"))
    if match:
        return match.group(1)

    raise RuntimeError(f"{name} not found in {path.name}")


def print_header_compile_flags() -> None:
    debug_mode = get_header_flag(DEBUG_MODE_RE, "DEBUG_MODE")
    use_distance_filter = get_header_flag(USE_DISTANCE_FILTER_RE, "USE_DISTANCE_FILTER")
    use_interleaved_dstwr = get_header_flag(USE_INTERLEAVED_DSTWR_RE, "USE_INTERLEAVED_DSTWR")
    node_count = get_node_count()
    node_tdma_slot_ms = get_node_tdma_slot_ms(debug_mode)
    node_tdma_guard_ms = get_source_flag(
        NODE_TDMA_HEADER,
        NODE_TDMA_GUARD_MS_RE,
        "NODE_TDMA_GUARD_MS",
    )
    data_rate = get_source_flag(UWB_SOURCE, DATA_RATE_RE, "data rate")

    print("Compile flags from firmware sources:")
    print(f"  DEBUG_MODE = {debug_mode}")
    print(f"  USE_DISTANCE_FILTER = {use_distance_filter}")
    print(f"  USE_INTERLEAVED_DSTWR = {use_interleaved_dstwr}")
    print(f"  NODE_COUNT = {node_count}")
    print()
    print(f"  NODE_TDMA_SLOT_MS = {node_tdma_slot_ms}")
    print(f"  NODE_TDMA_GUARD_MS = {node_tdma_guard_ms}")
    print(f"  DATA_RATE = {data_rate}")
    print()


def get_addresses() -> list[int]:
    return list(range(1, get_node_count() + 1)) + [0x00FF]


def get_target_name(addr: int) -> str:
    return f"BX{addr}"


def get_target_hex_source(target_name: str) -> Path:
    return CACHE_ROOT / target_name / f"{target_name}.hex"


def get_target_output_directory(target_name: str) -> str:
    return f"..\\..\\HEX files\\keil_cache\\{target_name}\\"


def get_target_listing_directory(target_name: str) -> str:
    return f"..\\..\\HEX files\\keil_cache\\{target_name}\\Listings\\"


def choose_output_directory(initial_dir: Path) -> Optional[Path]:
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
            initialdir=str(initial_dir),
            title="Select output folder for compiled HEX files",
        )
    finally:
        root.destroy()

    if not selected:
        return None

    return Path(selected)


def resolve_output_directory(default_output_dir: Path) -> Optional[Path]:
    while True:
        print()
        print("Compiled HEX files will be saved to:")
        print(default_output_dir)

        answer = input(
            "Use this folder? Press Enter or type Y to continue, or type N to choose another folder: "
        ).strip().lower()

        if answer in ("", "y", "yes"):
            return default_output_dir

        if answer not in ("n", "no"):
            print("Unknown choice. Please press Enter, type Y, or type N.")
            continue

        selected_dir = choose_output_directory(default_output_dir)
        if selected_dir is not None:
            print(f"Selected output folder: {selected_dir}")
            return selected_dir

        print()
        print("Folder selection was cancelled.")

        while True:
            cancel_answer = input(
                "Type C to close, D to use the default folder, or R to choose again: "
            ).strip().lower()

            if cancel_answer in ("c", "close"):
                return None

            if cancel_answer in ("d", "default"):
                return default_output_dir

            if cancel_answer in ("r", "retry", "again"):
                break

            print("Unknown choice. Please type C, D, or R.")


def remove_old_hex_files(output_dir: Path) -> None:
    old_hex_files = sorted(output_dir.glob("BX_node*.hex"))
    if not old_hex_files:
        return

    print()
    print("Found old HEX files in the output directory:")
    print(output_dir)
    print(f"Removing {len(old_hex_files)} old HEX file(s) before build...")

    for hex_file in old_hex_files:
        print(f"  Deleting {hex_file.name}")
        hex_file.unlink()


# ===========================================================================
# Temporary project sync
# ===========================================================================
def select_startup_file(primary_file: Path, fallback_file: Path) -> Optional[Path]:
    if primary_file.is_file():
        return primary_file

    if fallback_file.is_file():
        return fallback_file

    return None


def set_startup_file_path(target: ET.Element, startup_project_path: str) -> None:
    for file_node in target.findall(".//File"):
        file_name = file_node.find("FileName")
        if file_name is None or file_name.text != STARTUP_FILE_NAME:
            continue

        file_path = file_node.find("FilePath")
        if file_path is None:
            raise RuntimeError(
                f"FilePath for {STARTUP_FILE_NAME} not found in Keil project"
            )

        file_path.text = startup_project_path
        return

    raise RuntimeError(f"{STARTUP_FILE_NAME} not found in Keil project")


def normalize_define_csv(csv_text: str) -> list[str]:
    return [item.strip() for item in csv_text.split(",") if item.strip()]


def build_target_define(base_define: str, addr: int, lcd_enabled: bool) -> str:
    filtered = [
        item
        for item in normalize_define_csv(base_define)
        if not item.startswith("NODE_SHORT_ADDR=") and not item.startswith("NODE_LCD_ENABLE=")
    ]
    filtered.append(f"NODE_SHORT_ADDR=0x{addr:04X}")
    filtered.append(f"NODE_LCD_ENABLE={1 if lcd_enabled else 0}")
    return ",".join(filtered)


def retarget_keil_target(target: ET.Element, addr: int, base_define: str) -> None:
    target_name = get_target_name(addr)
    lcd_enabled = addr in LCD_ADDRESSES

    target_name_node = target.find("TargetName")
    if target_name_node is None:
        raise RuntimeError("TargetName not found in Keil project")

    target_name_node.text = target_name

    common = target.find("TargetOption/TargetCommonOption")
    if common is None:
        raise RuntimeError("TargetCommonOption not found in Keil project")

    output_directory = common.find("OutputDirectory")
    output_name = common.find("OutputName")
    listing_path = common.find("ListingPath")
    selected_for_batch = common.find("SelectedForBatchBuild")

    if output_directory is None or output_name is None or listing_path is None:
        raise RuntimeError("Keil project is missing output path fields")

    output_directory.text = get_target_output_directory(target_name)
    output_name.text = target_name
    listing_path.text = get_target_listing_directory(target_name)
    if selected_for_batch is not None:
        selected_for_batch.text = "1"

    define = target.find("TargetOption/TargetArmAds/Cads/VariousControls/Define")
    if define is None:
        raise RuntimeError("Define field not found in Keil project")

    define.text = build_target_define(base_define, addr, lcd_enabled)


def sync_temp_project(
    base_project: Path,
    temp_project: Path,
    startup_project_path: str,
) -> list[str]:
    node_count = get_node_count()
    addresses = list(range(1, node_count + 1)) + [0x00FF]

    print()
    print(f"Syncing temporary Keil project for NODE_COUNT = {node_count}...")

    shutil.copy2(base_project, temp_project)

    tree = ET.parse(temp_project)
    root = tree.getroot()

    targets_node = root.find("Targets")
    if targets_node is None or not list(targets_node):
        raise RuntimeError("No target template found in Murmur.uvprojx")

    template_target = copy.deepcopy(list(targets_node)[0])
    set_startup_file_path(template_target, startup_project_path)

    base_define_node = template_target.find("TargetOption/TargetArmAds/Cads/VariousControls/Define")
    if base_define_node is None:
        raise RuntimeError("Base target is missing C compiler defines")

    base_define = base_define_node.text or ""

    for child in list(targets_node):
        targets_node.remove(child)

    target_names = []
    for addr in addresses:
        target = copy.deepcopy(template_target)
        retarget_keil_target(target, addr, base_define)
        targets_node.append(target)
        target_names.append(get_target_name(addr))

    rte_target_infos = root.findall(".//targetInfos")
    for target_infos in rte_target_infos:
        for child in list(target_infos):
            target_infos.remove(child)
        for name in target_names:
            info = ET.Element("targetInfo")
            info.set("name", name)
            target_infos.append(info)

    tree.write(temp_project, encoding="utf-8", xml_declaration=True)

    print(f"Temporary project ready: {temp_project.name}")
    return target_names


def cleanup_temp_project(temp_project: Path) -> None:
    if temp_project.exists():
        temp_project.unlink()
        print(f"Removed temporary project: {temp_project.name}")


# ===========================================================================
# Build
# ===========================================================================
def ask_build_mode() -> str:
    answer = input(
        "Compile mode? Press Enter for build, or type rebuild to rebuild all: "
    ).strip().lower()

    if answer in ("", "b", "build"):
        print("Selected mode: build")
        return "-b"

    if answer in ("r", "rebuild"):
        print("Selected mode: rebuild")
        return "-r"

    print("Unknown choice, defaulting to build.")
    return "-b"


def keil_build(project_file: Path, target_name: str, log_file: Path, build_switch: str) -> int:
    cmd = [
        str(get_keil_uv4()),
        build_switch,
        str(project_file),
        "-t",
        target_name,
        "-j0",
        "-o",
        str(log_file),
    ]

    return subprocess.run(cmd).returncode


def explain_rc(rc: int) -> str:
    return {
        0: "success, no warnings",
        1: "success with warnings",
        2: "errors",
        3: "fatal error during build",
        11: "command-line argument error",
        12: "internal error",
        15: "could not open .uvprojx",
    }.get(rc, f"unknown exit code {rc}")


PROGRAM_SIZE_RE = re.compile(
    r"Program Size: Code=(\d+) RO-data=(\d+) RW-data=(\d+) ZI-data=(\d+)"
)

FLASH_TOTAL = 32 * 1024
RAM_TOTAL = 10 * 1024


def print_program_size(log_file: Path) -> None:
    try:
        match = PROGRAM_SIZE_RE.search(log_file.read_text(errors="replace"))
    except OSError:
        match = None

    if match is None:
        print("Program size: not found in build log")
        return

    code, ro, rw, zi = (int(group) for group in match.groups())
    flash = code + ro + rw
    ram = rw + zi

    print(f"Program size: Code={code}  RO-data={ro}  RW-data={rw}  ZI-data={zi}")
    print(f"  Flash: {flash:6d} / {FLASH_TOTAL} B  ({flash / FLASH_TOTAL:6.1%})")
    print(f"  RAM:   {ram:6d} / {RAM_TOTAL} B  ({ram / RAM_TOTAL:6.1%})")


def build_one(project_file: Path, addr: int, build_switch: str, output_dir: Path) -> bool:
    lcd = addr in LCD_ADDRESSES
    target_name = get_target_name(addr)

    print()
    print("============================================")
    print(f"Building {target_name}")
    print(f"SHORT_ADDR = 0x{addr:04X}")
    print(f"LCD_ENABLE = {'on' if lcd else 'off'}")
    print("============================================")

    log_file = output_dir / f"build_{target_name}.log"
    rc = keil_build(project_file, target_name, log_file, build_switch)

    print(f"Keil rc = {rc} ({explain_rc(rc)})")

    if rc >= 2:
        print(f"ERROR: build failed for {target_name}")
        if log_file.exists():
            print(f"Last lines from {log_file.name}:")
            for line in log_file.read_text(errors="replace").splitlines()[-50:]:
                print("  " + line)
        return False

    print_program_size(log_file)

    hex_source = get_target_hex_source(target_name)
    if not hex_source.exists():
        print("ERROR: expected HEX not found:")
        print(hex_source)
        return False

    dst = output_dir / f"BX_node{addr}.hex"
    shutil.copy2(hex_source, dst)

    print(f"Created: {dst}")
    return True


def build_all(build_switch: str, output_dir: Path) -> bool:
    try:
        keil_uv4 = get_keil_uv4()
    except FileNotFoundError as exc:
        print(f"ERROR: {exc}")
        return False

    for label, path in [
        ("UV4.exe", keil_uv4),
        ("header", HEADER),
        ("project", PROJECT_FILE),
    ]:
        if not path.exists():
            print(f"ERROR: {label} not found:")
            print(path)
            return False

    startup_file = select_startup_file(KEIL_STARTUP_FILE, RTE_STARTUP_FILE)
    if startup_file is None:
        print(f"ERROR: {STARTUP_FILE_NAME} not found in either location:")
        print(f"  {KEIL_STARTUP_FILE}")
        print(f"  {RTE_STARTUP_FILE}")
        return False

    if startup_file == RTE_STARTUP_FILE:
        startup_project_path = str(RTE_STARTUP_PROJECT_PATH)
    else:
        startup_project_path = str(startup_file)

    failed = []

    try:
        print(f"Using startup file: {startup_file}")

        try:
            expected_targets = sync_temp_project(
                PROJECT_FILE,
                TEMP_PROJECT_FILE,
                startup_project_path,
            )
        except (OSError, RuntimeError, ET.ParseError) as exc:
            print(f"ERROR: could not prepare temporary Keil project: {exc}")
            return False

        project_targets = {
            element.text.strip()
            for element in ET.parse(TEMP_PROJECT_FILE).getroot().findall(".//TargetName")
            if element.text and element.text.strip()
        }
        missing_targets = [target for target in expected_targets if target not in project_targets]
        if missing_targets:
            print("ERROR: missing target(s) in temporary project:")
            for target in missing_targets:
                print(f"  {target}")
            return False

        output_dir.mkdir(parents=True, exist_ok=True)
        remove_old_hex_files(output_dir)

        for addr in get_addresses():
            if not build_one(TEMP_PROJECT_FILE, addr, build_switch, output_dir):
                failed.append(addr)

        if failed:
            print()
            print(f"ERROR: builds failed for nodes: {failed}")
            return False

        print()
        print("All builds completed successfully.")
        return True

    finally:
        cleanup_temp_project(TEMP_PROJECT_FILE)


def ask_flash_after_build() -> bool:
    answer = input(
        "\nBuild finished. Flash now? Press Enter or type Y to continue: "
    ).strip().lower()
    return answer in ("", "y")


def run_flash_all(hex_dir: Path) -> int:
    flash_script = SCRIPT_DIR / "flash_all.py"
    if not flash_script.exists():
        print("ERROR: flash_all.py not found:")
        print(flash_script)
        return 1

    python_executable = sys.executable or "python"
    result = subprocess.run(
        [python_executable, str(flash_script), "--hex-dir", str(hex_dir)],
        cwd=str(PROJECT_ROOT),
    )
    return result.returncode


def main() -> int:
    try:
        # Check for Keil UV4.exe availability
        get_keil_uv4()
    except FileNotFoundError as exc:
        print(f"ERROR: {exc}")
        return 1

    if select_startup_file(KEIL_STARTUP_FILE, RTE_STARTUP_FILE) is None:
        print(f"ERROR: {STARTUP_FILE_NAME} not found in either location:")
        print(f"  {KEIL_STARTUP_FILE}")
        print(f"  {RTE_STARTUP_FILE}")
        return 1

    print_header_compile_flags()
    build_switch = ask_build_mode()
    output_dir = resolve_output_directory(OUTPUT_DIR)
    if output_dir is None:
        print()
        print("Build cancelled.")
        return 0

    build_ok = build_all(build_switch, output_dir)

    if not build_ok:
        print()
        print("Stopped because build failed.")
        return 1

    if not ask_flash_after_build():
        print()
        print("Build process completed.")
        return 0

    flash_rc = run_flash_all(output_dir)
    if flash_rc != 0:
        print()
        print("Build completed, but flashing reported failures.")
        return flash_rc

    print()
    print("Build and flashing process completed.")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print()
        print("Cancelled by user.")
        sys.exit(1)
