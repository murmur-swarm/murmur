"""Build the firmware EKF and guidance as a simulator native library."""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
C_SOURCE_DIR = (
    REPO_ROOT
    / "BPHero_UWB_BP400_Location"
    / "BP-UWB_LIB"
    / "kalman"
    / "relative_range_ekf"
)
BRIDGE_SOURCE = REPO_ROOT / "simulator" / "native" / "relative_range_ekf_bridge.c"
# The legacy guidance ABI is implemented by the Murmur swarm guidance law.
SWARM_SOURCE_DIR = REPO_ROOT / "firmware" / "murmur_swarm"
DEFAULT_OUTPUT_DIR = REPO_ROOT / "simulator" / "native" / "build"


def _library_filename() -> str:
    if sys.platform == "win32":
        return "relative_range_ekf.dll"
    if sys.platform.startswith("linux"):
        return "librelative_range_ekf.so"
    raise RuntimeError(
        f"Unsupported platform: {sys.platform}. "
        "The native EKF supports Windows with MinGW-w64 GCC and Linux with GCC; "
        "macOS is not supported."
    )


def build(output_dir: Path, *, compiler: str = "gcc") -> Path:
    compiler_path = shutil.which(compiler)
    if compiler_path is None:
        raise RuntimeError(
            f"C compiler '{compiler}' was not found on PATH. "
            "Install MinGW-w64 GCC on Windows or GCC on Linux, or pass "
            "--compiler with a GCC-compatible compiler command."
        )

    output_dir.mkdir(parents=True, exist_ok=True)
    output_path = output_dir / _library_filename()
    with tempfile.TemporaryDirectory(prefix="murmur_ekf_build_") as temp_directory:
        staging_dir = Path(temp_directory)
        for source in (
            C_SOURCE_DIR / "relative_range_ekf.c",
            C_SOURCE_DIR / "relative_range_ekf.h",
            C_SOURCE_DIR / "relative_pair_guidance.c",
            C_SOURCE_DIR / "relative_pair_guidance.h",
            C_SOURCE_DIR / "relative_pair_guidance_runtime.c",
            C_SOURCE_DIR / "relative_pair_guidance_runtime.h",
            BRIDGE_SOURCE,
            SWARM_SOURCE_DIR / "ms_config.h",
            SWARM_SOURCE_DIR / "ms_guidance.h",
            SWARM_SOURCE_DIR / "ms_guidance.c",
        ):
            shutil.copy2(source, staging_dir / source.name)
        staged_output = staging_dir / _library_filename()
        command = [
            compiler_path,
            "-shared",
            "-std=c99",
            "-O2",
            "-Wall",
            "-Wextra",
            "-Werror",
        ]
        if not sys.platform == "win32":
            command.append("-fPIC")
        else:
            command.append("-Wl,--export-all-symbols")
        command.extend(
            [
                str(staging_dir / "relative_range_ekf.c"),
                str(staging_dir / "relative_pair_guidance.c"),
                str(staging_dir / "relative_pair_guidance_runtime.c"),
                str(staging_dir / BRIDGE_SOURCE.name),
                str(staging_dir / "ms_guidance.c"),
                "-DMS_MAX_DRONES=16",
                "-I",
                str(staging_dir),
                "-o",
                str(staged_output),
            ]
        )
        if sys.platform.startswith("linux"):
            command.append("-lm")

        subprocess.run(command, check=True)
        shutil.copy2(staged_output, output_path)
    return output_path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=DEFAULT_OUTPUT_DIR,
        help="Directory for the generated DLL/SO",
    )
    parser.add_argument("--compiler", default="gcc")
    args = parser.parse_args()

    try:
        output_path = build(args.output_dir.resolve(), compiler=args.compiler)
    except (RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    print(output_path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
