"""Low-level ``ctypes`` binding for the firmware relative-range EKF."""

from __future__ import annotations

import ctypes
import os
import sys
from functools import lru_cache
from pathlib import Path


ABI_VERSION = 4
MAX_SPATIAL_DIM = 3
STATE_DIM = 6
CONTROL_DIM = 3
COV_DIM = 36

STATUS_OK = 0
STATUS_SKIPPED_NONFINITE_MEASUREMENT = 1
STATUS_SKIPPED_SINGULAR_RANGE = 2
STATUS_INVALID_TIMESTAMP = 3
STATUS_PREDICT_TIMESTAMP_DECREASING = 4
STATUS_UPDATE_TIMESTAMP_DECREASING = 5
STATUS_INVALID_ARGUMENT = 6


class CRelativeRangeEKFConfig(ctypes.Structure):
    _fields_ = [
        ("process_accel_std", ctypes.c_float),
        ("measurement_range_std", ctypes.c_float),
        ("measurement_relative_altitude_std", ctypes.c_float),
        ("initial_position_std", ctypes.c_float),
        ("initial_velocity_std", ctypes.c_float),
        ("min_range_for_update", ctypes.c_float),
        ("spatial_dimension", ctypes.c_uint8),
    ]


class CRelativeRangeEKFEstimate(ctypes.Structure):
    _fields_ = [
        ("relative_position_xy", ctypes.c_float * MAX_SPATIAL_DIM),
        ("relative_velocity_xy", ctypes.c_float * MAX_SPATIAL_DIM),
        ("estimated_distance", ctypes.c_float),
        ("spatial_dimension", ctypes.c_uint8),
    ]

    def __init__(self, *args: object, **kwargs: object) -> None:
        for field_name in ("relative_position_xy", "relative_velocity_xy"):
            value = kwargs.get(field_name)
            if value is None:
                continue
            values = tuple(float(component) for component in value)  # type: ignore[arg-type]
            if len(values) not in (2, 3):
                raise ValueError("native relative vectors must have shape (2,) or (3,)")
            kwargs[field_name] = (ctypes.c_float * MAX_SPATIAL_DIM)(
                *(values + (0.0,) * (MAX_SPATIAL_DIM - len(values)))
            )
            kwargs.setdefault("spatial_dimension", len(values))
        super().__init__(*args, **kwargs)

    @property
    def relative_position(self) -> ctypes.Array[ctypes.c_float]:
        return self.relative_position_xy

    @property
    def relative_velocity(self) -> ctypes.Array[ctypes.c_float]:
        return self.relative_velocity_xy


class CRelativeRangeEKFFilter(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_float * STATE_DIM),
        ("P", ctypes.c_float * COV_DIM),
        ("active_relative_acceleration_xy", ctypes.c_float * CONTROL_DIM),
        ("filter_time", ctypes.c_float),
        ("ready", ctypes.c_uint8),
        ("has_last_predict", ctypes.c_uint8),
        ("has_last_update", ctypes.c_uint8),
        ("last_predict", ctypes.c_float),
        ("last_update", ctypes.c_float),
        ("cfg", CRelativeRangeEKFConfig),
    ]


_ABI_LAYOUTS = {
    "config": (
        CRelativeRangeEKFConfig,
        (
            "process_accel_std",
            "measurement_range_std",
            "measurement_relative_altitude_std",
            "initial_position_std",
            "initial_velocity_std",
            "min_range_for_update",
            "spatial_dimension",
        ),
        "MurmurRelativeRangeEKF_ConfigFieldOffset",
    ),
    "estimate": (
        CRelativeRangeEKFEstimate,
        (
            "relative_position_xy",
            "relative_velocity_xy",
            "estimated_distance",
            "spatial_dimension",
        ),
        "MurmurRelativeRangeEKF_EstimateFieldOffset",
    ),
    "filter": (
        CRelativeRangeEKFFilter,
        (
            "x",
            "P",
            "active_relative_acceleration_xy",
            "filter_time",
            "ready",
            "has_last_predict",
            "has_last_update",
            "last_predict",
            "last_update",
            "cfg",
        ),
        "MurmurRelativeRangeEKF_FilterFieldOffset",
    ),
}


def native_library_filename() -> str:
    if sys.platform == "win32":
        return "relative_range_ekf.dll"
    if sys.platform.startswith("linux"):
        return "librelative_range_ekf.so"
    raise RuntimeError(
        f"Unsupported native EKF platform: {sys.platform}. "
        "Supported platforms are Windows with MinGW-w64 GCC and Linux with GCC; "
        "macOS is not supported."
    )


def default_native_library_path() -> Path:
    override = os.environ.get("MURMUR_RELATIVE_RANGE_EKF_LIBRARY")
    if override:
        return Path(override).expanduser().resolve()
    return Path(__file__).resolve().parent / "build" / native_library_filename()


def _missing_library_message(path: Path) -> str:
    return (
        f"Native relative-range EKF library was not found at '{path}'. "
        "Install MinGW-w64 GCC on Windows or GCC on Linux, then build it with: "
        "python scripts/build_relative_range_ekf.py"
    )


def _configure_library(library: ctypes.CDLL) -> None:
    float_pointer = ctypes.POINTER(ctypes.c_float)
    config_pointer = ctypes.POINTER(CRelativeRangeEKFConfig)
    filter_pointer = ctypes.POINTER(CRelativeRangeEKFFilter)
    estimate_pointer = ctypes.POINTER(CRelativeRangeEKFEstimate)

    library.MurmurRelativeRangeEKF_ABIVersion.argtypes = []
    library.MurmurRelativeRangeEKF_ABIVersion.restype = ctypes.c_uint32
    library.MurmurRelativeRangeEKF_SizeOfConfig.argtypes = []
    library.MurmurRelativeRangeEKF_SizeOfConfig.restype = ctypes.c_size_t
    library.MurmurRelativeRangeEKF_SizeOfEstimate.argtypes = []
    library.MurmurRelativeRangeEKF_SizeOfEstimate.restype = ctypes.c_size_t
    library.MurmurRelativeRangeEKF_SizeOfFilter.argtypes = []
    library.MurmurRelativeRangeEKF_SizeOfFilter.restype = ctypes.c_size_t

    library.RelativeRangeEKF_Init.argtypes = [
        filter_pointer,
        float_pointer,
        float_pointer,
        config_pointer,
    ]
    library.RelativeRangeEKF_Init.restype = ctypes.c_int
    library.RelativeRangeEKF_PredictTo.argtypes = [filter_pointer, ctypes.c_float]
    library.RelativeRangeEKF_PredictTo.restype = ctypes.c_int
    library.RelativeRangeEKF_Predict.argtypes = [
        filter_pointer,
        ctypes.c_float,
        float_pointer,
    ]
    library.RelativeRangeEKF_Predict.restype = ctypes.c_int
    library.RelativeRangeEKF_Update.argtypes = [
        filter_pointer,
        ctypes.c_float,
        ctypes.c_uint8,
        ctypes.c_float,
    ]
    library.RelativeRangeEKF_Update.restype = ctypes.c_int
    library.RelativeRangeEKF_UpdateRelativeAltitude.argtypes = [
        filter_pointer,
        ctypes.c_float,
        ctypes.c_uint8,
        ctypes.c_float,
    ]
    library.RelativeRangeEKF_UpdateRelativeAltitude.restype = ctypes.c_int
    library.RelativeRangeEKF_Step.argtypes = [
        filter_pointer,
        ctypes.c_float,
        float_pointer,
        ctypes.c_float,
    ]
    library.RelativeRangeEKF_Step.restype = ctypes.c_int
    library.RelativeRangeEKF_GetEstimate.argtypes = [filter_pointer, estimate_pointer]
    library.RelativeRangeEKF_GetEstimate.restype = ctypes.c_int


def _validate_abi(library: ctypes.CDLL, path: Path) -> None:
    version = int(library.MurmurRelativeRangeEKF_ABIVersion())
    if version != ABI_VERSION:
        raise RuntimeError(
            f"Native relative-range EKF ABI mismatch for '{path}': "
            f"version={version}; expected version={ABI_VERSION}. "
            "Rebuild with: python scripts/build_relative_range_ekf.py"
        )

    expected_sizes = {
        "config": ctypes.sizeof(CRelativeRangeEKFConfig),
        "estimate": ctypes.sizeof(CRelativeRangeEKFEstimate),
        "filter": ctypes.sizeof(CRelativeRangeEKFFilter),
    }
    actual_sizes = {
        "config": int(library.MurmurRelativeRangeEKF_SizeOfConfig()),
        "estimate": int(library.MurmurRelativeRangeEKF_SizeOfEstimate()),
        "filter": int(library.MurmurRelativeRangeEKF_SizeOfFilter()),
    }
    actual_offsets: dict[str, dict[str, int]] = {}
    expected_offsets: dict[str, dict[str, int]] = {}
    try:
        for layout_name, (structure, field_names, function_name) in _ABI_LAYOUTS.items():
            offset_function = getattr(library, function_name)
            offset_function.argtypes = [ctypes.c_uint32]
            offset_function.restype = ctypes.c_size_t
            expected_offsets[layout_name] = {
                field_name: int(getattr(structure, field_name).offset)
                for field_name in field_names
            }
            actual_offsets[layout_name] = {
                field_name: int(offset_function(field_index))
                for field_index, field_name in enumerate(field_names)
            }
    except AttributeError as exc:
        raise RuntimeError(
            f"Native relative-range EKF ABI mismatch for '{path}': "
            f"version={version} is missing layout symbol '{exc.name}'. "
            "Rebuild with: python scripts/build_relative_range_ekf.py"
        ) from exc

    if actual_sizes != expected_sizes or actual_offsets != expected_offsets:
        raise RuntimeError(
            f"Native relative-range EKF ABI mismatch for '{path}': "
            f"version={version}, sizes={actual_sizes}, offsets={actual_offsets}; "
            f"expected version={ABI_VERSION}, sizes={expected_sizes}, "
            f"offsets={expected_offsets}. "
            "Rebuild with: python scripts/build_relative_range_ekf.py"
        )


@lru_cache(maxsize=None)
def load_native_library(path: str | os.PathLike[str] | None = None) -> ctypes.CDLL:
    resolved_path = (
        default_native_library_path()
        if path is None
        else Path(path).expanduser().resolve()
    )
    if not resolved_path.is_file():
        raise RuntimeError(_missing_library_message(resolved_path))
    try:
        library = ctypes.CDLL(str(resolved_path))
    except OSError as exc:
        raise RuntimeError(
            f"Unable to load native relative-range EKF library '{resolved_path}': {exc}"
        ) from exc
    _configure_library(library)
    _validate_abi(library, resolved_path)
    return library
