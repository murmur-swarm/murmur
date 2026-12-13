"""Low-level ``ctypes`` binding for firmware relative-pair guidance."""

from __future__ import annotations

import ctypes
import os
from functools import lru_cache
from typing import Mapping, Sequence

from .relative_range_ekf_native import (
    CRelativeRangeEKFEstimate,
    CRelativeRangeEKFFilter,
    load_native_library,
)


ABI_VERSION = 4
MOTION_DIM = 3

STATUS_OK = 0
STATUS_INVALID_ARGUMENT = 1
STATUS_INVALID_PAIR_DATA = 2
STATUS_UNUSABLE_DIRECTION = 3
STATUS_NOT_READY = 4

MEASUREMENT_ACCELERATION = 0x01
MEASUREMENT_RANGE = 0x02
MEASUREMENT_BAROMETER = 0x04
MEASUREMENT_ALL = MEASUREMENT_ACCELERATION | MEASUREMENT_RANGE
MEASUREMENT_ALL_3D = MEASUREMENT_ALL | MEASUREMENT_BAROMETER


class CRelativePairGuidancePairInput(ctypes.Structure):
    _fields_ = [
        ("active", ctypes.c_uint8),
        ("direction_sign", ctypes.c_int8),
        ("desired_distance", ctypes.c_float),
        ("desired_relative_altitude", ctypes.c_float),
        ("weight", ctypes.c_float),
        ("estimate", CRelativeRangeEKFEstimate),
    ]


class CRelativePairGuidanceRuntime(ctypes.Structure):
    _fields_ = [
        ("peer_count", ctypes.c_uint16),
        ("spatial_dimension", ctypes.c_uint8),
        ("peers", ctypes.POINTER(CRelativePairGuidancePairInput)),
        ("acceleration_ready", ctypes.POINTER(ctypes.c_uint8)),
        ("range_ready", ctypes.POINTER(ctypes.c_uint8)),
        ("barometer_ready", ctypes.POINTER(ctypes.c_uint8)),
    ]


def _configure_library(library: ctypes.CDLL) -> None:
    float_pointer = ctypes.POINTER(ctypes.c_float)
    pair_pointer = ctypes.POINTER(CRelativePairGuidancePairInput)
    runtime_pointer = ctypes.POINTER(CRelativePairGuidanceRuntime)
    byte_pointer = ctypes.POINTER(ctypes.c_uint8)
    estimate_pointer = ctypes.POINTER(CRelativeRangeEKFEstimate)
    filter_pointer = ctypes.POINTER(CRelativeRangeEKFFilter)

    library.MurmurRelativePairGuidance_ABIVersion.argtypes = []
    library.MurmurRelativePairGuidance_ABIVersion.restype = ctypes.c_uint32
    library.MurmurRelativePairGuidance_SizeOfPairInput.argtypes = []
    library.MurmurRelativePairGuidance_SizeOfPairInput.restype = ctypes.c_size_t
    library.MurmurRelativePairGuidance_SizeOfRuntime.argtypes = []
    library.MurmurRelativePairGuidance_SizeOfRuntime.restype = ctypes.c_size_t

    library.RelativePairGuidance_Compute.argtypes = [
        pair_pointer,
        ctypes.c_uint16,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
        float_pointer,
        float_pointer,
    ]
    library.RelativePairGuidance_Compute.restype = ctypes.c_int
    library.RelativePairGuidanceRuntime_Init.argtypes = [
        runtime_pointer,
        pair_pointer,
        byte_pointer,
        byte_pointer,
        byte_pointer,
        ctypes.c_uint8,
        ctypes.c_uint16,
    ]
    library.RelativePairGuidanceRuntime_Init.restype = ctypes.c_int
    library.RelativePairGuidanceRuntime_ConfigurePeer.argtypes = [
        runtime_pointer,
        ctypes.c_uint16,
        ctypes.c_int8,
        ctypes.c_float,
        ctypes.c_float,
    ]
    library.RelativePairGuidanceRuntime_ConfigurePeer.restype = ctypes.c_int
    library.RelativePairGuidanceRuntime_SetDesiredDistance.argtypes = [
        runtime_pointer,
        ctypes.c_uint16,
        ctypes.c_float,
    ]
    library.RelativePairGuidanceRuntime_SetDesiredDistance.restype = ctypes.c_int
    library.RelativePairGuidanceRuntime_SetDesiredRelativeAltitude.argtypes = [
        runtime_pointer,
        ctypes.c_uint16,
        ctypes.c_float,
    ]
    library.RelativePairGuidanceRuntime_SetDesiredRelativeAltitude.restype = (
        ctypes.c_int
    )
    library.RelativePairGuidanceRuntime_SetPeerWeight.argtypes = [
        runtime_pointer,
        ctypes.c_uint16,
        ctypes.c_float,
    ]
    library.RelativePairGuidanceRuntime_SetPeerWeight.restype = ctypes.c_int
    library.RelativePairGuidanceRuntime_SetPeerActive.argtypes = [
        runtime_pointer,
        ctypes.c_uint16,
        ctypes.c_uint8,
    ]
    library.RelativePairGuidanceRuntime_SetPeerActive.restype = ctypes.c_int
    library.RelativePairGuidanceRuntime_PublishEstimate.argtypes = [
        runtime_pointer,
        ctypes.c_uint16,
        estimate_pointer,
        ctypes.c_uint8,
    ]
    library.RelativePairGuidanceRuntime_PublishEstimate.restype = ctypes.c_int
    library.MurmurRelativePairGuidanceRuntime_PublishFilterEstimate.argtypes = [
        runtime_pointer,
        ctypes.c_uint16,
        filter_pointer,
        ctypes.c_uint8,
    ]
    library.MurmurRelativePairGuidanceRuntime_PublishFilterEstimate.restype = (
        ctypes.c_int
    )
    library.RelativePairGuidanceRuntime_ClearPeerReadiness.argtypes = [
        runtime_pointer,
        ctypes.c_uint16,
        ctypes.c_uint8,
    ]
    library.RelativePairGuidanceRuntime_ClearPeerReadiness.restype = ctypes.c_int
    library.RelativePairGuidanceRuntime_ClearAllReadiness.argtypes = [runtime_pointer]
    library.RelativePairGuidanceRuntime_ClearAllReadiness.restype = ctypes.c_int
    library.RelativePairGuidanceRuntime_IsReady.argtypes = [runtime_pointer]
    library.RelativePairGuidanceRuntime_IsReady.restype = ctypes.c_uint8
    library.RelativePairGuidanceRuntime_Compute.argtypes = [
        runtime_pointer,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
        float_pointer,
        float_pointer,
    ]
    library.RelativePairGuidanceRuntime_Compute.restype = ctypes.c_int


def _validate_abi(library: ctypes.CDLL) -> None:
    version = int(library.MurmurRelativePairGuidance_ABIVersion())
    expected_sizes = {
        "pair_input": ctypes.sizeof(CRelativePairGuidancePairInput),
        "runtime": ctypes.sizeof(CRelativePairGuidanceRuntime),
    }
    actual_sizes = {
        "pair_input": int(library.MurmurRelativePairGuidance_SizeOfPairInput()),
        "runtime": int(library.MurmurRelativePairGuidance_SizeOfRuntime()),
    }
    if version != ABI_VERSION or actual_sizes != expected_sizes:
        path = os.environ.get("MURMUR_RELATIVE_RANGE_EKF_LIBRARY", "native library")
        raise RuntimeError(
            f"Native relative-pair guidance ABI mismatch for '{path}': "
            f"version={version}, sizes={actual_sizes}; "
            f"expected version={ABI_VERSION}, sizes={expected_sizes}. "
            "Rebuild with: python scripts/build_relative_range_ekf.py"
        )


@lru_cache(maxsize=None)
def load_guidance_library(
    path: str | os.PathLike[str] | None = None,
) -> ctypes.CDLL:
    library = load_native_library(path)
    try:
        _configure_library(library)
    except AttributeError as exc:
        resolved_path = os.environ.get(
            "MURMUR_RELATIVE_RANGE_EKF_LIBRARY",
            "native library",
        )
        raise RuntimeError(
            f"Native relative-pair guidance ABI mismatch for '{resolved_path}': "
            f"missing symbol '{exc.name}'. Rebuild with: "
            "python scripts/build_relative_range_ekf.py"
        ) from exc
    _validate_abi(library)
    return library


class NativeRelativePairGuidanceRuntime:
    """Own one persistent C guidance runtime and its caller-allocated buffers."""

    def __init__(
        self,
        *,
        local_point_index: int,
        point_count: int,
        spatial_dimension: int = 2,
        library: ctypes.CDLL | None = None,
    ) -> None:
        self.local_point_index = int(local_point_index)
        self.point_count = int(point_count)
        self.spatial_dimension = int(spatial_dimension)
        if self.point_count < 2:
            raise ValueError("native guidance runtime requires at least two points")
        if not 0 <= self.local_point_index < self.point_count:
            raise ValueError("local_point_index must reference an existing point")
        if self.spatial_dimension not in (2, 3):
            raise ValueError("spatial_dimension must be 2 or 3")

        self.library = load_guidance_library() if library is None else library
        self.peer_indices = tuple(
            index
            for index in range(self.point_count)
            if index != self.local_point_index
        )
        self.pair_keys = tuple(
            (
                min(self.local_point_index, peer_index),
                max(self.local_point_index, peer_index),
            )
            for peer_index in self.peer_indices
        )
        self._slot_by_pair = {
            pair_key: slot for slot, pair_key in enumerate(self.pair_keys)
        }
        peer_count = len(self.peer_indices)
        self._peers = (CRelativePairGuidancePairInput * peer_count)()
        self._acceleration_ready = (ctypes.c_uint8 * peer_count)()
        self._range_ready = (ctypes.c_uint8 * peer_count)()
        self._barometer_ready = (ctypes.c_uint8 * peer_count)()
        self._runtime = CRelativePairGuidanceRuntime()
        self._desired_distances_by_slot: list[float | None] = [None] * peer_count
        self._desired_relative_altitudes_by_slot: list[float | None] = [
            None
        ] * peer_count
        self._weights_by_slot: list[float | None] = [None] * peer_count
        self._active_by_slot: list[bool | None] = [None] * peer_count

        status = int(
            self.library.RelativePairGuidanceRuntime_Init(
                ctypes.byref(self._runtime),
                self._peers,
                self._acceleration_ready,
                self._range_ready,
                self._barometer_ready,
                self.spatial_dimension,
                peer_count,
            )
        )
        self._raise_for_status(status, operation="initialize")

    def configure_desired_distances(
        self,
        desired_distances: Sequence[float],
    ) -> None:
        self.configure_targets(desired_distances)

    def configure_targets(
        self,
        desired_distances: Sequence[float],
        desired_relative_altitudes: Sequence[float] | None = None,
    ) -> None:
        if len(desired_distances) != self.point_count:
            raise ValueError("desired_distances must contain one entry per point")
        if (
            desired_relative_altitudes is not None
            and len(desired_relative_altitudes) != self.point_count
        ):
            raise ValueError(
                "desired_relative_altitudes must contain one entry per point"
            )
        for slot, peer_index in enumerate(self.peer_indices):
            desired_distance = float(desired_distances[peer_index])
            previous_distance = self._desired_distances_by_slot[slot]
            direction_sign = (
                1 if self.local_point_index < peer_index else -1
            )
            previous_altitude = self._desired_relative_altitudes_by_slot[slot]
            if desired_relative_altitudes is None:
                desired_relative_altitude = (
                    0.0
                    if previous_altitude is None
                    else previous_altitude
                )
            elif self.spatial_dimension == 2:
                desired_relative_altitude = 0.0
            else:
                desired_relative_altitude = direction_sign * float(
                    desired_relative_altitudes[peer_index]
                )
            if (
                previous_distance == desired_distance
                and previous_altitude == desired_relative_altitude
            ):
                continue
            if previous_distance is None:
                status = int(
                    self.library.RelativePairGuidanceRuntime_ConfigurePeer(
                        ctypes.byref(self._runtime),
                        slot,
                        direction_sign,
                        desired_distance,
                        desired_relative_altitude,
                    )
                )
                operation = "configure peer"
            else:
                if previous_distance != desired_distance:
                    status = int(
                        self.library.RelativePairGuidanceRuntime_SetDesiredDistance(
                            ctypes.byref(self._runtime),
                            slot,
                            desired_distance,
                        )
                    )
                    self._raise_for_status(
                        status,
                        operation="set desired distance",
                    )
                if previous_altitude != desired_relative_altitude:
                    status = int(
                        self.library.RelativePairGuidanceRuntime_SetDesiredRelativeAltitude(
                            ctypes.byref(self._runtime),
                            slot,
                            desired_relative_altitude,
                        )
                    )
                    self._raise_for_status(
                        status,
                        operation="set desired relative altitude",
                    )
                operation = None
            if operation is not None:
                self._raise_for_status(status, operation=operation)
            self._desired_distances_by_slot[slot] = desired_distance
            self._desired_relative_altitudes_by_slot[slot] = (
                desired_relative_altitude
            )
            if previous_distance is None:
                self._weights_by_slot[slot] = 1.0

    def set_pair_weights(
        self,
        pair_weights: Mapping[tuple[int, int], float] | None,
    ) -> None:
        """Set peer contribution weights, defaulting unspecified pairs to one."""
        for slot, pair_key in enumerate(self.pair_keys):
            weight = (
                1.0
                if pair_weights is None
                else float(pair_weights.get(pair_key, 1.0))
            )
            if self._weights_by_slot[slot] == weight:
                continue
            status = int(
                self.library.RelativePairGuidanceRuntime_SetPeerWeight(
                    ctypes.byref(self._runtime),
                    slot,
                    weight,
                )
            )
            self._raise_for_status(status, operation="set peer weight")
            self._weights_by_slot[slot] = weight

    def set_communication_enabled(
        self,
        communication_enabled: Sequence[bool],
    ) -> None:
        if len(communication_enabled) != self.point_count:
            raise ValueError(
                "communication_enabled must contain one entry per point"
            )
        local_active = bool(communication_enabled[self.local_point_index])
        for slot, peer_index in enumerate(self.peer_indices):
            active = local_active and bool(communication_enabled[peer_index])
            if self._active_by_slot[slot] is active:
                continue
            status = int(
                self.library.RelativePairGuidanceRuntime_SetPeerActive(
                    ctypes.byref(self._runtime),
                    slot,
                    int(active),
                )
            )
            self._raise_for_status(status, operation="set peer active")
            self._active_by_slot[slot] = active

    def publish_estimate(
        self,
        pair_key: tuple[int, int],
        estimate: object,
        *,
        measurement_flags: int,
    ) -> None:
        slot = self._slot_for_pair(pair_key)
        estimate_c = self._to_c_estimate(estimate)
        status = int(
            self.library.RelativePairGuidanceRuntime_PublishEstimate(
                ctypes.byref(self._runtime),
                slot,
                ctypes.byref(estimate_c),
                int(measurement_flags),
            )
        )
        self._raise_for_status(status, operation="publish estimate")

    def publish_filter_estimate(
        self,
        pair_key: tuple[int, int],
        native_filter: CRelativeRangeEKFFilter,
        *,
        measurement_flags: int,
    ) -> None:
        """Publish an EKF-owned estimate without materializing it in Python."""
        slot = self._slot_for_pair(pair_key)
        status = int(
            self.library.MurmurRelativePairGuidanceRuntime_PublishFilterEstimate(
                ctypes.byref(self._runtime),
                slot,
                ctypes.byref(native_filter),
                int(measurement_flags),
            )
        )
        self._raise_for_status(status, operation="publish filter estimate")

    def is_ready(self) -> bool:
        return bool(
            self.library.RelativePairGuidanceRuntime_IsReady(
                ctypes.byref(self._runtime)
            )
        )

    def clear_peer_readiness(
        self,
        pair_key: tuple[int, int],
        *,
        measurement_flags: int,
    ) -> None:
        """Clear selected readiness bits for one canonical pair."""
        slot = self._slot_for_pair(pair_key)
        status = int(
            self.library.RelativePairGuidanceRuntime_ClearPeerReadiness(
                ctypes.byref(self._runtime),
                slot,
                int(measurement_flags),
            )
        )
        self._raise_for_status(status, operation="clear peer readiness")

    def clear_all_readiness(self) -> None:
        """Clear acceleration and range readiness for every peer."""
        status = int(
            self.library.RelativePairGuidanceRuntime_ClearAllReadiness(
                ctypes.byref(self._runtime)
            )
        )
        self._raise_for_status(status, operation="clear all readiness")

    def compute(
        self,
        *,
        control_dt: float,
        speed_coef: float,
        relative_altitude_weight: float = 1.0,
        current_velocity: Sequence[float],
    ) -> tuple[float, float, float]:
        if len(current_velocity) != MOTION_DIM:
            raise ValueError(
                "current_velocity must be a three-dimensional motion vector"
            )
        current_velocity_c = (ctypes.c_float * MOTION_DIM)(
            *map(float, current_velocity)
        )
        desired_acceleration_c = (ctypes.c_float * MOTION_DIM)()
        status = int(
            self.library.RelativePairGuidanceRuntime_Compute(
                ctypes.byref(self._runtime),
                float(control_dt),
                float(speed_coef),
                float(relative_altitude_weight),
                current_velocity_c,
                desired_acceleration_c,
            )
        )
        self._raise_for_status(status, operation="compute")
        return tuple(float(value) for value in desired_acceleration_c)

    def readiness_snapshot(
        self,
    ) -> dict[tuple[int, int], tuple[bool, ...]]:
        snapshot: dict[tuple[int, int], tuple[bool, ...]] = {}
        for slot, pair_key in enumerate(self.pair_keys):
            acceleration_ready = bool(self._acceleration_ready[slot])
            range_ready = bool(self._range_ready[slot])
            barometer_ready = bool(self._barometer_ready[slot])
            combined_ready = acceleration_ready and range_ready and (
                self.spatial_dimension == 2 or barometer_ready
            )
            snapshot[pair_key] = (
                (acceleration_ready, range_ready, combined_ready)
                if self.spatial_dimension == 2
                else (
                    acceleration_ready,
                    range_ready,
                    barometer_ready,
                    combined_ready,
                )
            )
        return snapshot

    def active_pair_estimates(
        self,
    ) -> tuple[tuple[int, CRelativeRangeEKFEstimate], ...]:
        return tuple(
            (
                int(self._peers[slot].direction_sign),
                self._peers[slot].estimate,
            )
            for slot in range(len(self.peer_indices))
            if self._peers[slot].active
        )

    def _slot_for_pair(self, pair_key: tuple[int, int]) -> int:
        if not isinstance(pair_key, tuple) or len(pair_key) != 2:
            raise ValueError("pair_key must have shape (i, j)")
        canonical_pair = (
            min(int(pair_key[0]), int(pair_key[1])),
            max(int(pair_key[0]), int(pair_key[1])),
        )
        try:
            return self._slot_by_pair[canonical_pair]
        except KeyError as exc:
            raise ValueError(
                f"Pair {canonical_pair} is not relevant to point "
                f"{self.local_point_index}"
            ) from exc

    @staticmethod
    def _to_c_estimate(estimate: object) -> CRelativeRangeEKFEstimate:
        if isinstance(estimate, CRelativeRangeEKFEstimate):
            return estimate
        try:
            relative_position = tuple(estimate.relative_position)
            relative_velocity = tuple(estimate.relative_velocity)
            estimated_distance = float(estimate.estimated_distance)
        except (AttributeError, TypeError) as exc:
            raise ValueError(
                "estimate must provide relative position, velocity, and distance"
            ) from exc
        if len(relative_position) not in (2, 3) or len(relative_velocity) != len(relative_position):
            raise ValueError("estimate relative vectors must share shape (2,) or (3,)")
        return CRelativeRangeEKFEstimate(
            relative_position_xy=relative_position,
            relative_velocity_xy=relative_velocity,
            estimated_distance=estimated_distance,
            spatial_dimension=len(relative_position),
        )

    @staticmethod
    def _raise_for_status(status: int, *, operation: str) -> None:
        if status == STATUS_OK:
            return
        if status == STATUS_NOT_READY:
            raise RuntimeError("Native guidance runtime is not ready")
        if status == STATUS_UNUSABLE_DIRECTION:
            raise RuntimeError("Unable to compute a usable EKF guidance direction")
        if status == STATUS_INVALID_PAIR_DATA:
            raise RuntimeError(
                f"Native guidance runtime received unusable pair data during "
                f"{operation}"
            )
        if status == STATUS_INVALID_ARGUMENT:
            raise ValueError(
                f"Native guidance runtime received invalid input during "
                f"{operation}"
            )
        raise RuntimeError(
            f"Native guidance runtime failed during {operation} with status "
            f"{status}"
        )
