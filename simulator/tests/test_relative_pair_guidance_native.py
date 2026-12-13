from __future__ import annotations

import ctypes
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

import simulator.native.relative_pair_guidance_native as guidance_native

from simulator.control import (
    LocalPairGuidanceInput,
    RelativePairController,
    calculate_relative_pair_acceleration,
)
from simulator.config import (
    ControlAlgorithm,
    EkfBackend,
    EkfInitializationMode,
    GuidanceBackend,
    GuidanceRuntimeBackend,
    SimulationConfig,
    SpatialDimension,
)
from simulator.core.geometry import distance_matrix
from simulator.estimation import RelativeRangeEKF
from simulator.native.relative_pair_guidance_native import (
    CRelativePairGuidancePairInput,
    CRelativePairGuidanceRuntime,
    MEASUREMENT_ACCELERATION,
    MEASUREMENT_ALL,
    MEASUREMENT_BAROMETER,
    MEASUREMENT_RANGE,
    STATUS_INVALID_ARGUMENT,
    STATUS_INVALID_PAIR_DATA,
    STATUS_OK,
    STATUS_UNUSABLE_DIRECTION,
    NativeRelativePairGuidanceRuntime,
    load_guidance_library,
)
from simulator.native.relative_range_ekf_native import (
    CRelativeRangeEKFEstimate,
    load_native_library,
    native_library_filename,
)
from simulator.core.setup import (
    SimulationInputs,
    StructureTargets,
    resolve_scenario_adapter,
)
from simulator.core.simulation_runner import SimulationRunner




@pytest.fixture(scope="module", autouse=True)
def native_guidance_library(tmp_path_factory: pytest.TempPathFactory):
    output_dir = tmp_path_factory.mktemp("relative_pair_guidance_native")
    repo_root = Path(__file__).resolve().parents[2]
    completed = subprocess.run(
        [
            sys.executable,
            str(repo_root / "scripts" / "build_relative_range_ekf.py"),
            "--output-dir",
            str(output_dir),
        ],
        cwd=repo_root,
        capture_output=True,
        text=True,
    )
    if completed.returncode != 0:
        pytest.skip(f"native guidance build unavailable: {completed.stderr.strip()}")

    previous = os.environ.get("MURMUR_RELATIVE_RANGE_EKF_LIBRARY")
    os.environ["MURMUR_RELATIVE_RANGE_EKF_LIBRARY"] = str(
        output_dir / native_library_filename()
    )
    load_native_library.cache_clear()
    load_guidance_library.cache_clear()
    yield
    load_guidance_library.cache_clear()
    load_native_library.cache_clear()
    if previous is None:
        os.environ.pop("MURMUR_RELATIVE_RANGE_EKF_LIBRARY", None)
    else:
        os.environ["MURMUR_RELATIVE_RANGE_EKF_LIBRARY"] = previous


def _estimate(
    relative_position: tuple[float, ...],
) -> CRelativeRangeEKFEstimate:
    position = np.asarray(relative_position, dtype=float)
    return CRelativeRangeEKFEstimate(
        relative_position_xy=tuple(position),
        relative_velocity_xy=tuple(np.zeros_like(position)),
        estimated_distance=float(np.linalg.norm(position)),
    )


def _pair(
    position_xy: tuple[float, ...],
    desired_distance: float,
    *,
    desired_relative_altitude: float = 0.0,
    active: bool = True,
    direction_sign: int = 1,
    weight: float = 1.0,
) -> CRelativePairGuidancePairInput:
    return CRelativePairGuidancePairInput(
        active=active,
        direction_sign=direction_sign,
        desired_distance=desired_distance,
        desired_relative_altitude=desired_relative_altitude,
        weight=weight,
        estimate=_estimate(position_xy),
    )


def _compute_native(
    pairs: list[CRelativePairGuidancePairInput],
    *,
    velocity: tuple[float, float, float] = (0.0, 0.0, 0.0),
    dt: float = 0.5,
    speed_coef: float = 0.25,
    relative_altitude_weight: float = 1.0,
) -> tuple[int, np.ndarray]:
    library = load_guidance_library()
    pair_array = (
        (CRelativePairGuidancePairInput * len(pairs))(*pairs)
        if pairs
        else None
    )
    current_velocity = (ctypes.c_float * 3)(*velocity)
    desired_acceleration = (ctypes.c_float * 3)()
    status = library.RelativePairGuidance_Compute(
        pair_array,
        len(pairs),
        dt,
        speed_coef,
        relative_altitude_weight,
        current_velocity,
        desired_acceleration,
    )
    return int(status), np.asarray(desired_acceleration, dtype=float)


def _ready_filter(position_xy: tuple[float, float]) -> RelativeRangeEKF:
    ekf = RelativeRangeEKF(
        initial_relative_position_xy=np.asarray(position_xy, dtype=float)
    )
    ekf.ready = True
    return ekf


def _ready_filter_3d(
    relative_position: tuple[float, float, float],
) -> RelativeRangeEKF:
    ekf = RelativeRangeEKF(
        initial_relative_position=np.asarray(relative_position, dtype=float),
        spatial_dimension=3,
    )
    ekf.ready = True
    return ekf


def _configure_runtime_extension_api(library: ctypes.CDLL) -> None:
    runtime_pointer = ctypes.POINTER(CRelativePairGuidanceRuntime)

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
    library.RelativePairGuidanceRuntime_ClearPeerReadiness.argtypes = [
        runtime_pointer,
        ctypes.c_uint16,
        ctypes.c_uint8,
    ]
    library.RelativePairGuidanceRuntime_ClearPeerReadiness.restype = ctypes.c_int
    library.RelativePairGuidanceRuntime_ClearAllReadiness.argtypes = [
        runtime_pointer
    ]
    library.RelativePairGuidanceRuntime_ClearAllReadiness.restype = ctypes.c_int


def test_guidance_loader_reports_missing_abi_symbol(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    guidance_native.load_guidance_library.cache_clear()
    monkeypatch.setattr(
        guidance_native,
        "load_native_library",
        lambda _path=None: object(),
    )

    with pytest.raises(RuntimeError, match="ABI mismatch.*missing symbol.*Rebuild"):
        guidance_native.load_guidance_library()

    guidance_native.load_guidance_library.cache_clear()


def test_guidance_abi_v4_layout_matches_native_library() -> None:
    library = load_guidance_library()

    assert guidance_native.ABI_VERSION == 4
    assert int(library.MurmurRelativePairGuidance_ABIVersion()) == 4
    assert int(library.MurmurRelativePairGuidance_SizeOfPairInput()) == (
        ctypes.sizeof(CRelativePairGuidancePairInput)
    )
    assert int(library.MurmurRelativePairGuidance_SizeOfRuntime()) == (
        ctypes.sizeof(CRelativePairGuidanceRuntime)
    )


def test_native_core_matches_python_for_multiple_and_inactive_peers() -> None:
    filters = {
        (0, 1): _ready_filter((2.0, 0.0)),
        (0, 2): _ready_filter((0.0, 3.0)),
    }
    guidance_input = LocalPairGuidanceInput(
        point_index=0,
        dimension=3,
        speed_coef=0.25,
        current_velocity=np.asarray([0.1, -0.2, 0.3]),
        dt=0.5,
        desired_distances=np.asarray([0.0, 1.0, 1.0, 100.0]),
        ekf_filters=filters,
        ekf_ready_by_pair={(0, 1): True, (0, 2): True, (0, 3): False},
        communication_enabled=np.asarray([True, True, True, False]),
    )
    expected = RelativePairController().step(guidance_input)

    status, actual = _compute_native(
        [
            _pair((2.0, 0.0), 1.0),
            _pair((0.0, 3.0), 1.0),
            _pair((99.0, 99.0), 100.0, active=False),
        ],
        velocity=(0.1, -0.2, 0.3),
    )

    assert status == STATUS_OK
    # These arithmetic-parity fixtures are intentionally well-conditioned so
    # the tight tolerance remains useful for detecting backend regressions.
    np.testing.assert_allclose(actual, expected, rtol=2e-6, atol=2e-6)


def test_native_core_matches_weighted_python_guidance() -> None:
    pair_weights = {(0, 1): 1.0, (0, 2): 0.25}
    guidance_input = LocalPairGuidanceInput(
        point_index=0,
        dimension=3,
        speed_coef=0.25,
        current_velocity=np.asarray([0.1, -0.2, 0.3]),
        dt=0.5,
        desired_distances=np.asarray([0.0, 1.0, 1.0]),
        ekf_filters={
            (0, 1): _ready_filter((2.0, 0.0)),
            (0, 2): _ready_filter((0.0, 2.0)),
        },
        ekf_ready_by_pair={(0, 1): True, (0, 2): True},
        pair_weights=pair_weights,
    )
    expected = RelativePairController().step(guidance_input)

    status, actual = _compute_native(
        [
            _pair((2.0, 0.0), 1.0, weight=1.0),
            _pair((0.0, 2.0), 1.0, weight=0.25),
        ],
        velocity=(0.1, -0.2, 0.3),
    )

    assert status == STATUS_OK
    np.testing.assert_allclose(actual, expected, rtol=2e-6, atol=2e-6)


@pytest.mark.parametrize("point_index", [0, 1])
@pytest.mark.parametrize("relative_altitude_weight", [0.0, 0.75, 2.0])
def test_native_core_matches_oriented_3d_altitude_guidance(
    point_index: int,
    relative_altitude_weight: float,
) -> None:
    pair_key = (0, 1)
    desired_distances = (
        np.asarray([0.0, 1.5])
        if point_index == 0
        else np.asarray([1.5, 0.0])
    )
    desired_relative_altitudes = (
        np.asarray([0.0, 0.25])
        if point_index == 0
        else np.asarray([-0.25, 0.0])
    )

    def guidance_input() -> LocalPairGuidanceInput:
        return LocalPairGuidanceInput(
            point_index=point_index,
            dimension=3,
            spatial_dimension=3,
            speed_coef=0.25,
            current_velocity=np.asarray([0.1, -0.2, 0.3]),
            dt=0.5,
            desired_distances=desired_distances,
            desired_relative_altitudes=desired_relative_altitudes,
            relative_altitude_weight=relative_altitude_weight,
            ekf_filters={pair_key: _ready_filter_3d((np.sqrt(3.0), 0.0, 1.0))},
            ekf_ready_by_pair={pair_key: True},
            ekf_acceleration_ready_by_pair={pair_key: True},
            ekf_range_ready_by_pair={pair_key: True},
            ekf_barometer_ready_by_pair={pair_key: True},
            pair_weights={pair_key: 0.4},
        )

    expected = RelativePairController(
        backend=GuidanceBackend.PYTHON
    ).step(guidance_input())
    actual = RelativePairController(
        backend=GuidanceBackend.C
    ).step(guidance_input())

    np.testing.assert_allclose(actual, expected, rtol=2e-6, atol=2e-6)


@pytest.mark.parametrize("invalid_weight", [0.0, -0.1, 1.1, np.nan])
def test_native_core_rejects_invalid_pair_weight(invalid_weight: float) -> None:
    status, actual = _compute_native(
        [_pair((2.0, 0.0), 1.0, weight=invalid_weight)]
    )

    assert status == STATUS_INVALID_PAIR_DATA
    np.testing.assert_array_equal(actual, np.zeros(3))


@pytest.mark.parametrize("invalid_weight", [-0.1, np.nan, np.inf])
def test_native_core_rejects_invalid_altitude_weight(
    invalid_weight: float,
) -> None:
    status, actual = _compute_native(
        [_pair((2.0, 0.0), 1.0)],
        relative_altitude_weight=invalid_weight,
    )

    assert status == STATUS_INVALID_ARGUMENT
    np.testing.assert_array_equal(actual, np.zeros(3))


@pytest.mark.parametrize("invalid_altitude", [np.nan, np.inf, -np.inf])
def test_native_core_rejects_nonfinite_altitude_target(
    invalid_altitude: float,
) -> None:
    status, actual = _compute_native(
        [
            _pair(
                (np.sqrt(3.0), 0.0, 1.0),
                2.0,
                desired_relative_altitude=invalid_altitude,
            )
        ]
    )

    assert status == STATUS_INVALID_PAIR_DATA
    np.testing.assert_array_equal(actual, np.zeros(3))


def test_native_core_matches_python_for_reverse_canonical_orientation() -> None:
    pair_filter = _ready_filter((2.0, 0.0))
    expected = RelativePairController().step(
        LocalPairGuidanceInput(
            point_index=1,
            dimension=3,
            speed_coef=0.25,
            current_velocity=np.zeros(3),
            dt=0.5,
            desired_distances=np.asarray([1.0, 0.0]),
            ekf_filters={(0, 1): pair_filter},
            ekf_ready_by_pair={(0, 1): True},
        )
    )

    status, actual = _compute_native(
        [_pair((2.0, 0.0), 1.0, direction_sign=-1)]
    )

    assert status == STATUS_OK
    np.testing.assert_allclose(actual, expected, rtol=2e-6, atol=2e-6)


def test_controller_facade_selects_native_backend_and_consumes_readiness() -> None:
    python_filter = _ready_filter((2.0, 0.0))
    native_filter = _ready_filter((2.0, 0.0))
    python_input = LocalPairGuidanceInput(
        point_index=0,
        dimension=3,
        speed_coef=0.25,
        current_velocity=np.asarray([0.1, 0.0, 0.0]),
        dt=0.5,
        desired_distances=np.asarray([0.0, 1.0]),
        ekf_filters={(0, 1): python_filter},
        ekf_ready_by_pair={(0, 1): True},
        pair_weights={(0, 1): 0.25},
    )
    native_input = LocalPairGuidanceInput(
        point_index=0,
        dimension=3,
        speed_coef=0.25,
        current_velocity=np.asarray([0.1, 0.0, 0.0]),
        dt=0.5,
        desired_distances=np.asarray([0.0, 1.0]),
        ekf_filters={(0, 1): native_filter},
        ekf_ready_by_pair={(0, 1): True},
        ekf_acceleration_ready_by_pair={(0, 1): True},
        ekf_range_ready_by_pair={(0, 1): True},
        pair_weights={(0, 1): 0.25},
    )

    expected = RelativePairController(backend=GuidanceBackend.PYTHON).step(
        python_input
    )
    actual = RelativePairController(backend=GuidanceBackend.C).step(native_input)

    np.testing.assert_allclose(actual, expected, rtol=2e-6, atol=2e-6)
    assert not native_input.ekf_ready_by_pair[(0, 1)]
    assert not native_input.ekf_acceleration_ready_by_pair[(0, 1)]
    assert not native_input.ekf_range_ready_by_pair[(0, 1)]


@pytest.mark.parametrize("backend", list(GuidanceBackend))
@pytest.mark.parametrize("invalid_value", [np.nan, np.inf, -np.inf])
@pytest.mark.parametrize("invalid_field", ["speed_coef", "desired_distance"])
def test_controller_backends_reject_non_finite_guidance_scalars_without_consuming_readiness(
    backend: GuidanceBackend,
    invalid_value: float,
    invalid_field: str,
) -> None:
    pair_filter = _ready_filter((2.0, 0.0))
    speed_coef = invalid_value if invalid_field == "speed_coef" else 0.25
    desired_distance = invalid_value if invalid_field == "desired_distance" else 1.0
    guidance_input = LocalPairGuidanceInput(
        point_index=0,
        dimension=3,
        speed_coef=speed_coef,
        current_velocity=np.zeros(3),
        dt=0.5,
        desired_distances=np.asarray([0.0, desired_distance]),
        ekf_filters={(0, 1): pair_filter},
        ekf_ready_by_pair={(0, 1): True},
        ekf_acceleration_ready_by_pair={(0, 1): True},
        ekf_range_ready_by_pair={(0, 1): True},
    )

    expected_message = (
        "speed_coef must be finite"
        if invalid_field == "speed_coef"
        else "desired distance for active pair \\(0, 1\\) must be finite"
    )
    with pytest.raises(ValueError, match=expected_message):
        RelativePairController(backend=backend).step(guidance_input)

    assert guidance_input.ekf_ready_by_pair[(0, 1)]
    assert guidance_input.ekf_acceleration_ready_by_pair[(0, 1)]
    assert guidance_input.ekf_range_ready_by_pair[(0, 1)]


@pytest.mark.parametrize("backend", list(GuidanceBackend))
@pytest.mark.parametrize("invalid_speed_coef", [np.nan, np.inf, -np.inf])
def test_controller_backends_validate_speed_coef_without_active_peers(
    backend: GuidanceBackend,
    invalid_speed_coef: float,
) -> None:
    guidance_input = LocalPairGuidanceInput(
        point_index=0,
        dimension=3,
        speed_coef=invalid_speed_coef,
        current_velocity=np.asarray([0.1, -0.2, 0.3]),
        dt=0.5,
        desired_distances=np.asarray([0.0, 1.0]),
        ekf_filters={},
        ekf_ready_by_pair={},
        communication_enabled=np.asarray([False, False]),
    )

    with pytest.raises(ValueError, match="speed_coef must be finite"):
        RelativePairController(backend=backend).step(guidance_input)


@pytest.mark.parametrize("backend", list(GuidanceBackend))
@pytest.mark.parametrize("invalid_weight", [-0.1, np.nan, np.inf])
def test_controller_backends_validate_altitude_weight_without_active_peers(
    backend: GuidanceBackend,
    invalid_weight: float,
) -> None:
    guidance_input = LocalPairGuidanceInput(
        point_index=0,
        dimension=3,
        spatial_dimension=3,
        speed_coef=0.25,
        current_velocity=np.asarray([0.1, -0.2, 0.3]),
        dt=0.5,
        desired_distances=np.asarray([0.0, 1.0]),
        relative_altitude_weight=invalid_weight,
        ekf_filters={},
        ekf_ready_by_pair={},
        communication_enabled=np.asarray([False, False]),
    )

    with pytest.raises(
        ValueError,
        match="relative_altitude_weight must be finite and >= 0",
    ):
        RelativePairController(backend=backend).step(guidance_input)


@pytest.mark.parametrize("invalid_speed_coef", [np.nan, np.inf, -np.inf])
def test_speed_helper_rejects_non_finite_speed_coef(
    invalid_speed_coef: float,
) -> None:
    guidance_input = LocalPairGuidanceInput(
        point_index=0,
        dimension=3,
        speed_coef=invalid_speed_coef,
        current_velocity=np.zeros(3),
        dt=0.5,
        desired_distances=np.asarray([0.0, 1.0]),
        ekf_filters={(0, 1): _ready_filter((2.0, 0.0))},
        ekf_ready_by_pair={(0, 1): True},
    )

    with pytest.raises(ValueError, match="speed_coef must be finite"):
        calculate_relative_pair_acceleration(guidance_input)


def test_native_core_requests_zero_velocity_without_active_peers() -> None:
    status, actual = _compute_native([], velocity=(2.0, -1.0, 0.5))

    assert status == STATUS_OK
    np.testing.assert_allclose(actual, np.asarray([-4.0, 2.0, -1.0]))


def test_native_core_stops_for_zero_guidance_error() -> None:
    status, actual = _compute_native([_pair((1.0, 0.0), 1.0)])

    assert status == STATUS_OK
    np.testing.assert_array_equal(actual, np.zeros(3))


def test_runtime_requires_both_measurements_and_consumes_only_on_success() -> None:
    library = load_guidance_library()
    pairs = (CRelativePairGuidancePairInput * 1)()
    acceleration_ready = (ctypes.c_uint8 * 1)()
    range_ready = (ctypes.c_uint8 * 1)()
    barometer_ready = (ctypes.c_uint8 * 1)()
    runtime = CRelativePairGuidanceRuntime()
    velocity = (ctypes.c_float * 3)(0.0, 0.0, 0.0)
    output = (ctypes.c_float * 3)()
    estimate = _estimate((2.0, 0.0))

    assert (
        library.RelativePairGuidanceRuntime_Init(
            ctypes.byref(runtime),
            pairs,
            acceleration_ready,
            range_ready,
            barometer_ready,
            2,
            1,
        )
        == STATUS_OK
    )
    assert (
        library.RelativePairGuidanceRuntime_ConfigurePeer(
            ctypes.byref(runtime), 0, 1, 1.0, 0.0
        )
        == STATUS_OK
    )
    assert (
        library.RelativePairGuidanceRuntime_SetPeerActive(
            ctypes.byref(runtime), 0, 1
        )
        == STATUS_OK
    )
    assert not library.RelativePairGuidanceRuntime_IsReady(ctypes.byref(runtime))

    assert (
        library.RelativePairGuidanceRuntime_PublishEstimate(
            ctypes.byref(runtime),
            0,
            ctypes.byref(estimate),
            MEASUREMENT_ACCELERATION,
        )
        == STATUS_OK
    )
    assert not library.RelativePairGuidanceRuntime_IsReady(ctypes.byref(runtime))
    assert (
        library.RelativePairGuidanceRuntime_PublishEstimate(
            ctypes.byref(runtime),
            0,
            ctypes.byref(estimate),
            MEASUREMENT_RANGE,
        )
        == STATUS_OK
    )
    assert library.RelativePairGuidanceRuntime_IsReady(ctypes.byref(runtime))

    assert (
        library.RelativePairGuidanceRuntime_Compute(
            ctypes.byref(runtime), 0.5, 0.25, 1.0, velocity, output
        )
        == STATUS_OK
    )
    assert not library.RelativePairGuidanceRuntime_IsReady(ctypes.byref(runtime))
    assert not acceleration_ready[0]
    assert not range_ready[0]

    assert (
        library.RelativePairGuidanceRuntime_PublishEstimate(
            ctypes.byref(runtime),
            0,
            ctypes.byref(_estimate((1.0, 0.0))),
            MEASUREMENT_ALL,
        )
        == STATUS_OK
    )
    assert (
        library.RelativePairGuidanceRuntime_Compute(
            ctypes.byref(runtime), 0.5, 0.25, 1.0, velocity, output
        )
        == STATUS_OK
    )
    assert not acceleration_ready[0]
    assert not range_ready[0]


def test_runtime_connectivity_transition_clears_stale_readiness() -> None:
    library = load_guidance_library()
    pairs = (CRelativePairGuidancePairInput * 1)()
    acceleration_ready = (ctypes.c_uint8 * 1)()
    range_ready = (ctypes.c_uint8 * 1)()
    barometer_ready = (ctypes.c_uint8 * 1)()
    runtime = CRelativePairGuidanceRuntime()
    estimate = _estimate((2.0, 0.0))
    library.RelativePairGuidanceRuntime_Init(
        ctypes.byref(runtime), pairs, acceleration_ready, range_ready,
        barometer_ready, 2, 1
    )
    library.RelativePairGuidanceRuntime_ConfigurePeer(
        ctypes.byref(runtime), 0, 1, 1.0, 0.0
    )
    library.RelativePairGuidanceRuntime_SetPeerActive(ctypes.byref(runtime), 0, 1)
    library.RelativePairGuidanceRuntime_PublishEstimate(
        ctypes.byref(runtime), 0, ctypes.byref(estimate), MEASUREMENT_ALL
    )

    library.RelativePairGuidanceRuntime_SetPeerActive(ctypes.byref(runtime), 0, 0)
    library.RelativePairGuidanceRuntime_SetPeerActive(ctypes.byref(runtime), 0, 1)

    assert not acceleration_ready[0]
    assert not range_ready[0]
    assert not library.RelativePairGuidanceRuntime_IsReady(ctypes.byref(runtime))


def test_runtime_selectively_clears_peer_readiness() -> None:
    library = load_guidance_library()
    _configure_runtime_extension_api(library)
    pairs = (CRelativePairGuidancePairInput * 2)()
    acceleration_ready = (ctypes.c_uint8 * 2)()
    range_ready = (ctypes.c_uint8 * 2)()
    barometer_ready = (ctypes.c_uint8 * 2)()
    runtime = CRelativePairGuidanceRuntime()
    estimate = _estimate((2.0, 0.0))
    library.RelativePairGuidanceRuntime_Init(
        ctypes.byref(runtime), pairs, acceleration_ready, range_ready,
        barometer_ready, 2, 2
    )
    for peer_index in range(2):
        library.RelativePairGuidanceRuntime_PublishEstimate(
            ctypes.byref(runtime),
            peer_index,
            ctypes.byref(estimate),
            MEASUREMENT_ALL,
        )

    assert (
        library.RelativePairGuidanceRuntime_ClearPeerReadiness(
            ctypes.byref(runtime), 0, MEASUREMENT_ACCELERATION
        )
        == STATUS_OK
    )
    assert list(acceleration_ready) == [0, 1]
    assert list(range_ready) == [1, 1]

    before = (list(acceleration_ready), list(range_ready))
    for peer_index, flags in ((0, 0), (0, 0x08), (2, MEASUREMENT_ALL)):
        assert (
            library.RelativePairGuidanceRuntime_ClearPeerReadiness(
                ctypes.byref(runtime), peer_index, flags
            )
            == STATUS_INVALID_ARGUMENT
        )
        assert (list(acceleration_ready), list(range_ready)) == before

    assert (
        library.RelativePairGuidanceRuntime_ClearPeerReadiness(
            ctypes.byref(runtime), 0, MEASUREMENT_RANGE
        )
        == STATUS_OK
    )
    assert list(acceleration_ready) == [0, 1]
    assert list(range_ready) == [0, 1]


def test_runtime_clears_all_readiness_including_zero_peer_runtime() -> None:
    library = load_guidance_library()
    _configure_runtime_extension_api(library)
    pairs = (CRelativePairGuidancePairInput * 2)()
    acceleration_ready = (ctypes.c_uint8 * 2)(1, 1)
    range_ready = (ctypes.c_uint8 * 2)(1, 1)
    barometer_ready = (ctypes.c_uint8 * 2)(1, 1)
    runtime = CRelativePairGuidanceRuntime()
    library.RelativePairGuidanceRuntime_Init(
        ctypes.byref(runtime), pairs, acceleration_ready, range_ready,
        barometer_ready, 2, 2
    )
    acceleration_ready[:] = (1, 1)
    range_ready[:] = (1, 1)

    assert (
        library.RelativePairGuidanceRuntime_ClearAllReadiness(
            ctypes.byref(runtime)
        )
        == STATUS_OK
    )
    assert list(acceleration_ready) == [0, 0]
    assert list(range_ready) == [0, 0]

    empty_runtime = CRelativePairGuidanceRuntime()
    assert (
        library.RelativePairGuidanceRuntime_Init(
            ctypes.byref(empty_runtime), None, None, None, None, 2, 0
        )
        == STATUS_OK
    )
    assert (
        library.RelativePairGuidanceRuntime_ClearAllReadiness(
            ctypes.byref(empty_runtime)
        )
        == STATUS_OK
    )


def test_runtime_updates_only_desired_distance() -> None:
    library = load_guidance_library()
    _configure_runtime_extension_api(library)
    pairs = (CRelativePairGuidancePairInput * 1)()
    acceleration_ready = (ctypes.c_uint8 * 1)()
    range_ready = (ctypes.c_uint8 * 1)()
    barometer_ready = (ctypes.c_uint8 * 1)()
    runtime = CRelativePairGuidanceRuntime()
    estimate = _estimate((2.0, 0.0))
    library.RelativePairGuidanceRuntime_Init(
        ctypes.byref(runtime), pairs, acceleration_ready, range_ready,
        barometer_ready, 2, 1
    )
    library.RelativePairGuidanceRuntime_ConfigurePeer(
        ctypes.byref(runtime), 0, -1, 1.0, 0.0
    )
    library.RelativePairGuidanceRuntime_PublishEstimate(
        ctypes.byref(runtime), 0, ctypes.byref(estimate), MEASUREMENT_ALL
    )

    assert (
        library.RelativePairGuidanceRuntime_SetDesiredDistance(
            ctypes.byref(runtime), 0, 2.5
        )
        == STATUS_OK
    )
    assert pairs[0].desired_distance == pytest.approx(2.5)
    assert pairs[0].direction_sign == -1
    assert acceleration_ready[0]
    assert range_ready[0]

    for invalid_distance in (float("nan"), float("inf"), float("-inf")):
        assert (
            library.RelativePairGuidanceRuntime_SetDesiredDistance(
                ctypes.byref(runtime), 0, invalid_distance
            )
            == STATUS_INVALID_PAIR_DATA
        )
        assert pairs[0].desired_distance == pytest.approx(2.5)
        assert pairs[0].direction_sign == -1
        assert acceleration_ready[0]
        assert range_ready[0]

    assert (
        library.RelativePairGuidanceRuntime_SetDesiredDistance(
            ctypes.byref(runtime), 1, 3.0
        )
        == STATUS_INVALID_ARGUMENT
    )
    assert pairs[0].desired_distance == pytest.approx(2.5)


def test_persistent_runtime_wrapper_maps_peer_slots_and_owns_buffers() -> None:
    runtime = NativeRelativePairGuidanceRuntime(
        local_point_index=1,
        point_count=3,
    )
    runtime.configure_desired_distances([1.0, 0.0, 2.0])
    runtime.set_communication_enabled([True, True, True])
    runtime.publish_estimate(
        (0, 1),
        _estimate((2.0, 0.0)),
        measurement_flags=MEASUREMENT_ALL,
    )
    runtime.publish_estimate(
        (1, 2),
        _estimate((0.0, 3.0)),
        measurement_flags=MEASUREMENT_ALL,
    )

    assert runtime.pair_keys == ((0, 1), (1, 2))
    assert [sign for sign, _ in runtime.active_pair_estimates()] == [-1, 1]
    assert ctypes.addressof(runtime._runtime.peers.contents) == ctypes.addressof(
        runtime._peers
    )
    assert runtime.readiness_snapshot() == {
        (0, 1): (True, True, True),
        (1, 2): (True, True, True),
    }


def test_two_dimensional_runtime_rejects_3d_estimates_and_barometer_flags() -> None:
    runtime = NativeRelativePairGuidanceRuntime(
        local_point_index=0,
        point_count=2,
        spatial_dimension=2,
    )
    runtime.configure_desired_distances([0.0, 1.0])
    runtime.set_communication_enabled([True, True])

    with pytest.raises(RuntimeError, match="unusable pair data"):
        runtime.publish_estimate(
            (0, 1),
            _estimate((1.0, 0.0, 0.0)),
            measurement_flags=MEASUREMENT_ALL,
        )
    with pytest.raises(ValueError, match="invalid input"):
        runtime.publish_estimate(
            (0, 1),
            _estimate((1.0, 0.0)),
            measurement_flags=MEASUREMENT_BAROMETER,
        )


def test_persistent_runtime_publishes_directly_from_native_filter() -> None:
    pair_filter = RelativeRangeEKF(
        initial_relative_position_xy=np.asarray([2.0, 0.5]),
        backend=EkfBackend.C,
    )
    runtime = NativeRelativePairGuidanceRuntime(
        local_point_index=0,
        point_count=2,
    )
    runtime.configure_desired_distances([0.0, 1.0])
    runtime.set_communication_enabled([True, True])

    native_filter = pair_filter.native_filter_handle
    assert native_filter is not None
    runtime.publish_filter_estimate(
        (0, 1),
        native_filter,
        measurement_flags=MEASUREMENT_ALL,
    )

    assert runtime.readiness_snapshot() == {
        (0, 1): (True, True, True),
    }
    [(direction_sign, estimate)] = runtime.active_pair_estimates()
    assert direction_sign == 1
    np.testing.assert_allclose(estimate.relative_position_xy[:2], [2.0, 0.5])
    assert estimate.estimated_distance == pytest.approx(np.hypot(2.0, 0.5))


def test_persistent_runtime_wrapper_computes_and_consumes_readiness() -> None:
    runtime = NativeRelativePairGuidanceRuntime(
        local_point_index=0,
        point_count=2,
    )
    runtime.configure_desired_distances([0.0, 1.0])
    runtime.set_communication_enabled([True, True])
    runtime.publish_estimate(
        (0, 1),
        _estimate((2.0, 0.0)),
        measurement_flags=MEASUREMENT_ACCELERATION,
    )
    assert not runtime.is_ready()
    runtime.publish_estimate(
        (0, 1),
        _estimate((2.0, 0.0)),
        measurement_flags=MEASUREMENT_RANGE,
    )
    assert runtime.is_ready()

    acceleration = runtime.compute(
        control_dt=0.5,
        speed_coef=0.25,
        current_velocity=(0.1, 0.0, 0.0),
    )

    # Relative-state law: s * k_p * e = 0.25 * 1 * (2 - 1); the own velocity is not used.
    np.testing.assert_allclose(acceleration, [0.25, 0.0, 0.0], atol=2e-6)
    assert runtime.readiness_snapshot() == {
        (0, 1): (False, False, False),
    }


def test_three_dimensional_runtime_requires_barometer_and_guides_in_z() -> None:
    runtime = NativeRelativePairGuidanceRuntime(
        local_point_index=0,
        point_count=2,
        spatial_dimension=3,
    )
    runtime.configure_desired_distances([0.0, 1.0])
    runtime.set_communication_enabled([True, True])
    estimate = RelativeRangeEKF(
        initial_relative_position=np.asarray([0.0, 0.0, 2.0]),
        spatial_dimension=3,
    ).estimate
    runtime.publish_estimate(
        (0, 1),
        estimate,
        measurement_flags=MEASUREMENT_ACCELERATION | MEASUREMENT_RANGE,
    )
    assert runtime.readiness_snapshot() == {
        (0, 1): (True, True, False, False),
    }
    assert not runtime.is_ready()

    runtime.publish_estimate(
        (0, 1),
        estimate,
        measurement_flags=MEASUREMENT_BAROMETER,
    )
    assert runtime.is_ready()
    np.testing.assert_allclose(
        runtime.compute(
            control_dt=0.5,
            speed_coef=0.25,
            current_velocity=(0.0, 0.0, 0.0),
        ),
        # s * (k_p e_range + lambda k_p e_height) = 0.25 * (1 + 2) along z
        (0.0, 0.0, 0.75),
        atol=2e-6,
    )


def test_three_dimensional_runtime_stores_canonical_altitude_targets() -> None:
    runtime = NativeRelativePairGuidanceRuntime(
        local_point_index=1,
        point_count=2,
        spatial_dimension=3,
    )

    runtime.configure_targets(
        [2.0, 0.0],
        [-0.5, 0.0],
    )

    assert runtime._peers[0].direction_sign == -1
    assert runtime._peers[0].desired_distance == pytest.approx(2.0)
    assert runtime._peers[0].desired_relative_altitude == pytest.approx(0.5)

    runtime.configure_targets(
        [2.0, 0.0],
        [-0.75, 0.0],
    )

    assert runtime._peers[0].desired_distance == pytest.approx(2.0)
    assert runtime._peers[0].desired_relative_altitude == pytest.approx(0.75)

    pair_key = (0, 1)
    estimate_filter = _ready_filter_3d((np.sqrt(3.0), 0.0, 1.0))
    runtime.set_pair_weights({pair_key: 0.4})
    runtime.set_communication_enabled([True, True])
    runtime.publish_estimate(
        pair_key,
        estimate_filter.estimate,
        measurement_flags=(
            MEASUREMENT_ACCELERATION | MEASUREMENT_RANGE | MEASUREMENT_BAROMETER
        ),
    )
    expected = RelativePairController().step(
        LocalPairGuidanceInput(
            point_index=1,
            dimension=3,
            spatial_dimension=3,
            speed_coef=0.25,
            current_velocity=np.asarray([0.1, -0.2, 0.3]),
            dt=0.5,
            desired_distances=np.asarray([2.0, 0.0]),
            desired_relative_altitudes=np.asarray([-0.75, 0.0]),
            relative_altitude_weight=1.5,
            ekf_filters={pair_key: estimate_filter},
            ekf_ready_by_pair={pair_key: True},
            pair_weights={pair_key: 0.4},
        )
    )

    actual = runtime.compute(
        control_dt=0.5,
        speed_coef=0.25,
        relative_altitude_weight=1.5,
        current_velocity=(0.1, -0.2, 0.3),
    )

    np.testing.assert_allclose(actual, expected, rtol=2e-6, atol=2e-6)


def test_persistent_runtime_updates_only_changed_configuration(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    runtime = NativeRelativePairGuidanceRuntime(
        local_point_index=0,
        point_count=3,
    )
    runtime.configure_desired_distances([0.0, 1.0, 2.0])
    runtime.set_communication_enabled([True, True, True])
    original_set_distance = runtime.library.RelativePairGuidanceRuntime_SetDesiredDistance
    original_set_active = runtime.library.RelativePairGuidanceRuntime_SetPeerActive
    original_set_weight = runtime.library.RelativePairGuidanceRuntime_SetPeerWeight
    distance_calls: list[int] = []
    active_calls: list[int] = []
    weight_calls: list[int] = []

    def record_set_distance(runtime_pointer, slot, desired_distance):
        distance_calls.append(int(slot))
        return original_set_distance(runtime_pointer, slot, desired_distance)

    def record_set_active(runtime_pointer, slot, active):
        active_calls.append(int(slot))
        return original_set_active(runtime_pointer, slot, active)

    def record_set_weight(runtime_pointer, slot, weight):
        weight_calls.append(int(slot))
        return original_set_weight(runtime_pointer, slot, weight)

    monkeypatch.setattr(
        runtime.library,
        "RelativePairGuidanceRuntime_SetDesiredDistance",
        record_set_distance,
    )
    monkeypatch.setattr(
        runtime.library,
        "RelativePairGuidanceRuntime_SetPeerActive",
        record_set_active,
    )
    monkeypatch.setattr(
        runtime.library,
        "RelativePairGuidanceRuntime_SetPeerWeight",
        record_set_weight,
    )

    runtime.configure_desired_distances([0.0, 1.0, 2.0])
    runtime.set_communication_enabled([True, True, True])
    runtime.set_pair_weights({(0, 1): 1.0, (0, 2): 1.0})
    assert distance_calls == []
    assert active_calls == []
    assert weight_calls == []

    runtime.configure_desired_distances([0.0, 1.5, 2.0])
    runtime.set_communication_enabled([True, False, True])
    runtime.set_pair_weights({(0, 1): 0.25, (0, 2): 1.0})
    assert distance_calls == [0]
    assert active_calls == [0]
    assert weight_calls == [0]
    assert runtime._peers[0].desired_distance == pytest.approx(1.5)
    assert runtime._peers[0].direction_sign == 1
    assert runtime._peers[0].weight == pytest.approx(0.25)
    with pytest.raises(RuntimeError, match="unusable pair data.*set peer weight"):
        runtime.set_pair_weights({(0, 1): -0.1})
    assert runtime._peers[0].weight == pytest.approx(0.25)


def test_persistent_runtime_wrapper_exposes_readiness_clear_controls() -> None:
    runtime = NativeRelativePairGuidanceRuntime(
        local_point_index=0,
        point_count=3,
    )
    runtime.configure_desired_distances([0.0, 1.0, 2.0])
    runtime.set_communication_enabled([True, True, True])
    for pair_key in runtime.pair_keys:
        runtime.publish_estimate(
            pair_key,
            _estimate((2.0, 0.0)),
            measurement_flags=MEASUREMENT_ALL,
        )

    runtime.clear_peer_readiness(
        (0, 1),
        measurement_flags=MEASUREMENT_ACCELERATION,
    )
    assert runtime.readiness_snapshot() == {
        (0, 1): (False, True, False),
        (0, 2): (True, True, True),
    }
    with pytest.raises(ValueError, match="invalid input"):
        runtime.clear_peer_readiness((0, 1), measurement_flags=0x08)

    runtime.clear_all_readiness()
    assert runtime.readiness_snapshot() == {
        (0, 1): (False, False, False),
        (0, 2): (False, False, False),
    }


def test_persistent_runtime_matches_python_with_mixed_peer_readiness() -> None:
    filters = {
        (0, 1): _ready_filter((2.0, 0.5)),
        (1, 2): _ready_filter((4.0, -1.0)),
        (1, 3): _ready_filter((-0.5, 3.0)),
    }
    desired_distances = np.asarray([1.0, 0.0, 5.0, 1.5])
    communication_enabled = np.asarray([True, True, False, True])
    current_velocity = np.asarray([0.2, -0.1, 0.05])
    pair_weights = {(0, 1): 0.25, (1, 2): 1.0, (1, 3): 0.75}
    guidance_input = LocalPairGuidanceInput(
        point_index=1,
        dimension=3,
        speed_coef=0.25,
        current_velocity=current_velocity,
        dt=0.5,
        desired_distances=desired_distances,
        ekf_filters=filters,
        ekf_ready_by_pair={(0, 1): True, (1, 2): False, (1, 3): True},
        ekf_acceleration_ready_by_pair={
            (0, 1): True,
            (1, 2): True,
            (1, 3): True,
        },
        ekf_range_ready_by_pair={
            (0, 1): True,
            (1, 2): False,
            (1, 3): True,
        },
        communication_enabled=communication_enabled,
        pair_weights=pair_weights,
    )
    expected = RelativePairController().step(guidance_input)

    runtime = NativeRelativePairGuidanceRuntime(
        local_point_index=1,
        point_count=4,
    )
    runtime.configure_desired_distances(desired_distances)
    runtime.set_communication_enabled(communication_enabled)
    runtime.set_pair_weights(pair_weights)
    runtime.publish_estimate(
        (0, 1),
        filters[(0, 1)].estimate,
        measurement_flags=MEASUREMENT_ALL,
    )
    runtime.publish_estimate(
        (1, 2),
        filters[(1, 2)].estimate,
        measurement_flags=MEASUREMENT_ACCELERATION,
    )
    runtime.publish_estimate(
        (1, 3),
        filters[(1, 3)].estimate,
        measurement_flags=MEASUREMENT_ALL,
    )

    assert runtime.is_ready()
    actual = runtime.compute(
        control_dt=0.5,
        speed_coef=0.25,
        current_velocity=current_velocity,
    )
    np.testing.assert_allclose(actual, expected, rtol=2e-3, atol=2e-4)
    assert runtime.readiness_snapshot() == {
        (0, 1): (False, False, False),
        (1, 2): (True, False, False),
        (1, 3): (False, False, False),
    }

    runtime.set_communication_enabled([True, True, True, True])
    runtime.publish_estimate(
        (0, 1),
        filters[(0, 1)].estimate,
        measurement_flags=MEASUREMENT_ALL,
    )
    runtime.publish_estimate(
        (1, 3),
        filters[(1, 3)].estimate,
        measurement_flags=MEASUREMENT_ALL,
    )
    runtime.publish_estimate(
        (1, 2),
        filters[(1, 2)].estimate,
        measurement_flags=MEASUREMENT_ACCELERATION,
    )
    assert not runtime.is_ready()
    with pytest.raises(RuntimeError, match="not ready"):
        runtime.compute(
            control_dt=0.5,
            speed_coef=0.25,
            current_velocity=current_velocity,
        )


def test_persistent_runtime_consumes_readiness_after_zero_error_stop() -> None:
    runtime = NativeRelativePairGuidanceRuntime(
        local_point_index=0,
        point_count=2,
    )
    runtime.configure_desired_distances([0.0, 1.0])
    runtime.set_communication_enabled([True, True])

    with pytest.raises(RuntimeError, match="not ready"):
        runtime.compute(
            control_dt=0.5,
            speed_coef=0.25,
            current_velocity=(0.0, 0.0, 0.0),
        )

    runtime.publish_estimate(
        (0, 1),
        _estimate((1.0, 0.0)),
        measurement_flags=MEASUREMENT_ALL,
    )
    acceleration = runtime.compute(
        control_dt=0.5,
        speed_coef=0.25,
        current_velocity=(0.0, 0.0, 0.0),
    )
    np.testing.assert_array_equal(acceleration, (0.0, 0.0, 0.0))
    assert runtime.readiness_snapshot() == {
        (0, 1): (False, False, False),
    }


def test_persistent_runtime_requests_stop_without_active_peers() -> None:
    runtime = NativeRelativePairGuidanceRuntime(
        local_point_index=0,
        point_count=2,
    )
    runtime.configure_desired_distances([0.0, 1.0])
    runtime.set_communication_enabled([True, False])

    assert runtime.is_ready()
    acceleration = runtime.compute(
        control_dt=0.5,
        speed_coef=0.25,
        current_velocity=(2.0, -1.0, 0.5),
    )

    np.testing.assert_allclose(acceleration, [-4.0, 2.0, -1.0])


def test_engine_uses_explicit_native_readiness_refresh(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    target = np.asarray(
        [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
        dtype=float,
    )
    initial = np.asarray(
        [[0.0, 0.0, 0.0], [1.3, 0.0, 0.0]],
        dtype=float,
    )
    desired_distances = distance_matrix(target)
    cfg = SimulationConfig(seed=4)
    cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
    cfg.runtime.guidance_backend = GuidanceBackend.C
    cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.C
    cfg.runtime.reconnect_filter_warmup_s = 0.3
    inputs = SimulationInputs(
        cfg=cfg,
        initial_points=initial,
        targets=StructureTargets(
            desired_points=target,
            desired_distances=desired_distances,
            desired_heights=target[:, 2],
        ),
        scenario_adapter=resolve_scenario_adapter(
            cfg=cfg,
            initial_points=initial,
            desired_distances=desired_distances,
        ),
    )
    runner = SimulationRunner(inputs)
    engine = runner.engine
    points = engine.points
    pair_key = (0, 1)

    engine._mark_pair_measurement_ready(
        points,
        pair_key,
        measurement_kind="acceleration",
    )
    assert not engine.point_ekfs_ready(0)
    assert not points[0].ekf_acceleration_ready_by_pair[pair_key]
    engine.refresh_native_readiness(0)
    assert points[0].ekf_acceleration_ready_by_pair[pair_key]
    assert not points[0].ekf_range_ready_by_pair[pair_key]

    points[0].ekf_range_ready_by_pair[pair_key] = True
    points[0].ekf_ready_by_pair[pair_key] = True
    assert not engine.point_ekfs_ready(0)
    assert points[0].ekf_range_ready_by_pair[pair_key]
    assert points[0].ekf_ready_by_pair[pair_key]

    engine.refresh_native_readiness(0)
    assert not points[0].ekf_range_ready_by_pair[pair_key]
    assert not points[0].ekf_ready_by_pair[pair_key]

    engine._mark_pair_measurement_ready(
        points,
        pair_key,
        measurement_kind="range",
    )
    assert engine.point_ekfs_ready(0)
    assert engine.point_ekfs_ready(1)
    assert not points[0].ekf_ready_by_pair[pair_key]
    engine.refresh_native_readiness(0)
    engine.refresh_native_readiness(1)
    assert points[0].ekf_ready_by_pair[pair_key]

    engine.controllers[0].step(engine._build_guidance_input(0, points[0]))
    assert not engine.point_ekfs_ready(0)
    assert points[0].ekf_ready_by_pair[pair_key]
    engine.refresh_native_readiness(0)
    assert not points[0].ekf_ready_by_pair[pair_key]
    assert engine.point_ekfs_ready(1)

    communication = np.asarray([True, True], dtype=bool)
    monkeypatch.setattr(
        engine,
        "_read_communication_enabled_mask",
        lambda: communication.copy(),
    )
    engine._last_communication_enabled = communication.copy()
    communication[1] = False
    engine._reset_readiness_for_communication_changes()

    assert engine.point_ekfs_ready(0)
    assert not points[0].ekf_ready_by_pair[pair_key]
    assert not points[1].ekf_ready_by_pair[pair_key]

    communication[1] = True
    engine._reset_readiness_for_communication_changes()
    assert engine._recovering_points.tolist() == [False, True]
    assert engine._guidance_enabled.tolist() == [True, False]

    for _ in range(2):
        engine._record_recovery_filter_updates([pair_key])
    assert engine._recovering_points.tolist() == [False, True]
    assert engine._guidance_enabled.tolist() == [True, False]

    engine._record_recovery_filter_updates([pair_key])
    assert engine._recovering_points.tolist() == [False, True]
    assert engine._recovery_release_pending.tolist() == [False, True]
    assert engine._guidance_enabled.tolist() == [True, False]

    engine._activate_pending_recoveries()
    assert engine._recovering_points.tolist() == [False, False]
    assert engine._guidance_enabled.tolist() == [True, True]
    assert not engine.point_ekfs_ready(0)

    engine._mark_pair_measurement_ready(
        points,
        pair_key,
        measurement_kind="acceleration",
    )
    engine._mark_pair_measurement_ready(
        points,
        pair_key,
        measurement_kind="range",
    )
    assert engine.point_ekfs_ready(0)
    assert engine.point_ekfs_ready(1)
    engine.controllers[0].step(engine._build_guidance_input(0, points[0]))
    native_runtime = engine.controllers[0]._require_native_runtime()
    assert native_runtime._peers[0].weight == pytest.approx(0.1)


def test_noisy_simulation_matches_all_valid_native_backend_combinations() -> None:
    target = np.asarray(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ],
        dtype=float,
    )
    initial = np.asarray(
        [
            [0.0, 0.0, 0.0],
            [1.3, 0.1, 0.0],
            [0.1, 1.2, 0.0],
            [1.2, 1.3, 0.0],
        ],
        dtype=float,
    )
    desired_distances = distance_matrix(target)
    histories: dict[
        tuple[EkfBackend, GuidanceBackend, GuidanceRuntimeBackend],
        np.ndarray,
    ] = {}
    guidance_combinations = (
        (GuidanceBackend.PYTHON, GuidanceRuntimeBackend.PYTHON),
        (GuidanceBackend.C, GuidanceRuntimeBackend.PYTHON),
        (GuidanceBackend.C, GuidanceRuntimeBackend.C),
    )

    for ekf_backend in EkfBackend:
        for guidance_backend, guidance_runtime_backend in guidance_combinations:
            cfg = SimulationConfig(seed=9)
            cfg.control_algorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF
            cfg.runtime.ekf_backend = ekf_backend
            cfg.runtime.guidance_backend = guidance_backend
            cfg.runtime.guidance_runtime_backend = guidance_runtime_backend
            cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
            cfg.runtime.max_iterations = 60
            inputs = SimulationInputs(
                cfg=cfg,
                initial_points=initial,
                targets=StructureTargets(
                    desired_points=target,
                    desired_distances=desired_distances,
                    desired_heights=target[:, 2],
                ),
                scenario_adapter=resolve_scenario_adapter(
                    cfg=cfg,
                    initial_points=initial,
                    desired_distances=desired_distances,
                ),
            )

            result = SimulationRunner(inputs).run()

            assert result.positions_history.shape == (4, 60, 3)
            assert np.all(np.isfinite(result.positions_history))
            histories[
                (ekf_backend, guidance_backend, guidance_runtime_backend)
            ] = result.positions_history

    baseline = histories[
        (
            EkfBackend.PYTHON,
            GuidanceBackend.PYTHON,
            GuidanceRuntimeBackend.PYTHON,
        )
    ]
    for combination, history in histories.items():
        np.testing.assert_allclose(
            history,
            baseline,
            rtol=2e-3,
            atol=2e-4,
            err_msg=f"backend combination {combination}",
        )


def test_three_dimensional_simulation_runs_fully_native() -> None:
    target = np.asarray(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]
    )
    initial = target + np.asarray(
        [
            [0.0, 0.0, 0.0],
            [0.2, 0.1, 0.1],
            [0.1, 0.2, -0.1],
            [-0.1, 0.1, 0.2],
        ]
    )
    desired_distances = distance_matrix(target)
    cfg = SimulationConfig(seed=9)
    cfg.spatial_dimension = SpatialDimension.THREE_D
    cfg.control_algorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF
    cfg.runtime.ekf_backend = EkfBackend.C
    cfg.runtime.guidance_backend = GuidanceBackend.C
    cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.C
    cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
    cfg.runtime.dt = 0.01
    cfg.runtime.max_iterations = 8
    cfg.sensors.distance_update_rate_hz = 100.0
    cfg.sensors.acceleration_update_rate_hz = 100.0
    cfg.sensors.barometer_update_rate_hz = 100.0
    inputs = SimulationInputs(
        cfg=cfg,
        initial_points=initial,
        targets=StructureTargets(
            desired_points=target,
            desired_distances=desired_distances,
            desired_heights=target[:, 2],
        ),
        scenario_adapter=resolve_scenario_adapter(
            cfg=cfg,
            initial_points=initial,
            desired_distances=desired_distances,
        ),
    )

    runner = SimulationRunner(inputs)
    result = runner.run()

    assert result.positions_history.shape == (4, 8, 3)
    assert np.all(np.isfinite(result.positions_history))
    assert all(
        pair_filter.backend == "c" and pair_filter.spatial_dimension == 3
        for point in runner.points
        for pair_filter in point.ekf_filters.values()
    )
