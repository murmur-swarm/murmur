from __future__ import annotations

import ctypes
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from simulator.config import ControlAlgorithm, EkfBackend, EkfInitializationMode, SimulationConfig
from simulator.core.geometry import distance_matrix
from simulator.estimation import RelativeRangeEKF, RelativeRangeEKFConfig
from simulator.estimation.relative_range_ekf import RANGE_DIAGNOSTICS_HISTORY_MAXLEN
from simulator.native.relative_range_ekf_native import (
    ABI_VERSION,
    CRelativeRangeEKFConfig,
    CRelativeRangeEKFEstimate,
    CRelativeRangeEKFFilter,
    STATUS_INVALID_ARGUMENT,
    _validate_abi,
    load_native_library,
    native_library_filename,
)
from simulator.core.setup import SimulationInputs, StructureTargets, resolve_scenario_adapter
from simulator.core.simulation_runner import SimulationRunner


def _native_build_is_required() -> bool:
    value = os.environ.get("MURMUR_REQUIRE_NATIVE_EKF", "")
    return value.strip().lower() in {"1", "true", "yes", "on"}


@pytest.fixture(scope="module", autouse=True)
def native_ekf_library(tmp_path_factory: pytest.TempPathFactory):
    output_dir = tmp_path_factory.mktemp("relative_range_ekf_native")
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
        details = "\n".join(
            output.strip()
            for output in (completed.stdout, completed.stderr)
            if output.strip()
        )
        message = f"native EKF build unavailable:\n{details or '(no build output)'}"
        if _native_build_is_required():
            pytest.fail(message, pytrace=False)
        pytest.skip(message)

    previous = os.environ.get("MURMUR_RELATIVE_RANGE_EKF_LIBRARY")
    os.environ["MURMUR_RELATIVE_RANGE_EKF_LIBRARY"] = str(
        output_dir / native_library_filename()
    )
    load_native_library.cache_clear()
    yield
    load_native_library.cache_clear()
    if previous is None:
        os.environ.pop("MURMUR_RELATIVE_RANGE_EKF_LIBRARY", None)
    else:
        os.environ["MURMUR_RELATIVE_RANGE_EKF_LIBRARY"] = previous


def _make_pair(backend: EkfBackend) -> RelativeRangeEKF:
    return RelativeRangeEKF(
        initial_relative_position_xy=np.asarray([0.4, 1.2], dtype=float),
        initial_relative_velocity_xy=np.asarray([0.1, -0.2], dtype=float),
        cfg=RelativeRangeEKFConfig(
            process_acceleration_std=0.35,
            measurement_range_std=0.08,
        ),
        backend=backend,
    )


def _state_and_covariance(ekf: RelativeRangeEKF) -> tuple[np.ndarray, np.ndarray]:
    implementation = ekf._implementation
    if ekf.backend == "python":
        return (
            np.asarray(implementation._ekf.x, dtype=float).copy(),
            np.asarray(implementation._ekf.P, dtype=float).copy(),
        )
    return implementation._state_vector(), implementation._covariance()


def _assert_filters_close(
    native_ekf: RelativeRangeEKF,
    python_ekf: RelativeRangeEKF,
    *,
    state_rtol: float = 2e-5,
    state_atol: float = 2e-6,
    covariance_rtol: float = 3e-5,
    covariance_atol: float = 3e-6,
) -> None:
    python_state, python_covariance = _state_and_covariance(python_ekf)
    native_state, native_covariance = _state_and_covariance(native_ekf)
    np.testing.assert_allclose(
        native_state,
        python_state,
        rtol=state_rtol,
        atol=state_atol,
    )
    np.testing.assert_allclose(
        native_covariance,
        python_covariance,
        rtol=covariance_rtol,
        atol=covariance_atol,
    )
    np.testing.assert_allclose(
        native_ekf.estimate.relative_position_xy,
        python_ekf.estimate.relative_position_xy,
        rtol=state_rtol,
        atol=state_atol,
    )
    np.testing.assert_allclose(
        native_ekf.estimate.relative_velocity_xy,
        python_ekf.estimate.relative_velocity_xy,
        rtol=state_rtol,
        atol=state_atol,
    )
    np.testing.assert_allclose(
        native_ekf.active_relative_acceleration_xy,
        python_ekf.active_relative_acceleration_xy,
        rtol=state_rtol,
        atol=state_atol,
    )
    assert native_ekf.filter_time_s == pytest.approx(
        python_ekf.filter_time_s,
        rel=state_rtol,
        abs=state_atol,
    )
    assert native_ekf.ready is python_ekf.ready
    _assert_optional_close(native_ekf.last_predict, python_ekf.last_predict, state_rtol, state_atol)
    _assert_optional_close(native_ekf.last_update, python_ekf.last_update, state_rtol, state_atol)


def _assert_optional_close(actual, expected, rtol: float, atol: float) -> None:
    """Equal when both are None (nothing predicted/updated yet), else close.
    pytest.approx(None, rel=...) raises a TypeError in some pytest versions."""
    if expected is None or actual is None:
        assert actual is expected
        return
    assert actual == pytest.approx(expected, rel=rtol, abs=atol)


def test_native_bridge_reports_complete_abi_layout() -> None:
    library = load_native_library()
    layouts = (
        (
            CRelativeRangeEKFConfig,
            "MurmurRelativeRangeEKF_ConfigFieldOffset",
        ),
        (
            CRelativeRangeEKFEstimate,
            "MurmurRelativeRangeEKF_EstimateFieldOffset",
        ),
        (
            CRelativeRangeEKFFilter,
            "MurmurRelativeRangeEKF_FilterFieldOffset",
        ),
    )

    assert int(library.MurmurRelativeRangeEKF_ABIVersion()) == ABI_VERSION
    for structure, function_name in layouts:
        offset_function = getattr(library, function_name)
        for field_index, (field_name, _) in enumerate(structure._fields_):
            assert int(offset_function(field_index)) == getattr(structure, field_name).offset
        assert int(offset_function(len(structure._fields_))) == ctypes.c_size_t(-1).value


def test_native_bridge_rejects_legacy_abi_before_offset_lookup() -> None:
    class LegacyLibrary:
        @staticmethod
        def MurmurRelativeRangeEKF_ABIVersion() -> int:
            return ABI_VERSION - 1

    with pytest.raises(
        RuntimeError,
        match=rf"version={ABI_VERSION - 1}; expected version={ABI_VERSION}",
    ):
        _validate_abi(LegacyLibrary(), Path("legacy-relative-range-ekf"))


def test_native_bridge_rejects_field_offset_mismatch() -> None:
    class FakeCFunction:
        def __init__(self, implementation):
            self._implementation = implementation

        def __call__(self, *args):
            return self._implementation(*args)

    class MismatchedLibrary:
        MurmurRelativeRangeEKF_ABIVersion = FakeCFunction(lambda: ABI_VERSION)
        MurmurRelativeRangeEKF_SizeOfConfig = FakeCFunction(
            lambda: ctypes.sizeof(CRelativeRangeEKFConfig)
        )
        MurmurRelativeRangeEKF_SizeOfEstimate = FakeCFunction(
            lambda: ctypes.sizeof(CRelativeRangeEKFEstimate)
        )
        MurmurRelativeRangeEKF_SizeOfFilter = FakeCFunction(
            lambda: ctypes.sizeof(CRelativeRangeEKFFilter)
        )
        MurmurRelativeRangeEKF_ConfigFieldOffset = FakeCFunction(
            lambda field_index: getattr(
                CRelativeRangeEKFConfig,
                CRelativeRangeEKFConfig._fields_[field_index][0],
            ).offset
            + (4 if field_index == 0 else 0)
        )
        MurmurRelativeRangeEKF_EstimateFieldOffset = FakeCFunction(
            lambda field_index: getattr(
                CRelativeRangeEKFEstimate,
                CRelativeRangeEKFEstimate._fields_[field_index][0],
            ).offset
        )
        MurmurRelativeRangeEKF_FilterFieldOffset = FakeCFunction(
            lambda field_index: getattr(
                CRelativeRangeEKFFilter,
                CRelativeRangeEKFFilter._fields_[field_index][0],
            ).offset
        )

    with pytest.raises(RuntimeError, match=r"offsets=.*process_accel_std"):
        _validate_abi(MismatchedLibrary(), Path("misaligned-relative-range-ekf"))


def test_native_entry_points_reject_null_filter() -> None:
    library = load_native_library()

    assert (
        int(library.RelativeRangeEKF_PredictTo(None, ctypes.c_float(0.0)))
        == STATUS_INVALID_ARGUMENT
    )


def test_native_entry_points_reject_invalid_dimension_and_clear_failed_init() -> None:
    library = load_native_library()
    filter_state = CRelativeRangeEKFFilter()
    filter_state.x[0] = 9.0
    config = CRelativeRangeEKFConfig(spatial_dimension=7)
    position = (ctypes.c_float * 3)(1.0, 2.0, 3.0)

    assert (
        int(
            library.RelativeRangeEKF_Init(
                ctypes.byref(filter_state),
                position,
                None,
                ctypes.byref(config),
            )
        )
        == STATUS_INVALID_ARGUMENT
    )
    assert list(filter_state.x) == [0.0] * 6
    assert (
        int(
            library.RelativeRangeEKF_Update(
                ctypes.byref(filter_state),
                ctypes.c_float(1.0),
                ctypes.c_uint8(0),
                ctypes.c_float(0.0),
            )
        )
        == STATUS_INVALID_ARGUMENT
    )
    estimate = CRelativeRangeEKFEstimate()
    assert (
        int(
            library.RelativeRangeEKF_GetEstimate(
                ctypes.byref(filter_state),
                ctypes.byref(estimate),
            )
        )
        == STATUS_INVALID_ARGUMENT
    )
    assert (
        int(
            library.RelativeRangeEKF_Update(
                None,
                ctypes.c_float(1.0),
                ctypes.c_uint8(1),
                ctypes.c_float(0.0),
            )
        )
        == STATUS_INVALID_ARGUMENT
    )


def test_native_backend_matches_python_event_sequence() -> None:
    python_ekf = _make_pair(EkfBackend.PYTHON)
    native_ekf = _make_pair(EkfBackend.C)

    for ekf in (python_ekf, native_ekf):
        ekf.predict(
            timestamp=0.0,
            control_relative_acceleration_xy=np.asarray([0.7, -0.1], dtype=float),
        )
        assert ekf.update(timestamp=0.12, measured_distance=1.22)
        assert ekf.update(timestamp=0.21, measured_distance=1.19)
        ekf.predict(
            timestamp=0.30,
            control_relative_acceleration_xy=np.asarray([-0.2, 0.4], dtype=float),
        )
        assert ekf.update(timestamp=0.30, measured_distance=1.17)
        assert ekf.update(timestamp=0.45, measured_distance=1.15)

    _assert_filters_close(native_ekf, python_ekf)
    assert native_ekf.filter_time_s == pytest.approx(0.45, abs=2e-7)
    assert native_ekf.last_range_update_diagnostics is not None
    assert python_ekf.last_range_update_diagnostics is not None
    assert native_ekf.last_range_update_diagnostics.nis == pytest.approx(
        python_ekf.last_range_update_diagnostics.nis,
        rel=5e-5,
        abs=5e-7,
    )


@pytest.mark.parametrize("backend", list(EkfBackend))
def test_disabling_diagnostics_preserves_filter_state_bit_for_bit(
    backend: EkfBackend,
) -> None:
    enabled = _make_pair(backend)
    disabled = RelativeRangeEKF(
        initial_relative_position_xy=np.asarray([0.4, 1.2], dtype=float),
        initial_relative_velocity_xy=np.asarray([0.1, -0.2], dtype=float),
        cfg=RelativeRangeEKFConfig(
            process_acceleration_std=0.35,
            measurement_range_std=0.08,
        ),
        backend=backend,
        collect_diagnostics=False,
    )

    for pair_filter in (enabled, disabled):
        pair_filter.predict(
            timestamp=0.0,
            control_relative_acceleration_xy=np.asarray([0.7, -0.1]),
        )
        assert pair_filter.update(timestamp=0.12, measured_distance=1.22)
        pair_filter.predict(
            timestamp=0.30,
            control_relative_acceleration_xy=np.asarray([-0.2, 0.4]),
        )
        assert pair_filter.update(timestamp=0.45, measured_distance=1.15)

    enabled_state, enabled_covariance = _state_and_covariance(enabled)
    disabled_state, disabled_covariance = _state_and_covariance(disabled)
    np.testing.assert_array_equal(disabled_state, enabled_state)
    np.testing.assert_array_equal(disabled_covariance, enabled_covariance)
    assert enabled.last_range_update_diagnostics is not None
    assert len(enabled.range_update_diagnostics_history) == 2
    assert disabled.last_range_update_diagnostics is None
    assert len(disabled.range_update_diagnostics_history) == 0


def test_native_backend_matches_python_over_long_horizon() -> None:
    python_ekf = RelativeRangeEKF(
        initial_relative_position_xy=np.asarray([0.4, 1.2], dtype=float),
        initial_relative_velocity_xy=np.zeros(2, dtype=float),
        cfg=RelativeRangeEKFConfig(
            process_acceleration_std=0.35,
            measurement_range_std=0.08,
        ),
        backend=EkfBackend.PYTHON,
    )
    native_ekf = RelativeRangeEKF(
        initial_relative_position_xy=np.asarray([0.4, 1.2], dtype=float),
        initial_relative_velocity_xy=np.zeros(2, dtype=float),
        cfg=RelativeRangeEKFConfig(
            process_acceleration_std=0.35,
            measurement_range_std=0.08,
        ),
        backend=EkfBackend.C,
    )
    measured_distance = float(np.hypot(0.4, 1.2))

    for event_index in range(2_000):
        timestamp = (event_index + 1) * 0.02
        if event_index % 2 == 0:
            for ekf in (python_ekf, native_ekf):
                ekf.predict(
                    timestamp=timestamp,
                    control_relative_acceleration_xy=np.zeros(2, dtype=float),
                )
        else:
            for ekf in (python_ekf, native_ekf):
                assert ekf.update(
                    timestamp=timestamp,
                    measured_distance=measured_distance,
                )

    _assert_filters_close(
        native_ekf,
        python_ekf,
        state_rtol=5e-4,
        state_atol=2e-5,
        covariance_rtol=2e-3,
        covariance_atol=2e-5,
    )
    assert native_ekf.filter_time_s == pytest.approx(40.0, abs=5e-6)
    assert len(native_ekf.range_update_diagnostics_history) == RANGE_DIAGNOSTICS_HISTORY_MAXLEN
    assert len(python_ekf.range_update_diagnostics_history) == RANGE_DIAGNOSTICS_HISTORY_MAXLEN
    assert native_ekf.range_update_diagnostics_history.maxlen == RANGE_DIAGNOSTICS_HISTORY_MAXLEN
    assert python_ekf.range_update_diagnostics_history.maxlen == RANGE_DIAGNOSTICS_HISTORY_MAXLEN
    assert native_ekf.last_range_update_diagnostics is not None
    assert python_ekf.last_range_update_diagnostics is not None
    assert native_ekf.range_update_diagnostics_history[-1] is native_ekf.last_range_update_diagnostics
    assert python_ekf.range_update_diagnostics_history[-1] is python_ekf.last_range_update_diagnostics
    assert native_ekf.last_range_update_diagnostics.nis == pytest.approx(
        python_ekf.last_range_update_diagnostics.nis,
        rel=2e-3,
        abs=2e-6,
    )


def test_native_backend_matches_python_rejected_update_contracts() -> None:
    python_ekf = _make_pair(EkfBackend.PYTHON)
    native_ekf = _make_pair(EkfBackend.C)

    for ekf in (python_ekf, native_ekf):
        assert not ekf.update(timestamp=float("nan"), measured_distance=1.0)
        assert not ekf.ready
    _assert_filters_close(native_ekf, python_ekf)

    for ekf in (python_ekf, native_ekf):
        ekf.predict(timestamp=1.0, control_relative_acceleration_xy=np.zeros(2))
        assert not ekf.update(timestamp=1.0, measured_distance=float("nan"))
    _assert_filters_close(native_ekf, python_ekf)

    for ekf in (python_ekf, native_ekf):
        with pytest.raises(ValueError, match="predict timestamp must be non-decreasing"):
            ekf.update(timestamp=0.5, measured_distance=1.0)
    _assert_filters_close(native_ekf, python_ekf)

    singular_filters = [
        RelativeRangeEKF(
            initial_relative_position_xy=np.zeros(2),
            backend=backend,
        )
        for backend in (EkfBackend.PYTHON, EkfBackend.C)
    ]
    for ekf in singular_filters:
        assert not ekf.update(timestamp=0.0, measured_distance=1.0)
        assert ekf.ready
        assert ekf.last_range_update_diagnostics is None
    _assert_filters_close(singular_filters[1], singular_filters[0])


def test_native_three_dimensional_range_and_altitude_match_python() -> None:
    config = RelativeRangeEKFConfig(
        process_acceleration_std=0.3,
        measurement_range_std=0.08,
        measurement_relative_altitude_std=0.12,
    )
    filters = [
        RelativeRangeEKF(
            initial_relative_position=np.asarray([3.0, 4.0, 2.0]),
            initial_relative_velocity=np.asarray([0.1, -0.2, 0.3]),
            spatial_dimension=3,
            cfg=config,
            backend=backend,
        )
        for backend in (EkfBackend.PYTHON, EkfBackend.C)
    ]
    for ekf in filters:
        ekf.predict(
            timestamp=0.0,
            control_relative_acceleration=np.asarray([0.2, -0.1, 0.4]),
        )
        ekf.predict(
            timestamp=0.7,
            control_relative_acceleration=np.asarray([-0.1, 0.3, 0.0]),
        )
        assert ekf.update(timestamp=0.7, measured_distance=5.7)
        assert ekf.update_relative_altitude(
            timestamp=0.7,
            measured_relative_altitude=2.35,
        )

    _assert_filters_close(filters[1], filters[0], state_atol=3e-6)
    assert filters[0].last_update == pytest.approx(0.7)
    assert filters[1].last_update == pytest.approx(0.7)
    np.testing.assert_allclose(
        filters[1].estimate.relative_position,
        filters[0].estimate.relative_position,
        rtol=2e-5,
        atol=2e-6,
    )


def test_short_simulation_runs_with_native_backend() -> None:
    target = np.asarray(
        [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
        dtype=float,
    )
    initial = np.asarray(
        [[0.0, 0.0, 0.0], [1.3, 0.1, 0.0], [0.1, 1.2, 0.0]],
        dtype=float,
    )
    desired_distances = distance_matrix(target)
    cfg = SimulationConfig(seed=9)
    cfg.control_algorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF
    cfg.runtime.ekf_backend = EkfBackend.C
    cfg.runtime.ekf_initialization = EkfInitializationMode.TRUE_STATE
    cfg.runtime.max_iterations = 4
    cfg.sensors.distance_noise_std = 0.0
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

    assert result.positions_history.shape == (3, 4, 3)
    assert all(
        pair_filter.backend == "c"
        for point in runner.points
        for pair_filter in point.ekf_filters.values()
    )
    assert np.all(np.isfinite(result.positions_history))
