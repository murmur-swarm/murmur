import json
import queue
import threading
import time
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient

from simulator.app.main import create_app


def _wait_for_terminal_state(client: TestClient, job_id: str, timeout_s: float = 10.0) -> dict:
    deadline = time.time() + timeout_s
    last_payload = None
    while time.time() < deadline:
        response = client.get(f"/api/runs/{job_id}")
        assert response.status_code == 200
        last_payload = response.json()
        if last_payload["status"] in {"completed", "failed"}:
            return last_payload
        time.sleep(0.05)
    raise AssertionError(f"Job {job_id} did not finish in time; last payload: {last_payload}")


def _wait_for_monte_carlo_terminal(
    client: TestClient,
    batch_id: str,
    timeout_s: float = 10.0,
) -> dict:
    deadline = time.time() + timeout_s
    last_payload = None
    while time.time() < deadline:
        response = client.get(f"/api/monte-carlo/runs/{batch_id}")
        assert response.status_code == 200
        last_payload = response.json()
        if last_payload["status"] in {
            "completed",
            "completed_with_failures",
            "cancelled",
            "failed",
        }:
            return last_payload
        time.sleep(0.01)
    raise AssertionError(
        f"Batch {batch_id} did not finish in time; last payload: {last_payload}"
    )


def _collect_sse_messages(client: TestClient, job_id: str, timeout_s: float = 10.0) -> list[dict]:
    deadline = time.time() + timeout_s
    messages: list[dict] = []
    current_event = None

    with client.stream("GET", f"/api/runs/{job_id}/events") as response:
        assert response.status_code == 200
        for raw_line in response.iter_lines():
            if time.time() > deadline:
                break
            if not raw_line:
                continue
            line = raw_line.decode("utf-8") if isinstance(raw_line, bytes) else raw_line
            if line.startswith("event: "):
                current_event = line.removeprefix("event: ")
                continue
            if line.startswith("data: ") and current_event is not None:
                messages.append(
                    {
                        "event": current_event,
                        "data": json.loads(line.removeprefix("data: ")),
                    }
                )
                if current_event in {"completed", "failed"}:
                    break
                current_event = None

    return messages


def test_index_renders() -> None:
    client = TestClient(create_app())
    response = client.get("/")
    assert response.status_code == 200
    assert "Simulator Control Room" in response.text
    assert "Run Configuration" in response.text
    assert "Options" in response.text
    assert "Advanced parameters" in response.text
    assert "Config Presets" in response.text
    assert "Stream FPS" in response.text
    assert "Scale (m)" in response.text
    assert "EKF backend" in response.text
    assert "Guidance backend" in response.text
    assert "Guidance runtime backend" in response.text
    assert "Max acceleration (m/s²)" in response.text
    assert "Summary" not in response.text
    assert "Scenario Editor" in response.text
    assert "Monte Carlo" in response.text
    assert "Save as new scenario" in response.text


def test_monte_carlo_api_runs_reports_progress_and_downloads_results() -> None:
    client = TestClient(create_app())
    create_response = client.post(
        "/api/monte-carlo/runs",
        json={
            "scenario_name": "algorithm_only_flat",
            "run_count": 2,
            "base_seed": 70,
            "max_iterations": 3,
            "execution_mode": "sequential",
        },
    )
    assert create_response.status_code == 200
    created = create_response.json()
    assert created["base_seed"] == 70
    assert created["execution_mode"] == "sequential"
    assert created["worker_count"] == 1

    terminal = _wait_for_monte_carlo_terminal(client, created["batch_id"])
    assert terminal["status"] == "completed"
    assert terminal["progress"]["batch_progress"] == 1.0
    assert terminal["progress"]["completed_count"] == 2
    assert terminal["progress"]["worker_count"] == 1
    assert terminal["progress"]["active_count"] == 0
    assert [item["seed"] for item in terminal["run_results"]] == [70, 71]

    result_response = client.get(
        f"/api/monte-carlo/runs/{created['batch_id']}/result"
    )
    assert result_response.status_code == 200
    result = result_response.json()["result"]
    assert result["evaluation_metric"] == "mae"
    assert result["summary"]["successful_count"] == 2
    assert result["summary"]["final_evaluation_value"]["count"] == 2
    assert result["summary"]["relative_altitude_rmse_m"]["count"] == 2
    assert all(
        run["relative_altitude_rmse_m"] is not None
        for run in result["runs"]
    )
    assert len(result["runs"]) == 2

    csv_response = client.get(
        f"/api/monte-carlo/runs/{created['batch_id']}/csv"
    )
    assert csv_response.status_code == 200
    assert csv_response.headers["content-type"].startswith("text/csv")
    assert "run_number,seed,status" in csv_response.text
    assert "relative_altitude_rmse_m" in csv_response.text.splitlines()[0]
    assert "70,completed" in csv_response.text


def test_monte_carlo_create_response_keeps_the_original_base_seed(monkeypatch) -> None:
    from simulator.app.services import monte_carlo_runner
    from simulator.app.monte_carlo import MonteCarloProgress

    class ImmediateThread:
        def __init__(self, *, target, args, daemon) -> None:
            self.target = target
            self.args = args
            self.daemon = daemon

        def start(self) -> None:
            thread = threading.Thread(
                target=self.target,
                args=self.args,
                daemon=self.daemon,
            )
            thread.start()

    class FakeResult:
        status = "completed"

        @staticmethod
        def to_dict() -> dict:
            return {"runs": []}

    real_configuration = monte_carlo_runner.MonteCarloConfiguration
    built_configurations = []

    def build_configuration(*args, **kwargs):
        configuration = real_configuration(*args, **kwargs)
        built_configurations.append(configuration)
        return configuration

    def advance_to_the_next_seed(configuration, *, progress_callback, **_kwargs):
        progress_callback(
            MonteCarloProgress(
                run_number=2,
                run_count=2,
                seed=configuration.base_seed + 1,
                iteration=0,
                max_iterations=1,
                run_progress=0.0,
                completed_count=1,
                failed_count=0,
                batch_progress=0.5,
                elapsed_seconds=0.01,
            )
        )
        return FakeResult()

    monkeypatch.setattr(monte_carlo_runner, "run_monte_carlo", advance_to_the_next_seed)
    monkeypatch.setattr(
        monte_carlo_runner,
        "MonteCarloConfiguration",
        build_configuration,
    )
    monkeypatch.setattr(
        monte_carlo_runner,
        "threading",
        SimpleNamespace(
            Thread=ImmediateThread,
            Event=threading.Event,
            Lock=threading.Lock,
        ),
    )
    client = TestClient(create_app())

    response = client.post(
        "/api/monte-carlo/runs",
        json={
            "scenario_name": "algorithm_only_flat",
            "run_count": 2,
            "base_seed": 700,
            "worker_count": 1,
        },
    )

    assert response.status_code == 200
    assert response.json()["base_seed"] == 700
    assert response.json()["execution_mode"] == "parallel"
    assert response.json()["worker_count"] == 1
    assert len(built_configurations) == 1


def test_monte_carlo_api_validates_requests_and_missing_batches() -> None:
    client = TestClient(create_app())

    assert client.post(
        "/api/monte-carlo/runs",
        json={"scenario_name": "algorithm_only_flat", "run_count": 0},
    ).status_code == 422
    assert client.post(
        "/api/monte-carlo/runs",
        json={"scenario_name": "missing", "run_count": 1},
    ).status_code == 422
    assert client.post(
        "/api/monte-carlo/runs",
        json={
            "scenario_name": "algorithm_only_flat",
            "run_count": 1,
            "loss_type": "mae",
        },
    ).status_code == 422
    assert client.post(
        "/api/monte-carlo/runs",
        json={
            "scenario_name": "algorithm_only_flat",
            "run_count": 1,
            "execution_mode": "sequential",
            "worker_count": 2,
        },
    ).status_code == 422
    assert client.get("/api/monte-carlo/runs/missing").status_code == 404
    assert client.post(
        "/api/monte-carlo/runs/missing/cancel"
    ).status_code == 404


def test_monte_carlo_api_enforces_work_limits() -> None:
    client = TestClient(create_app())
    base_payload = {"scenario_name": "algorithm_only_flat", "run_count": 1}

    assert client.post(
        "/api/monte-carlo/runs",
        json={**base_payload, "run_count": 10_001},
    ).status_code == 422
    assert client.post(
        "/api/monte-carlo/runs",
        json={**base_payload, "max_iterations": 1_000_001},
    ).status_code == 422
    assert client.post(
        "/api/monte-carlo/runs",
        json={**base_payload, "worker_count": 0},
    ).status_code == 422
    assert client.post(
        "/api/monte-carlo/runs",
        json={**base_payload, "worker_count": 10_001},
    ).status_code == 422
    assert client.post(
        "/api/monte-carlo/runs",
        json={**base_payload, "execution_mode": "threads"},
    ).status_code == 422
    assert client.post(
        "/api/monte-carlo/runs",
        json={"scenario_name": "algorithm_only_flat", "run_count": 10_000, "max_iterations": 10_001},
    ).status_code == 422


def test_monte_carlo_api_rejects_a_second_active_batch(monkeypatch) -> None:
    from simulator.app.services import monte_carlo_runner

    started = threading.Event()
    release = threading.Event()

    def slow_run(*_args, **_kwargs):
        started.set()
        release.wait(timeout=2.0)
        raise RuntimeError("finished test batch")

    monkeypatch.setattr(monte_carlo_runner, "run_monte_carlo", slow_run)
    client = TestClient(create_app())
    payload = {"scenario_name": "algorithm_only_flat", "run_count": 1}
    first = client.post("/api/monte-carlo/runs", json=payload)
    assert first.status_code == 200
    assert started.wait(timeout=1.0)

    second = client.post("/api/monte-carlo/runs", json=payload)
    assert second.status_code == 409
    release.set()
    _wait_for_monte_carlo_terminal(client, first.json()["batch_id"])


def test_monte_carlo_manager_retains_only_recent_terminal_batches() -> None:
    from simulator.app.services.monte_carlo_runner import (
        MAX_TERMINAL_BATCHES,
        MonteCarloBatchRecord,
        MonteCarloRunManager,
    )

    manager = MonteCarloRunManager(simulator_run_manager=None)
    for index in range(MAX_TERMINAL_BATCHES + 1):
        batch_id = f"batch-{index}"
        manager._records[batch_id] = MonteCarloBatchRecord(
            batch_id=batch_id,
            base_seed=index,
            status="completed",
            progress={},
        )
        manager._cancel_events[batch_id] = threading.Event()
        manager._subscribers[batch_id] = []
        manager._last_published_at[batch_id] = 0.0

    with manager._lock:
        manager._evict_terminal_batches_locked()

    assert manager.get_batch("batch-0") is None
    assert manager.get_batch(f"batch-{MAX_TERMINAL_BATCHES}") is not None
    assert len(manager._records) == MAX_TERMINAL_BATCHES


def test_monte_carlo_manager_shutdown_cancels_and_joins_workers(monkeypatch) -> None:
    from simulator.app.schemas import MonteCarloRunRequest
    from simulator.app.services import monte_carlo_runner

    manager = create_app().state.monte_carlo_manager

    class HoldingThread:
        instances = []

        def __init__(self, *, target, args, daemon) -> None:
            self.target = target
            self.args = args
            self.daemon = daemon
            self.alive = True
            self.lock_was_available = False
            self.instances.append(self)

        def start(self) -> None:
            pass

        def join(self, timeout=None) -> None:
            self.lock_was_available = manager._lock.acquire(blocking=False)
            if self.lock_was_available:
                manager._lock.release()
            self.alive = False

        def is_alive(self) -> bool:
            return self.alive

    monkeypatch.setattr(monte_carlo_runner.threading, "Thread", HoldingThread)
    payload = MonteCarloRunRequest(
        scenario_name="algorithm_only_flat",
        run_count=1,
        base_seed=1,
        max_iterations=1,
    )
    batch = manager.start_batch(payload)

    assert manager.shutdown(timeout=1.0) is True
    worker = HoldingThread.instances[0]
    assert worker.lock_was_available is True
    assert manager._cancel_events[batch.batch_id].is_set()
    with pytest.raises(monte_carlo_runner.MonteCarloBatchConflictError):
        manager.start_batch(payload)


def test_monte_carlo_shutdown_aborts_a_batch_still_being_prepared(monkeypatch) -> None:
    from simulator.app.schemas import MonteCarloRunRequest
    from simulator.app.services import monte_carlo_runner

    manager = create_app().state.monte_carlo_manager
    entered_build = threading.Event()
    release_build = threading.Event()
    original_build = manager.simulator_run_manager.build_run_configuration
    errors = []

    def blocking_build(*args, **kwargs):
        entered_build.set()
        assert release_build.wait(timeout=1.0)
        return original_build(*args, **kwargs)

    monkeypatch.setattr(
        manager.simulator_run_manager,
        "build_run_configuration",
        blocking_build,
    )
    payload = MonteCarloRunRequest(
        scenario_name="algorithm_only_flat",
        run_count=1,
        base_seed=1,
        max_iterations=1,
    )

    def start_batch() -> None:
        try:
            manager.start_batch(payload)
        except Exception as exc:
            errors.append(exc)

    starter = threading.Thread(target=start_batch)
    starter.start()
    assert entered_build.wait(timeout=1.0)
    assert manager.shutdown(timeout=0.0) is True
    release_build.set()
    starter.join(timeout=1.0)

    assert len(errors) == 1
    assert isinstance(errors[0], monte_carlo_runner.MonteCarloBatchConflictError)
    assert manager._active_batch_ids == set()
    assert manager._cancel_events == {}
    assert manager._records == {}
    assert manager._workers == {}


def test_monte_carlo_start_failure_rolls_back_manager_state(monkeypatch) -> None:
    from simulator.app.schemas import MonteCarloRunRequest
    from simulator.app.services import monte_carlo_runner

    manager = create_app().state.monte_carlo_manager

    class FailingThread:
        def __init__(self, **_kwargs) -> None:
            pass

        def start(self) -> None:
            raise RuntimeError("cannot start worker")

    monkeypatch.setattr(monte_carlo_runner.threading, "Thread", FailingThread)
    payload = MonteCarloRunRequest(
        scenario_name="algorithm_only_flat",
        run_count=1,
        base_seed=1,
        max_iterations=1,
    )

    with pytest.raises(RuntimeError, match="cannot start worker"):
        manager.start_batch(payload)

    assert manager._active_batch_ids == set()
    assert manager._cancel_events == {}
    assert manager._records == {}
    assert manager._workers == {}


def test_app_lifespan_shuts_down_monte_carlo_manager(monkeypatch) -> None:
    from simulator.app import main as app_main

    app = create_app()
    calls = []
    run_sync_calls = []

    async def run_sync(function):
        run_sync_calls.append(function)
        return function()

    monkeypatch.setattr(
        app.state.monte_carlo_manager,
        "shutdown",
        lambda: calls.append(True) or True,
    )
    monkeypatch.setattr(app_main.to_thread, "run_sync", run_sync)

    with TestClient(app):
        pass

    assert calls == [True]
    assert len(run_sync_calls) == 1


def test_app_lifespan_shuts_down_after_run_phase_exception(monkeypatch) -> None:
    from simulator.app import main as app_main

    app = create_app()
    calls = []

    async def run_sync(function):
        return function()

    monkeypatch.setattr(
        app.state.monte_carlo_manager,
        "shutdown",
        lambda: calls.append(True) or True,
    )
    monkeypatch.setattr(app_main.to_thread, "run_sync", run_sync)

    with pytest.raises(RuntimeError, match="run phase failed"):
        with TestClient(app):
            raise RuntimeError("run phase failed")

    assert calls == [True]


def test_monte_carlo_terminal_sse_reconnect_starts_with_snapshot() -> None:
    client = TestClient(create_app())
    created = client.post(
        "/api/monte-carlo/runs",
        json={
            "scenario_name": "algorithm_only_flat",
            "run_count": 1,
            "base_seed": 90,
            "max_iterations": 1,
        },
    ).json()
    _wait_for_monte_carlo_terminal(client, created["batch_id"])

    event_name = None
    event_data = None
    with client.stream(
        "GET",
        f"/api/monte-carlo/runs/{created['batch_id']}/events",
    ) as response:
        assert response.status_code == 200
        for line in response.iter_lines():
            if line.startswith("event: "):
                event_name = line.removeprefix("event: ")
            elif line.startswith("data: "):
                event_data = json.loads(line.removeprefix("data: "))

    assert event_name == "snapshot"
    assert event_data["status"] == "completed"
    assert event_data["progress"]["batch_progress"] == 1.0


def test_monte_carlo_sse_uses_incremental_result_payloads() -> None:
    from simulator.app.services.monte_carlo_runner import (
        MonteCarloBatchRecord,
        MonteCarloRunManager,
    )

    manager = MonteCarloRunManager(simulator_run_manager=None)
    record = MonteCarloBatchRecord(
        batch_id="batch",
        base_seed=10,
        status="running",
        progress={},
        run_results=[{"run_number": 1, "seed": 10}],
    )
    subscriber = queue.Queue()
    manager._records[record.batch_id] = record
    manager._cancel_events[record.batch_id] = threading.Event()
    manager._subscribers[record.batch_id] = [subscriber]
    manager._last_published_at[record.batch_id] = float("-inf")

    manager._publish(record.batch_id, "progress", force=True)
    progress_message = subscriber.get_nowait()
    assert "run_results" not in progress_message["data"]

    record.run_results.append({"run_number": 2, "seed": 11})
    manager._publish(record.batch_id, "run_result", force=True)
    result_message = subscriber.get_nowait()
    assert "run_results" not in result_message["data"]
    assert result_message["data"]["run_result"] == {"run_number": 2, "seed": 11}

    record.status = "completed"
    snapshot = next(manager.stream_events(record.batch_id))
    assert snapshot["event"] == "snapshot"
    assert snapshot["data"]["run_results"] == [
        {"run_number": 1, "seed": 10},
        {"run_number": 2, "seed": 11},
    ]


def test_web_run_request_types_share_override_conversion() -> None:
    from simulator.app.schemas import MonteCarloRunRequest, RunRequest
    from simulator.app.services.run_overrides import build_simulation_run_overrides

    values = {
        "scenario_name": "algorithm_only",
        "spatial_dimension": "3d",
        "control_algorithm": "local_pair_relative_ekf",
        "max_iterations": 42,
        "structure_scale": 9.0,
        "structure_translation_xyz": (1.0, 2.0, 3.0),
        "structure_rotation_rpy_deg": (10.0, 20.0, 30.0),
        "relative_altitude_weight": 1.75,
        "distance_noise_std": 0.1,
        "distance_bias_std": 0.12,
        "range_bias_profile": "bp400_empirical",
    }
    run_overrides = build_simulation_run_overrides(RunRequest(seed=3, **values))
    batch_overrides = build_simulation_run_overrides(MonteCarloRunRequest(run_count=2, **values))

    assert run_overrides == batch_overrides


def test_monte_carlo_cancel_stops_active_batch(monkeypatch) -> None:
    from simulator.app.services import monte_carlo_runner
    from simulator.app.monte_carlo import (
        MetricStatistics,
        MonteCarloResult,
        MonteCarloSummary,
    )

    started = threading.Event()

    def cancellable_run(*_args, should_cancel, **_kwargs):
        started.set()
        deadline = time.time() + 2.0
        while not should_cancel() and time.time() < deadline:
            time.sleep(0.005)
        empty = MetricStatistics(0, None, None, None, None, None, None, None)
        return MonteCarloResult(
            base_seed=1,
            evaluation_metric="mae",
            requested_run_count=2,
            status="cancelled",
            elapsed_seconds=0.01,
            runs=(),
            summary=MonteCarloSummary(0, 0, 0, empty, empty, empty, empty),
        )

    monkeypatch.setattr(monte_carlo_runner, "run_monte_carlo", cancellable_run)
    client = TestClient(create_app())
    created = client.post(
        "/api/monte-carlo/runs",
        json={
            "scenario_name": "algorithm_only_flat",
            "run_count": 2,
            "base_seed": 1,
            "max_iterations": 10,
        },
    ).json()
    assert started.wait(timeout=1.0)

    cancel_response = client.post(
        f"/api/monte-carlo/runs/{created['batch_id']}/cancel"
    )
    assert cancel_response.status_code == 200
    assert cancel_response.json()["cancellation_requested"] is True
    terminal = _wait_for_monte_carlo_terminal(client, created["batch_id"])
    assert terminal["status"] == "cancelled"


def test_monte_carlo_result_is_unavailable_while_running(monkeypatch) -> None:
    from simulator.app.services import monte_carlo_runner
    from simulator.app.monte_carlo import (
        MetricStatistics,
        MonteCarloResult,
        MonteCarloSummary,
    )

    started = threading.Event()
    release = threading.Event()

    def slow_run(*_args, **_kwargs):
        started.set()
        release.wait(timeout=2.0)
        empty = MetricStatistics(0, None, None, None, None, None, None, None)
        return MonteCarloResult(
            base_seed=1,
            evaluation_metric="mae",
            requested_run_count=1,
            status="cancelled",
            elapsed_seconds=0.0,
            runs=(),
            summary=MonteCarloSummary(
                successful_count=0,
                failed_count=0,
                cancelled_count=0,
                final_evaluation_value=empty,
                minimum_evaluation_value=empty,
                mean_evaluation_value=empty,
                duration_seconds=empty,
            ),
        )

    monkeypatch.setattr(monte_carlo_runner, "run_monte_carlo", slow_run)
    client = TestClient(create_app())
    created = client.post(
        "/api/monte-carlo/runs",
        json={
            "scenario_name": "algorithm_only_flat",
            "run_count": 1,
            "max_iterations": 1,
        },
    ).json()
    assert started.wait(timeout=1.0)
    try:
        assert client.get(
            f"/api/monte-carlo/runs/{created['batch_id']}/result"
        ).status_code == 409
    finally:
        release.set()


def test_options_endpoint_lists_presets_and_config_fields() -> None:
    client = TestClient(create_app())
    response = client.get("/api/options")
    assert response.status_code == 200
    payload = response.json()
    assert "algorithm_only" in payload["scenario_names"]
    assert "local_pair_relative_ekf" in payload["control_algorithms"]
    assert payload["ekf_backends"] == ["python", "c"]
    assert payload["guidance_backends"] == ["python", "c"]
    assert payload["guidance_runtime_backends"] == ["python", "c"]
    assert payload["evaluation_metrics"] == ["mae", "rmse"]
    assert "loss_types" not in payload
    assert "chunk_units" not in payload
    assert any(field["name"] == "max_iterations" for field in payload["configurable_fields"])
    assert any(field["name"] == "compute_point_error" for field in payload["configurable_fields"])
    assert all(field["name"] != "chunk_unit" for field in payload["configurable_fields"])
    defaults = {field["name"]: field["default"] for field in payload["configurable_fields"]}
    assert defaults["max_iterations"] == 30000
    assert defaults["dt"] == 0.01
    assert defaults["control_update_rate_hz"] == 10.0
    assert defaults["structure_scale"] == 12.0
    assert defaults["spatial_dimension"] == "2d"
    assert payload["spatial_dimensions"] == ["2d", "3d"]
    assert defaults["compute_point_error"] is False
    assert defaults["ekf_backend"] == "c"
    assert defaults["guidance_backend"] == "c"
    assert defaults["guidance_runtime_backend"] == "c"
    assert defaults["evaluation_metric"] == "mae"
    assert defaults["relative_altitude_weight"] == 1.0
    assert defaults["distance_bias_std"] == 0.0
    assert defaults["range_bias_profile"] == "none"
    assert payload["range_bias_profiles"] == [
        "none",
        "aps011_ch2_prf64",
        "bp400_empirical",
    ]


def test_options_expose_scenario_defaults() -> None:
    client = TestClient(create_app())
    payload = client.get("/api/options").json()
    defaults = payload["scenario_defaults"]
    assert defaults["algorithm_only"]["initialization_mode"] == "random_uniform"
    assert defaults["algorithm_only"]["uniform_half_range"] == 12.0
    assert defaults["defaults_with_overrides"]["uniform_half_range"] == 8.0
    assert defaults["mixed_control_demo"]["initialization_mode"] == "explicit"
    assert defaults["mixed_control_demo"]["uniform_half_range"] is None


def test_scenario_editor_options_expose_parameterized_structure_limit() -> None:
    client = TestClient(create_app())

    payload = client.get("/api/scenarios").json()

    assert payload["max_parameterized_points"] == 256


def test_uniform_half_range_overrides_scenario_preset() -> None:
    from simulator.app.schemas import RunRequest
    from simulator.app.services.simulator_runner import SimulatorRunManager

    manager = SimulatorRunManager()
    run_config = manager._build_run_configuration(
        RunRequest(scenario_name="algorithm_only", uniform_half_range=25.0)
    )
    assert run_config.scenario.initialization.half_range == 25.0

    # Without an explicit value the scenario's own half-range is preserved.
    run_config = manager._build_run_configuration(RunRequest(scenario_name="algorithm_only"))
    assert run_config.scenario.initialization.half_range == 12.0


def test_control_update_rate_maps_into_runtime_config_and_metadata() -> None:
    from simulator.app.schemas import RunRequest
    from simulator.app.services.simulator_runner import SimulatorRunManager

    manager = SimulatorRunManager()
    payload = RunRequest(scenario_name="algorithm_only", control_update_rate_hz=4.0)
    run_config = manager._build_run_configuration(payload)

    assert run_config.cfg.runtime.control_update_rate_hz == 4.0

    metadata = manager._build_job_metadata(payload, resolved_cfg=run_config.cfg)
    assert metadata["control_update_rate_hz"] == 4.0


def test_relative_altitude_weight_maps_into_runtime_config_and_metadata() -> None:
    from simulator.app.schemas import RunRequest
    from simulator.app.services.simulator_runner import SimulatorRunManager

    manager = SimulatorRunManager()
    payload = RunRequest(
        scenario_name="algorithm_only",
        relative_altitude_weight=1.75,
    )
    run_config = manager._build_run_configuration(payload)

    assert run_config.cfg.runtime.relative_altitude_weight == 1.75
    metadata = manager._build_job_metadata(payload, resolved_cfg=run_config.cfg)
    assert metadata["relative_altitude_weight"] == 1.75


def test_distance_bias_std_maps_into_sensor_config_and_metadata() -> None:
    from simulator.app.schemas import RunRequest
    from simulator.app.services.simulator_runner import SimulatorRunManager

    manager = SimulatorRunManager()
    payload = RunRequest(
        scenario_name="algorithm_only",
        distance_bias_std=0.12,
    )
    run_config = manager._build_run_configuration(payload)

    assert run_config.cfg.sensors.distance_bias_std == 0.12
    metadata = manager._build_job_metadata(payload, resolved_cfg=run_config.cfg)
    assert metadata["distance_bias_std"] == 0.12


def test_range_bias_profile_maps_into_sensor_config_and_metadata() -> None:
    from simulator.config import RangeBiasProfile
    from simulator.app.schemas import RunRequest
    from simulator.app.services.simulator_runner import SimulatorRunManager

    manager = SimulatorRunManager()
    payload = RunRequest(
        scenario_name="algorithm_only",
        range_bias_profile="bp400_empirical",
    )
    run_config = manager._build_run_configuration(payload)

    assert run_config.cfg.sensors.range_bias_profile is RangeBiasProfile.BP400_EMPIRICAL
    metadata = manager._build_job_metadata(payload, resolved_cfg=run_config.cfg)
    assert metadata["range_bias_profile"] == "bp400_empirical"


def test_ekf_backend_maps_into_runtime_config_and_metadata() -> None:
    from simulator.config import EkfBackend
    from simulator.app.schemas import RunRequest
    from simulator.app.services.simulator_runner import SimulatorRunManager

    manager = SimulatorRunManager()
    payload = RunRequest(scenario_name="algorithm_only", ekf_backend="c")
    run_config = manager._build_run_configuration(payload)

    assert run_config.cfg.runtime.ekf_backend is EkfBackend.C
    metadata = manager._build_job_metadata(payload, resolved_cfg=run_config.cfg)
    assert metadata["ekf_backend"] == "c"


def test_guidance_backend_maps_into_runtime_config_and_metadata() -> None:
    from simulator.config import GuidanceBackend
    from simulator.app.schemas import RunRequest
    from simulator.app.services.simulator_runner import SimulatorRunManager

    manager = SimulatorRunManager()
    payload = RunRequest(scenario_name="algorithm_only", guidance_backend="c")
    run_config = manager._build_run_configuration(payload)

    assert run_config.cfg.runtime.guidance_backend is GuidanceBackend.C
    metadata = manager._build_job_metadata(payload, resolved_cfg=run_config.cfg)
    assert metadata["guidance_backend"] == "c"


def test_guidance_runtime_backend_maps_into_config_and_metadata() -> None:
    from simulator.config import GuidanceBackend, GuidanceRuntimeBackend
    from simulator.app.schemas import RunRequest
    from simulator.app.services.simulator_runner import SimulatorRunManager

    manager = SimulatorRunManager()
    payload = RunRequest(
        scenario_name="algorithm_only",
        guidance_backend="c",
        guidance_runtime_backend="c",
    )
    run_config = manager._build_run_configuration(payload)

    assert run_config.cfg.runtime.guidance_backend is GuidanceBackend.C
    assert (
        run_config.cfg.runtime.guidance_runtime_backend
        is GuidanceRuntimeBackend.C
    )
    metadata = manager._build_job_metadata(payload, resolved_cfg=run_config.cfg)
    assert metadata["guidance_runtime_backend"] == "c"


def test_c_guidance_runtime_rejects_python_guidance() -> None:
    from simulator.app.schemas import RunRequest
    from simulator.app.services.simulator_runner import SimulatorRunManager

    manager = SimulatorRunManager()
    payload = RunRequest(
        scenario_name="algorithm_only",
        guidance_backend="python",
        guidance_runtime_backend="c",
    )

    with pytest.raises(ValueError, match="guidance_runtime_backend='c'"):
        manager._build_run_configuration(payload)


def test_history_endpoint_returns_frames_so_far() -> None:
    client = TestClient(create_app())
    assert client.get("/api/runs/missing-job/history").status_code == 404

    create_response = client.post(
        "/api/runs",
        json={"scenario_name": "algorithm_only", "seed": 7, "max_iterations": 4},
    )
    job_id = create_response.json()["job_id"]
    _wait_for_terminal_state(client, job_id)

    history = client.get(f"/api/runs/{job_id}/history").json()
    assert history["job_id"] == job_id
    assert history["frame_count"] == 4
    assert history["dt"] is not None
    # Point-major: n_points lists, each with frame_count positions of 3 axes.
    assert len(history["position_history"]) > 0
    assert len(history["position_history"][0]) == 4
    assert len(history["position_history"][0][0]) == 3
    assert len(history["communication_history"]) == 4
    assert all(all(frame) for frame in history["communication_history"])


def test_run_lifecycle_completes_and_returns_result() -> None:
    client = TestClient(create_app())
    create_response = client.post(
        "/api/runs",
        json={
            "scenario_name": "algorithm_only",
            "seed": 7,
            "max_iterations": 4,
            "distance_noise_std": 0.0,
            "structure_scale": 2.0,
        },
    )
    assert create_response.status_code == 200
    job_id = create_response.json()["job_id"]

    terminal = _wait_for_terminal_state(client, job_id)
    assert terminal["status"] == "completed"
    assert terminal["progress"] == 1.0
    assert terminal["has_result"] is True

    result_response = client.get(f"/api/runs/{job_id}/result")
    assert result_response.status_code == 200
    result = result_response.json()
    assert result["status"] == "completed"
    assert result["metadata"]["scenario_name"] == "algorithm_only"
    assert result["metadata"]["max_iterations"] == 4
    assert result["metadata"]["compute_point_error"] is False
    assert result["metadata"]["evaluation_metric"] == "mae"
    assert "loss_history" not in result
    assert "point_error_history" not in result
    assert set(result["evaluation_histories"]) == {"mae", "rmse"}
    assert len(result["evaluation_histories"]["mae"]) == 4
    assert len(result["evaluation_histories"]["rmse"]) == 4
    assert result["point_error_histories"] == {}
    assert result["summary"]["point_count"] > 0
    assert result["summary"]["frame_count"] > 0
    assert result["summary"]["relative_altitude_rmse_m"] >= 0.0
    assert len(result["final_positions"]) == result["summary"]["point_count"]
    assert len(result["position_history"]) == result["summary"]["point_count"]
    assert len(result["communication_history"]) == result["summary"]["frame_count"]
    assert result["performance"]["iterations_per_second"] > 0.0
    assert result["performance"]["active_wall_seconds"] > 0.0
    assert result["performance"]["realtime_factor"] == pytest.approx(
        result["performance"]["iterations_per_second"] * result["metadata"]["dt"],
    )
    assert result["performance"]["ekf_event_count"] >= 0
    assert result["performance"]["guidance_update_count"] >= 0
    assert "ekf_microseconds_per_event" in result["performance"]
    assert "guidance_microseconds_per_update" in result["performance"]


@pytest.mark.parametrize("field_value", ["mse", "not-a-metric"])
def test_run_rejects_unsupported_evaluation_metric(field_value: str) -> None:
    client = TestClient(create_app())
    response = client.post(
        "/api/runs",
        json={"scenario_name": "algorithm_only", "evaluation_metric": field_value},
    )

    assert response.status_code == 422


def test_run_rejects_removed_loss_type_field() -> None:
    client = TestClient(create_app())
    response = client.post(
        "/api/runs",
        json={"scenario_name": "algorithm_only", "loss_type": "mae"},
    )

    assert response.status_code == 422


def test_blank_seed_is_resolved_and_can_reproduce_the_run(monkeypatch) -> None:
    from simulator.app.services import simulator_runner

    resolved_seed = 3_735_928_559
    monkeypatch.setattr(simulator_runner.secrets, "randbits", lambda bits: resolved_seed)
    client = TestClient(create_app())

    first_response = client.post(
        "/api/runs",
        json={"scenario_name": "algorithm_only", "max_iterations": 4},
    )
    assert first_response.status_code == 200
    first_job_id = first_response.json()["job_id"]
    _wait_for_terminal_state(client, first_job_id)
    first_result = client.get(f"/api/runs/{first_job_id}/result").json()

    assert first_result["metadata"]["seed"] == resolved_seed

    replay_response = client.post(
        "/api/runs",
        json={
            "scenario_name": "algorithm_only",
            "seed": resolved_seed,
            "max_iterations": 4,
        },
    )
    assert replay_response.status_code == 200
    replay_job_id = replay_response.json()["job_id"]
    _wait_for_terminal_state(client, replay_job_id)
    replay_result = client.get(f"/api/runs/{replay_job_id}/result").json()

    assert replay_result["position_history"] == first_result["position_history"]


def test_sse_stream_emits_iteration_and_completed_events() -> None:
    client = TestClient(create_app())
    create_response = client.post(
        "/api/runs",
        json={
            "scenario_name": "algorithm_only",
            "seed": 11,
            "max_iterations": 4,
            "distance_noise_std": 0.0,
        },
    )
    assert create_response.status_code == 200
    job_id = create_response.json()["job_id"]

    messages = _collect_sse_messages(client, job_id)
    event_names = [message["event"] for message in messages]
    assert event_names[0] == "metadata"
    assert event_names.count("metadata") == 1
    assert event_names[-1] == "completed"
    iteration_messages = [message for message in messages if message["event"] == "iteration"]
    for iteration_message in iteration_messages:
        assert iteration_message["data"]["status"] == "running"
        assert iteration_message["data"]["points"]
        assert all(iteration_message["data"]["communication_enabled"])
        assert set(iteration_message["data"]["evaluation_metrics"]) == {"mae", "rmse"}
        assert iteration_message["data"]["point_errors_by_metric"] == {}
        assert "point_error_summaries" not in iteration_message["data"]
        assert "loss" not in iteration_message["data"]
        assert "point_errors" not in iteration_message["data"]
        assert iteration_message["data"]["max_iterations"] == 4
        assert "metadata" not in iteration_message["data"]
        assert "performance" in iteration_message["data"]
        iteration_rate = iteration_message["data"]["performance"]["iterations_per_second"]
        if iteration_rate is not None:
            assert iteration_rate > 0.0
    assert messages[0]["data"]["metadata"]["max_iterations"] == 4
    assert messages[0]["data"]["metadata"]["compute_point_error"] is False
    completed_message = messages[-1]
    assert "metadata" not in completed_message["data"]
    assert "position_history" not in completed_message["data"]
    assert "loss_history" not in completed_message["data"]
    assert completed_message["data"]["points"]
    assert all(completed_message["data"]["communication_enabled"])
    assert completed_message["data"]["performance"]["iterations_per_second"] > 0.0
    assert completed_message["data"]["performance"]["ekf_event_count"] > 0
    assert completed_message["data"]["performance"]["ekf_microseconds_per_event"] > 0.0
    assert completed_message["data"]["performance"]["guidance_update_count"] > 0
    assert completed_message["data"]["performance"]["guidance_microseconds_per_update"] > 0.0


def test_late_sse_subscriber_receives_metadata_before_completed() -> None:
    client = TestClient(create_app())
    create_response = client.post(
        "/api/runs",
        json={
            "scenario_name": "algorithm_only",
            "seed": 17,
            "max_iterations": 1,
            "distance_noise_std": 0.0,
            "evaluation_metric": "rmse",
        },
    )
    assert create_response.status_code == 200
    job_id = create_response.json()["job_id"]
    _wait_for_terminal_state(client, job_id)

    messages = _collect_sse_messages(client, job_id)

    assert [message["event"] for message in messages] == ["metadata", "completed"]
    assert messages[0]["data"]["metadata"]["evaluation_metric"] == "rmse"
    assert messages[1]["data"]["job_id"] == job_id


def test_web_result_tracks_communication_failure_and_recovery() -> None:
    from simulator.core.structures import StructureType
    from simulator.scenarios import (
        InitialStateSpec,
        IterationAt,
        PointPlan,
        Scenario,
        SetCommunication,
        TransitionRule,
    )

    app = create_app()
    manager = app.state.run_manager
    manager.scenario_builders["communication_failure"] = lambda: Scenario(
        name="communication_failure",
        structure=StructureType.Predefined("line"),
        initialization=InitialStateSpec(mode="desired"),
        defaults=PointPlan(
            initial_mode="frozen",
            transitions=[
                TransitionRule(
                    when=IterationAt(1),
                    then=SetCommunication(enabled=False, point_index=1),
                ),
                TransitionRule(
                    when=IterationAt(3),
                    then=SetCommunication(enabled=True, point_index=1),
                ),
            ],
        ),
    )
    client = TestClient(app)
    create_response = client.post(
        "/api/runs",
        json={
            "scenario_name": "communication_failure",
            "max_iterations": 5,
            "dt": 0.1,
            "control_update_rate_hz": 10.0,
            "distance_update_rate_hz": 10.0,
            "acceleration_update_rate_hz": 10.0,
            "barometer_update_rate_hz": 10.0,
            "ekf_initialization": "true_state",
        },
    )
    job_id = create_response.json()["job_id"]
    _wait_for_terminal_state(client, job_id)

    result = client.get(f"/api/runs/{job_id}/result").json()
    assert result["communication_history"] == [
        [True, True],
        [True, True],
        [True, False],
        [True, False],
        [True, True],
    ]
    history = client.get(f"/api/runs/{job_id}/history").json()
    assert history["communication_history"] == result["communication_history"]


def test_run_with_compute_point_error_true_returns_point_error_history() -> None:
    client = TestClient(create_app())
    create_response = client.post(
        "/api/runs",
        json={
            "scenario_name": "algorithm_only",
            "seed": 13,
            "max_iterations": 4,
            "distance_noise_std": 0.0,
            "compute_point_error": True,
        },
    )
    assert create_response.status_code == 200
    job_id = create_response.json()["job_id"]

    _wait_for_terminal_state(client, job_id)
    result = client.get(f"/api/runs/{job_id}/result").json()
    history = client.get(f"/api/runs/{job_id}/history").json()

    assert result["metadata"]["compute_point_error"] is True
    assert "point_error_history" not in result
    assert "point_error_history" not in history
    assert set(result["point_error_histories"]) == {"mae", "rmse"}
    assert "point_error_stddev_histories" not in result
    assert len(result["point_error_histories"]["mae"]) == 4
    assert len(result["point_error_histories"]["rmse"]) == 4
    assert all(isinstance(frame, list) for frame in result["point_error_histories"]["mae"])
    assert len(result["point_error_stddev_history"]) == 4
    assert result["evaluation_histories"] == history["evaluation_histories"]
    assert result["point_error_histories"] == history["point_error_histories"]
    assert result["point_error_stddev_history"] == history["point_error_stddev_history"]


def test_sse_endpoint_rejects_unknown_job() -> None:
    client = TestClient(create_app())
    response = client.get("/api/runs/missing-job/events")
    assert response.status_code == 404
    assert "was not found" in response.json()["detail"]


def test_rmse_run_omits_point_error_stddev_history() -> None:
    client = TestClient(create_app())
    create_response = client.post(
        "/api/runs",
        json={
            "scenario_name": "algorithm_only",
            "seed": 13,
            "max_iterations": 2,
            "distance_noise_std": 0.0,
            "compute_point_error": True,
            "evaluation_metric": "rmse",
        },
    )
    assert create_response.status_code == 200
    job_id = create_response.json()["job_id"]

    _wait_for_terminal_state(client, job_id)
    result = client.get(f"/api/runs/{job_id}/result").json()
    assert result["point_error_stddev_history"] == []


def test_invalid_request_returns_clear_validation_error() -> None:
    client = TestClient(create_app())
    response = client.post(
        "/api/runs",
        json={
            "scenario_name": "algorithm_only",
            "max_iterations": 0,
        },
    )
    assert response.status_code == 422
    detail = response.json()["detail"]
    assert any("max_iterations" in str(item) for item in detail)


def test_negative_seed_is_rejected_before_run_creation() -> None:
    client = TestClient(create_app())

    response = client.post(
        "/api/runs",
        json={
            "scenario_name": "algorithm_only",
            "seed": -1,
        },
    )

    assert response.status_code == 422
    detail = response.json()["detail"]
    assert any("seed" in str(item) for item in detail)


def test_acceleration_lag_tau_allows_zero() -> None:
    client = TestClient(create_app())
    response = client.post(
        "/api/runs",
        json={
            "scenario_name": "algorithm_only",
            "max_iterations": 1,
            "acceleration_lag_tau": 0.0,
        },
    )
    assert response.status_code == 200


def test_loss_threshold_allows_zero() -> None:
    client = TestClient(create_app())
    response = client.post(
        "/api/runs",
        json={
            "scenario_name": "algorithm_only",
            "max_iterations": 1,
            "loss_threshold": 0.0,
        },
    )
    assert response.status_code == 200


def test_failed_run_surfaces_structured_error() -> None:
    app = create_app()
    app.state.run_manager.scenario_builders["broken"] = lambda: (_ for _ in ()).throw(RuntimeError("boom"))
    client = TestClient(app)

    create_response = client.post("/api/runs", json={"scenario_name": "broken", "max_iterations": 2})
    assert create_response.status_code == 200
    job_id = create_response.json()["job_id"]

    terminal = _wait_for_terminal_state(client, job_id)
    assert terminal["status"] == "failed"
    assert terminal["error"]["type"] == "RuntimeError"
    assert "boom" in terminal["error"]["message"]

    stream_messages = _collect_sse_messages(client, job_id)
    assert stream_messages[-1]["event"] == "failed"
    assert stream_messages[-1]["data"]["error"]["type"] == "RuntimeError"
