from __future__ import annotations

import time
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from fastapi.testclient import TestClient

from simulator.app.main import create_app
from simulator.app.schemas import RunRequest
from simulator.app.services.job_store import JobStore
from simulator.app.services.simulator_runner import SimulatorRunManager
from simulator.config import SimulationConfig
from simulator.core.engine import PointRuntimeState
from simulator.core.models import SimulationResult


class _FakeSimulationRunner:
    def __init__(
        self,
        simulation_inputs,
        callback=None,
        state_callback=None,
        should_stop=None,
        wait_if_paused=None,
        compute_point_error=True,
        profile_backends=False,
        retain_metric_histories=True,
    ) -> None:
        self.cfg = simulation_inputs.cfg
        self.callback = callback
        self.state_callback = state_callback
        self.should_stop = should_stop
        self.wait_if_paused = wait_if_paused
        self.compute_point_error = compute_point_error
        self.profile_backends = profile_backends
        self.retain_metric_histories = retain_metric_histories
        self.communication_history = []
        self.latest_evaluation_metrics = {}
        self.latest_point_errors_by_metric = {}
        self.latest_point_error_stddevs = None

    def run(self) -> SimulationResult:
        points = np.asarray([[1.0, 2.0, 3.0]], dtype=float)
        loss_history = []
        positions_history = []
        for iteration in range(int(self.cfg.runtime.max_iterations)):
            if self.wait_if_paused is not None:
                self.wait_if_paused()
            if self.should_stop is not None and self.should_stop():
                break
            frame_points = points + float(iteration)
            frame_loss = float(iteration) + 0.5
            self.latest_evaluation_metrics = {
                "mae": frame_loss,
                "rmse": frame_loss,
            }
            self.latest_point_errors_by_metric = {
                "mae": np.asarray([frame_loss], dtype=float),
                "rmse": np.asarray([frame_loss], dtype=float),
            } if self.compute_point_error else {}
            self.latest_point_error_stddevs = (
                np.asarray([0.0], dtype=float) if self.compute_point_error else None
            )
            if self.callback is not None:
                self.callback(frame_points, frame_loss)
            communication_enabled = np.ones(frame_points.shape[0], dtype=bool)
            self.communication_history.append(communication_enabled)
            if self.state_callback is not None:
                self.state_callback(
                    PointRuntimeState(
                        it=iteration,
                        positions=frame_points,
                        communication_enabled=communication_enabled,
                    ),
                    frame_loss,
                )
            positions_history.append(frame_points.copy())
            loss_history.append(frame_loss)
            time.sleep(0.01)
        if positions_history:
            positions_array = np.transpose(np.stack(positions_history, axis=0), (1, 0, 2))
        else:
            positions_array = points[:, None, :]
        return SimulationResult(
            positions_history=positions_array,
            loss_history=np.asarray(loss_history, dtype=float),
            communication_history=np.asarray(self.communication_history, dtype=bool)
            if self.communication_history
            else None,
        )


class _FailingSimulationRunner:
    def __init__(
        self,
        simulation_inputs,
        callback=None,
        state_callback=None,
        should_stop=None,
        wait_if_paused=None,
        compute_point_error=True,
        profile_backends=False,
        retain_metric_histories=True,
    ) -> None:
        del simulation_inputs
        del callback
        del state_callback
        del should_stop
        del wait_if_paused
        del compute_point_error
        del profile_backends
        del retain_metric_histories

    def run(self) -> SimulationResult:
        raise RuntimeError("simulated failure")


def _fake_prepare_simulation_inputs(run_config):
    return SimpleNamespace(
        cfg=run_config.cfg,
        targets=SimpleNamespace(
            desired_distances=np.asarray([[0.0]], dtype=float),
            desired_relative_altitudes=np.asarray([[0.0]], dtype=float),
        ),
        scenario_adapter=SimpleNamespace(
            num_points=1,
            mode_for_point=lambda index: "algorithm",
        ),
    )


def _create_payload(*, max_iterations: int = 20, **overrides) -> dict:
    payload = {
        "scenario_name": "algorithm_only",
        "max_iterations": max_iterations,
    }
    payload.update(overrides)
    return payload


class WebResetCancellationTests(unittest.TestCase):
    def test_run_manager_uses_high_resolution_clock_by_default(self) -> None:
        manager = SimulatorRunManager()

        self.assertIs(manager._clock, time.perf_counter)

    def _wait_for_status(self, client: TestClient, job_id: str, expected: str, timeout_s: float = 1.5) -> dict:
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            response = client.get(f"/api/runs/{job_id}")
            self.assertEqual(response.status_code, 200)
            payload = response.json()
            if payload["status"] == expected:
                return payload
            time.sleep(0.01)
        self.fail(f"Timed out waiting for status '{expected}'")

    def _wait_for_playback_phase(self, client: TestClient, job_id: str, expected: str, timeout_s: float = 1.5) -> dict:
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            response = client.get(f"/api/runs/{job_id}")
            self.assertEqual(response.status_code, 200)
            payload = response.json()
            if payload["playback_phase"] == expected:
                return payload
            time.sleep(0.01)
        self.fail(f"Timed out waiting for playback phase '{expected}'")

    def test_realtime_events_are_sampled_but_full_history_is_retained(self) -> None:
        clock_values = iter(index / 1000.0 for index in range(100))
        manager = SimulatorRunManager(clock=lambda: next(clock_values), display_fps=60.0)
        published_events: list[dict] = []
        original_publish = manager.job_store.publish_event

        def capture_event(job_id: str, *, event: str, data: dict) -> None:
            published_events.append({"event": event, "data": data})
            original_publish(job_id, event=event, data=data)

        manager.job_store.publish_event = capture_event
        with patch(
            "simulator.app.services.simulator_runner.prepare_simulation_inputs_for_scenario",
            side_effect=_fake_prepare_simulation_inputs,
        ), patch("simulator.app.services.simulator_runner.SimulationRunner", _FakeSimulationRunner):
            job = manager.start_run(RunRequest(scenario_name="algorithm_only", max_iterations=20))
            deadline = time.time() + 2.0
            while time.time() < deadline:
                snapshot = manager.get_job(job.job_id)
                if snapshot is not None and snapshot.status == "completed":
                    break
                time.sleep(0.01)
            else:
                self.fail("Timed out waiting for sampled realtime run")

        iteration_events = [item for item in published_events if item["event"] == "iteration"]
        self.assertGreaterEqual(len(iteration_events), 1)
        self.assertLessEqual(len(iteration_events), 3)
        self.assertEqual(iteration_events[0]["data"]["iteration_count"], 1)
        self.assertTrue(all("metadata" not in item["data"] for item in iteration_events))
        self.assertEqual(len(manager.job_store.get_history_frames(job.job_id) or []), 20)
        history_snapshot = manager.job_store.get_history_snapshot(job.job_id) or {}
        self.assertEqual(len(history_snapshot["evaluation_histories"]["mae"]), 20)
        self.assertEqual(len(history_snapshot["evaluation_histories"]["rmse"]), 20)
        self.assertNotIn("loss_history", history_snapshot)
        self.assertNotIn("point_error_history", history_snapshot)
        self.assertTrue(all("performance" in item["data"] for item in iteration_events))

    def test_postrun_performance_sampling_does_not_poll_the_clock_per_iteration(self) -> None:
        clock_call_count = 0

        def clock() -> float:
            nonlocal clock_call_count
            clock_call_count += 1
            return clock_call_count / 100.0

        manager = SimulatorRunManager(clock=clock)
        with patch(
            "simulator.app.services.simulator_runner.prepare_simulation_inputs_for_scenario",
            side_effect=_fake_prepare_simulation_inputs,
        ), patch("simulator.app.services.simulator_runner.SimulationRunner", _FakeSimulationRunner):
            job = manager.start_run(
                RunRequest(
                    scenario_name="algorithm_only",
                    max_iterations=20,
                    playback_mode="postrun",
                )
            )
            deadline = time.time() + 2.0
            while time.time() < deadline:
                snapshot = manager.get_job(job.job_id)
                if snapshot is not None and snapshot.status == "completed":
                    break
                time.sleep(0.01)
            else:
                self.fail("Timed out waiting for postrun performance sampling")

        self.assertLessEqual(clock_call_count, 5)
        self.assertIsNotNone(snapshot.performance)
        self.assertGreater(snapshot.performance["iterations_per_second"], 0.0)

    def test_missing_metric_history_fails_instead_of_recomputing(self) -> None:
        manager = SimulatorRunManager()
        original_snapshot = manager.job_store.get_history_snapshot

        def incomplete_snapshot(job_id: str) -> dict | None:
            snapshot = original_snapshot(job_id)
            if snapshot is not None:
                snapshot["evaluation_histories"].pop("rmse", None)
            return snapshot

        manager.job_store.get_history_snapshot = incomplete_snapshot
        with patch(
            "simulator.app.services.simulator_runner.prepare_simulation_inputs_for_scenario",
            side_effect=_fake_prepare_simulation_inputs,
        ), patch("simulator.app.services.simulator_runner.SimulationRunner", _FakeSimulationRunner):
            job = manager.start_run(RunRequest(scenario_name="algorithm_only", max_iterations=2))
            deadline = time.time() + 2.0
            while time.time() < deadline:
                snapshot = manager.get_job(job.job_id)
                if snapshot is not None and snapshot.status == "failed":
                    break
                time.sleep(0.01)
            else:
                self.fail("Timed out waiting for the invariant failure")

        self.assertEqual(snapshot.error["type"], "RuntimeError")
        self.assertEqual(snapshot.error["message"], "Evaluation histories are incomplete")

    def test_pause_wait_reports_only_the_time_spent_blocked(self) -> None:
        store = JobStore()
        job = store.create_job(metadata={}, max_iterations=1)
        store.mark_running(job.job_id)
        store.request_pause(job.job_id)
        wait_started = threading.Event()
        clock_values = iter((10.0, 15.0))

        def clock() -> float:
            wait_started.set()
            return next(clock_values)

        blocked_seconds: list[float] = []
        waiter = threading.Thread(
            target=lambda: blocked_seconds.append(
                store.wait_until_running(job.job_id, clock=clock)
            )
        )
        waiter.start()
        self.assertTrue(wait_started.wait(timeout=1.0))
        store.request_resume(job.job_id)
        waiter.join(timeout=1.0)

        self.assertFalse(waiter.is_alive())
        self.assertEqual(blocked_seconds, [5.0])

    def test_cancel_endpoint_marks_running_job_cancelled(self) -> None:
        with patch("simulator.app.services.simulator_runner.prepare_simulation_inputs_for_scenario", side_effect=_fake_prepare_simulation_inputs), patch(
            "simulator.app.services.simulator_runner.SimulationRunner",
            _FakeSimulationRunner,
        ):
            app = create_app()
            with TestClient(app) as client:
                create_response = client.post("/api/runs", json=_create_payload())
                self.assertEqual(create_response.status_code, 200)
                job_id = create_response.json()["job_id"]

                self._wait_for_status(client, job_id, "running")

                cancel_response = client.post(f"/api/runs/{job_id}/cancel")
                self.assertEqual(cancel_response.status_code, 200)
                self.assertTrue(cancel_response.json()["cancellation_requested"])

                cancelled_status = self._wait_for_status(client, job_id, "cancelled")
                self.assertLess(cancelled_status["iteration_count"], cancelled_status["max_iterations"])

                result_response = client.get(f"/api/runs/{job_id}/result")
                self.assertEqual(result_response.status_code, 409)

    def test_cancelled_job_stream_snapshot_is_terminal(self) -> None:
        with patch("simulator.app.services.simulator_runner.prepare_simulation_inputs_for_scenario", side_effect=_fake_prepare_simulation_inputs), patch(
            "simulator.app.services.simulator_runner.SimulationRunner",
            _FakeSimulationRunner,
        ):
            app = create_app()
            with TestClient(app) as client:
                create_response = client.post("/api/runs", json=_create_payload())
                job_id = create_response.json()["job_id"]

                self._wait_for_status(client, job_id, "running")
                client.post(f"/api/runs/{job_id}/cancel")
                self._wait_for_status(client, job_id, "cancelled")

                # The snapshot of a finished job is a few server-sent events
                # (metadata, then the terminal event); depending on the
                # HTTP stack they arrive in one chunk or several, so read
                # until the terminal event (or the end of the stream).
                with client.stream("GET", f"/api/runs/{job_id}/events") as response:
                    self.assertEqual(response.status_code, 200)
                    snapshot = ""
                    for chunk in response.iter_text():
                        snapshot += chunk
                        if "event: cancelled" in snapshot or len(snapshot) > 200_000:
                            break

                self.assertIn("event: cancelled", snapshot)
                self.assertIn(f"\"job_id\": \"{job_id}\"", snapshot)

    def test_cancel_endpoint_is_safe_for_completed_and_failed_jobs(self) -> None:
        with self.subTest("completed"):
            with patch("simulator.app.services.simulator_runner.prepare_simulation_inputs_for_scenario", side_effect=_fake_prepare_simulation_inputs), patch(
                "simulator.app.services.simulator_runner.SimulationRunner",
                _FakeSimulationRunner,
            ):
                app = create_app()
                with TestClient(app) as client:
                    create_response = client.post("/api/runs", json=_create_payload(max_iterations=1))
                    job_id = create_response.json()["job_id"]
                    self._wait_for_status(client, job_id, "completed")

                    cancel_response = client.post(f"/api/runs/{job_id}/cancel")
                    self.assertEqual(cancel_response.status_code, 200)
                    self.assertEqual(cancel_response.json()["status"], "completed")
                    self.assertFalse(cancel_response.json()["cancellation_requested"])

        with self.subTest("failed"):
            with patch("simulator.app.services.simulator_runner.prepare_simulation_inputs_for_scenario", side_effect=_fake_prepare_simulation_inputs), patch(
                "simulator.app.services.simulator_runner.SimulationRunner",
                _FailingSimulationRunner,
            ):
                app = create_app()
                with TestClient(app) as client:
                    create_response = client.post("/api/runs", json=_create_payload())
                    job_id = create_response.json()["job_id"]
                    self._wait_for_status(client, job_id, "failed")

                    cancel_response = client.post(f"/api/runs/{job_id}/cancel")
                    self.assertEqual(cancel_response.status_code, 200)
                    self.assertEqual(cancel_response.json()["status"], "failed")
                    self.assertFalse(cancel_response.json()["cancellation_requested"])

    def test_pause_and_resume_keep_same_job_running(self) -> None:
        with patch("simulator.app.services.simulator_runner.prepare_simulation_inputs_for_scenario", side_effect=_fake_prepare_simulation_inputs), patch(
            "simulator.app.services.simulator_runner.SimulationRunner",
            _FakeSimulationRunner,
        ):
            app = create_app()
            with TestClient(app) as client:
                create_response = client.post("/api/runs", json=_create_payload(max_iterations=8))
                job_id = create_response.json()["job_id"]

                self._wait_for_status(client, job_id, "running")
                paused_response = client.post(f"/api/runs/{job_id}/pause")
                self.assertEqual(paused_response.status_code, 200)
                self.assertTrue(paused_response.json()["action_applied"])

                paused_status = self._wait_for_status(client, job_id, "paused")
                paused_iterations = paused_status["iteration_count"]
                time.sleep(0.05)
                paused_status_again = client.get(f"/api/runs/{job_id}").json()
                self.assertEqual(paused_status_again["iteration_count"], paused_iterations)

                resume_response = client.post(f"/api/runs/{job_id}/resume")
                self.assertEqual(resume_response.status_code, 200)
                self.assertTrue(resume_response.json()["action_applied"])
                resumed_status = self._wait_for_status(client, job_id, "running")
                self.assertEqual(resumed_status["job_id"], job_id)
                self.assertGreaterEqual(resumed_status["iteration_count"], paused_iterations)
                self._wait_for_status(client, job_id, "completed")

    def test_pause_event_snapshot_is_terminal_for_new_subscriber_until_resume(self) -> None:
        with patch("simulator.app.services.simulator_runner.prepare_simulation_inputs_for_scenario", side_effect=_fake_prepare_simulation_inputs), patch(
            "simulator.app.services.simulator_runner.SimulationRunner",
            _FakeSimulationRunner,
        ):
            app = create_app()
            with TestClient(app) as client:
                create_response = client.post("/api/runs", json=_create_payload(max_iterations=8))
                job_id = create_response.json()["job_id"]
                self._wait_for_status(client, job_id, "running")

                client.post(f"/api/runs/{job_id}/pause")
                self._wait_for_status(client, job_id, "paused")
                manager = app.state.run_manager
                event_stream = manager.stream_events(job_id)
                first_message = next(event_stream)

                self.assertEqual(first_message["event"], "metadata")
                paused_message = next(event_stream)
                self.assertEqual(paused_message["event"], "paused")
                self.assertEqual(paused_message["data"]["job_id"], job_id)
                self.assertNotIn("metadata", paused_message["data"])

                client.post(f"/api/runs/{job_id}/resume")
                self._wait_for_status(client, job_id, "running")

    def test_pause_resume_are_safe_for_terminal_jobs(self) -> None:
        with patch("simulator.app.services.simulator_runner.prepare_simulation_inputs_for_scenario", side_effect=_fake_prepare_simulation_inputs), patch(
            "simulator.app.services.simulator_runner.SimulationRunner",
            _FakeSimulationRunner,
        ):
            app = create_app()
            with TestClient(app) as client:
                create_response = client.post("/api/runs", json=_create_payload(max_iterations=1))
                job_id = create_response.json()["job_id"]
                self._wait_for_status(client, job_id, "completed")

                pause_response = client.post(f"/api/runs/{job_id}/pause")
                self.assertEqual(pause_response.status_code, 200)
                self.assertEqual(pause_response.json()["status"], "completed")
                self.assertFalse(pause_response.json()["action_applied"])

                resume_response = client.post(f"/api/runs/{job_id}/resume")
                self.assertEqual(resume_response.status_code, 200)
                self.assertEqual(resume_response.json()["status"], "completed")
                self.assertFalse(resume_response.json()["action_applied"])

    def test_reset_cancels_paused_run(self) -> None:
        with patch("simulator.app.services.simulator_runner.prepare_simulation_inputs_for_scenario", side_effect=_fake_prepare_simulation_inputs), patch(
            "simulator.app.services.simulator_runner.SimulationRunner",
            _FakeSimulationRunner,
        ):
            app = create_app()
            with TestClient(app) as client:
                create_response = client.post("/api/runs", json=_create_payload(max_iterations=8))
                job_id = create_response.json()["job_id"]
                self._wait_for_status(client, job_id, "running")

                client.post(f"/api/runs/{job_id}/pause")
                self._wait_for_status(client, job_id, "paused")

                cancel_response = client.post(f"/api/runs/{job_id}/cancel")
                self.assertEqual(cancel_response.status_code, 200)
                self.assertTrue(cancel_response.json()["cancellation_requested"])
                self._wait_for_status(client, job_id, "cancelled")

    def test_chunked_mode_waits_for_playback_ack_between_chunks(self) -> None:
        with patch("simulator.app.services.simulator_runner.prepare_simulation_inputs_for_scenario", side_effect=_fake_prepare_simulation_inputs), patch(
            "simulator.app.services.simulator_runner.SimulationRunner",
            _FakeSimulationRunner,
        ):
            app = create_app()
            with TestClient(app) as client:
                create_response = client.post(
                    "/api/runs",
                    json=_create_payload(
                        max_iterations=5,
                        playback_mode="chunked",
                        chunk_iterations=2,
                        compute_point_error=True,
                    ),
                )
                job_id = create_response.json()["job_id"]

                first_chunk = self._wait_for_playback_phase(client, job_id, "playing")
                self.assertEqual(first_chunk["iteration_count"], 2)
                self.assertGreater(first_chunk["performance"]["iterations_per_second"], 0.0)

                manager = app.state.run_manager
                event_stream = manager.stream_events(job_id)
                first_message = next(event_stream)
                self.assertEqual(first_message["event"], "metadata")
                chunk_message = next(event_stream)
                self.assertEqual(chunk_message["event"], "chunk")
                self.assertEqual(chunk_message["data"]["chunk_index"], 0)
                self.assertGreater(
                    chunk_message["data"]["performance"]["iterations_per_second"],
                    0.0,
                )
                self.assertNotIn("metadata", chunk_message["data"])
                self.assertEqual(len(chunk_message["data"]["position_history"][0]), 2)
                self.assertEqual(len(chunk_message["data"]["evaluation_histories"]["mae"]), 2)
                self.assertEqual(len(chunk_message["data"]["evaluation_histories"]["rmse"]), 2)
                self.assertEqual(len(chunk_message["data"]["point_error_histories"]["mae"]), 2)
                self.assertEqual(len(chunk_message["data"]["point_error_histories"]["rmse"]), 2)
                self.assertEqual(len(chunk_message["data"]["point_error_stddev_history"]), 2)
                self.assertNotIn("point_error_stddev_histories", chunk_message["data"])
                self.assertNotIn("loss_history", chunk_message["data"])
                self.assertNotIn("point_error_history", chunk_message["data"])

                ack_one = client.post(f"/api/runs/{job_id}/playback-ack")
                self.assertEqual(ack_one.status_code, 200)
                self.assertTrue(ack_one.json()["action_applied"])

                second_chunk = self._wait_for_playback_phase(client, job_id, "playing")
                self.assertEqual(second_chunk["iteration_count"], 4)

                ack_two = client.post(f"/api/runs/{job_id}/playback-ack")
                self.assertEqual(ack_two.status_code, 200)
                self.assertTrue(ack_two.json()["action_applied"])

                final_chunk = self._wait_for_playback_phase(client, job_id, "playing")
                self.assertEqual(final_chunk["iteration_count"], 5)

                ack_three = client.post(f"/api/runs/{job_id}/playback-ack")
                self.assertEqual(ack_three.status_code, 200)
                self.assertTrue(ack_three.json()["action_applied"])
                completed = self._wait_for_status(client, job_id, "completed")
                self.assertEqual(completed["playback_phase"], "completed")

    def test_postrun_mode_returns_full_history_after_compute(self) -> None:
        with patch("simulator.app.services.simulator_runner.prepare_simulation_inputs_for_scenario", side_effect=_fake_prepare_simulation_inputs), patch(
            "simulator.app.services.simulator_runner.SimulationRunner",
            _FakeSimulationRunner,
        ):
            app = create_app()
            with TestClient(app) as client:
                create_response = client.post(
                    "/api/runs",
                    json=_create_payload(
                        max_iterations=4,
                        playback_mode="postrun",
                        compute_point_error=True,
                    ),
                )
                job_id = create_response.json()["job_id"]

                completed = self._wait_for_status(client, job_id, "completed")
                self.assertEqual(completed["playback_phase"], "completed")

                result_response = client.get(f"/api/runs/{job_id}/result")
                self.assertEqual(result_response.status_code, 200)
                result_payload = result_response.json()
                self.assertEqual(result_payload["metadata"]["playback_mode"], "postrun")
                self.assertEqual(len(result_payload["position_history"][0]), 4)
                self.assertEqual(len(result_payload["evaluation_histories"]["mae"]), 4)
                self.assertEqual(len(result_payload["evaluation_histories"]["rmse"]), 4)
                self.assertEqual(len(result_payload["point_error_histories"]["mae"]), 4)
                self.assertEqual(len(result_payload["point_error_histories"]["rmse"]), 4)
                self.assertEqual(len(result_payload["point_error_stddev_history"]), 4)
                self.assertNotIn("loss_history", result_payload)
                self.assertNotIn("point_error_history", result_payload)
                self.assertGreater(
                    result_payload["performance"]["iterations_per_second"],
                    0.0,
                )

    def test_history_endpoint_returns_evaluation_histories(self) -> None:
        with patch("simulator.app.services.simulator_runner.prepare_simulation_inputs_for_scenario", side_effect=_fake_prepare_simulation_inputs), patch(
            "simulator.app.services.simulator_runner.SimulationRunner",
            _FakeSimulationRunner,
        ):
            app = create_app()
            with TestClient(app) as client:
                create_response = client.post(
                    "/api/runs",
                    json=_create_payload(max_iterations=4, compute_point_error=True),
                )
                job_id = create_response.json()["job_id"]
                self._wait_for_status(client, job_id, "completed")

                history_response = client.get(f"/api/runs/{job_id}/history")
                self.assertEqual(history_response.status_code, 200)
                payload = history_response.json()
                self.assertEqual(payload["frame_count"], 4)
                self.assertEqual(len(payload["evaluation_histories"]["mae"]), 4)
                self.assertEqual(len(payload["evaluation_histories"]["rmse"]), 4)
                self.assertEqual(len(payload["point_error_histories"]["mae"]), 4)
                self.assertEqual(len(payload["point_error_histories"]["rmse"]), 4)
                self.assertEqual(len(payload["point_error_stddev_history"]), 4)
                self.assertNotIn("loss_history", payload)
                self.assertNotIn("point_error_history", payload)
                self.assertEqual(len(payload["position_history"][0]), 4)

    def test_options_include_evaluation_metric_defaults(self) -> None:
        app = create_app()
        with TestClient(app) as client:
            response = client.get("/api/options")
            self.assertEqual(response.status_code, 200)
            payload = response.json()
            self.assertEqual(payload["evaluation_metrics"], ["mae", "rmse"])
            configurable = {field["name"]: field for field in payload["configurable_fields"]}
            self.assertEqual(configurable["evaluation_metric"]["default"], "mae")
            self.assertIn("loss_threshold", configurable)
            self.assertNotIn("target_abs_error", configurable)
            self.assertEqual(configurable["loss_threshold"]["default"], 0.25)
            self.assertIn("does not stop", configurable["loss_threshold"]["description"])


class SimulatorRunManagerCancellationTests(unittest.TestCase):
    def test_iteration_snapshot_includes_latest_evaluation_metrics(self) -> None:
        store = JobStore()
        job = store.create_job(metadata={"dt": 0.1}, max_iterations=5)
        store.mark_running(job.job_id)
        store.update_progress(
            job.job_id,
            iteration_count=1,
            max_iterations=5,
            latest_points=[[1.0, 2.0, 3.0]],
            evaluation_metrics={"mae": 7.5, "rmse": 8.0},
        )

        snapshot = store.build_stream_snapshot(job.job_id)

        self.assertIsNotNone(snapshot)
        self.assertEqual(snapshot["event"], "iteration")
        self.assertEqual(snapshot["data"]["evaluation_metrics"], {"mae": 7.5, "rmse": 8.0})
        self.assertNotIn("loss", snapshot["data"])

    def test_cancel_job_returns_none_for_unknown_id(self) -> None:
        manager = SimulatorRunManager()

        self.assertIsNone(manager.cancel_job("missing"))

    def test_chunked_playback_prefers_chunk_iterations(self) -> None:
        manager = SimulatorRunManager()
        cfg = SimulationConfig()
        cfg.runtime.dt = 0.25
        payload = RunRequest(
            scenario_name="algorithm_only",
            playback_mode="chunked",
            dt=0.25,
            chunk_simulation_seconds=9.0,
            chunk_iterations=3,
        )

        resolved = manager._resolve_playback_settings(payload, cfg)

        self.assertEqual(resolved["resolved_chunk_iterations"], 3)
        self.assertEqual(resolved["chunk_iterations"], 3)
        self.assertEqual(resolved["chunk_simulation_seconds"], 0.75)

    def test_non_chunked_playback_ignores_chunk_values(self) -> None:
        manager = SimulatorRunManager()
        cfg = SimulationConfig()
        payload = RunRequest(
            scenario_name="algorithm_only",
            playback_mode="postrun",
            chunk_simulation_seconds=2.0,
            chunk_iterations=200,
        )

        resolved = manager._resolve_playback_settings(payload, cfg)

        self.assertIsNone(resolved["resolved_chunk_iterations"])
        self.assertIsNone(resolved["chunk_iterations"])
        self.assertIsNone(resolved["chunk_simulation_seconds"])
