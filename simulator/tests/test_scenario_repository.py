from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient

from simulator.app.main import create_app
from simulator.config import SimulationConfig
from simulator.core.structures import MAX_STRUCTURE_POINTS, StructureType
from simulator.scenarios import (
    ConstantVelocity,
    ExceptFor,
    InitialStateSpec,
    IterationAt,
    LinearAcceleration,
    PointPlan,
    RadialAcceleration,
    Scenario,
    ScenarioRepository,
    SetCommunication,
    SetMode,
    TransitionRule,
    UpdateManualMotion,
    compile_scenario,
    scenario_from_document,
    scenario_to_document,
)


def _full_scenario(name: str = "full_model") -> Scenario:
    return Scenario(
        name=name,
        structure=StructureType.RegularPolygon(5),
        initialization=InitialStateSpec(
            mode="explicit",
            points=[[float(index), 0.0, 0.0] for index in range(5)],
        ),
        defaults=PointPlan(
            initial_mode="manual",
            manual_motion=LinearAcceleration([0.1, 0.2, 0.3]),
            transitions=[
                TransitionRule(
                    when=IterationAt(10),
                    then=UpdateManualMotion(
                        RadialAcceleration(
                            acceleration=1.5,
                            center=[1.0, 2.0, 3.0],
                            axis=[0.0, 0.0, 1.0],
                            speed_magnitude=2.0,
                        )
                    ),
                ),
                TransitionRule(
                    when=IterationAt(20),
                    then=SetMode(mode="algorithm"),
                ),
                TransitionRule(
                    when=IterationAt(25),
                    then=SetCommunication(
                        enabled=False,
                        point_index=ExceptFor([4]),
                    ),
                ),
            ],
        ),
        point_overrides=[
            PointPlan(
                point_index=ExceptFor([4]),
                initial_mode="frozen",
                transitions=[
                    TransitionRule(
                        when=IterationAt(30),
                        then=SetMode(
                            mode="manual",
                            manual_motion=ConstantVelocity([0.0, 1.0, 0.0]),
                            duration=5,
                            release="back_to_algorithm",
                        ),
                    )
                ],
            ),
            PointPlan(
                point_index=[4],
                initial_mode="algorithm",
            ),
        ],
    )


def _repository(tmp_path: Path) -> ScenarioRepository:
    return ScenarioRepository(
        {"builtin": lambda: _full_scenario("builtin")},
        project_dir=tmp_path / "project",
        local_dir=tmp_path / "local",
    )


def test_canonical_document_round_trip_covers_full_model() -> None:
    original = _full_scenario()
    document = scenario_to_document(original)
    restored = scenario_from_document(document)

    assert scenario_to_document(restored) == document
    assert document["structure"] == {"kind": "regular_polygon", "n_points": 5}
    assert document["point_overrides"][0]["selector"] == {
        "type": "except",
        "indices": [4],
    }
    assert (
        document["defaults"]["transitions"][0]["then"]["manual_motion"]["type"]
        == "radial_acceleration"
    )
    assert document["defaults"]["transitions"][2]["then"] == {
        "type": "set_communication",
        "enabled": False,
        "point_selector": {
            "type": "except",
            "indices": [4],
        },
    }


@pytest.mark.parametrize("scope", ["local", "project"])
def test_repository_persists_and_reloads_each_storage_scope(
    tmp_path: Path,
    scope: str,
) -> None:
    repository = _repository(tmp_path)
    document = scenario_to_document(_full_scenario(f"{scope}_scenario"))
    entry = repository.save_new(document, storage_scope=scope)

    assert entry.source == scope
    assert entry.path is not None
    assert Path(entry.path).exists()

    reloaded = _repository(tmp_path)
    assert scenario_to_document(reloaded.get(entry.name)) == document

    compiled = compile_scenario(reloaded.get(entry.name), n_points=5)
    adapter = compiled.scenario_adapter
    assert adapter.mode_for_point(4) == "algorithm"
    assert adapter.mode_for_point(0) == "manual"  # normalized frozen mode
    before = adapter.manual_control_command(
        0,
        point_i=np.zeros(3),
        prev_velocity=np.zeros(3),
        cfg=SimulationConfig(),
    )
    np.testing.assert_allclose(before.value, np.zeros(3))
    adapter.advance_all(30)
    after = adapter.manual_control_command(
        0,
        point_i=np.zeros(3),
        prev_velocity=np.zeros(3),
        cfg=SimulationConfig(),
    )
    np.testing.assert_allclose(after.value, [0.0, 1.0, 0.0])


def test_repository_never_overwrites_builtin_or_saved_names(tmp_path: Path) -> None:
    repository = _repository(tmp_path)
    with pytest.raises(FileExistsError):
        repository.save_new(
            scenario_to_document(_full_scenario("builtin")),
            storage_scope="local",
        )

    document = scenario_to_document(_full_scenario("unique"))
    repository.save_new(document, storage_scope="project")
    original_bytes = (tmp_path / "project" / "unique.json").read_bytes()
    with pytest.raises(FileExistsError):
        repository.save_new(document, storage_scope="local")
    assert (tmp_path / "project" / "unique.json").read_bytes() == original_bytes


@pytest.mark.parametrize(
    "name",
    ["CON", "prn", "Aux", "nul", "COM1", "com9", "LPT1", "lpt9"],
)
def test_repository_rejects_windows_reserved_names(
    tmp_path: Path,
    name: str,
) -> None:
    repository = _repository(tmp_path)

    with pytest.raises(ValueError, match="reserved by Windows"):
        repository.save_new(
            scenario_to_document(_full_scenario(name)),
            storage_scope="local",
        )


def test_repository_rejects_case_insensitive_name_collisions(tmp_path: Path) -> None:
    repository = _repository(tmp_path)
    repository.save_new(
        scenario_to_document(_full_scenario("Foo")),
        storage_scope="project",
    )

    with pytest.raises(FileExistsError):
        repository.save(
            scenario_to_document(_full_scenario("foo")),
            storage_scope="local",
            overwrite=True,
        )

    assert repository.names() == ["builtin", "Foo"]
    assert (tmp_path / "project" / "Foo.json").exists()
    assert not (tmp_path / "local" / "foo.json").exists()


def test_repository_reload_ignores_case_insensitive_name_collision(
    tmp_path: Path,
    caplog: pytest.LogCaptureFixture,
) -> None:
    project_dir = tmp_path / "project"
    project_dir.mkdir()
    first = scenario_to_document(_full_scenario("Foo"))
    second = scenario_to_document(_full_scenario("foo"))
    (project_dir / "a.json").write_text(
        json.dumps(first),
        encoding="utf-8",
    )
    (project_dir / "b.json").write_text(
        json.dumps(second),
        encoding="utf-8",
    )

    repository = _repository(tmp_path)

    assert repository.names() == ["builtin", "Foo"]
    assert "conflicts with existing scenario 'Foo'" in caplog.text


def test_repository_overwrites_stale_invalid_target(tmp_path: Path) -> None:
    project_dir = tmp_path / "project"
    project_dir.mkdir()
    target_path = project_dir / "stale.json"
    target_path.write_text("{not valid json", encoding="utf-8")
    repository = _repository(tmp_path)
    document = scenario_to_document(_full_scenario("stale"))

    with pytest.raises(FileExistsError):
        repository.save_new(document, storage_scope="project")

    entry, overwritten = repository.save(
        document,
        storage_scope="project",
        overwrite=True,
    )

    assert overwritten is True
    assert entry.name == "stale"
    assert scenario_to_document(repository.get("stale")) == document
    assert scenario_to_document(_repository(tmp_path).get("stale")) == document


def test_repository_restores_stale_target_when_scope_move_fails(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    local_dir = tmp_path / "local"
    project_dir = tmp_path / "project"
    local_dir.mkdir()
    project_dir.mkdir()
    document = scenario_to_document(_full_scenario("rollback_stale"))
    local_path = local_dir / "rollback_stale.json"
    local_path.write_text(json.dumps(document), encoding="utf-8")
    target_path = project_dir / "rollback_stale.json"
    stale_bytes = b"{not valid json"
    target_path.write_bytes(stale_bytes)
    repository = _repository(tmp_path)
    original_unlink = Path.unlink

    def fail_source_unlink(path: Path, *args, **kwargs) -> None:
        if path == local_path:
            raise OSError("simulated source deletion failure")
        original_unlink(path, *args, **kwargs)

    monkeypatch.setattr(Path, "unlink", fail_source_unlink)

    with pytest.raises(OSError, match="simulated source deletion failure"):
        repository.save(
            document,
            storage_scope="project",
            overwrite=True,
        )

    assert local_path.exists()
    assert target_path.read_bytes() == stale_bytes
    assert repository.entries()[-1].source == "local"


def test_repository_overwrites_user_scenario_in_same_scope(tmp_path: Path) -> None:
    repository = _repository(tmp_path)
    original = scenario_to_document(_full_scenario("replace_me"))
    repository.save_new(original, storage_scope="local")

    updated = scenario_to_document(_full_scenario("replace_me"))
    updated["defaults"]["transitions"][1]["when"]["iteration"] = 99
    entry, overwritten = repository.save(
        updated,
        storage_scope="local",
        overwrite=True,
    )

    assert overwritten is True
    assert entry.source == "local"
    assert scenario_to_document(repository.get("replace_me")) == updated
    assert len(list((tmp_path / "local").glob("replace_me.json"))) == 1


@pytest.mark.parametrize(
    ("source_scope", "target_scope"),
    [("local", "project"), ("project", "local")],
)
def test_repository_overwrite_can_move_storage_scope(
    tmp_path: Path,
    source_scope: str,
    target_scope: str,
) -> None:
    repository = _repository(tmp_path)
    document = scenario_to_document(_full_scenario("move_me"))
    repository.save_new(document, storage_scope=source_scope)

    entry, overwritten = repository.save(
        document,
        storage_scope=target_scope,
        overwrite=True,
    )

    assert overwritten is True
    assert entry.source == target_scope
    assert not (tmp_path / source_scope / "move_me.json").exists()
    assert (tmp_path / target_scope / "move_me.json").exists()


def test_repository_rejects_builtin_overwrite_and_preserves_invalid_update(
    tmp_path: Path,
) -> None:
    repository = _repository(tmp_path)
    with pytest.raises(PermissionError):
        repository.save(
            scenario_to_document(_full_scenario("builtin")),
            storage_scope="project",
            overwrite=True,
        )

    original = scenario_to_document(_full_scenario("keep_valid"))
    repository.save_new(original, storage_scope="project")
    original_bytes = (tmp_path / "project" / "keep_valid.json").read_bytes()
    invalid = scenario_to_document(_full_scenario("keep_valid"))
    invalid["point_overrides"][0]["selector"] = {"type": "single", "index": 999}

    with pytest.raises(ValueError, match="out-of-range index"):
        repository.save(invalid, storage_scope="local", overwrite=True)

    assert (tmp_path / "project" / "keep_valid.json").read_bytes() == original_bytes
    assert not (tmp_path / "local" / "keep_valid.json").exists()


@pytest.mark.parametrize("scope", ["local", "project"])
def test_repository_deletes_only_user_created_scenarios(
    tmp_path: Path,
    scope: str,
) -> None:
    repository = _repository(tmp_path)
    document = scenario_to_document(_full_scenario("delete_me"))
    created = repository.save_new(document, storage_scope=scope)

    deleted = repository.delete("delete_me")

    assert deleted == created
    assert not Path(created.path).exists()
    assert "delete_me" not in repository.names()
    with pytest.raises(KeyError):
        repository.get("delete_me")
    with pytest.raises(PermissionError):
        repository.delete("builtin")
    with pytest.raises(KeyError):
        repository.delete("missing")


def test_concurrent_same_name_save_has_one_winner(tmp_path: Path) -> None:
    repository = _repository(tmp_path)
    document = scenario_to_document(_full_scenario("concurrent"))

    def save_once() -> str:
        try:
            repository.save_new(document, storage_scope="project")
            return "saved"
        except FileExistsError:
            return "conflict"

    with ThreadPoolExecutor(max_workers=4) as executor:
        results = list(executor.map(lambda _: save_once(), range(4)))

    assert results.count("saved") == 1
    assert results.count("conflict") == 3


def test_invalid_files_are_ignored_without_hiding_valid_files(
    tmp_path: Path,
    caplog: pytest.LogCaptureFixture,
) -> None:
    project_dir = tmp_path / "project"
    project_dir.mkdir()
    (project_dir / "bad.json").write_text("{not valid json", encoding="utf-8")

    repository = _repository(tmp_path)

    assert repository.names() == ["builtin"]
    assert "Ignoring invalid scenario file" in caplog.text


def test_scenario_api_save_clone_and_run(tmp_path: Path) -> None:
    project_dir = tmp_path / "project"
    local_dir = tmp_path / "local"
    client = TestClient(
        create_app(
            project_scenario_dir=project_dir,
            local_scenario_dir=local_dir,
        )
    )

    builtin = client.get("/api/scenarios/algorithm_only").json()
    builtin["name"] = "web_created"
    response = client.post(
        "/api/scenarios",
        json={"storage_scope": "local", "scenario": builtin},
    )
    assert response.status_code == 201
    assert response.json()["source"] == "local"
    assert response.json()["overwritten"] is False
    assert (local_dir / "web_created.json").exists()

    names = [item["name"] for item in client.get("/api/scenarios").json()["scenarios"]]
    assert "web_created" in names
    assert "web_created" in client.get("/api/options").json()["scenario_names"]

    restarted_client = TestClient(
        create_app(
            project_scenario_dir=project_dir,
            local_scenario_dir=local_dir,
        )
    )
    assert (
        restarted_client.get("/api/scenarios/web_created").json()["name"]
        == "web_created"
    )

    run_response = client.post(
        "/api/runs",
        json={"scenario_name": "web_created", "max_iterations": 1},
    )
    assert run_response.status_code == 200


def test_scenario_api_rejects_conflicts_and_invalid_documents(tmp_path: Path) -> None:
    client = TestClient(
        create_app(
            project_scenario_dir=tmp_path / "project",
            local_scenario_dir=tmp_path / "local",
        )
    )
    builtin = client.get("/api/scenarios/algorithm_only").json()

    conflict = client.post(
        "/api/scenarios",
        json={"storage_scope": "project", "scenario": builtin},
    )
    assert conflict.status_code == 409
    assert "confirm overwrite" in conflict.json()["detail"]

    protected = client.post(
        "/api/scenarios",
        json={
            "storage_scope": "project",
            "scenario": builtin,
            "overwrite": True,
        },
    )
    assert protected.status_code == 409
    assert "Built-in scenario" in protected.json()["detail"]

    builtin["name"] = "../unsafe"
    invalid_name = client.post(
        "/api/scenarios",
        json={"storage_scope": "project", "scenario": builtin},
    )
    assert invalid_name.status_code == 422
    assert "scenario.name" in invalid_name.json()["detail"]

    builtin["name"] = "bad_index"
    builtin["point_overrides"] = [
        {
            "selector": {"type": "single", "index": 999},
            "initial_mode": "algorithm",
            "manual_motion": None,
            "transitions": [],
        }
    ]
    invalid_index = client.post(
        "/api/scenarios",
        json={"storage_scope": "project", "scenario": builtin},
    )
    assert invalid_index.status_code == 422
    assert "out-of-range index" in invalid_index.json()["detail"]

    builtin["name"] = "too_many_points"
    builtin["structure"] = {
        "kind": "line",
        "n_points": MAX_STRUCTURE_POINTS + 1,
    }
    too_many_points = client.post(
        "/api/scenarios",
        json={"storage_scope": "project", "scenario": builtin},
    )
    assert too_many_points.status_code == 422
    assert "<= 256" in too_many_points.json()["detail"]

    builtin["name"] = "con"
    builtin["structure"] = {"kind": "line", "n_points": 2}
    reserved_name = client.post(
        "/api/scenarios",
        json={"storage_scope": "project", "scenario": builtin},
    )
    assert reserved_name.status_code == 422
    assert "reserved by Windows" in reserved_name.json()["detail"]


def test_scenario_api_reports_case_insensitive_name_conflict(tmp_path: Path) -> None:
    client = TestClient(
        create_app(
            project_scenario_dir=tmp_path / "project",
            local_scenario_dir=tmp_path / "local",
        )
    )
    document = client.get("/api/scenarios/algorithm_only").json()
    document["name"] = "Foo"
    assert client.post(
        "/api/scenarios",
        json={"storage_scope": "project", "scenario": document},
    ).status_code == 201

    document["name"] = "foo"
    conflict = client.post(
        "/api/scenarios",
        json={
            "storage_scope": "local",
            "scenario": document,
            "overwrite": True,
        },
    )

    assert conflict.status_code == 409
    assert "case-insensitively" in conflict.json()["detail"]
    assert "'Foo'" in conflict.json()["detail"]


def test_scenario_api_overwrites_and_moves_user_scenario(tmp_path: Path) -> None:
    project_dir = tmp_path / "project"
    local_dir = tmp_path / "local"
    client = TestClient(
        create_app(
            project_scenario_dir=project_dir,
            local_scenario_dir=local_dir,
        )
    )
    document = client.get("/api/scenarios/algorithm_only").json()
    document["name"] = "api_overwrite"
    created = client.post(
        "/api/scenarios",
        json={"storage_scope": "local", "scenario": document},
    )
    assert created.status_code == 201

    document["initialization"]["half_range"] = 17.0
    unconfirmed = client.post(
        "/api/scenarios",
        json={"storage_scope": "project", "scenario": document},
    )
    assert unconfirmed.status_code == 409
    assert "confirm overwrite" in unconfirmed.json()["detail"]
    assert (local_dir / "api_overwrite.json").exists()
    assert not (project_dir / "api_overwrite.json").exists()

    overwritten = client.post(
        "/api/scenarios",
        json={
            "storage_scope": "project",
            "scenario": document,
            "overwrite": True,
        },
    )

    assert overwritten.status_code == 201
    payload = overwritten.json()
    assert payload["overwritten"] is True
    assert payload["source"] == "project"
    assert payload["scenario"]["initialization"]["half_range"] == 17.0
    assert not (local_dir / "api_overwrite.json").exists()
    assert (project_dir / "api_overwrite.json").exists()


def test_scenario_api_deletes_user_scenario_and_protects_builtins(
    tmp_path: Path,
) -> None:
    project_dir = tmp_path / "project"
    client = TestClient(
        create_app(
            project_scenario_dir=project_dir,
            local_scenario_dir=tmp_path / "local",
        )
    )
    document = client.get("/api/scenarios/algorithm_only").json()
    document["name"] = "api_delete"
    created = client.post(
        "/api/scenarios",
        json={"storage_scope": "project", "scenario": document},
    )
    assert created.status_code == 201

    deleted = client.delete("/api/scenarios/api_delete")

    assert deleted.status_code == 200
    assert deleted.json()["name"] == "api_delete"
    assert deleted.json()["source"] == "project"
    assert not (project_dir / "api_delete.json").exists()
    assert client.get("/api/scenarios/api_delete").status_code == 404
    assert "api_delete" not in client.get("/api/options").json()["scenario_names"]

    protected = client.delete("/api/scenarios/algorithm_only")
    assert protected.status_code == 403
    assert "cannot be deleted" in protected.json()["detail"]
    assert client.delete("/api/scenarios/missing").status_code == 404
