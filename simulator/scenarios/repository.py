"""Persistent JSON storage and canonical serialization for simulator scenarios."""

from __future__ import annotations

from dataclasses import dataclass
import json
import logging
import os
from pathlib import Path
import re
import tempfile
from threading import RLock
from typing import Callable, Literal

from simulator.core.structures import StructureKind, StructureType, get_structure

from .compiler import compile_scenario
from .models import (
    ConstantVelocity,
    ExceptFor,
    InitialStateSpec,
    IterationAt,
    LinearAcceleration,
    PointPlan,
    RadialAcceleration,
    Scenario,
    SetCommunication,
    SetMode,
    TransitionRule,
    UpdateManualMotion,
)


logger = logging.getLogger(__name__)

StorageScope = Literal["local", "project"]
ScenarioFactory = Callable[[], Scenario]
_SAFE_NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$")
_WINDOWS_RESERVED_NAMES = {
    "con",
    "prn",
    "aux",
    "nul",
    *(f"com{index}" for index in range(1, 10)),
    *(f"lpt{index}" for index in range(1, 10)),
}


@dataclass(frozen=True)
class ScenarioEntry:
    name: str
    source: Literal["builtin", "project", "local"]
    path: str | None


class ScenarioNameConflictError(FileExistsError):
    """A scenario name collides with an existing name under case folding."""

    def __init__(self, requested_name: str, existing_name: str) -> None:
        super().__init__(requested_name)
        self.requested_name = requested_name
        self.existing_name = existing_name


def validate_scenario_name(name: str) -> str:
    normalized = str(name).strip()
    if not _SAFE_NAME.fullmatch(normalized):
        raise ValueError(
            "scenario.name must be 1-64 characters and contain only letters, "
            "numbers, '_' or '-'"
        )
    if normalized.casefold() in _WINDOWS_RESERVED_NAMES:
        raise ValueError(
            f"scenario.name '{normalized}' is reserved by Windows"
        )
    return normalized


def _structure_to_document(structure: StructureType) -> dict:
    document = {"kind": structure.kind.value}
    if structure.kind == StructureKind.PREDEFINED:
        document["name"] = structure.name
    else:
        document["n_points"] = structure.n_points
    return document


def _structure_from_document(document: dict) -> StructureType:
    kind = document.get("kind")
    if kind == "predefined":
        return StructureType.Predefined(document.get("name"))
    if kind == "regular_polygon":
        return StructureType.RegularPolygon(document.get("n_points"))
    if kind == "line":
        return StructureType.Line(document.get("n_points"))
    raise ValueError("scenario.structure.kind must be predefined, regular_polygon, or line")


def _motion_to_document(motion) -> dict | None:
    if motion is None:
        return None
    if isinstance(motion, ConstantVelocity):
        return {"type": "constant_velocity", "velocity": list(motion.velocity)}
    if isinstance(motion, LinearAcceleration):
        return {"type": "linear_acceleration", "acceleration": list(motion.a)}
    if isinstance(motion, RadialAcceleration):
        return {
            "type": "radial_acceleration",
            "acceleration": motion.acceleration,
            "center": list(motion.center),
            "axis": list(motion.axis),
            "speed_magnitude": motion.speed_magnitude,
        }
    return {"type": "constant_velocity", "velocity": list(motion)}


def _motion_from_document(document: dict | None):
    if document is None:
        return None
    motion_type = document.get("type")
    if motion_type == "constant_velocity":
        return ConstantVelocity(document.get("velocity"))
    if motion_type == "linear_acceleration":
        return LinearAcceleration(document.get("acceleration"))
    if motion_type == "radial_acceleration":
        return RadialAcceleration(
            acceleration=document.get("acceleration"),
            center=document.get("center", [0.0, 0.0, 0.0]),
            axis=document.get("axis", [0.0, 0.0, 1.0]),
            speed_magnitude=document.get("speed_magnitude"),
        )
    raise ValueError(
        "manual_motion.type must be constant_velocity, linear_acceleration, or radial_acceleration"
    )


def _selector_to_document(selector) -> dict | None:
    if selector is None:
        return None
    if isinstance(selector, ExceptFor):
        return {"type": "except", "indices": list(selector.indices)}
    if isinstance(selector, int) and not isinstance(selector, bool):
        return {"type": "single", "index": selector}
    return {"type": "list", "indices": list(selector)}


def _selector_from_document(document: dict | None):
    if document is None:
        return None
    selector_type = document.get("type")
    if selector_type == "single":
        return document.get("index")
    if selector_type == "list":
        return document.get("indices")
    if selector_type == "except":
        return ExceptFor(document.get("indices"))
    raise ValueError("point selector type must be single, list, or except")


def _action_to_document(action) -> dict:
    if isinstance(action, SetMode):
        return {
            "type": "set_mode",
            "mode": action.mode,
            "manual_motion": _motion_to_document(
                action.manual_motion
                if action.manual_motion is not None
                else action.manual_velocity
            ),
            "duration": action.duration,
            "release": action.release,
        }
    if isinstance(action, UpdateManualMotion):
        return {
            "type": "update_manual_motion",
            "manual_motion": _motion_to_document(action.manual_motion),
        }
    if isinstance(action, SetCommunication):
        document = {
            "type": "set_communication",
            "enabled": action.enabled,
        }
        if action.point_index is not None:
            document["point_selector"] = _selector_to_document(action.point_index)
        return document
    raise ValueError("Unsupported scenario transition action")


def _action_from_document(document: dict):
    action_type = document.get("type")
    if action_type == "set_mode":
        return SetMode(
            mode=document.get("mode"),
            manual_motion=_motion_from_document(document.get("manual_motion")),
            duration=document.get("duration"),
            release=document.get("release"),
        )
    if action_type == "update_manual_motion":
        return UpdateManualMotion(
            manual_motion=_motion_from_document(document.get("manual_motion"))
        )
    if action_type == "set_communication":
        return SetCommunication(
            enabled=document.get("enabled"),
            point_index=_selector_from_document(document.get("point_selector")),
        )
    raise ValueError(
        "transition action type must be set_mode, update_manual_motion, or set_communication"
    )


def _plan_to_document(plan: PointPlan, *, include_selector: bool) -> dict:
    document = {
        "initial_mode": plan.initial_mode,
        "manual_motion": _motion_to_document(
            plan.manual_motion if plan.manual_motion is not None else plan.manual_velocity
        ),
        "transitions": [
            {
                "when": {"type": "iteration_at", "iteration": transition.when.iteration},
                "then": _action_to_document(transition.then),
            }
            for transition in plan.transitions
        ],
    }
    if include_selector:
        document["selector"] = _selector_to_document(plan.point_index)
    return document


def _plan_from_document(document: dict, *, include_selector: bool) -> PointPlan:
    transitions = []
    for transition in document.get("transitions", []):
        when = transition.get("when", {})
        if when.get("type") != "iteration_at":
            raise ValueError("transition.when.type must be iteration_at")
        transitions.append(
            TransitionRule(
                when=IterationAt(when.get("iteration")),
                then=_action_from_document(transition.get("then", {})),
            )
        )
    return PointPlan(
        point_index=_selector_from_document(document.get("selector"))
        if include_selector
        else None,
        initial_mode=document.get("initial_mode"),
        manual_motion=_motion_from_document(document.get("manual_motion")),
        transitions=transitions,
    )


def scenario_to_document(scenario: Scenario) -> dict:
    initialization = {
        "mode": scenario.initialization.mode,
        "half_range": scenario.initialization.half_range,
        "points": None
        if scenario.initialization.points is None
        else [list(point) for point in scenario.initialization.points],
    }
    return {
        "name": scenario.name,
        "structure": _structure_to_document(scenario.structure),
        "initialization": initialization,
        "defaults": _plan_to_document(scenario.defaults, include_selector=False),
        "point_overrides": [
            _plan_to_document(plan, include_selector=True)
            for plan in scenario.point_overrides
        ],
    }


def scenario_from_document(document: dict) -> Scenario:
    if not isinstance(document, dict):
        raise ValueError("scenario must be a JSON object")
    initialization = document.get("initialization", {})
    scenario = Scenario(
        name=validate_scenario_name(document.get("name", "")),
        structure=_structure_from_document(document.get("structure", {})),
        initialization=InitialStateSpec(
            mode=initialization.get("mode"),
            half_range=initialization.get("half_range"),
            points=initialization.get("points"),
        ),
        defaults=_plan_from_document(document.get("defaults", {}), include_selector=False),
        point_overrides=[
            _plan_from_document(plan, include_selector=True)
            for plan in document.get("point_overrides", [])
        ],
    )
    n_points = int(get_structure(scenario.structure).shape[0])
    compile_scenario(scenario, n_points=n_points)
    return scenario


class ScenarioRepository:
    """Combine built-in factories with project and local JSON scenarios."""

    def __init__(
        self,
        builtin_factories: dict[str, ScenarioFactory],
        *,
        project_dir: Path,
        local_dir: Path,
    ) -> None:
        self._builtin_factories = dict(builtin_factories)
        self.project_dir = Path(project_dir)
        self.local_dir = Path(local_dir)
        self._lock = RLock()
        self._documents: dict[str, dict] = {}
        self._entries: dict[str, ScenarioEntry] = {
            name: ScenarioEntry(name=name, source="builtin", path=None)
            for name in self._builtin_factories
        }
        self.reload()

    def reload(self) -> None:
        with self._lock:
            self._documents.clear()
            self._entries = {
                name: ScenarioEntry(name=name, source="builtin", path=None)
                for name in self._builtin_factories
            }
            for source, directory in (
                ("project", self.project_dir),
                ("local", self.local_dir),
            ):
                if not directory.exists():
                    continue
                for path in sorted(directory.glob("*.json")):
                    try:
                        document = json.loads(path.read_text(encoding="utf-8"))
                        scenario = scenario_from_document(document)
                        conflicting_name = self._case_insensitive_entry_name(
                            scenario.name
                        )
                        if conflicting_name is not None:
                            raise ValueError(
                                f"scenario name '{scenario.name}' conflicts with "
                                f"existing scenario '{conflicting_name}'"
                            )
                        self._documents[scenario.name] = scenario_to_document(scenario)
                        self._entries[scenario.name] = ScenarioEntry(
                            name=scenario.name,
                            source=source,
                            path=str(path.resolve()),
                        )
                    except Exception:
                        logger.warning("Ignoring invalid scenario file %s", path, exc_info=True)

    def names(self) -> list[str]:
        return list(self._entries)

    def entries(self) -> list[ScenarioEntry]:
        return list(self._entries.values())

    def _case_insensitive_entry_name(self, name: str) -> str | None:
        folded_name = name.casefold()
        return next(
            (
                existing_name
                for existing_name in self._entries
                if existing_name.casefold() == folded_name
            ),
            None,
        )

    def get(self, name: str) -> Scenario:
        if name in self._builtin_factories:
            return self._builtin_factories[name]()
        document = self._documents.get(name)
        if document is None:
            raise KeyError(name)
        return scenario_from_document(document)

    def document(self, name: str) -> dict:
        return scenario_to_document(self.get(name))

    def save(
        self,
        document: dict,
        *,
        storage_scope: StorageScope,
        overwrite: bool = False,
    ) -> tuple[ScenarioEntry, bool]:
        scenario = scenario_from_document(document)
        canonical = scenario_to_document(scenario)
        target_dir = self.local_dir if storage_scope == "local" else self.project_dir
        target_path = target_dir / f"{scenario.name}.json"

        with self._lock:
            existing = self._entries.get(scenario.name)
            conflicting_name = self._case_insensitive_entry_name(scenario.name)
            if conflicting_name is not None and conflicting_name != scenario.name:
                raise ScenarioNameConflictError(
                    scenario.name,
                    conflicting_name,
                )
            if existing is not None and not overwrite:
                raise FileExistsError(scenario.name)
            if existing is not None and existing.source == "builtin":
                raise PermissionError(scenario.name)

            target_dir.mkdir(parents=True, exist_ok=True)
            target_existed = target_path.exists()
            temp_path: Path | None = None
            backup_path: Path | None = None
            try:
                with tempfile.NamedTemporaryFile(
                    mode="w",
                    encoding="utf-8",
                    suffix=".json.tmp",
                    prefix=f".{scenario.name}.",
                    dir=target_dir,
                    delete=False,
                ) as handle:
                    json.dump(canonical, handle, indent=2, ensure_ascii=False)
                    handle.write("\n")
                    handle.flush()
                    os.fsync(handle.fileno())
                    temp_path = Path(handle.name)

                old_path = (
                    Path(existing.path)
                    if existing is not None and existing.path is not None
                    else None
                )
                same_target = (
                    old_path is not None
                    and old_path.resolve() == target_path.resolve()
                )

                if same_target:
                    os.replace(temp_path, target_path)
                    temp_path = None
                elif overwrite:
                    if target_existed:
                        with tempfile.NamedTemporaryFile(
                            suffix=".json.bak",
                            prefix=f".{scenario.name}.",
                            dir=target_dir,
                            delete=False,
                        ) as backup_handle:
                            backup_path = Path(backup_handle.name)
                        backup_path.unlink()
                        os.replace(target_path, backup_path)
                    try:
                        os.replace(temp_path, target_path)
                        temp_path = None
                        if old_path is not None:
                            old_path.unlink()
                    except Exception:
                        target_path.unlink(missing_ok=True)
                        if backup_path is not None and backup_path.exists():
                            os.replace(backup_path, target_path)
                            backup_path = None
                        raise
                else:
                    os.link(temp_path, target_path)
                    if old_path is not None:
                        try:
                            old_path.unlink()
                        except Exception:
                            target_path.unlink(missing_ok=True)
                            raise
            except FileExistsError:
                raise FileExistsError(scenario.name) from None
            finally:
                if temp_path is not None:
                    temp_path.unlink(missing_ok=True)
                if backup_path is not None:
                    backup_path.unlink(missing_ok=True)

            entry = ScenarioEntry(
                name=scenario.name,
                source=storage_scope,
                path=str(target_path.resolve()),
            )
            self._documents[scenario.name] = canonical
            self._entries[scenario.name] = entry
            return entry, existing is not None or target_existed

    def save_new(self, document: dict, *, storage_scope: StorageScope) -> ScenarioEntry:
        """Backward-compatible create-only helper."""
        entry, _ = self.save(
            document,
            storage_scope=storage_scope,
            overwrite=False,
        )
        return entry

    def delete(self, name: str) -> ScenarioEntry:
        """Delete one persisted user scenario and unregister it."""
        with self._lock:
            entry = self._entries.get(name)
            if entry is None:
                raise KeyError(name)
            if entry.source == "builtin":
                raise PermissionError(name)
            if entry.path is None:
                raise FileNotFoundError(name)

            Path(entry.path).unlink()
            del self._documents[name]
            del self._entries[name]
            return entry
