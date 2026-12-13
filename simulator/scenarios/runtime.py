from __future__ import annotations

import copy
from dataclasses import dataclass, field
from typing import Literal

import numpy as np

from simulator.config import SimulationConfig

from .models import IterationAt


@dataclass(frozen=True)
class NormalizedConstantVelocity:
    velocity: np.ndarray


@dataclass(frozen=True)
class NormalizedLinearAcceleration:
    acceleration: np.ndarray


@dataclass(frozen=True)
class NormalizedRadialAcceleration:
    acceleration: float
    center: np.ndarray
    axis: np.ndarray
    speed_magnitude: float | None


@dataclass(frozen=True, slots=True)
class ManualControlCommand:
    kind: Literal["velocity", "acceleration"]
    value: np.ndarray


@dataclass(frozen=True)
class NormalizedSetMode:
    mode: str
    manual_motion: NormalizedConstantVelocity | NormalizedLinearAcceleration | NormalizedRadialAcceleration
    duration: int | None
    release_mode: str | None

    @property
    def manual_velocity(self) -> np.ndarray:
        return _manual_motion_as_velocity(self.manual_motion)


@dataclass(frozen=True)
class NormalizedUpdateManualMotion:
    manual_motion: NormalizedConstantVelocity | NormalizedLinearAcceleration | NormalizedRadialAcceleration

    @property
    def manual_velocity(self) -> np.ndarray:
        return _manual_motion_as_velocity(self.manual_motion)


@dataclass(frozen=True)
class NormalizedSetCommunication:
    enabled: bool
    target_indices: tuple[int, ...] | None = None


@dataclass(frozen=True)
class NormalizedTransition:
    when: IterationAt
    action: NormalizedSetMode | NormalizedUpdateManualMotion | NormalizedSetCommunication


@dataclass(frozen=True)
class NormalizedPointPlan:
    point_index: int
    initial_mode: str
    initial_manual_motion: NormalizedConstantVelocity | NormalizedLinearAcceleration | NormalizedRadialAcceleration
    transitions: tuple[NormalizedTransition, ...]

    @property
    def initial_manual_velocity(self) -> np.ndarray:
        return _manual_motion_as_velocity(self.initial_manual_motion)


@dataclass(frozen=True, slots=True)
class PointInitialValues:
    position: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    desired_acceleration: np.ndarray
    desired_distances: np.ndarray
    desired_relative_altitudes: np.ndarray | None = None


@dataclass
class PointStateMachine:
    """Runtime state machine for a single point in a compiled scenario."""

    point_index: int
    mode: str
    manual_motion: NormalizedConstantVelocity | NormalizedLinearAcceleration | NormalizedRadialAcceleration
    transitions: tuple[NormalizedTransition, ...]
    active_until_iteration: int | None = None
    release_mode: str | None = None
    consumed_transitions: set[int] = field(default_factory=set)
    radial_initial_speed_magnitude: float | None = None
    communication_enabled: bool = True

    @classmethod
    def from_plan(cls, plan: NormalizedPointPlan) -> "PointStateMachine":
        return cls(
            point_index=int(plan.point_index),
            mode=plan.initial_mode,
            manual_motion=plan.initial_manual_motion,
            transitions=plan.transitions,
        )


    def requires_algorithm_control(self) -> bool:
        return self.mode != "manual"

    def advance(self, *, iteration: int, communication_setter=None) -> None:
        self._apply_timed_release(iteration=iteration)
        self._apply_transition_rules(
            iteration=iteration,
            communication_setter=communication_setter,
        )

    def manual_control_command(
        self,
        *,
        point_i: np.ndarray,
        prev_velocity: np.ndarray,
        dt: float,
        max_acceleration: float,
    ) -> ManualControlCommand:
        if self.mode != "manual":
            raise ValueError("manual_control_command requires manual mode")
        return self._manual_control_command(
            point_i=np.asarray(point_i, dtype=float),
            prev_velocity=np.asarray(prev_velocity, dtype=float),
            dt=float(dt),
            max_acceleration=float(max_acceleration),
        )

    def snapshot(self) -> dict[str, object]:
        return {
            "mode": self.mode,
            "communication_enabled": self.communication_enabled,
            "manual_velocity": self._manual_motion_velocity(
                point_i=np.zeros(3, dtype=float),
                prev_velocity=np.zeros(3, dtype=float),
                dt=0.0,
                max_acceleration=np.inf,
            ).tolist(),
            "manual_motion": _manual_motion_snapshot(self.manual_motion),
            "radial_initial_speed_magnitude": self.radial_initial_speed_magnitude,
            "active_until_iteration": self.active_until_iteration,
            "release_mode": self.release_mode,
        }

    def _apply_timed_release(self, *, iteration: int) -> None:
        if self.active_until_iteration is None:
            return
        if int(iteration) < int(self.active_until_iteration):
            return

        release_mode = self.release_mode or self.mode
        self.mode = release_mode
        self.active_until_iteration = None
        self.release_mode = None

    def _apply_transition_rules(self, *, iteration: int, communication_setter=None) -> None:
        for transition_index, transition in enumerate(self.transitions):
            if transition_index in self.consumed_transitions:
                continue
            if not self._condition_true(transition=transition, iteration=iteration):
                continue

            self._apply_action(
                transition=transition,
                iteration=iteration,
                communication_setter=communication_setter,
            )
            self.consumed_transitions.add(transition_index)
            break

    def _condition_true(self, *, transition: NormalizedTransition, iteration: int) -> bool:
        when = transition.when
        if isinstance(when, IterationAt):
            return int(iteration) >= int(when.iteration)

        raise ValueError(f"Unsupported condition type: {type(when).__name__}")

    def _apply_action(
        self,
        *,
        transition: NormalizedTransition,
        iteration: int,
        communication_setter=None,
    ) -> None:
        action = transition.action

        if isinstance(action, NormalizedSetMode):
            self.mode = action.mode
            self.manual_motion = action.manual_motion
            self.radial_initial_speed_magnitude = None

            if action.duration is None:
                self.active_until_iteration = None
                self.release_mode = None
                return

            self.active_until_iteration = int(iteration) + int(action.duration)
            self.release_mode = action.release_mode or self.mode
            return

        if isinstance(action, NormalizedUpdateManualMotion):
            if self.mode != "manual":
                raise ValueError(
                    "UpdateManualMotion requires manual mode at trigger-time "
                    f"(point_index={self.point_index}, iteration={int(iteration)}, current_mode='{self.mode}')"
                )
            self.manual_motion = action.manual_motion
            self.radial_initial_speed_magnitude = None
            return

        if isinstance(action, NormalizedSetCommunication):
            target_indices = action.target_indices or (self.point_index,)
            if communication_setter is None:
                if self.point_index in target_indices:
                    self.communication_enabled = bool(action.enabled)
            else:
                communication_setter(target_indices, bool(action.enabled))
            return

        raise ValueError(f"Unsupported transition action type: {type(action).__name__}")

    def _manual_control_command(
        self,
        *,
        point_i: np.ndarray,
        prev_velocity: np.ndarray,
        dt: float,
        max_acceleration: float,
    ) -> ManualControlCommand:
        motion = self.manual_motion

        if isinstance(motion, NormalizedConstantVelocity):
            return ManualControlCommand(
                kind="velocity",
                value=np.asarray(motion.velocity, dtype=float),
            )

        if isinstance(motion, NormalizedLinearAcceleration):
            return ManualControlCommand(
                kind="acceleration",
                value=np.asarray(motion.acceleration, dtype=float),
            )

        if isinstance(motion, NormalizedRadialAcceleration):
            radial = np.asarray(point_i, dtype=float) - np.asarray(motion.center, dtype=float)
            tangent = np.cross(np.asarray(motion.axis, dtype=float), radial)
            radius = float(np.linalg.norm(tangent))
            if radius <= 0.0:
                raise ValueError("RadialAcceleration radius must be > 0")

            if motion.speed_magnitude is None:
                if self.radial_initial_speed_magnitude is None:
                    self.radial_initial_speed_magnitude = float(np.linalg.norm(np.asarray(prev_velocity, dtype=float)))
                requested_speed = float(self.radial_initial_speed_magnitude)
            else:
                requested_speed = float(motion.speed_magnitude)

            if requested_speed < 0.0:
                raise ValueError("RadialAcceleration speed_magnitude must be >= 0")
            if max_acceleration <= 0.0:
                raise ValueError("runtime.max_acceleration must be > 0 for RadialAcceleration")

            max_speed = float(np.sqrt(max_acceleration * radius))
            effective_speed = min(requested_speed, max_speed)

            tangent_direction = tangent / radius
            if float(motion.acceleration) < 0.0:
                tangent_direction = -tangent_direction
            return ManualControlCommand(
                kind="velocity",
                value=np.asarray(tangent_direction * effective_speed, dtype=float),
            )

        raise ValueError(f"Unsupported manual motion type: {type(motion).__name__}")

    def _manual_motion_velocity(
        self,
        *,
        point_i: np.ndarray,
        prev_velocity: np.ndarray,
        dt: float,
        max_acceleration: float,
    ) -> np.ndarray:
        command = self._manual_control_command(
            point_i=point_i,
            prev_velocity=prev_velocity,
            dt=dt,
            max_acceleration=max_acceleration,
        )
        if command.kind == "velocity":
            return np.asarray(command.value, dtype=float)
        return np.asarray(prev_velocity, dtype=float) + np.asarray(command.value, dtype=float) * float(dt)


class ScenarioAdapter:
    """Unified scenario runtime for point initialization, targets, and control."""

    def __init__(
        self,
        point_state_machines_or_normalized,
        *,
        initial_points: np.ndarray | None = None,
        desired_distances: np.ndarray | None = None,
        desired_heights: np.ndarray | None = None,
        global_transitions: tuple[NormalizedTransition, ...] | None = None,
    ):
        if hasattr(point_state_machines_or_normalized, "per_point_plans"):
            point_state_machines = tuple(
                PointStateMachine.from_plan(plan)
                for plan in point_state_machines_or_normalized.per_point_plans
            )
            resolved_global_transitions = tuple(
                point_state_machines_or_normalized.global_transitions
            )
        else:
            point_state_machines = tuple(copy.deepcopy(point_state_machines_or_normalized))
            resolved_global_transitions = tuple(global_transitions or ())

        self._machines = {machine.point_index: machine for machine in point_state_machines}
        self._global_transitions = copy.deepcopy(resolved_global_transitions)
        self._consumed_global_transitions: set[int] = set()
        self._initial_points = None if initial_points is None else np.asarray(initial_points, dtype=float).copy()
        self._desired_distances = (
            None if desired_distances is None else np.asarray(desired_distances, dtype=float).copy()
        )
        if desired_heights is None and self._desired_distances is not None:
            desired_heights = np.zeros(self._desired_distances.shape[0], dtype=float)
        self._desired_heights = (
            None
            if desired_heights is None
            else np.asarray(desired_heights, dtype=float).copy()
        )
        if self._desired_distances is not None and self._desired_heights is not None:
            point_count = int(self._desired_distances.shape[0])
            if self._desired_heights.shape != (point_count,):
                raise ValueError(
                    "ScenarioAdapter desired_heights must contain one value per point"
                )
            if not np.all(np.isfinite(self._desired_heights)):
                raise ValueError("ScenarioAdapter desired_heights must be finite")

    @property
    def num_points(self) -> int:
        if self._desired_distances is None:
            raise RuntimeError("ScenarioAdapter desired_distances are not configured")
        return int(self._desired_distances.shape[0])
        
    def with_runtime_data(
        self,
        *,
        initial_points: np.ndarray,
        desired_distances: np.ndarray,
        desired_heights: np.ndarray | None = None,
    ) -> "ScenarioAdapter":
        point_state_machines = copy.deepcopy(tuple(self._machines.values()))
        return ScenarioAdapter(
            point_state_machines,
            initial_points=np.asarray(initial_points, dtype=float),
            desired_distances=np.asarray(desired_distances, dtype=float),
            desired_heights=(
                None
                if desired_heights is None
                else np.asarray(desired_heights, dtype=float)
            ),
            global_transitions=copy.deepcopy(self._global_transitions),
        )

    def get_initial_values(self, index: int) -> PointInitialValues:
        initial_points = self._require_initial_points()
        position = np.asarray(initial_points[int(index)], dtype=float).copy()
        zeros = np.zeros_like(position, dtype=float)
        desired_distances = self.desired_distances_for_point(point_index=index)
        desired_relative_altitudes = self.desired_relative_altitudes_for_point(
            point_index=index
        )
        return PointInitialValues(
            position=position,
            velocity=zeros.copy(),
            acceleration=zeros.copy(),
            desired_acceleration=zeros.copy(),
            desired_distances=np.asarray(desired_distances, dtype=float).copy(),
            desired_relative_altitudes=np.asarray(
                desired_relative_altitudes,
                dtype=float,
            ).copy(),
        )

    def desired_distances_matrix(self) -> np.ndarray:
        return self._require_desired_distances().copy()

    def desired_distances_for_point(self, *, point_index: int) -> np.ndarray:
        desired_distances = self._require_desired_distances()
        return np.asarray(desired_distances[int(point_index)], dtype=float).copy()

    def desired_relative_altitudes_matrix(self) -> np.ndarray:
        desired_heights = self._require_desired_heights()
        return np.asarray(
            desired_heights[np.newaxis, :] - desired_heights[:, np.newaxis],
            dtype=float,
        )

    def desired_relative_altitudes_for_point(self, *, point_index: int) -> np.ndarray:
        return self.desired_relative_altitudes_matrix()[int(point_index)].copy()

    def manual_control_command(
        self,
        i: int,
        *,
        point_i: np.ndarray,
        prev_velocity: np.ndarray,
        cfg: SimulationConfig,
    ) -> ManualControlCommand:
        machine = self._machine_for_point(int(i))
        return machine.manual_control_command(
            point_i=np.asarray(point_i, dtype=float),
            prev_velocity=np.asarray(prev_velocity, dtype=float),
            dt=float(cfg.runtime.dt),
            max_acceleration=float(cfg.runtime.max_acceleration),
        )

    def requires_algorithm_control(
        self,
        i: int,
    ) -> bool:
        return self._machine_for_point(int(i)).requires_algorithm_control()

    def advance_all(self, iteration: int) -> None:
        self._apply_global_transitions(iteration=int(iteration))
        for machine in self._machines.values():
            machine.advance(
                iteration=int(iteration),
                communication_setter=self._set_communication_for_points,
            )

    def _apply_global_transitions(self, *, iteration: int) -> None:
        for transition_index, transition in enumerate(self._global_transitions):
            if transition_index in self._consumed_global_transitions:
                continue
            if not isinstance(transition.when, IterationAt):
                raise ValueError(
                    f"Unsupported condition type: {type(transition.when).__name__}"
                )
            if int(iteration) < int(transition.when.iteration):
                continue
            action = transition.action
            if not isinstance(action, NormalizedSetCommunication):
                raise ValueError(
                    "Global scenario transitions must use SetCommunication"
                )
            if action.target_indices is None:
                raise ValueError(
                    "Global SetCommunication transition requires target indices"
                )
            self._set_communication_for_points(
                action.target_indices,
                bool(action.enabled),
            )
            self._consumed_global_transitions.add(transition_index)
            break

    def _set_communication_for_points(
        self,
        point_indices: tuple[int, ...],
        enabled: bool,
    ) -> None:
        for point_index in point_indices:
            self._machine_for_point(int(point_index)).communication_enabled = bool(enabled)

    def weight_multiplier(
        self,
        i: int,
        j: int,
        error: float,
        current: float,
        target: float,
        weight_cfg,
        optimization_cfg,
    ) -> float:
        del i, j, error, current, target, weight_cfg, optimization_cfg
        return 1.0

    def snapshot(self) -> dict[int, dict[str, object]]:
        return {i: machine.snapshot() for i, machine in self._machines.items()}

    def mode_for_point(self, point_index: int) -> str:
        return self._machine_for_point(int(point_index)).mode

    def communication_enabled_for_point(self, point_index: int) -> bool:
        return bool(self._machine_for_point(int(point_index)).communication_enabled)

    def communication_enabled_mask(self) -> np.ndarray:
        point_count = (
            int(self._desired_distances.shape[0])
            if self._desired_distances is not None
            else len(self._machines)
        )
        return np.asarray(
            [
                self.communication_enabled_for_point(point_index)
                for point_index in range(point_count)
            ],
            dtype=bool,
        )

    def _require_initial_points(self) -> np.ndarray:
        if self._initial_points is None:
            raise RuntimeError("ScenarioAdapter initial_points are not configured")
        return self._initial_points

    def _require_desired_distances(self) -> np.ndarray:
        if self._desired_distances is None:
            raise RuntimeError("ScenarioAdapter desired_distances are not configured")
        return self._desired_distances

    def _require_desired_heights(self) -> np.ndarray:
        if self._desired_heights is None:
            raise RuntimeError("ScenarioAdapter desired_heights are not configured")
        return self._desired_heights

    def _machine_for_point(self, point_index: int) -> PointStateMachine:
        machine = self._machines.get(point_index)
        if machine is not None:
            return machine

        return PointStateMachine(
            point_index=int(point_index),
            mode="algorithm",
            manual_motion=NormalizedConstantVelocity(np.zeros(3, dtype=float)),
            transitions=(),
        )


def _manual_motion_as_velocity(
    motion: NormalizedConstantVelocity | NormalizedLinearAcceleration | NormalizedRadialAcceleration,
) -> np.ndarray:
    if isinstance(motion, NormalizedConstantVelocity):
        return np.asarray(motion.velocity, dtype=float)
    return np.zeros(3, dtype=float)


def _manual_motion_snapshot(
    motion: NormalizedConstantVelocity | NormalizedLinearAcceleration | NormalizedRadialAcceleration,
) -> dict[str, object]:
    if isinstance(motion, NormalizedConstantVelocity):
        return {
            "type": "constant_velocity",
            "velocity": np.asarray(motion.velocity, dtype=float).tolist(),
        }
    if isinstance(motion, NormalizedLinearAcceleration):
        return {
            "type": "linear_acceleration",
            "a": np.asarray(motion.acceleration, dtype=float).tolist(),
        }
    if isinstance(motion, NormalizedRadialAcceleration):
        return {
            "type": "radial_acceleration",
            "acceleration": float(motion.acceleration),
            "center": np.asarray(motion.center, dtype=float).tolist(),
            "axis": np.asarray(motion.axis, dtype=float).tolist(),
            "speed_magnitude": motion.speed_magnitude,
        }
    return {"type": type(motion).__name__}


