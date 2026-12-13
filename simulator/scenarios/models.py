from __future__ import annotations

from dataclasses import dataclass, field
from typing import Literal, Sequence

from simulator.core.structures import StructureType


InitializationMode = Literal["random_uniform", "random_uniform_flat", "explicit", "desired"]
ControlModeName = Literal["algorithm", "manual", "frozen"]
ReleaseModeName = Literal["stay", "back_to_algorithm"]


@dataclass(frozen=True)
class ExceptFor:
    """Select all points except the listed indices."""

    indices: Sequence[int]

    def __len__(self) -> int:
        return len(self.indices)

    def __getitem__(self, item):
        return self.indices[item]


PointSelector = int | Sequence[int] | ExceptFor


@dataclass(frozen=True)
class ConstantVelocity:
    """Manual motion with a fixed desired velocity vector in world coordinates."""

    velocity: Sequence[float]


@dataclass(frozen=True)
class LinearAcceleration:
    """Manual motion with a constant global 3D acceleration vector.

    Runtime update is: ``v_next = v_prev + a * dt``.
    """

    a: Sequence[float]


@dataclass(frozen=True)
class RadialAcceleration:
    """Manual motion that accelerates tangentially around an axis and center."""

    acceleration: float
    center: Sequence[float] = (0.0, 0.0, 0.0)
    axis: Sequence[float] = (0.0, 0.0, 1.0)
    speed_magnitude: float | None = None


ManualMotionSpec = ConstantVelocity | LinearAcceleration | RadialAcceleration | Sequence[float]


@dataclass(frozen=True)
class InitialStateSpec:
    """Declarative initialization settings for one run."""

    mode: InitializationMode
    half_range: float | None = None
    points: Sequence[Sequence[float]] | None = None


@dataclass(frozen=True)
class IterationAt:
    """Condition that becomes true at or after a given iteration."""

    iteration: int


ConditionSpec = IterationAt


@dataclass(frozen=True)
class SetMode:
    """Transition action that changes control mode for a point."""

    mode: ControlModeName
    manual_motion: ManualMotionSpec | None = None
    manual_velocity: Sequence[float] | None = None
    duration: int | None = None
    release: ReleaseModeName | None = None


@dataclass(frozen=True)
class UpdateManualMotion:
    """Transition action that updates manual motion without changing mode."""

    manual_motion: ManualMotionSpec


@dataclass(frozen=True)
class SetCommunication:
    """Transition action that enables or disables point communication."""

    enabled: bool
    point_index: PointSelector | None = None


TransitionActionSpec = SetMode | UpdateManualMotion | SetCommunication


@dataclass(frozen=True)
class TransitionRule:
    """A single conditional transition rule."""

    when: ConditionSpec
    then: TransitionActionSpec


@dataclass(frozen=True)
class PointPlan:
    """Control plan for one or many points."""

    initial_mode: ControlModeName
    point_index: PointSelector | None = None
    manual_motion: ManualMotionSpec | None = None
    manual_velocity: Sequence[float] | None = None
    transitions: Sequence[TransitionRule] = field(default_factory=tuple)


@dataclass(frozen=True)
class Scenario:
    """Top-level scenario declaration."""

    name: str
    structure: StructureType
    initialization: InitialStateSpec
    defaults: PointPlan = PointPlan(initial_mode="algorithm")
    point_overrides: Sequence[PointPlan] = field(default_factory=tuple)

