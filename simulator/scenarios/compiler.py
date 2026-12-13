from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Iterable, Optional, Sequence, cast

import numpy as np

from simulator.config import SimulationConfig
from simulator.core.structures import StructureType
from simulator.core.setup import (
    SimulationInputs,
    StructureSpec,
    build_structure_targets,
    resolve_scenario_adapter,
)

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
from .runtime import (
    NormalizedConstantVelocity,
    NormalizedLinearAcceleration,
    NormalizedPointPlan,
    NormalizedRadialAcceleration,
    NormalizedSetCommunication,
    NormalizedSetMode,
    NormalizedTransition,
    NormalizedUpdateManualMotion,
    PointStateMachine,
    ScenarioAdapter,
)

if TYPE_CHECKING:
    from simulator.core.runner import SimulationRunConfiguration


@dataclass(frozen=True)
class NormalizedScenario:
    name: str
    initialization: InitialStateSpec
    per_point_plans: tuple[NormalizedPointPlan, ...]
    global_transitions: tuple[NormalizedTransition, ...] = ()


@dataclass(frozen=True)
class _PointPlanBucket:
    initial_mode: str
    initial_manual_motion: NormalizedConstantVelocity | NormalizedLinearAcceleration | NormalizedRadialAcceleration
    transitions: tuple[NormalizedTransition, ...]


@dataclass(frozen=True)
class CompiledScenario:
    """Runtime-ready scenario artifact produced by compile_scenario(...)."""

    name: str
    initialization: InitialStateSpec
    normalized: NormalizedScenario
    point_state_machines: tuple[PointStateMachine, ...]
    scenario_adapter: ScenarioAdapter


def compile_scenario(
    scenario: Scenario,
    *,
    n_points: int,
) -> CompiledScenario:
    """Compile a declarative Scenario into runtime-ready state machines and policies."""
    normalized = normalize_scenario(scenario, n_points=n_points)
    point_state_machines = tuple(
        PointStateMachine.from_plan(plan)
        for plan in normalized.per_point_plans
    )
    scenario_adapter = ScenarioAdapter(
        point_state_machines,
        global_transitions=normalized.global_transitions,
    )

    return CompiledScenario(
        name=normalized.name,
        initialization=normalized.initialization,
        normalized=normalized,
        point_state_machines=point_state_machines,
        scenario_adapter=scenario_adapter,
    )


def prepare_simulation_inputs_for_scenario(
    run_config: SimulationRunConfiguration,
    *,
    seed: Optional[int] = None,
) -> SimulationInputs:
    """Build ``SimulationInputs`` from a declarative simulation run configuration.

    This function performs the scenario compilation and runtime assembly stage.
    Execution is intentionally performed later via
    ``SimulationRunner(simulation_inputs).run()``.
    """
    cfg = run_config.cfg
    scenario = run_config.scenario

    spec = StructureSpec(
        structure=scenario.structure,
        scale=float(cfg.structure.scale),
        translation=tuple(cfg.structure.translation),
        rotation_deg=float(cfg.structure.rotation_deg),
        translation_xyz=cfg.structure.translation_xyz,
        rotation_rpy_deg=cfg.structure.rotation_rpy_deg,
        spatial_dimension=cfg.spatial_dimension,
    )
    targets = build_structure_targets(spec)

    compiled = compile_scenario(scenario, n_points=int(targets.desired_points.shape[0]))
    initial_points = _build_initial_points(
        cfg=cfg,
        desired_points=targets.desired_points,
        scenario_name=scenario.name,
        scenario_initialization=compiled.initialization,
        seed=seed,
    )
    scenario_adapter = compiled.scenario_adapter.with_runtime_data(
        initial_points=initial_points,
        desired_distances=targets.desired_distances,
        desired_heights=targets.desired_heights,
    )

    scenario_adapter = resolve_scenario_adapter(
        cfg=cfg,
        desired_heights=targets.desired_heights,
        scenario_adapter=scenario_adapter,
        initial_points=initial_points,
        desired_distances=targets.desired_distances,
    )

    return SimulationInputs(
        cfg=cfg,
        initial_points=initial_points,
        targets=targets,
        scenario_adapter=scenario_adapter,
    )


def validate_scenario(scenario: Scenario) -> None:
    if not scenario.name.strip():
        raise ValueError("scenario.name must be a non-empty string")
    if not isinstance(scenario.structure, StructureType):
        raise ValueError("scenario.structure must be a StructureType")

    _validate_initialization(scenario.initialization)

    if scenario.defaults.point_index is not None:
        raise ValueError("scenario.defaults.point_index must be omitted")

    _validate_plan_shape(scenario.defaults, where="scenario.defaults")

    for idx, override in enumerate(scenario.point_overrides):
        _validate_plan_shape(override, where=f"scenario.point_overrides[{idx}]")
        if override.point_index is None:
            raise ValueError(f"scenario.point_overrides[{idx}].point_index is required")


def normalize_scenario(scenario: Scenario, *, n_points: int) -> NormalizedScenario:
    validate_scenario(scenario)
    if n_points <= 0:
        raise ValueError("n_points must be > 0")

    defaults_mode, defaults_motion = _normalize_mode_and_motion(
        scenario.defaults.initial_mode,
        scenario.defaults.manual_motion,
        scenario.defaults.manual_velocity,
        where="scenario.defaults",
        mode_field="initial_mode",
    )
    defaults_transitions = _normalize_transitions(
        scenario.defaults.transitions,
        where="scenario.defaults",
        n_points=n_points,
    )
    targeted_default_communication_transitions = tuple(
        transition
        for transition in defaults_transitions
        if isinstance(transition.action, NormalizedSetCommunication)
        and transition.action.target_indices is not None
    )
    per_point_default_transitions = tuple(
        transition
        for transition in defaults_transitions
        if not (
            isinstance(transition.action, NormalizedSetCommunication)
            and transition.action.target_indices is not None
        )
    )

    plans: list[_PointPlanBucket] = [
        _PointPlanBucket(
            initial_mode=defaults_mode,
            initial_manual_motion=defaults_motion,
            transitions=per_point_default_transitions,
        )
        for _ in range(n_points)
    ]

    for override_idx, override in enumerate(scenario.point_overrides):
        indices = _normalize_indices(
            cast(int | Iterable[int] | None, override.point_index),
            n_points=n_points,
            where=f"scenario.point_overrides[{override_idx}]",
        )
        mode, motion = _normalize_mode_and_motion(
            override.initial_mode,
            override.manual_motion,
            override.manual_velocity,
            where=f"scenario.point_overrides[{override_idx}]",
            mode_field="initial_mode",
        )
        transitions = _normalize_transitions(
            override.transitions,
            where=f"scenario.point_overrides[{override_idx}]",
            n_points=n_points,
        )

        for point_index in indices:
            plans[point_index] = _PointPlanBucket(
                initial_mode=mode,
                initial_manual_motion=motion,
                transitions=transitions,
            )

    per_point_plans = tuple(
        NormalizedPointPlan(
            point_index=i,
            initial_mode=plan.initial_mode,
            initial_manual_motion=plan.initial_manual_motion,
            transitions=plan.transitions,
        )
        for i, plan in enumerate(plans)
    )

    return NormalizedScenario(
        name=scenario.name,
        initialization=scenario.initialization,
        per_point_plans=per_point_plans,
        global_transitions=targeted_default_communication_transitions,
    )


def _build_initial_points(
    *,
    cfg: SimulationConfig,
    desired_points: np.ndarray,
    scenario_name: str,
    scenario_initialization,
    seed: Optional[int],
) -> np.ndarray:
    mode = scenario_initialization.mode

    if mode == "explicit":
        points = np.asarray(scenario_initialization.points, dtype=float)
        if points.shape != desired_points.shape:
            raise ValueError(
                "Scenario '{name}' explicit initialization has shape {actual}, expected {expected} "
                "for structure point count".format(
                    name=scenario_name,
                    actual=tuple(points.shape),
                    expected=tuple(desired_points.shape),
                )
            )
        points = points.copy()
        if cfg.spatial_dimension.value == "2d":
            if not np.allclose(points[:, 2], 0.0, atol=1e-12):
                raise ValueError("2d simulations require planar explicit initial points")
            points[:, 2] = 0.0
        return points

    if mode == "random_uniform":
        half_range = scenario_initialization.half_range
        bound = float(cfg.runtime.uniform_half_range if half_range is None else half_range)
        if bound <= 0.0:
            raise ValueError("scenario.initialization.half_range must be > 0")

        rng = np.random.default_rng(cfg.seed if seed is None else seed)
        points = np.asarray(rng.uniform(-bound, bound, size=desired_points.shape), dtype=float)
        if cfg.spatial_dimension.value == "2d":
            points[:, 2] = 0.0
        return points

    if mode == "random_uniform_flat":
        half_range = scenario_initialization.half_range
        bound = float(cfg.runtime.uniform_half_range if half_range is None else half_range)
        if bound <= 0.0:
            raise ValueError("scenario.initialization.half_range must be > 0")

        rng = np.random.default_rng(cfg.seed if seed is None else seed)
        points = rng.uniform(-bound, bound, size=desired_points.shape)
        points[..., 2] = 0.0
        return np.asarray(points, dtype=float)

    if mode == "desired":
        return desired_points.copy()

    raise ValueError(f"Unsupported scenario initialization mode: {mode}")


def _validate_initialization(initialization: InitialStateSpec) -> None:
    if initialization.mode not in {"random_uniform", "random_uniform_flat", "explicit", "desired"}:
        raise ValueError(
            "scenario.initialization.mode must be one of {'random_uniform', 'random_uniform_flat', 'explicit', 'desired'}"
        )

    if initialization.mode == "random_uniform" or initialization.mode == "random_uniform_flat":
        if initialization.points is not None:
            raise ValueError(
                f"scenario.initialization.points must be omitted for {initialization.mode} mode"
            )
        if initialization.half_range is not None and float(initialization.half_range) <= 0.0:
            raise ValueError("scenario.initialization.half_range must be > 0 when provided")

    if initialization.mode == "explicit":
        if initialization.points is None:
            raise ValueError("scenario.initialization.points is required for explicit mode")
        arr = np.asarray(initialization.points, dtype=float)
        if arr.ndim != 2 or arr.shape[1] != 3:
            raise ValueError("scenario.initialization.points must have shape (n_points, 3)")
        if initialization.half_range is not None:
            raise ValueError("scenario.initialization.half_range must be omitted for explicit mode")


def _validate_plan_shape(plan: PointPlan, *, where: str) -> None:
    _normalize_mode_and_motion(
        plan.initial_mode,
        plan.manual_motion,
        plan.manual_velocity,
        where=where,
        mode_field="initial_mode",
    )
    _normalize_transitions(plan.transitions, where=where)


def _normalize_indices(
    indices_value: int | Iterable[int] | ExceptFor | None,
    *,
    n_points: int,
    where: str,
) -> tuple[int, ...]:
    if isinstance(indices_value, bool):
        raise ValueError(f"{where}.point_index must be an integer index or selector")

    if isinstance(indices_value, int):
        indices = (int(indices_value),)
    elif isinstance(indices_value, ExceptFor):
        excluded = _normalize_index_iterable(
            indices_value.indices,
            where=f"{where}.point_index.indices",
            n_points=n_points,
        )
        excluded_set = set(excluded)
        indices = tuple(i for i in range(int(n_points)) if i not in excluded_set)
    else:
        if indices_value is None:
            raise ValueError(f"{where}.point_index is required")
        indices = _normalize_index_iterable(
            indices_value,
            where=f"{where}.point_index",
            n_points=n_points,
        )

    if not indices:
        raise ValueError(f"{where}.point_index must not be empty")

    if len(set(indices)) != len(indices):
        raise ValueError(f"{where}.point_index contains duplicates")

    for point_index in indices:
        if point_index < 0 or point_index >= n_points:
            raise ValueError(
                f"{where}.point_index contains out-of-range index {point_index} for {n_points} points"
            )

    return indices


def _normalize_index_iterable(values: Iterable[int], *, where: str, n_points: int) -> tuple[int, ...]:
    try:
        raw = tuple(values)
    except TypeError as exc:
        raise ValueError(f"{where} must be an int or an iterable of ints") from exc

    normalized: list[int] = []
    for idx, value in enumerate(raw):
        if isinstance(value, bool):
            raise ValueError(f"{where}[{idx}] must be an integer")
        try:
            point_index = int(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{where}[{idx}] must be an integer") from exc
        if point_index < 0 or point_index >= n_points:
            raise ValueError(
                f"{where} contains out-of-range index {point_index} for {n_points} points"
            )
        normalized.append(point_index)

    if len(set(normalized)) != len(normalized):
        raise ValueError(f"{where} contains duplicates")

    return tuple(normalized)


def _normalize_mode_and_motion(
    mode: str,
    manual_motion,
    manual_velocity,
    *,
    where: str,
    mode_field: str,
) -> tuple[
    str,
    NormalizedConstantVelocity | NormalizedLinearAcceleration | NormalizedRadialAcceleration,
]:
    if mode not in {"algorithm", "manual", "frozen"}:
        raise ValueError(
            f"{where}.{mode_field} must be one of {{'algorithm', 'manual', 'frozen'}}"
        )

    if manual_motion is not None and manual_velocity is not None:
        raise ValueError(f"{where} cannot define both manual_motion and manual_velocity")

    if mode == "frozen":
        if manual_motion is not None:
            raise ValueError(f"{where}.manual_motion must be omitted when {mode_field}='frozen'")
        if manual_velocity is not None:
            raise ValueError(f"{where}.manual_velocity must be omitted when {mode_field}='frozen'")
        return "manual", NormalizedConstantVelocity(velocity=np.zeros(3, dtype=float))

    if mode == "algorithm":
        if manual_motion is not None:
            raise ValueError(f"{where}.manual_motion must be omitted when {mode_field}='algorithm'")
        if manual_velocity is not None:
            raise ValueError(f"{where}.manual_velocity must be omitted when {mode_field}='algorithm'")
        return "algorithm", NormalizedConstantVelocity(velocity=np.zeros(3, dtype=float))

    if manual_motion is None and manual_velocity is None:
        raise ValueError(
            f"{where}.manual_motion is required when {mode_field}='manual'"
        )

    if manual_motion is not None:
        normalized_motion = _normalize_manual_motion(manual_motion, where=f"{where}.manual_motion")
    else:
        normalized_motion = _normalize_manual_motion(
            ConstantVelocity(velocity=cast(Sequence[float], manual_velocity)),
            where=f"{where}.manual_velocity",
        )
    return "manual", normalized_motion


def _normalize_manual_motion(
    value,
    *,
    where: str,
) -> NormalizedConstantVelocity | NormalizedLinearAcceleration | NormalizedRadialAcceleration:
    if isinstance(value, ConstantVelocity):
        return NormalizedConstantVelocity(velocity=_normalize_vector3(value.velocity, where=f"{where}.velocity"))

    if isinstance(value, LinearAcceleration):
        return NormalizedLinearAcceleration(
            acceleration=_normalize_vector3(value.a, where=f"{where}.a")
        )

    if isinstance(value, RadialAcceleration):
        axis = _normalize_vector3(value.axis, where=f"{where}.axis")
        axis_norm = float(np.linalg.norm(axis))
        if axis_norm <= 0.0:
            raise ValueError(f"{where}.axis must be non-zero")
        acceleration = float(value.acceleration)
        if not np.isfinite(acceleration):
            raise ValueError(f"{where}.acceleration must be finite")

        speed_magnitude: float | None
        if value.speed_magnitude is None:
            speed_magnitude = None
        else:
            speed_magnitude = float(value.speed_magnitude)
            if not np.isfinite(speed_magnitude):
                raise ValueError(f"{where}.speed_magnitude must be finite when provided")
            if speed_magnitude < 0.0:
                raise ValueError(f"{where}.speed_magnitude must be >= 0 when provided")

        center = _normalize_vector3(value.center, where=f"{where}.center")
        return NormalizedRadialAcceleration(
            acceleration=acceleration,
            center=center,
            axis=axis / axis_norm,
            speed_magnitude=speed_magnitude,
        )

    return NormalizedConstantVelocity(velocity=_normalize_vector3(value, where=where))


def _normalize_vector3(value, *, where: str) -> np.ndarray:
    vector = np.asarray(value, dtype=float)
    if vector.shape != (3,):
        raise ValueError(f"{where} must have shape (3,)")
    if not np.isfinite(vector).all():
        raise ValueError(f"{where} must contain only finite values")
    return vector


def _normalize_transitions(
    transitions: Iterable[TransitionRule],
    *,
    where: str,
    n_points: int | None = None,
) -> tuple[NormalizedTransition, ...]:
    normalized: list[NormalizedTransition] = []

    for transition_idx, transition in enumerate(transitions):
        if not isinstance(transition, TransitionRule):
            raise ValueError(f"{where}.transitions[{transition_idx}] must be a TransitionRule")

        when = transition.when
        if isinstance(when, IterationAt):
            if when.iteration < 0:
                raise ValueError(f"{where}.transitions[{transition_idx}].when.iteration must be >= 0")
        else:
            raise ValueError(
                f"{where}.transitions[{transition_idx}].when must be IterationAt"
            )

        action = _normalize_transition_action(
            transition.then,
            where=f"{where}.transitions[{transition_idx}].then",
            n_points=n_points,
        )
        normalized.append(NormalizedTransition(when=when, action=action))

    return tuple(normalized)


def _normalize_transition_action(
    action,
    *,
    where: str,
    n_points: int | None,
) -> NormalizedSetMode | NormalizedUpdateManualMotion | NormalizedSetCommunication:
    if isinstance(action, SetMode):
        return _normalize_set_mode(action, where=where)

    if isinstance(action, UpdateManualMotion):
        return _normalize_update_manual_motion(action, where=where)

    if isinstance(action, SetCommunication):
        if not isinstance(action.enabled, bool):
            raise ValueError(f"{where}.enabled must be a boolean")
        target_indices = None
        if action.point_index is not None and n_points is not None:
            target_indices = _normalize_indices(
                action.point_index,
                n_points=n_points,
                where=f"{where}.point_index",
            )
        return NormalizedSetCommunication(
            enabled=action.enabled,
            target_indices=target_indices,
        )

    raise ValueError(
        f"{where} must be a SetMode, UpdateManualMotion, or SetCommunication"
    )


def _normalize_set_mode(action: SetMode, *, where: str) -> NormalizedSetMode:
    if not isinstance(action, SetMode):
        raise ValueError(f"{where} must be a SetMode")

    if action.mode not in {"algorithm", "manual", "frozen"}:
        raise ValueError(f"{where}.mode must be one of {{'algorithm', 'manual', 'frozen'}}")

    normalized_mode, manual_motion = _normalize_mode_and_motion(
        action.mode,
        action.manual_motion,
        action.manual_velocity,
        where=where,
        mode_field="mode",
    )

    if action.duration is not None:
        if action.duration <= 0:
            raise ValueError(f"{where}.duration must be > 0 when provided")
        if normalized_mode != "manual":
            raise ValueError(f"{where}.duration is supported only for manual/frozen actions")

    if action.release is not None and action.duration is None:
        raise ValueError(f"{where}.release requires duration to be set")

    release_mode: str | None
    if action.release is None:
        release_mode = None
    elif action.release == "stay":
        release_mode = "manual"
    elif action.release == "back_to_algorithm":
        release_mode = "algorithm"
    else:
        raise ValueError(
            f"{where}.release must be one of {{'stay', 'back_to_algorithm'}}"
        )

    return NormalizedSetMode(
        mode=normalized_mode,
        manual_motion=manual_motion,
        duration=action.duration,
        release_mode=release_mode,
    )


def _normalize_update_manual_motion(
    action: UpdateManualMotion,
    *,
    where: str,
) -> NormalizedUpdateManualMotion:
    return NormalizedUpdateManualMotion(
        manual_motion=_normalize_manual_motion(action.manual_motion, where=f"{where}.manual_motion"),
    )



