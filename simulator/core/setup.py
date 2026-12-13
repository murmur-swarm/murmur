from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, Optional, Tuple

import numpy as np

from simulator.config import SimulationConfig, SpatialDimension
from simulator.core.geometry import distance_matrix
from simulator.core.structures import StructureType, get_structure

if TYPE_CHECKING:
    from simulator.scenarios.adapter import ScenarioAdapter


@dataclass(frozen=True)
class StructureSpec:
    structure: StructureType = StructureType.Predefined("hexagram")
    scale: float = 1.0
    translation: Tuple[float, float] = (0.0, 0.0)
    rotation_deg: float = 0.0
    translation_xyz: Tuple[float, float, float] | None = None
    rotation_rpy_deg: Tuple[float, float, float] | None = None
    spatial_dimension: SpatialDimension | None = None


@dataclass(frozen=True)
class SimulationInputs:
    cfg: SimulationConfig
    initial_points: np.ndarray
    targets: "StructureTargets"
    scenario_adapter: "ScenarioAdapter"

    @property
    def desired_distances(self) -> np.ndarray:
        return self.targets.desired_distances


@dataclass(frozen=True)
class StructureTargets:
    desired_points: np.ndarray
    desired_distances: np.ndarray
    desired_heights: np.ndarray
    desired_relative_altitudes: np.ndarray | None = None

    def __post_init__(self) -> None:
        desired_points = np.asarray(self.desired_points, dtype=float)
        desired_distances = np.asarray(self.desired_distances, dtype=float)
        desired_heights = np.asarray(self.desired_heights, dtype=float)
        if desired_points.ndim != 2 or desired_points.shape[1] != 3:
            raise ValueError("StructureTargets desired_points must have shape (n, 3)")
        point_count = int(desired_points.shape[0])
        if desired_distances.shape != (point_count, point_count):
            raise ValueError(
                "StructureTargets desired_distances must have shape (n, n)"
            )
        if desired_heights.shape != (point_count,):
            raise ValueError(
                "StructureTargets desired_heights must have shape (n,)"
            )
        relative_altitudes = self.desired_relative_altitudes
        if relative_altitudes is None:
            relative_altitudes = (
                desired_heights[np.newaxis, :] - desired_heights[:, np.newaxis]
            )
        relative_altitudes = np.asarray(relative_altitudes, dtype=float)
        expected_relative_altitudes = (
            desired_heights[np.newaxis, :] - desired_heights[:, np.newaxis]
        )
        if relative_altitudes.shape != (point_count, point_count):
            raise ValueError(
                "StructureTargets desired_relative_altitudes must have shape (n, n)"
            )
        if not np.all(np.isfinite(relative_altitudes)):
            raise ValueError(
                "StructureTargets desired_relative_altitudes must be finite"
            )
        if not np.allclose(
            relative_altitudes,
            expected_relative_altitudes,
            rtol=0.0,
            atol=1e-12,
        ):
            raise ValueError(
                "StructureTargets desired_relative_altitudes must match desired_heights"
            )
        object.__setattr__(self, "desired_relative_altitudes", relative_altitudes)


def build_structure_targets(spec: StructureSpec) -> StructureTargets:
    desired_points = get_structure(spec=spec)
    if (
        spec.spatial_dimension is SpatialDimension.TWO_D
        and not np.allclose(desired_points[:, 2], 0.0, atol=1e-12)
    ):
        raise ValueError("2d simulations require a planar target structure")
    desired_distances = distance_matrix(np.asarray(desired_points, dtype=float))
    desired_heights = np.asarray(desired_points[:, 2], dtype=float)
    desired_relative_altitudes = (
        desired_heights[np.newaxis, :] - desired_heights[:, np.newaxis]
    )
    return StructureTargets(
        desired_points=np.asarray(desired_points, dtype=float),
        desired_distances=np.asarray(desired_distances, dtype=float),
        desired_heights=np.asarray(desired_heights, dtype=float),
        desired_relative_altitudes=np.asarray(
            desired_relative_altitudes,
            dtype=float,
        ),
    )


def build_initial_points(
    *,
    cfg: SimulationConfig,
    desired_points: np.ndarray,
    seed: Optional[int] = None,
) -> np.ndarray:
    rng = np.random.default_rng(cfg.seed if seed is None else seed)
    bound = cfg.runtime.uniform_half_range
    initial_points = rng.uniform(-bound, bound, size=(len(desired_points), 3))
    if cfg.spatial_dimension is SpatialDimension.TWO_D:
        initial_points[:, 2] = 0.0

    return np.asarray(initial_points, dtype=float)


def resolve_scenario_adapter(
    *,
    cfg: SimulationConfig,
    desired_heights: Optional[np.ndarray] = None,
    scenario_adapter: Optional["ScenarioAdapter"] = None,
    initial_points: np.ndarray | None = None,
    desired_distances: np.ndarray | None = None,
) -> "ScenarioAdapter":
    resolved_scenario_adapter = scenario_adapter

    if resolved_scenario_adapter is None:
        from simulator.scenarios.adapter import ScenarioAdapter

        if initial_points is None or desired_distances is None:
            raise ValueError("initial_points and desired_distances are required when scenario_adapter is not provided")
        resolved_scenario_adapter = ScenarioAdapter(
            (),
            initial_points=np.asarray(initial_points, dtype=float),
            desired_distances=np.asarray(desired_distances, dtype=float),
            desired_heights=(
                None
                if desired_heights is None
                else np.asarray(desired_heights, dtype=float)
            ),
        )
    elif initial_points is not None and desired_distances is not None:
        resolved_scenario_adapter = resolved_scenario_adapter.with_runtime_data(
            initial_points=np.asarray(initial_points, dtype=float),
            desired_distances=np.asarray(desired_distances, dtype=float),
            desired_heights=(
                None
                if desired_heights is None
                else np.asarray(desired_heights, dtype=float)
            ),
        )

    return resolved_scenario_adapter


def build_simulation_inputs(
    *,
    cfg: SimulationConfig,
    structure: StructureType,
    initial_points: Optional[np.ndarray] = None,
    seed: Optional[int] = None,
    scenario_adapter: Optional["ScenarioAdapter"] = None,
) -> SimulationInputs:
    spec = StructureSpec(
        structure=structure,
        scale=float(cfg.structure.scale),
        translation=tuple(cfg.structure.translation),
        rotation_deg=float(cfg.structure.rotation_deg),
        translation_xyz=cfg.structure.translation_xyz,
        rotation_rpy_deg=cfg.structure.rotation_rpy_deg,
        spatial_dimension=cfg.spatial_dimension,
    )
    targets = build_structure_targets(spec)

    points0 = (
        np.asarray(initial_points, dtype=float)
        if initial_points is not None
        else build_initial_points(
            cfg=cfg,
            desired_points=targets.desired_points,
            seed=seed,
        )
    )

    resolved_scenario_adapter = resolve_scenario_adapter(
        cfg=cfg,
        desired_heights=targets.desired_heights,
        scenario_adapter=scenario_adapter,
        initial_points=points0,
        desired_distances=targets.desired_distances,
    )

    return SimulationInputs(
        cfg=cfg,
        initial_points=points0,
        targets=targets,
        scenario_adapter=resolved_scenario_adapter,
    )


