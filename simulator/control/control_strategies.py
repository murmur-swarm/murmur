from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Protocol

import numpy as np

from simulator.config import ControlAlgorithm

from simulator.core.models import Point
from .relative_pair_guidance import LocalPairGuidanceInput, RelativePairController


class ControlStrategy(Protocol):
    """Compute the desired acceleration for one point at the control stage."""

    def compute_desired_acceleration(self, point_index: int, point: Point) -> np.ndarray | None:
        ...


@dataclass(frozen=True, slots=True)
class ControlStrategyContext:
    """Runtime helpers shared with control strategies."""

    controllers: list[RelativePairController]
    point_ekfs_ready: Callable[[int], bool]
    build_guidance_input: Callable[[int, Point | None], LocalPairGuidanceInput]


class LocalPairRelativeEkfControlStrategy:
    """Use local pairwise EKF guidance for algorithm-driven points."""

    def __init__(self, context: ControlStrategyContext) -> None:
        self.context = context

    def compute_desired_acceleration(self, point_index: int, point: Point) -> np.ndarray | None:
        if not self.context.point_ekfs_ready(point_index):
            return None
        guidance_input = self.context.build_guidance_input(point_index, point)
        return self.context.controllers[point_index].step(guidance_input)


def build_control_strategy(
    control_algorithm: ControlAlgorithm,
    context: ControlStrategyContext,
) -> ControlStrategy:
    """Build the configured control strategy once during engine setup."""

    if control_algorithm == ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF:
        return LocalPairRelativeEkfControlStrategy(context)

    if control_algorithm == ControlAlgorithm.PAIR_DISTANCE_SETPOINT:
        raise ValueError(
            "Control algorithm 'pair_distance_setpoint' is reserved for future work and is not implemented yet."
        )

    raise ValueError(f"Unsupported control algorithm: {control_algorithm}")
