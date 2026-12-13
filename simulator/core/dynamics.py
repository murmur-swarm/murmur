from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from simulator.config import SimulationConfig, SpatialDimension

from .models import Point


def clamp_vector_norm(
    vec: np.ndarray,
    max_norm: float,
) -> np.ndarray:
    """Clamp a vector so its magnitude does not exceed ``max_norm``."""
    v = np.asarray(vec, dtype=float)
    norm = float(np.linalg.norm(v))

    if norm == 0.0 or norm <= max_norm:
        return v

    return v * (float(max_norm) / norm)


@dataclass(slots=True)
class DynamicsModel:
    cfg: SimulationConfig
    rng: np.random.Generator
    lag_taus: np.ndarray = field(init=False, repr=False)

    def initialize_lag_taus(self, num_points: int) -> None:
        tau_nominal = float(self.cfg.runtime.acceleration_lag_tau)
        if tau_nominal == 0.0:
            self.lag_taus = np.zeros(num_points, dtype=float)
            return

        z = self.rng.standard_normal(num_points)
        self.lag_taus = tau_nominal * np.exp(0.2 * z - 0.02)

    def _tau_for_point(self, point: Point) -> float:
        if point.index is None:
            raise ValueError("DynamicsModel requires Point.index to resolve lag tau")
        point_index = int(point.index)
        if point_index < 0:
            raise ValueError("DynamicsModel requires Point.index to be non-negative")
        return self.lag_taus[point_index]

    def integrate_point_dynamics(
        self,
        point: Point,
        reference_velocity: np.ndarray | None = None,
    ) -> Point:
        """One integration step. ``reference_velocity`` (speed_limit_reference
        'formation'): the speed limit applies to the velocity relative to it."""
        dt = self.cfg.runtime.dt
        max_speed = float(self.cfg.runtime.max_speed)
        max_acceleration = float(self.cfg.runtime.max_acceleration)

        tau_i = float(self._tau_for_point(point))

        alpha = 1.0 if tau_i == 0.0 else 1.0 - np.exp(-dt / tau_i)

        position_prev = np.asarray(point.position, dtype=float)
        velocity_prev = np.asarray(point.velocity, dtype=float)
        acceleration_prev = np.asarray(point.acceleration, dtype=float)
        desired_acceleration = np.asarray(point.desired_acceleration, dtype=float)
        if self.cfg.spatial_dimension is SpatialDimension.TWO_D:
            desired_acceleration = desired_acceleration.copy()
            desired_acceleration[2] = 0.0

        acceleration = acceleration_prev + alpha * (
            desired_acceleration - acceleration_prev
        )
        acceleration = clamp_vector_norm(acceleration, max_acceleration)

        velocity = velocity_prev + acceleration * dt
        if reference_velocity is None:
            velocity = clamp_vector_norm(velocity, max_speed)
        else:
            reference = np.asarray(reference_velocity, dtype=float)
            velocity = reference + clamp_vector_norm(velocity - reference, max_speed)

        realized_acceleration = (velocity - velocity_prev) / dt

        position = position_prev + velocity * dt

        if self.cfg.spatial_dimension is SpatialDimension.TWO_D:
            position[2] = 0.0
            velocity[2] = 0.0
            realized_acceleration[2] = 0.0

        point.position = np.asarray(position, dtype=float)
        point.velocity = np.asarray(velocity, dtype=float)
        point.acceleration = np.asarray(realized_acceleration, dtype=float)
        return point
