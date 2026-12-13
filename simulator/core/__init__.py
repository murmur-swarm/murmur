"""Core simulation models, assembly, and execution APIs."""

from .dynamics import DynamicsModel
from .engine import SimulationEngine
from .geometry import (
    compute_distance,
    distance_matrix,
    error_matrix,
    formation_loss,
    formation_loss_from_distances,
    formation_loss_from_errors,
    upper_triangle_distance_errors,
    validate_distances,
)
from .models import MeasurementId, MeasurementSample, Point, PointMeasurements, SimulationResult
from .runner import SimulationRunConfiguration, configure_logging, run_simulation
from .sensors import SensorEmulator
from .setup import (
    SimulationInputs,
    StructureSpec,
    StructureTargets,
    build_initial_points,
    build_simulation_inputs,
    build_structure_targets,
    resolve_scenario_adapter,
)
from .simulation_runner import SimulationRunner
from .structures import (
    MAX_STRUCTURE_POINTS,
    StructureKind,
    StructureType,
    build_desired_distances,
    get_structure,
)

__all__ = [
    "DynamicsModel",
    "SimulationEngine",
    "SimulationInputs",
    "SimulationRunConfiguration",
    "SimulationRunner",
    "SensorEmulator",
    "StructureSpec",
    "StructureTargets",
    "MeasurementId",
    "MeasurementSample",
    "Point",
    "PointMeasurements",
    "SimulationResult",
    "compute_distance",
    "distance_matrix",
    "error_matrix",
    "upper_triangle_distance_errors",
    "formation_loss_from_errors",
    "formation_loss_from_distances",
    "formation_loss",
    "validate_distances",
    "StructureKind",
    "StructureType",
    "MAX_STRUCTURE_POINTS",
    "build_desired_distances",
    "build_initial_points",
    "build_simulation_inputs",
    "build_structure_targets",
    "configure_logging",
    "get_structure",
    "resolve_scenario_adapter",
    "run_simulation",
]
