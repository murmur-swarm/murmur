"""Simulation run helpers shared by console apps.

This module builds a synthetic target configuration, runs a chosen simulation
assembly, then either plots progress or records point histories for offline
inspection.
"""
from __future__ import annotations

from dataclasses import dataclass
import logging
from typing import Callable

import numpy as np

from simulator.config import SimulationConfig
from simulator.config.validation import validate_config
from simulator.scenarios import prepare_simulation_inputs_for_scenario
from simulator.scenarios.models import Scenario
from simulator.visualization import make_draw_callback
from .engine import PointRuntimeState
from .simulation_runner import SimulationRunner
from .models import SimulationResult
from .setup import SimulationInputs


logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class SimulationRunConfiguration:
    cfg: SimulationConfig
    scenario: Scenario


def _build_callback_for_cfg(
    cfg: SimulationConfig,
    desired_points: np.ndarray,
) -> Callable[..., None]:
    if cfg.visualization.plot:
        return make_draw_callback(
            desired_points,
            trail_length=cfg.visualization.trail_length,
            width_px=cfg.visualization.width_px,
            height_px=cfg.visualization.height_px,
            dpi=cfg.visualization.dpi,
            pos_x=cfg.visualization.pos_x,
            pos_y=cfg.visualization.pos_y,
            fps=cfg.visualization.fps,
            frame_stride=cfg.visualization.frame_stride,
            xlim=cfg.visualization.xlim,
            ylim=cfg.visualization.ylim,
            zlim=cfg.visualization.zlim,
        )

    def _ignore_positions(
        points: np.ndarray,
        frame_loss: float,
        communication_enabled: np.ndarray | None = None,
    ) -> None:
        del points, frame_loss, communication_enabled

    return _ignore_positions


def _build_callback(
    simulation_inputs: SimulationInputs,
):
    """Build the execution callback from prepared simulation inputs."""
    cfg = simulation_inputs.cfg
    desired_points = simulation_inputs.targets.desired_points
    return _build_callback_for_cfg(cfg, desired_points)


def configure_logging(run_config: SimulationRunConfiguration) -> None:
    """Configure logging for a scenario run.

    Parameters
    ----------
    run_config : SimulationRunConfiguration
        Run-level configuration bundle containing the simulation logging settings.
    """    
    logging.basicConfig(
        level=run_config.cfg.logging.log_level,
        format="%(asctime)s | %(levelname)s | %(name)s | %(message)s",
    )


def run_simulation(
    run_config: SimulationRunConfiguration,
) -> SimulationResult:
    """Run a declarative scenario from a complete simulation run configuration.

    Returns the positions history and per-frame loss history for the scenario.
    """
    validate_config(run_config)
    configure_logging(run_config)

    logger.info("Starting simulation scenario: %s", run_config.scenario.name)

    simulation_inputs = prepare_simulation_inputs_for_scenario(run_config)
    draw_callback = _build_callback(simulation_inputs)

    def state_callback(state: PointRuntimeState, frame_loss: float) -> None:
        draw_callback(
            state.positions,
            frame_loss,
            state.communication_enabled,
        )

    runner = SimulationRunner(simulation_inputs, state_callback=state_callback)
    return runner.run()
