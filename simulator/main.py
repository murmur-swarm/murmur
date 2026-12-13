"""Primary runnable entry point for the simulator package."""

from __future__ import annotations

import logging
import sys
from pathlib import Path

# Allow direct execution via ``python simulator/main.py`` in addition to
# package-style execution such as ``python -m simulator.main``.
if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from simulator.config.config_models import EkfInitializationMode
from simulator.config import ControlAlgorithm, SimulationConfig
from simulator.core.runner import SimulationRunConfiguration, run_simulation
from simulator import scenarios

def build_simulation_run_configuration() -> SimulationRunConfiguration:
    """Build the default simulator configuration and scenario definition."""
    cfg = SimulationConfig()

    # ============================================================
    # Global / reproducibility
    # ============================================================
    scale = 12
    seed = 233

    cfg.seed = seed

    # ============================================================
    # Logging / visualization
    # ============================================================
    cfg.logging.log_level = logging.INFO
    cfg.visualization.plot = False

    # Optional visualization bounds
    cfg.visualization.xlim = (-scale * 1.5, scale * 1.5)
    cfg.visualization.ylim = (-scale * 1.5, scale * 1.5)
    cfg.visualization.zlim = (-scale * 1.5, scale * 1.5)

    # ============================================================
    # Structure
    # ============================================================
    cfg.structure.scale = float(scale)

    # ============================================================
    # Runtime / dynamics
    # ============================================================
    cfg.runtime.dt = 0.01
    cfg.runtime.max_iterations = int(50 / cfg.runtime.dt)
    cfg.runtime.speed_coef = 0.25
    cfg.runtime.acceleration_lag_tau = 0.2
    cfg.runtime.guidance_velocity_noise_std = 0.5

    # Stop / clipping thresholds
    cfg.runtime.loss_threshold = 0.25
    cfg.runtime.max_speed = 4.0
    cfg.runtime.max_acceleration = 25

    # Uniform initialization range
    cfg.runtime.uniform_half_range = scale

    cfg.runtime.ekf_initialization = EkfInitializationMode.MDS

    # ============================================================
    # Sensors and noise
    # ============================================================
    cfg.sensors.distance_update_rate_hz = 10
    cfg.sensors.distance_noise_std = 0.04

    cfg.sensors.acceleration_update_rate_hz = 100
    cfg.sensors.acceleration_sensor_noise_std = 0.02
    cfg.sensors.ekf_process_acceleration_std = 0.35

    cfg.sensors.barometer_update_rate_hz = 25
    cfg.sensors.barometer_noise_std = 0.08

    # ============================================================
    # Algorithm selection
    # ============================================================
    cfg.control_algorithm = ControlAlgorithm.LOCAL_PAIR_RELATIVE_EKF

    # ============================================================
    # Scenario selection
    # ============================================================

    # Scenario declarations live in scenarios/presets.py.
    # scenario = scenarios.mixed_control_scenario()
    # scenario = scenarios.algorithm_only_scenario(scale)
    # scenario = scenarios.algorithm_only_flat_scenario(scale)
    scenario = scenarios.custom_scenario2()


    return SimulationRunConfiguration(
        cfg=cfg,
        scenario=scenario,
    )

def main(matlab: bool = False):
    """Run the default simulator scenario."""
    run_config = build_simulation_run_configuration()
    if matlab:
        run_config.cfg.visualization.plot = False
    else:
        run_config.cfg.logging.log_level = logging.DEBUG

    return run_simulation(run_config)

if __name__ == "__main__":
    main()
