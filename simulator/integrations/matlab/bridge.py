"""Python bridge for MATLAB-facing headless simulation execution.

This module lives on the Python side of the integration boundary.
MATLAB scripts belong under ``simulator/integrations/matlab/`` and import this
module via ``simulator.integrations.matlab`` when they need headless simulator
output.

This module is intentionally minimal:
- no CLI behavior
- no plotting
- no logging configuration

It provides a single function that runs the simulation in headless mode and
returns the full position history as a plain NumPy array.
"""
from __future__ import annotations

import numpy as np

from simulator.main import main
from simulator.core.models import SimulationResult


def _as_matlab_array(result: SimulationResult | np.ndarray | None) -> np.ndarray:
    if result is None:
        raise RuntimeError("Headless simulator run expected positions history but received None")
    if isinstance(result, SimulationResult):
        positions = result.positions_history
    else:
        positions = result
    return np.array(positions, dtype=np.float64, order="C", copy=True)

def run_simulation_headless() -> np.ndarray:
    return _as_matlab_array(main(matlab=True))

if __name__ == "__main__":
    run_simulation_headless()
