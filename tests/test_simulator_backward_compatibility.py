import logging
from unittest.mock import patch

from simulator import SimulationRunConfiguration, run_simulation
from simulator.integrations import run_simulation_headless
from simulator.main import build_simulation_run_configuration, main
from simulator.core.simulation_runner import SimulationRunner


def test_default_run_configuration_shape_is_preserved() -> None:
    run_config = build_simulation_run_configuration()
    assert isinstance(run_config, SimulationRunConfiguration)
    assert run_config.cfg.visualization.plot is False
    assert hasattr(run_config, "scenario")


def test_main_remains_callable_for_default_and_matlab_modes() -> None:
    with patch("simulator.main.run_simulation", return_value="sentinel") as mocked_run:
        result_default = main(matlab=False)
        result_matlab = main(matlab=True)

    assert result_default == "sentinel"
    assert result_matlab == "sentinel"
    assert mocked_run.call_count == 2

    default_config = mocked_run.call_args_list[0].args[0]
    matlab_config = mocked_run.call_args_list[1].args[0]
    assert default_config.cfg.logging.log_level == logging.DEBUG
    assert matlab_config.cfg.visualization.plot is False


def test_public_simulator_imports_remain_available() -> None:
    assert callable(run_simulation)
    assert callable(run_simulation_headless)
    assert callable(SimulationRunner)
