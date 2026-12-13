from __future__ import annotations

import logging
import unittest

import numpy as np

from simulator.config import (
    EkfBackend,
    EstimatorStructure,
    GuidanceBackend,
    GuidanceRuntimeBackend,
    SimulationConfig,
    SpatialDimension,
)
from simulator.config.validation import _validate_simulation_config
from simulator.control import LocalPairGuidanceInput, calculate_relative_pair_acceleration
from simulator.core.runner import SimulationRunConfiguration
from simulator.core.simulation_runner import SimulationRunner
from simulator.core.structures import StructureType
from simulator.estimation.relative_range_ekf import RelativeRangeEKF, RelativeRangeEKFConfig
from simulator.estimation.swarm_ekf import SwarmEKF, SwarmEKFConfig
from simulator.scenarios import prepare_simulation_inputs_for_scenario
from simulator.scenarios.models import InitialStateSpec, PointPlan, Scenario


def _swarm_runner(structure: str, spatial_dimension: SpatialDimension) -> SimulationRunner:
    cfg = SimulationConfig(seed=3)
    cfg.spatial_dimension = spatial_dimension
    cfg.logging.log_level = logging.WARNING
    cfg.visualization.plot = False
    cfg.structure.scale = 12.0
    cfg.runtime.ekf_backend = EkfBackend.PYTHON
    cfg.runtime.guidance_backend = GuidanceBackend.PYTHON
    cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.PYTHON
    cfg.runtime.estimator_structure = EstimatorStructure.SWARM
    scenario = Scenario(
        name="swarm_ekf_test",
        structure=StructureType.Predefined(structure),
        initialization=InitialStateSpec(mode="desired"),
        defaults=PointPlan(initial_mode="algorithm"),
    )
    inputs = prepare_simulation_inputs_for_scenario(SimulationRunConfiguration(cfg=cfg, scenario=scenario))
    return SimulationRunner(inputs, compute_point_error=False, collect_ekf_diagnostics=False)


class SwarmEKFTests(unittest.TestCase):
    def test_two_drones_reproduce_the_pairwise_ekf(self) -> None:
        for d in (2, 3):
            rng = np.random.default_rng(1)
            pair = RelativeRangeEKF(
                initial_relative_position=np.asarray([5.0, 1.0, 0.5][:d]),
                initial_relative_velocity=np.asarray([0.1, -0.2, 0.05][:d]),
                spatial_dimension=d,
                cfg=RelativeRangeEKFConfig(
                    process_acceleration_std=0.35,
                    measurement_range_std=0.04,
                    measurement_relative_altitude_std=float(np.sqrt(2.0) * 0.08),
                ),
                backend="python",
                collect_diagnostics=False,
            )
            swarm = SwarmEKF(
                initial_positions=np.vstack([np.zeros(d), [5.0, 1.0, 0.5][:d]]),
                initial_velocities=np.vstack([np.zeros(d), [0.1, -0.2, 0.05][:d]]),
                spatial_dimension=d,
                cfg=SwarmEKFConfig(
                    process_acceleration_std=0.35,
                    acceleration_noise_std=0.0,
                    measurement_range_std=0.04,
                    barometer_noise_std=0.08,
                ),
                initial_covariance=np.diag([1.0] * d + [0.25] * d),
            )
            for k in range(400):
                t = 0.01 * k
                if k % 4 == 0:
                    a0, a1 = rng.normal(0.0, 1.0, d), rng.normal(0.0, 1.0, d)
                    pair.predict(timestamp=t, control_relative_acceleration=a1 - a0)
                    swarm.apply_broadcast(t, accelerations={0: a0, 1: a1})
                if k % 10 == 0:
                    measured = 6.0 + rng.normal()
                    pair.update(timestamp=t, measured_distance=measured)
                    swarm.apply_broadcast(t, ranges={(0, 1): measured})
                if d == 3 and k % 4 == 2:
                    h0, h1 = rng.normal(), 0.4 + rng.normal()
                    pair.update_relative_altitude(measured_relative_altitude=h1 - h0, timestamp=t)
                    swarm.apply_broadcast(t, barometers={0: h0, 1: h1})
            inner = pair._implementation._ekf
            np.testing.assert_allclose(swarm.x, inner.x, atol=1e-10)
            np.testing.assert_allclose(swarm.P, inner.P, atol=1e-10)

    def test_consistent_on_matched_model(self) -> None:
        """Monte Carlo NEES of a 5-drone 3-D swarm stays near its dof.

        Short horizon on purpose: with range-only updates the common rotation
        of the formation is weakly observable and the Cartesian EKF becomes
        overconfident in it over tens of seconds (with linear position
        measurements the same model stays consistent indefinitely).
        """
        n, d, dt = 5, 3, 0.01
        cfg = SwarmEKFConfig(
            process_acceleration_std=0.35,
            acceleration_noise_std=0.0,
            measurement_range_std=0.04,
            barometer_noise_std=0.08,
            initial_position_std=0.1,
            initial_velocity_std=0.2,
        )
        q = cfg.per_drone_acceleration_psd
        nominal = 10.0 * np.asarray(
            [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 0], [0.5, 0.5, 0.6]], dtype=float
        )
        nees = []
        for run in range(20):
            rng = np.random.default_rng(100 + run)
            p = nominal + rng.normal(0.0, cfg.initial_position_std, (n, d))
            v = rng.normal(0.0, cfg.initial_velocity_std, (n, d))
            ekf = SwarmEKF(initial_positions=nominal, spatial_dimension=d, cfg=cfg)
            held = np.zeros((n, d))
            for k in range(200):
                t = k * dt
                acc = None
                if k % 4 == 0:
                    held = rng.normal(0.0, 0.5, (n, d))
                    acc = {i: held[i] for i in range(n)}
                ranges = baro = None
                if k % 10 == 0:
                    ranges = {
                        (i, j): float(np.linalg.norm(p[j] - p[i]) + rng.normal(0.0, 0.04))
                        for i in range(n)
                        for j in range(i + 1, n)
                    }
                    baro = {i: float(p[i, 2] + rng.normal(0.0, 0.08)) for i in range(n)}
                ekf.apply_broadcast(t, accelerations=acc, ranges=ranges, barometers=baro)
                if k % 50 == 49:
                    nees.append(ekf.nees(p, v) / ekf.x.size)
                a = held + rng.normal(0.0, np.sqrt(q / dt), (n, d))
                p = p + v * dt + 0.5 * a * dt * dt
                v = v + a * dt
        self.assertLess(abs(np.mean(nees) - 1.0), 0.25, f"mean NEES/dof {np.mean(nees):.2f}")

    def test_replicated_copies_stay_identical_with_opposite_pair_forces(self) -> None:
        for structure, dim in (("hexagon", SpatialDimension.TWO_D), ("pyramid", SpatialDimension.THREE_D)):
            runner = _swarm_runner(structure, dim)
            engine = runner.engine
            for _ in range(300):
                engine.step()
            copies = engine.swarm_filters
            self.assertEqual(len(copies), len(engine.points))
            self.assertEqual(len({id(c) for c in copies}), len(copies))
            for other in copies[1:]:
                self.assertTrue(np.array_equal(other.x, copies[0].x))
                self.assertTrue(np.array_equal(other.P, copies[0].P))
            cfg = engine.cfg
            targets = runner.simulation_inputs.targets
            n = len(engine.points)
            for a in range(n):
                for b in range(a + 1, n):
                    forces = []
                    for owner in (a, b):
                        view = engine._ekf_filters_for_point(owner)[(a, b)]
                        self.assertIs(view._ekf, copies[owner])
                        e = view.estimate
                        mask = np.zeros(n, dtype=bool)
                        mask[[a, b]] = True
                        forces.append(
                            calculate_relative_pair_acceleration(
                                LocalPairGuidanceInput(
                                    point_index=owner,
                                    dimension=3,
                                    spatial_dimension=cfg.spatial_dimension.axis_count,
                                    speed_coef=float(cfg.runtime.speed_coef),
                                    current_velocity=np.zeros(3),
                                    dt=float(cfg.runtime.dt),
                                    desired_distances=np.asarray(targets.desired_distances)[owner],
                                    desired_relative_altitudes=np.asarray(
                                        targets.desired_relative_altitudes
                                    )[owner],
                                    ekf_filters={},
                                    ekf_ready_by_pair={},
                                    communication_enabled=mask,
                                    oracle_relative_states={
                                        (a, b): (e.relative_position, e.relative_velocity)
                                    },
                                )
                            )
                        )
                    self.assertGreater(np.linalg.norm(forces[0]), 0.0)
                    self.assertTrue(np.array_equal(forces[0], -forces[1]))

    def test_swarm_requires_python_guidance_runtime(self) -> None:
        cfg = SimulationConfig()
        cfg.runtime.estimator_structure = EstimatorStructure.SWARM
        cfg.runtime.guidance_backend = GuidanceBackend.C
        cfg.runtime.guidance_runtime_backend = GuidanceRuntimeBackend.C
        with self.assertRaises(ValueError):
            _validate_simulation_config(cfg)


if __name__ == "__main__":
    unittest.main()
