"""R2: inertial/baro data shared through the per-cycle REPORT (Phase D).

runtime.swarm_imu_sharing='report': every drone's REPORT carries the mean of
its own samples since its previous REPORT; copies apply it held from the
window start; guidance reads the control copy predicted to the present.
"""
from __future__ import annotations

import math
import types
import unittest

import numpy as np

from simulator.config import SimulationConfig
from simulator.config.validation import _validate_simulation_config as validate_config
from simulator.core.engine import SimulationEngine
from simulator.core.uwb_protocol import FrameLoss, InterleavedRangingProtocol, ProtocolTiming
from simulator.estimation.cycle_swarm_estimator import CycleSwarmEstimator
from simulator.estimation.swarm_ekf import SwarmEKF, SwarmEKFConfig

DT = 0.01


def _exact(_i, _j, distance):
    return distance


def _ring(n=4, radius=2.0):
    a = 2.0 * np.pi * np.arange(n) / n
    return np.column_stack([radius * np.cos(a), radius * np.sin(a), np.zeros(n)])


class ProtocolReportTests(unittest.TestCase):
    def test_reports_are_sent_without_ranges_and_listed_per_copy(self) -> None:
        n = 4
        # Every POLL lost: no range at all, but every drone still reports.
        protocol = InterleavedRangingProtocol(
            n, ProtocolTiming.preset("anchored", n), FrameLoss(poll=1.0), np.random.default_rng(1), _exact
        )
        cycle_s = protocol.timing.cycle_s
        seen = [dict() for _ in range(n)]
        for step in range(int(round(2.5 * cycle_s / DT)) + 2):
            for m, d in enumerate(protocol.advance(step * DT, _ring(n))):
                self.assertFalse(d.ranges)
                seen[m].update(d.reports)
        for m in range(n):
            self.assertEqual(set(seen[m]), set(range(n)))
            for sender, (cycle, t_report) in seen[m].items():
                expected = cycle * cycle_s + protocol.report_offset(sender)
                self.assertAlmostEqual(t_report, expected, places=9)


class StateReportTests(unittest.TestCase):
    def _fake_engine(self, n, cycle_s):
        return types.SimpleNamespace(
            points=[None] * n,
            ranging_protocol=types.SimpleNamespace(timing=types.SimpleNamespace(cycle_s=cycle_s)),
        )

    def test_window_means_and_window_start(self) -> None:
        engine = self._fake_engine(2, 0.05)
        engine.ranging_protocol.timing.beacon_s = 0.002
        engine.ranging_protocol.timing.block_s = 0.01
        engine.ranging_protocol.report_offset = lambda j: 0.025 + 0.005 * j
        build = SimulationEngine._build_state_reports.__get__(engine)
        delivery = types.SimpleNamespace
        none = [delivery(reports={}), delivery(reports={})]
        build(0.01, {0: np.array([1.0, 0.0]), 1: np.array([0.0, 2.0])}, {}, none)
        build(0.02, {0: np.array([3.0, 0.0]), 1: np.array([0.0, 4.0])}, {}, none)
        # Drone 0 reports at t = 0.025 (sent this step), drone 1 not yet.
        out = build(0.03, {0: np.array([9.0, 9.0])}, {},
                    [delivery(reports={0: (0, 0.025)}), delivery(reports={0: (0, 0.025)})])
        self.assertEqual(set(out), {0})
        t_start, acc, baro, t_baro = out[0]
        self.assertAlmostEqual(t_baro, 0.0 + 0.002 + 0.5 * 1 * 0.01)   # cycle start 0, mid blocks
        self.assertAlmostEqual(t_start, 0.025 - 0.05)        # first window: one cycle long
        np.testing.assert_allclose(acc, [2.0, 0.0])           # samples at 0.01 and 0.02 only
        self.assertIsNone(baro)
        # Next report of drone 0: window starts at its previous report.
        out = build(0.08, {}, {}, [delivery(reports={0: (1, 0.075)}), delivery(reports={})])
        self.assertAlmostEqual(out[0][0], 0.025)
        np.testing.assert_allclose(out[0][1], [9.0, 9.0])


class EstimatorTests(unittest.TestCase):
    def _estimator(self):
        cfg = SwarmEKFConfig(estimate_acceleration_bias=True, acceleration_bias_std=0.05,
                             acceleration_sample_covers_elapsed_interval=False)
        return CycleSwarmEstimator(SwarmEKF(initial_positions=_ring(3), initial_velocities=None,
                                            spatial_dimension=2, cfg=cfg))

    def test_push_without_sample_only_buffers_ranges(self) -> None:
        est = self._estimator()
        est.push(None, accelerations={}, barometers={}, ranges={(0, 1): 3.4}, instants={(0, 1): 0.01},
                 cycles={(0, 1): 0})
        self.assertEqual(len(est._samples), 0)
        self.assertEqual(est.last_sample_time_s, -math.inf)
        est.push(0.02, accelerations={1: np.array([0.5, 0.0])}, barometers={}, ranges={}, instants={},
                 cycles={})
        self.assertEqual(len(est._samples), 1)
        self.assertEqual(est.last_sample_time_s, 0.02)

    def test_out_of_order_samples_are_sorted_and_same_time_samples_merged(self) -> None:
        est = self._estimator()
        est.push(0.03, accelerations={1: np.array([1.0, 0.0])}, barometers={}, ranges={}, instants={}, cycles={})
        est.push(0.02, accelerations={}, barometers={1: 1.0}, ranges={}, instants={}, cycles={})
        est.push(0.02, accelerations={}, barometers={2: 1.5}, ranges={}, instants={}, cycles={})
        self.assertEqual([s.time_s for s in est._samples], [0.02, 0.03])
        self.assertEqual(est._samples[0].barometers, {1: 1.0, 2: 1.5})

    def test_control_at_predicts_a_view_without_touching_the_control_copy(self) -> None:
        est = self._estimator()
        est.control.set_acceleration(1, np.array([1.0, 0.0]))
        x0 = est.control.x.copy()
        view = est.control_at(0.5)
        np.testing.assert_array_equal(est.control.x, x0)
        self.assertEqual(est.control.filter_time_s, 0.0)
        self.assertEqual(view.filter_time_s, 0.5)
        self.assertAlmostEqual(view.position_of(1)[0] - x0[0], 0.5 * 1.0 * 0.5**2)  # 1/2 a t^2
        self.assertIs(view.P, est.control.P)


class ConfigTests(unittest.TestCase):
    def test_report_sharing_needs_cycle_mode(self) -> None:
        cfg = SimulationConfig()
        cfg.runtime.swarm_imu_sharing = "report"
        with self.assertRaisesRegex(ValueError, "swarm_update_mode='cycle'"):
            validate_config(cfg)
        cfg.runtime.swarm_imu_sharing = "bogus"
        with self.assertRaisesRegex(ValueError, "'ideal' or 'report'"):
            validate_config(cfg)


class CampaignTests(unittest.TestCase):
    def test_short_nominal_run_with_report_sharing(self) -> None:
        from simulator.experiments import campaign
        case = campaign.make_case("ring:6", 1, 4.0, imu_sharing="report")
        row = campaign.run_spec(campaign.RunSpec("t", "r2", case, "hold"))
        self.assertEqual(row["failure"], "")
        self.assertLess(row["final_rms_m"], 0.5)
        self.assertLess(row["estimate_error_max_m"], 0.5)


if __name__ == "__main__":
    unittest.main()
