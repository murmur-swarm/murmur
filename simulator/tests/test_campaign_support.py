"""Support code of the simulation campaign (docs/experiment_plan.md).

Drone geometry and collision counting, the collision-avoidance force, the UWB
communication range, radio silence, the cycle-synchronous filter, the
formation builders and the campaign helpers.
"""

from __future__ import annotations

import unittest

import numpy as np

from simulator.control.relative_pair_guidance import CollisionAvoidanceParams
from simulator.core.safety import DroneGeometry, SafetyMonitor
from simulator.core.structures import StructureType, get_structure
from simulator.core.uwb_protocol import (
    FrameLoss,
    InterleavedRangingProtocol,
    LinkRange,
    ProtocolTiming,
)
from simulator.estimation.cycle_swarm_estimator import CycleSwarmEstimator, pair_distance_divergence
from simulator.estimation.swarm_ekf import SwarmEKF, SwarmEKFConfig
from simulator.experiments.campaign import (
    RunSpec,
    _scenario_targets,
    experiment_specs,
    make_case,
    wilson,
)
from simulator.experiments.ekf_ladder_diagnostic import nearest_neighbour_scale, resolve_structure
from simulator.tests.test_swarm_ekf_rotation import IMU_CFG

DT = 0.01


def _ring(n: int = 6, spacing: float = 3.0) -> np.ndarray:
    radius = spacing / (2.0 * np.sin(np.pi / n))
    a = 2.0 * np.pi * np.arange(n) / n
    return np.column_stack([radius * np.cos(a), radius * np.sin(a), np.zeros(n)])


class GeometryAndSafetyTests(unittest.TestCase):
    def test_cylinder_overlap(self) -> None:
        g = DroneGeometry()
        self.assertAlmostEqual(g.collision_distance_m, 0.5)
        self.assertTrue(g.bodies_overlap(np.array([0.49, 0.0, 0.0])))
        self.assertFalse(g.bodies_overlap(np.array([0.51, 0.0, 0.0])))
        self.assertFalse(g.bodies_overlap(np.array([0.1, 0.0, 0.25])))  # stacked, 2h = 0.2 m
        self.assertTrue(g.bodies_overlap(np.array([0.1, 0.0, 0.15])))
        self.assertTrue(g.bodies_overlap(np.array([0.3, 0.0])))          # 2-D
        with self.assertRaises(ValueError):
            DroneGeometry(radius_m=0.0)

    def test_monitor_counts_events_not_steps(self) -> None:
        mon = SafetyMonitor(3, DroneGeometry(), near_miss_distance_m=0.6, safety_distance_m=1.2, dt_s=DT)
        far = np.array([[0.0, 0, 0], [5.0, 0, 0], [0.0, 5, 0]])
        close = far.copy()
        close[1] = [0.3, 0.0, 0.0]
        for p in [far, close, close, close, far, close, far]:
            mon.update(p)
        r = mon.report
        self.assertEqual(r.collisions, 2)
        self.assertEqual(r.near_misses, 2)
        self.assertEqual(r.colliding_pairs, {(0, 1)})
        self.assertAlmostEqual(r.first_collision_s, DT)
        self.assertAlmostEqual(r.min_separation_m, 0.3)
        self.assertAlmostEqual(r.min_clearance_m, -0.2)
        self.assertAlmostEqual(r.time_below_safety_s, 4 * DT)

    def test_inactive_drones_are_ignored(self) -> None:
        mon = SafetyMonitor(2, DroneGeometry(), near_miss_distance_m=0.6, safety_distance_m=1.2, dt_s=DT)
        mon.update(np.zeros((2, 3)), active=np.array([True, False]))
        self.assertEqual(mon.report.collisions, 0)

    def test_monitor_rejects_inconsistent_thresholds(self) -> None:
        with self.assertRaises(ValueError):
            SafetyMonitor(2, DroneGeometry(), near_miss_distance_m=0.4, safety_distance_m=1.0, dt_s=DT)
        with self.assertRaises(ValueError):
            SafetyMonitor(2, DroneGeometry(), near_miss_distance_m=0.8, safety_distance_m=0.7, dt_s=DT)


class AvoidanceForceTests(unittest.TestCase):
    P = CollisionAvoidanceParams(
        min_distance=0.6, safety_distance=1.2, gain=1.0, uncertainty_sigmas=2.0,
        emergency_distance=0.6, max_acceleration=10.0,
    )

    def test_zero_beyond_safety_distance_and_continuous_there(self) -> None:
        self.assertEqual(self.P.force(1.2), 0.0)
        self.assertEqual(self.P.force(3.0), 0.0)
        self.assertLess(self.P.force(1.2 - 1e-6), 1e-4)

    def test_monotone_and_capped(self) -> None:
        d = np.linspace(0.61, 1.19, 50)
        f = [self.P.force(x) for x in d]
        self.assertTrue(all(a >= b for a, b in zip(f, f[1:])))
        self.assertEqual(self.P.force(0.6), 10.0)
        self.assertEqual(self.P.force(0.3), 10.0)
        self.assertLessEqual(max(f), 10.0)

    def test_force_is_minus_potential_gradient(self) -> None:
        psi = lambda x: self.P.gain * (1.2 - x) ** 2 / (x - 0.6)
        for x in (0.8, 1.0, 1.1):
            h = 1e-6
            self.assertAlmostEqual(self.P.force(x), -(psi(x + h) - psi(x - h)) / (2 * h), places=4)


def _guidance(point, rel_p, rel_v, params, desired=1.5, integral_state=None, integral_gain=0.0, close_counts=None):
    from simulator.control.relative_pair_guidance import (
        LocalPairGuidanceInput,
        calculate_relative_pair_acceleration,
    )

    desired_row = np.array([0.0, desired]) if point == 0 else np.array([desired, 0.0])
    gi = LocalPairGuidanceInput(
        point_index=point, dimension=3, spatial_dimension=2, speed_coef=0.25,
        current_velocity=np.zeros(3), dt=0.01, desired_distances=desired_row,
        desired_relative_altitudes=np.zeros(2), position_gain=4.0, velocity_gain=4.0,
        ekf_filters={}, ekf_ready_by_pair={}, communication_enabled=np.array([True, True]),
        oracle_relative_states={(0, 1): (np.asarray(rel_p, float), np.asarray(rel_v, float))},
        collision_avoidance=params, integral_gain=integral_gain, integral_state=integral_state,
        close_counts=close_counts,
    )
    return calculate_relative_pair_acceleration(gi)[:2]


class AvoidanceLoopTests(unittest.TestCase):
    TUNED = CollisionAvoidanceParams(
        min_distance=0.6, safety_distance=1.2, gain=0.15, uncertainty_sigmas=0.0,
        emergency_distance=0.6, max_acceleration=3.0, damping=3.0, freeze_integral=True,
    )

    def test_commands_are_equal_and_opposite(self) -> None:
        rel_p, rel_v = [0.9, 0.1], [-0.5, 0.2]          # inside d_s, closing
        a0 = _guidance(0, rel_p, rel_v, self.TUNED)
        a1 = _guidance(1, rel_p, rel_v, self.TUNED)
        np.testing.assert_allclose(a0, -a1, atol=1e-12)

    def test_damping_opposes_the_closing_speed(self) -> None:
        from dataclasses import replace

        rel_p, rel_v = [0.9, 0.0], [-0.5, 0.0]          # b approaching a
        undamped = replace(self.TUNED, damping=0.0)
        rel_acc = lambda p: _guidance(1, rel_p, rel_v, p) - _guidance(0, rel_p, rel_v, p)
        # relative acceleration along +x (separating) is larger with damping
        self.assertGreater(rel_acc(self.TUNED)[0], rel_acc(undamped)[0] + 1.0)
        # no damping term outside d_s
        far = [2.0, 0.0]
        np.testing.assert_allclose(
            _guidance(0, far, rel_v, self.TUNED), _guidance(0, far, rel_v, undamped), atol=1e-12
        )

    def test_integrator_holds_inside_the_safety_distance(self) -> None:
        state = {}
        _guidance(0, [0.9, 0.0], [0.0, 0.0], self.TUNED, desired=0.8, integral_state=state, integral_gain=2.0)
        np.testing.assert_array_equal(state[(0, 1)], [0.0, 0.0])
        _guidance(0, [1.4, 0.0], [0.0, 0.0], self.TUNED, desired=1.3, integral_state=state, integral_gain=2.0)
        self.assertNotEqual(state[(0, 1)][0], 0.0)

    def test_emergency_push_is_separate_from_the_barrier_cap(self) -> None:
        from dataclasses import replace

        params = replace(self.TUNED, emergency_acceleration=10.0)
        self.assertEqual(params.emergency_push, 10.0)
        self.assertEqual(replace(self.TUNED, emergency_acceleration=None).emergency_push, 3.0)

    def test_reuse_only_unaffected_runs(self) -> None:
        import json
        import tempfile
        from pathlib import Path

        from simulator.experiments.campaign import _reuse_rows

        specs = experiment_specs("E4", [1], 10.0)
        by_label = {s.label: s for s in specs}
        far = by_label["N=6 shrink x0.5 @20 s, avoidance"]
        close = by_label["N=6 swap 1<->2 @20 s, avoidance"]
        off = by_label["N=6 swap 1<->2 @20 s, no avoidance"]
        rows = [
            dict(run_id=far.run_id, min_separation_m=1.6, failure=""),
            dict(run_id=close.run_id, min_separation_m=0.9, failure=""),
            dict(run_id=off.run_id, min_separation_m=0.3, failure=""),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "v2" / "E4.jsonl"
            path.parent.mkdir()
            path.write_text("\n".join(json.dumps(r) for r in rows), encoding="utf-8")
            reused = {r["run_id"] for r in _reuse_rows(path, specs, set(), 1.5)}
        self.assertEqual(reused, {far.run_id, off.run_id})

    def test_sharing_divides_by_the_busier_endpoint(self) -> None:
        from dataclasses import replace

        shared = replace(self.TUNED, damping=0.0, share_among_neighbours=True)
        rel_p, rel_v = [0.9, 0.0], [0.0, 0.0]
        alone = _guidance(0, rel_p, rel_v, shared, desired=0.9, close_counts=np.array([1, 1]))
        crowded = _guidance(0, rel_p, rel_v, shared, desired=0.9, close_counts=np.array([1, 2]))
        np.testing.assert_allclose(crowded, alone / 2.0, atol=1e-12)
        np.testing.assert_allclose(
            _guidance(1, rel_p, rel_v, shared, desired=0.9, close_counts=np.array([1, 2])), -crowded, atol=1e-12
        )

    def test_sideways_push_only_while_closing(self) -> None:
        from dataclasses import replace

        side = replace(self.TUNED, damping=0.0, tangential=1.5)
        closing = _guidance(0, [0.9, 0.0], [-0.5, 0.0], side, desired=0.9)
        holding = _guidance(0, [0.9, 0.0], [0.0, 0.0], side, desired=0.9)
        self.assertNotEqual(closing[1], 0.0)          # sideways component appears
        self.assertEqual(holding[1], 0.0)             # none while holding
        np.testing.assert_allclose(_guidance(1, [0.9, 0.0], [-0.5, 0.0], side, desired=0.9), -closing, atol=1e-12)

    def test_linear_profile(self) -> None:
        from dataclasses import replace

        lin = replace(self.TUNED, profile="linear")
        self.assertAlmostEqual(lin.force(0.9), 1.5)
        self.assertEqual(lin.force(1.3), 0.0)
        self.assertEqual(lin.force(0.5), 3.0)


class LinkRangeTests(unittest.TestCase):
    def test_loss_profile(self) -> None:
        link = LinkRange(max_range_m=10.0, soft_fraction=0.8)
        self.assertEqual(link.loss_probability(7.9), 0.0)
        self.assertAlmostEqual(link.loss_probability(9.0), 0.5)
        self.assertEqual(link.loss_probability(10.0), 1.0)
        self.assertEqual(LinkRange().loss_probability(1e6), 0.0)
        with self.assertRaises(ValueError):
            LinkRange(max_range_m=5.0, soft_fraction=0.0)

    def _protocol(self, link=LinkRange(), n=6):
        return InterleavedRangingProtocol(
            n, ProtocolTiming.preset("anchored", n), FrameLoss(), np.random.default_rng(1),
            lambda i, j, d: d, link_range=link,
        )

    def test_hard_range_removes_long_pairs_and_far_drones(self) -> None:
        # Ring of 6 at 3 m: neighbours 3 m, second 5.2 m, opposite 6 m.
        points = _ring()
        protocol = self._protocol(LinkRange(max_range_m=5.5))
        seen = set()
        for k in range(200):
            for d in protocol.advance(k * DT, points):
                seen |= set(d.ranges)
        # Drone 4 (index 3) is 6 m from the reference drone: it never hears the
        # beacon, so none of its pairs is ranged; opposite pairs are out of range.
        self.assertFalse(any(3 in key for key in seen))
        self.assertFalse(any(abs(a - b) == 3 for a, b in seen))
        self.assertIn((0, 1), seen)
        self.assertIn((0, 2), seen)  # 5.2 m < 5.5 m
        self.assertLess(protocol.stats.ranging_ratio, 1.0)

    def test_unlimited_range_is_unchanged(self) -> None:
        protocol = self._protocol()
        for k in range(200):
            protocol.advance(k * DT, _ring())
        self.assertEqual(protocol.stats.ranging_ratio, 1.0)

    def test_silenced_drone_drops_out_and_returns(self) -> None:
        protocol = self._protocol()
        points = _ring()
        protocol.silenced = {2}
        during = set()
        for k in range(100):
            for d in protocol.advance(k * DT, points):
                during |= set(d.ranges)
        protocol.silenced = set()
        after = set()
        for k in range(100, 200):
            for d in protocol.advance(k * DT, points):
                after |= set(d.ranges)
        self.assertFalse(any(2 in key for key in during))
        self.assertTrue(any(2 in key for key in after))


def _swarm(n: int = 4) -> SwarmEKF:
    return SwarmEKF(initial_positions=_ring(n), spatial_dimension=2, cfg=SwarmEKFConfig(**IMU_CFG))


class CycleEstimatorTests(unittest.TestCase):
    def _drive(self, report_loss: float, seed: int = 2):
        n = 4
        points = _ring(n)
        protocol = InterleavedRangingProtocol(
            n, ProtocolTiming.preset("anchored", n), FrameLoss(report=report_loss),
            np.random.default_rng(seed), lambda i, j, d: d,
        )
        copies = [CycleSwarmEstimator(_swarm(n)) for _ in range(n)]
        zero = {k: np.zeros(3) for k in range(n)}
        for step in range(1, 301):
            t = step * DT
            deliveries = protocol.advance(t, points)
            closed = protocol.pop_closed_cycles(t)
            for est, d in zip(copies, deliveries):
                est.push(t, accelerations=zero, barometers={}, ranges=d.ranges,
                         instants=d.instants, cycles=d.cycles)
                if closed:
                    est.close_cycles(closed)
                est.sync_control()
        return protocol, copies

    def test_copies_stay_identical_without_loss(self) -> None:
        protocol, copies = self._drive(0.0)
        self.assertGreater(copies[0].fused_cycles, 5)
        self.assertEqual(len({c.fused_ranges for c in copies}), 1)
        self.assertEqual(copies[0].fused_ranges, copies[0].fused_cycles * 6)
        self.assertEqual(pair_distance_divergence([c.shared for c in copies]), 0.0)
        self.assertEqual(pair_distance_divergence([c.control for c in copies]), 0.0)

    def test_report_loss_makes_copies_differ_in_what_they_fuse(self) -> None:
        _, copies = self._drive(0.3)
        self.assertGreater(len({c.fused_ranges for c in copies}), 1)

    def test_shared_filter_lags_and_control_is_current(self) -> None:
        _, copies = self._drive(0.0)
        est = copies[0]
        self.assertLessEqual(est.shared.filter_time_s, 3.0)
        self.assertAlmostEqual(est._control_time_s, 3.0)


class StructureTests(unittest.TestCase):
    def test_two_layer(self) -> None:
        for n in (4, 5, 6, 9, 16):
            p = get_structure(StructureType.TwoLayer(n), scale=1.0)
            self.assertEqual(p.shape, (n, 3))
            low = int(np.ceil(n / 2))
            np.testing.assert_allclose(p[:low, 2], 0.0)
            self.assertTrue(np.all(p[low:, 2] > 0.0))
        with self.assertRaises(ValueError):
            StructureType.TwoLayer(3)

    def test_resolve_and_spacing(self) -> None:
        for name, dims in (("ring:5", 2), ("layers:8", 3), ("hexagon_2d", 2)):
            structure, dimension = resolve_structure(name)
            self.assertEqual(dimension.axis_count, dims)
            scale = nearest_neighbour_scale(structure, 2.5)
            p = get_structure(structure, scale=scale)
            iu, ju = np.triu_indices(p.shape[0], k=1)
            self.assertAlmostEqual(float(np.linalg.norm(p[ju] - p[iu], axis=1).min()), 2.5)
        with self.assertRaises(ValueError):
            resolve_structure("star:5")


class CampaignHelperTests(unittest.TestCase):
    def test_wilson(self) -> None:
        lo, hi = wilson(20, 20)
        self.assertAlmostEqual(hi, 1.0)
        self.assertAlmostEqual(lo, 0.839, places=3)
        lo, hi = wilson(0, 20)
        self.assertEqual(lo, 0.0)
        self.assertAlmostEqual(hi, 0.161, places=3)

    def test_scenario_targets(self) -> None:
        p = _ring()
        d = np.linalg.norm(p[:, None] - p[None], axis=-1)
        h = np.zeros_like(d)
        case = make_case("ring:6", 1, 10.0)
        shrink = _scenario_targets(RunSpec("x", "x", case, "shrink", scenario_param=0.5), d, h)[0]
        np.testing.assert_allclose(shrink, 0.5 * d)
        squeeze = _scenario_targets(RunSpec("x", "x", case, "squeeze", scenario_param=0.9), d, h)[0]
        self.assertAlmostEqual(squeeze[np.triu_indices(6, 1)].min(), 0.9)
        swap = _scenario_targets(RunSpec("x", "x", case, "swap"), d, h)[0]
        self.assertAlmostEqual(swap[0, 2], d[1, 2])
        self.assertAlmostEqual(swap[0, 1], d[0, 1])
        np.testing.assert_allclose(swap, swap.T)

    def test_experiment_definitions_are_unique_and_valid(self) -> None:
        from simulator.experiments.ekf_ladder_diagnostic import build_config
        from simulator.config.validation import _validate_simulation_config

        for name in ("E1", "E2", "E3", "E4", "E5", "E6", "E7", "pilot", "tune",
                     "S3", "S3b", "S3c", "S4", "S4b", "S4c", "S5", "F"):
            specs = experiment_specs(name, [1, 2], 10.0)
            ids = [s.run_id for s in specs]
            self.assertEqual(len(ids), len(set(ids)), name)
            for spec in {s.label: s for s in specs}.values():
                _validate_simulation_config(build_config(spec.case))

    def test_make_case_estimator_mode(self) -> None:
        self.assertEqual(make_case("ring:6", 1, 1.0).mode, "swarm")
        self.assertEqual(make_case("ring:6", 1, 1.0, mode="shared").mode, "shared")

    def test_perturbation_scales_with_spacing(self) -> None:
        self.assertAlmostEqual(make_case("ring:6", 1, 1.0, spacing_m=1.0).position_perturbation_m, 0.1)
        self.assertAlmostEqual(make_case("ring:6", 1, 1.0, spacing_m=8.0).position_perturbation_m, 0.5)


if __name__ == "__main__":
    unittest.main()


class PaperPresetTest(unittest.TestCase):
    """campaign.PRESETS["paper"]: the Crazyflie reference configuration."""

    def test_preset_sets_fields_and_overrides_win(self):
        from simulator.experiments.campaign import PRESETS
        case = make_case("ring:6", 1, 10.0, preset="paper")
        for key, value in PRESETS["paper"].items():
            self.assertEqual(getattr(case, key), value, key)
        case = make_case("ring:6", 1, 10.0, preset="paper", rsl_bias="aps011")
        self.assertEqual(case.rsl_bias, "aps011")

    def test_no_preset_keeps_legacy_defaults(self):
        case = make_case("ring:6", 1, 10.0)
        self.assertEqual(case.speed_coef_ref_neighbours, 0.0)
        self.assertEqual(case.imu_sharing, "ideal")

    def test_unknown_preset(self):
        with self.assertRaises(ValueError):
            make_case("ring:6", 1, 10.0, preset="nope")
