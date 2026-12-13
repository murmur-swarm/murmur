"""Zero-collision measures (step 3): braking condition and lost-link behaviour."""

from __future__ import annotations

import math
import unittest
from dataclasses import replace

import numpy as np

from simulator.control.relative_pair_guidance import (
    CollisionAvoidanceParams,
    LocalPairGuidanceInput,
    calculate_relative_pair_acceleration,
)

BASE = CollisionAvoidanceParams(
    min_distance=0.6, safety_distance=1.2, gain=0.15, uncertainty_sigmas=0.0,
    emergency_distance=0.6, max_acceleration=3.0, damping=3.0, freeze_integral=True,
)
BRAKING = replace(BASE, braking_deceleration=1.5, braking_latency_s=0.15)


def _guidance(point, rel_p, rel_v, params, desired=3.0, stale=None, integral_state=None, integral_gain=0.0):
    desired_row = np.array([0.0, desired]) if point == 0 else np.array([desired, 0.0])
    gi = LocalPairGuidanceInput(
        point_index=point, dimension=3, spatial_dimension=2, speed_coef=0.25,
        current_velocity=np.zeros(3), dt=0.01, desired_distances=desired_row,
        desired_relative_altitudes=np.zeros(2), position_gain=4.0, velocity_gain=4.0,
        ekf_filters={}, ekf_ready_by_pair={}, communication_enabled=np.array([True, True]),
        oracle_relative_states={(0, 1): (np.asarray(rel_p, float), np.asarray(rel_v, float))},
        collision_avoidance=params, stale_pairs=stale,
        integral_gain=integral_gain, integral_state=integral_state,
    )
    return calculate_relative_pair_acceleration(gi)[:2]


def _relative(rel_p, rel_v, params, **kw):
    """Relative acceleration a_b - a_a."""
    return _guidance(1, rel_p, rel_v, params, **kw) - _guidance(0, rel_p, rel_v, params, **kw)


class BrakingConditionTests(unittest.TestCase):
    def test_allowed_speed_formula(self) -> None:
        a, tau = 1.5, 0.15
        gap = 1.0
        expected = -a * tau + math.sqrt((a * tau) ** 2 + 2 * a * gap)
        self.assertAlmostEqual(BRAKING.allowed_closing_speed(gap), expected)
        self.assertEqual(BRAKING.allowed_closing_speed(-0.2), 0.0)
        self.assertEqual(BASE.allowed_closing_speed(1.0), float("inf"))

    def test_a_pair_braking_at_the_planned_rate_stops_before_d_min(self) -> None:
        # Start at the allowed speed, wait tau, then decelerate at a: stops within the gap.
        gap = 2.0
        v = BRAKING.allowed_closing_speed(gap)
        travel = v * BRAKING.braking_latency_s + v * v / (2 * BRAKING.braking_deceleration)
        self.assertAlmostEqual(travel, gap, places=9)

    def test_no_push_below_the_allowed_speed_or_when_separating(self) -> None:
        self.assertEqual(BRAKING.braking_push(3.0, 0.0, 0.5), 0.0)
        self.assertEqual(BRAKING.braking_push(0.8, 0.0, -1.0), 0.0)
        self.assertEqual(BASE.braking_push(0.8, 0.0, 5.0), 0.0)

    def test_push_grows_with_excess_and_is_capped(self) -> None:
        small = BRAKING.braking_push(2.0, 0.0, 2.2)
        large = BRAKING.braking_push(2.0, 0.0, 2.6)
        self.assertGreater(large, small)
        self.assertGreater(small, 0.0)
        self.assertEqual(BRAKING.braking_push(0.7, 0.0, 5.0), BRAKING.braking_max_acceleration)

    def test_margin_makes_braking_earlier(self) -> None:
        self.assertGreater(BRAKING.braking_push(2.0, 0.5, 2.2), BRAKING.braking_push(2.0, 0.0, 2.2))

    def test_guidance_brakes_fast_approach_outside_safety_distance(self) -> None:
        rel_p, rel_v = [2.0, 0.0], [-3.0, 0.0]        # 2 m apart (beyond d_s), closing at 3 m/s
        with_braking = _relative(rel_p, rel_v, BRAKING)
        without = _relative(rel_p, rel_v, BASE)
        expected = 2.0 * BRAKING.braking_push(2.0, 0.0, 3.0)
        self.assertAlmostEqual(with_braking[0] - without[0], expected)
        np.testing.assert_allclose(
            _guidance(0, rel_p, rel_v, BRAKING), -_guidance(1, rel_p, rel_v, BRAKING), atol=1e-12
        )

    def test_holding_formation_is_unaffected(self) -> None:
        rel_p, rel_v = [0.9, 0.0], [0.0, 0.0]          # tight but steady
        np.testing.assert_allclose(_relative(rel_p, rel_v, BRAKING), _relative(rel_p, rel_v, BASE))


class LostLinkTests(unittest.TestCase):
    def test_stale_pair_keeps_only_velocity_alignment(self) -> None:
        rel_p, rel_v = [4.0, 0.0], [0.2, -0.1]           # 1 m too far, drifting
        stale = frozenset({(0, 1)})
        acc = _guidance(0, rel_p, rel_v, None, stale=stale)
        np.testing.assert_allclose(acc, 0.25 * 4.0 * np.asarray(rel_v))
        fresh = _guidance(0, rel_p, rel_v, None)
        self.assertGreater(abs(fresh[0] - acc[0]), 0.5)  # the range term is gone

    def test_stale_pair_keeps_avoidance(self) -> None:
        rel_p, rel_v = [0.8, 0.0], [0.0, 0.0]
        stale = frozenset({(0, 1)})
        with_avoidance = _guidance(0, rel_p, rel_v, BASE, stale=stale)
        self.assertLess(with_avoidance[0], -0.1)         # pushed away from b

    def test_stale_pair_integrator_is_held(self) -> None:
        state = {(0, 1): np.array([0.3, 0.0])}
        _guidance(0, [3.2, 0.0], [0.0, 0.0], None, stale=frozenset({(0, 1)}),
                  integral_state=state, integral_gain=2.0)
        np.testing.assert_array_equal(state[(0, 1)], [0.3, 0.0])


class EngineTests(unittest.TestCase):
    def _engine(self, **overrides):
        from simulator.experiments.campaign import make_case
        from simulator.experiments.ekf_ladder_diagnostic import build_runner

        case = make_case("ring:6", 1, 2.0, **overrides)
        return build_runner(case)[1]

    def test_braking_parameters_and_automatic_latency(self) -> None:
        engine = self._engine(collision_braking_deceleration=1.5)
        params = engine.collision_avoidance
        self.assertEqual(params.braking_deceleration, 1.5)
        cycle = engine._ranging_cycle_s()
        self.assertAlmostEqual(params.braking_latency_s, cycle + 1.0 / engine.cfg.runtime.control_update_rate_hz)
        fixed = self._engine(collision_braking_deceleration=1.5, collision_braking_latency_s=0.3)
        self.assertEqual(fixed.collision_avoidance.braking_latency_s, 0.3)

    def test_stale_pairs_follow_the_range_ages(self) -> None:
        engine = self._engine(lost_link_timeout_s=0.5)
        self.assertGreaterEqual(engine._lost_link_timeout_s, 0.5)
        self.assertIsNone(self._engine()._stale_pairs(0))
        emulator = engine.points[0].sensor_emulator
        emulator.time_s = 0.0
        self.assertEqual(engine._stale_pairs(0), frozenset())     # start-up grace
        emulator.time_s = 5.0
        engine._raw_ranges[0] = {(0, k): (3.0, 4.9) for k in range(1, 6)}
        engine._raw_ranges[0][(0, 2)] = (3.0, 1.0)                  # old
        self.assertEqual(engine._stale_pairs(0), frozenset({(0, 2)}))
        del engine._raw_ranges[0][(0, 3)]                           # never received
        self.assertEqual(engine._stale_pairs(0), frozenset({(0, 2), (0, 3)}))

    def test_silent_drone_stops_sharing_imu(self) -> None:
        engine = self._engine(ranging_protocol="interleaved", silent_radio_blocks_imu_sharing=True)
        engine.ranging_protocol = engine._build_ranging_protocol(0.0)
        engine.ranging_protocol.silenced = {2}
        acc = {k: np.full(2, float(k + 1)) for k in range(6)}
        baro = {k: float(k) for k in range(6)}
        a, b = engine._shared_for_copy(0, acc, baro)
        np.testing.assert_array_equal(a[2], [0.0, 0.0])
        np.testing.assert_array_equal(a[3], acc[3])
        self.assertNotIn(2, b)
        a, b = engine._shared_for_copy(2, acc, baro)
        np.testing.assert_array_equal(a[2], acc[2])
        np.testing.assert_array_equal(a[0], [0.0, 0.0])
        self.assertEqual(set(b), {2})

    def test_sharing_unchanged_when_switched_off(self) -> None:
        engine = self._engine(ranging_protocol="interleaved", silent_radio_blocks_imu_sharing=False)
        engine.ranging_protocol = engine._build_ranging_protocol(0.0)
        engine.ranging_protocol.silenced = {2}
        acc = {k: np.ones(2) for k in range(6)}
        self.assertIs(engine._shared_for_copy(0, acc, {})[0], acc)


class RunMetricsTest(unittest.TestCase):
    """One 1-s run through the campaign runner: the new metrics are produced."""

    def test_structure_metrics_present(self) -> None:
        from simulator.experiments.campaign import RunSpec, make_case, run_spec

        case = make_case("ring:6", 1, 1.0, collision_braking_deceleration=1.5, lost_link_timeout_s=0.5,
                         silent_radio_blocks_imu_sharing=True)
        row = run_spec(RunSpec("S3", "smoke", case, silence_drone=1, silence_window_s=(0.3, 0.8)))
        self.assertEqual(row["collisions_intact"], 0)
        self.assertIn("structure_lost_s", row)
        self.assertGreaterEqual(row["estimate_error_max_m"], 0.0)


class ReadinessGateTests(unittest.TestCase):
    def test_guidance_refuses_unrefreshed_pair_only_with_the_gate(self) -> None:
        from simulator.control.relative_pair_guidance import _iter_guidance_pairs

        class _Est:
            estimated_distance = 3.0
            relative_position = np.array([3.0, 0.0])
            relative_velocity = np.zeros(2)

        class _Filt:
            estimate = _Est()

            class cfg:
                min_range_for_update = 0.01

        def gi(require):
            return LocalPairGuidanceInput(
                point_index=0, dimension=3, spatial_dimension=2, speed_coef=0.25,
                current_velocity=np.zeros(3), dt=0.01, desired_distances=np.array([0.0, 3.0]),
                ekf_filters={(0, 1): _Filt()}, ekf_ready_by_pair={(0, 1): False},
                communication_enabled=np.array([True, True]), require_fresh_pairs=require,
            )

        with self.assertRaises(RuntimeError):
            _iter_guidance_pairs(gi(True))
        self.assertEqual(len(_iter_guidance_pairs(gi(False))[2]), 1)

    def test_engine_ready_every_period_without_the_gate(self) -> None:
        from simulator.experiments.campaign import make_case
        from simulator.experiments.ekf_ladder_diagnostic import build_runner

        engine = build_runner(make_case("ring:6", 1, 2.0, guidance_requires_fresh_pairs=False))[1]
        for key in engine.points[0].ekf_ready_by_pair:
            engine.points[0].ekf_ready_by_pair[key] = False
            engine.points[0].ekf_range_ready_by_pair[key] = False
        self.assertTrue(engine.point_ekfs_ready(0))
        gated = build_runner(make_case("ring:6", 1, 2.0, guidance_requires_fresh_pairs=True))[1]
        for key in gated.points[0].ekf_range_ready_by_pair:
            gated.points[0].ekf_range_ready_by_pair[key] = False
        self.assertFalse(gated.point_ekfs_ready(0))


class RejoinTests(unittest.TestCase):
    def _engine(self, **overrides):
        from simulator.experiments.campaign import make_case
        from simulator.experiments.ekf_ladder_diagnostic import build_runner

        return build_runner(make_case("ring:6", 1, 2.0, **overrides))[1]

    def test_rejoining_copy_takes_a_neighbours_filter(self) -> None:
        engine = self._engine(rejoin_state_transfer_after_s=0.5)
        self.assertGreaterEqual(engine._rejoin_after_s, 0.5)
        engine._last_range_time = [10.0, 7.0, 10.0, 10.0, 10.0, 10.0]
        donor = engine.swarm_filters[0]
        donor.x[:] = donor.x + 0.123
        engine._transfer_state_to(1, 10.0)
        np.testing.assert_array_equal(engine.swarm_filters[1].x, donor.x)
        self.assertIsNot(engine.swarm_filters[1], donor)
        self.assertEqual(engine.rejoin_transfers, 1)

    def test_no_donor_no_transfer(self) -> None:
        engine = self._engine(rejoin_state_transfer_after_s=0.5)
        engine._last_range_time = [1.0] * 6
        before = engine.swarm_filters[1]
        engine._transfer_state_to(1, 10.0)
        self.assertIs(engine.swarm_filters[1], before)

    def test_v6_nominal_and_v5_overrides(self) -> None:
        from simulator.experiments.campaign import NOMINAL, V5_OVERRIDES, make_case

        self.assertFalse(NOMINAL["guidance_requires_fresh_pairs"])
        self.assertEqual(NOMINAL["collision_braking_deceleration"], 1.5)
        case = make_case("ring:6", 1, 2.0, **V5_OVERRIDES)
        self.assertTrue(case.guidance_requires_fresh_pairs)
        self.assertEqual(case.collision_braking_deceleration, 0.0)
        self.assertEqual(case.rejoin_state_transfer_after_s, 0.0)


class FormationBoundAndPriorityTests(unittest.TestCase):
    def _gi(self, rel_p, rel_v, params, limit=0.0, desired=3.0, kv=4.0):
        return LocalPairGuidanceInput(
            point_index=0, dimension=3, spatial_dimension=2, speed_coef=0.25,
            current_velocity=np.zeros(3), dt=0.01, desired_distances=np.array([0.0, desired]),
            desired_relative_altitudes=np.zeros(2), position_gain=4.0, velocity_gain=kv,
            ekf_filters={}, ekf_ready_by_pair={}, communication_enabled=np.array([True, True]),
            oracle_relative_states={(0, 1): (np.asarray(rel_p, float), np.asarray(rel_v, float))},
            collision_avoidance=params, formation_max_acceleration=limit,
        )

    def test_formation_part_is_bounded(self) -> None:
        free = calculate_relative_pair_acceleration(self._gi([10.0, 0.0], [0.0, 0.0], None))[:2]
        self.assertGreater(np.linalg.norm(free), 2.0)
        bounded = calculate_relative_pair_acceleration(self._gi([10.0, 0.0], [0.0, 0.0], None, limit=2.0))[:2]
        self.assertAlmostEqual(float(np.linalg.norm(bounded)), 2.0)
        np.testing.assert_allclose(bounded / 2.0, free / np.linalg.norm(free))

    def test_bound_does_not_limit_safety_terms(self) -> None:
        rel_p, rel_v = [0.7, 0.0], [-2.0, 0.0]
        params = replace(BRAKING, braking_priority=False)
        a = calculate_relative_pair_acceleration(self._gi(rel_p, rel_v, params, limit=0.1, desired=0.7))[:2]
        self.assertLess(a[0], -2.0)            # pushed away far more than the formation bound

    def test_priority_removes_inward_formation_pull_in_a_conflict(self) -> None:
        rel_p, rel_v = [2.0, 0.0], [-3.0, 0.0]       # closing fast
        pull_in = dict(desired=0.5, kv=0.0)          # formation wants to get closer (no velocity term)
        base = replace(BRAKING, braking_priority=False)
        pri = replace(BRAKING, braking_priority=True)
        a_base = calculate_relative_pair_acceleration(self._gi(rel_p, rel_v, base, **pull_in))[:2]
        a_pri = calculate_relative_pair_acceleration(self._gi(rel_p, rel_v, pri, **pull_in))[:2]
        self.assertLess(a_pri[0], a_base[0])          # less towards the other drone
        push = BRAKING.braking_push(2.0, 0.0, 3.0)
        self.assertLessEqual(a_pri[0], -push + 1e-9)  # nothing left pulling inward

    def test_priority_inactive_without_conflict(self) -> None:
        rel_p, rel_v = [2.0, 0.0], [0.0, 0.0]
        a = calculate_relative_pair_acceleration(self._gi(rel_p, rel_v, replace(BRAKING, braking_priority=True), desired=0.9))
        b = calculate_relative_pair_acceleration(self._gi(rel_p, rel_v, replace(BRAKING, braking_priority=False), desired=0.9))
        np.testing.assert_allclose(a, b)


class ErrorSaturationTests(unittest.TestCase):
    def _a(self, point, rel_p, e_max, desired=3.0):
        desired_row = np.array([0.0, desired]) if point == 0 else np.array([desired, 0.0])
        gi = LocalPairGuidanceInput(
            point_index=point, dimension=3, spatial_dimension=2, speed_coef=0.25,
            current_velocity=np.zeros(3), dt=0.01, desired_distances=desired_row,
            desired_relative_altitudes=np.zeros(2), position_gain=4.0, velocity_gain=4.0,
            ekf_filters={}, ekf_ready_by_pair={}, communication_enabled=np.array([True, True]),
            oracle_relative_states={(0, 1): (np.asarray(rel_p, float), np.zeros(2))},
            formation_error_saturation_m=e_max,
        )
        return calculate_relative_pair_acceleration(gi)[:2]

    def test_large_error_is_saturated_small_error_unchanged(self) -> None:
        self.assertAlmostEqual(self._a(0, [10.0, 0.0], 0.5)[0], 0.25 * 4.0 * 0.5)
        np.testing.assert_allclose(self._a(0, [3.2, 0.0], 0.5), self._a(0, [3.2, 0.0], 0.0))

    def test_saturated_terms_stay_equal_and_opposite(self) -> None:
        rel = [7.0, -2.0]
        np.testing.assert_allclose(self._a(0, rel, 0.5), -self._a(1, rel, 0.5), atol=1e-12)


class HoldCourseTests(unittest.TestCase):
    def _engine(self, **kw):
        from simulator.experiments.campaign import make_case
        from simulator.experiments.ekf_ladder_diagnostic import build_runner

        return build_runner(make_case("ring:6", 1, 2.0, **kw))[1]

    def test_isolated_drone_holds_its_velocity(self) -> None:
        engine = self._engine()
        self.assertTrue(engine.cfg.runtime.isolated_hold_course)
        point = engine.points[1]
        point.sensor_emulator.time_s = 10.0
        engine._last_range_time = [10.0, 5.0, 10.0, 10.0, 10.0, 10.0]
        point.velocity = np.array([1.0, 0.0, 0.0])
        self.assertTrue(engine._hold_course(1, point))
        np.testing.assert_allclose(point.desired_acceleration[:2], [0.0, 0.0], atol=0.05)
        point.velocity = np.array([1.5, 0.0, 0.0])          # it sped up -> brake back
        self.assertTrue(engine._hold_course(1, point))
        self.assertLess(point.desired_acceleration[0], -0.5)

    def test_connected_drone_is_not_held(self) -> None:
        engine = self._engine()
        point = engine.points[0]
        point.sensor_emulator.time_s = 10.0
        engine._last_range_time = [9.9] * 6
        self.assertFalse(engine._hold_course(0, point))

    def test_off_in_v5(self) -> None:
        from simulator.experiments.campaign import V5_OVERRIDES

        engine = self._engine(**V5_OVERRIDES)
        engine._last_range_time = [0.0] * 6
        engine.points[1].sensor_emulator.time_s = 10.0
        self.assertFalse(engine._hold_course(1, engine.points[1]))


if __name__ == "__main__":
    unittest.main()
