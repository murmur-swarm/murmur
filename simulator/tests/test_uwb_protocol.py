"""Frame-level ranging protocol model (simulator/core/uwb_protocol.py)."""

from __future__ import annotations

import unittest
from dataclasses import replace

import numpy as np

from simulator.core.uwb_protocol import (
    FrameLoss,
    InterleavedRangingProtocol,
    ProtocolTiming,
    balanced_schedule,
    quantize_range,
)

DT = 0.01


def _exact(_i: int, _j: int, distance: float) -> float:
    return distance


def _hexagon(n: int = 6, radius: float = 3.0) -> np.ndarray:
    angles = 2.0 * np.pi * np.arange(n) / n
    return np.column_stack([radius * np.cos(angles), radius * np.sin(angles), np.zeros(n)])


def _run(protocol, duration_s, positions_at, enabled=None):
    """Drive the model like the engine does; return per-step deliveries."""
    out = []
    steps = int(round(duration_s / DT))
    for step in range(steps + 1):
        t = step * DT
        out.append((t, protocol.advance(t, positions_at(t), enabled)))
    return out


def _protocol(n=6, timing="firmware", loss=FrameLoss(), seed=1, holdover=False, measure=_exact):
    return InterleavedRangingProtocol(
        n,
        ProtocolTiming.preset(timing, n),
        loss,
        np.random.default_rng(seed),
        measure,
        holdover=holdover,
    )


class ScheduleAndTimingTests(unittest.TestCase):
    def test_schedule_for_six_matches_the_paper_table(self) -> None:
        self.assertEqual(
            balanced_schedule(6),
            [(1, [2, 3, 6]), (2, [3, 4, 6]), (3, [4, 5, 6]), (4, [1, 5, 6]), (5, [1, 2, 6])],
        )

    def test_schedule_covers_every_pair_once_with_minimal_load(self) -> None:
        for n in range(2, 30):
            pairs = [tuple(sorted((i, j))) for i, rs in balanced_schedule(n) for j in rs]
            self.assertEqual(len(pairs), n * (n - 1) // 2)
            self.assertEqual(len(set(pairs)), len(pairs))
            self.assertEqual(max(len(rs) for _, rs in balanced_schedule(n)), (n + 1) // 2)

    def test_cycle_durations_of_table_i(self) -> None:
        self.assertAlmostEqual(ProtocolTiming.firmware(6).cycle_s, 0.132)
        self.assertAlmostEqual(ProtocolTiming.radio_anchored(6).cycle_s, 0.0505)
        self.assertAlmostEqual(ProtocolTiming.firmware(7).slot_s, 0.011)  # N = 7 needs 11 ms
        self.assertAlmostEqual(ProtocolTiming.firmware(6).phase_s, 0.002)

    def test_quantization(self) -> None:
        self.assertAlmostEqual(quantize_range(1.2399, "truncate_cm"), 1.23)
        self.assertAlmostEqual(quantize_range(1.2399, "round_cm"), 1.24)
        self.assertAlmostEqual(quantize_range(1.2399, "none"), 1.2399)


class LosslessDeliveryTests(unittest.TestCase):
    def test_every_copy_gets_every_pair_once_per_cycle(self) -> None:
        protocol = _protocol()
        points = _hexagon()
        result = _run(protocol, 1.0, lambda t: points)
        n_cycles = protocol.stats.cycles
        counts = np.zeros((6, 6, 6), dtype=int)  # copy, a, b
        for _, deliveries in result:
            for m, d in enumerate(deliveries):
                for (a, b), value in d.ranges.items():
                    counts[m, a, b] += 1
                    self.assertAlmostEqual(value, float(np.linalg.norm(points[a] - points[b])))
        # Every completed cycle (reports out) is delivered in full to every copy.
        delivered_cycles = counts[0, 0, 1]
        self.assertIn(delivered_cycles, (n_cycles - 1, n_cycles))
        for m in range(6):
            for a in range(6):
                for b in range(a + 1, 6):
                    self.assertEqual(counts[m, a, b], delivered_cycles)
        self.assertEqual(protocol.stats.ranging_ratio, 1.0)

    def test_update_rate_is_one_over_the_cycle(self) -> None:
        for timing in ("firmware", "anchored"):
            protocol = _protocol(timing=timing)
            points = _hexagon()
            result = _run(protocol, 5.0, lambda t: points)
            times = [t for t, d in result if (0, 1) in d[3].ranges]
            period = np.mean(np.diff(times))
            self.assertAlmostEqual(period, protocol.timing.cycle_s, delta=DT)

    def test_range_refers_to_the_response_instant(self) -> None:
        protocol = _protocol()
        base = _hexagon()
        velocity = np.zeros((6, 3))
        velocity[2] = [2.0, -1.0, 0.0]   # drone 3 moves, others hover

        def positions(t):
            return base + velocity * t

        first = None
        for t, deliveries in _run(protocol, 0.5, positions):
            if (0, 2) in deliveries[0].ranges:
                first = deliveries[0]
                break
        self.assertIsNotNone(first)
        instant = first.instants[(0, 2)]
        # Pair (1,3) is block 1, responder index 1: t_P + 1 phase + Q offset.
        t = protocol.timing
        expected = t.beacon_s + t.poll_offset_s + t.phase_s + t.response_offset_s
        self.assertAlmostEqual(instant, expected, places=12)
        p = positions(instant)
        self.assertAlmostEqual(first.ranges[(0, 2)], float(np.linalg.norm(p[2] - p[0])), places=9)


class LossTests(unittest.TestCase):
    def test_beacon_loss_removes_all_ranges_of_the_drone(self) -> None:
        protocol = _protocol(loss=FrameLoss(beacon=1.0))
        result = _run(protocol, 1.0, lambda t: _hexagon())
        self.assertTrue(all(not d.ranges for _, ds in result for d in ds))
        self.assertEqual(protocol.stats.measured_ranges, 0)

    def test_holdover_bridges_missed_beacons(self) -> None:
        for holdover, expect_ranges in ((True, True), (False, False)):
            protocol = _protocol(holdover=holdover)
            points = _hexagon()
            _run(protocol, 0.3, lambda t: points)          # learn the schedule
            protocol.loss = FrameLoss(beacon=1.0)          # then lose every beacon
            measured_before = protocol.stats.measured_ranges
            for step in range(31, 101):
                protocol.advance(step * DT, points)
            self.assertEqual(protocol.stats.measured_ranges > measured_before + 15, expect_ranges)

    def test_report_loss_leaves_each_copy_with_its_own_ranges(self) -> None:
        protocol = _protocol(loss=FrameLoss(report=1.0))
        result = _run(protocol, 1.0, lambda t: _hexagon())
        responders = {}
        for i, rs in balanced_schedule(6):
            for j in rs:
                responders[(min(i, j) - 1, max(i, j) - 1)] = j - 1
        seen = [set() for _ in range(6)]
        for _, deliveries in result:
            for m, d in enumerate(deliveries):
                seen[m] |= set(d.ranges)
        for m in range(6):
            self.assertEqual(seen[m], {k for k, j in responders.items() if j == m})

    def test_poll_loss_abandons_every_block(self) -> None:
        protocol = _protocol(loss=FrameLoss(poll=1.0))
        _run(protocol, 1.0, lambda t: _hexagon())
        self.assertEqual(protocol.stats.measured_ranges, 0)
        self.assertEqual(protocol.stats.blocks_abandoned, protocol.stats.blocks_run)

    def test_late_final_loses_the_block(self) -> None:
        protocol = _protocol(loss=FrameLoss(final_late=1.0))
        _run(protocol, 1.0, lambda t: _hexagon())
        self.assertEqual(protocol.stats.measured_ranges, 0)
        self.assertEqual(protocol.stats.finals_late, protocol.stats.blocks_run)

    def test_response_loss_costs_single_ranges(self) -> None:
        protocol = _protocol(loss=FrameLoss(response=0.3), seed=4)
        _run(protocol, 20.0, lambda t: _hexagon())
        self.assertAlmostEqual(protocol.stats.ranging_ratio, 0.7, delta=0.03)
        self.assertGreater(protocol.stats.partial_finals, 0)

    def test_disabled_drone_neither_ranges_nor_reports(self) -> None:
        protocol = _protocol()
        enabled = np.array([True, True, True, False, True, True])
        result = _run(protocol, 1.0, lambda t: _hexagon(), enabled)
        for _, deliveries in result:
            for d in deliveries:
                self.assertFalse(any(3 in key for key in d.ranges))

    def test_reproducible(self) -> None:
        a = _protocol(loss=FrameLoss(poll=0.2, report=0.2), seed=9)
        b = _protocol(loss=FrameLoss(poll=0.2, report=0.2), seed=9)
        ra = _run(a, 2.0, lambda t: _hexagon())
        rb = _run(b, 2.0, lambda t: _hexagon())
        self.assertEqual([[d.ranges for d in ds] for _, ds in ra], [[d.ranges for d in ds] for _, ds in rb])


class EngineIntegrationTests(unittest.TestCase):
    def _case(self, **kw):
        from simulator.experiments.ekf_ladder_diagnostic import Case

        base = Case("hexagon_2d", 2, "swarm", variant="imu", duration_s=6.0, seed=3,
                    position_gain=4.0, velocity_gain=4.0, integral_gain=2.0)
        return replace(base, **kw)

    def test_swarm_simulation_runs_on_the_protocol(self) -> None:
        from simulator.experiments.ekf_ladder_diagnostic import build_runner

        _, engine = build_runner(self._case(ranging_protocol="interleaved"))
        for _ in range(300):
            engine.step()
        protocol = engine.ranging_protocol
        self.assertIsNotNone(protocol)
        self.assertGreater(protocol.stats.cycles, 20)
        self.assertEqual(protocol.stats.ranging_ratio, 1.0)
        positions = np.asarray([p.position for p in engine.points])[:, :2]
        self.assertTrue(np.all(np.isfinite(positions)))

    def test_ideal_mode_is_unchanged(self) -> None:
        from simulator.experiments.ekf_ladder_diagnostic import build_runner

        _, engine = build_runner(self._case())
        for _ in range(50):
            engine.step()
        self.assertIsNone(engine.ranging_protocol)

    def test_interleaved_requires_the_swarm_estimator(self) -> None:
        from simulator.config import SimulationConfig
        from simulator.config.validation import _validate_simulation_config

        cfg = SimulationConfig(seed=1)
        cfg.sensors.ranging_protocol = "interleaved"
        with self.assertRaises(ValueError):
            _validate_simulation_config(cfg)


if __name__ == "__main__":
    unittest.main()


class ResponderWithoutBeaconTests(unittest.TestCase):
    """Firmware semantics (murmur_uwb): a responder answers a POLL also without
    the cycle's beacon; the legacy model (Table V) keeps it silent."""

    @staticmethod
    def _stats(responder_without_beacon: bool, holdover: bool):
        protocol = InterleavedRangingProtocol(
            6, ProtocolTiming.preset("anchored", 6), FrameLoss(beacon=0.3), np.random.default_rng(7),
            _exact, holdover=holdover, responder_without_beacon=responder_without_beacon)
        points = np.array([[3.0 * np.cos(a), 3.0 * np.sin(a), 0.0]
                           for a in np.linspace(0.0, 2.0 * np.pi, 6, endpoint=False)])
        _run(protocol, 20.0, lambda t: points)
        return protocol.stats

    def test_without_holdover_answering_responders_measure_more(self) -> None:
        legacy = self._stats(False, holdover=False)
        firmware = self._stats(True, holdover=False)
        self.assertGreater(firmware.measured_ranges, legacy.measured_ranges)
        self.assertLess(firmware.partial_finals, legacy.partial_finals)

    def test_with_holdover_both_semantics_agree(self) -> None:
        a = self._stats(False, holdover=True)
        b = self._stats(True, holdover=True)
        # identical except before a drone's first beacon (no schedule to hold over)
        self.assertLess(abs(a.measured_ranges - b.measured_ranges), 0.01 * a.measured_ranges)
        self.assertLess(abs(a.partial_finals - b.partial_finals), 0.05 * a.blocks_run)
