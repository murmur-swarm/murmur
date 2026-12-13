"""Rigid pair subsets and their TDMA schedule (core/ranging_graph.py)."""

from __future__ import annotations

import unittest

import numpy as np

from simulator.core.ranging_graph import (
    horizontal_positions,
    is_redundantly_rigid,
    is_rigid,
    nearest_neighbour_pairs,
    rigid_ranging_pairs,
    subset_schedule,
)
from simulator.core.uwb_protocol import FrameLoss, InterleavedRangingProtocol, ProtocolTiming


def _ring(n: int, spacing: float = 3.0) -> np.ndarray:
    a = 2 * np.pi * np.arange(n) / n
    return np.c_[np.cos(a), np.sin(a)] * spacing / (2 * np.sin(np.pi / n))


def _dist(p: np.ndarray) -> np.ndarray:
    return np.linalg.norm(p[:, None] - p[None], axis=-1)


class RigidityTests(unittest.TestCase):
    def test_triangle_rigid_square_not(self) -> None:
        tri = np.array([[0.0, 0.0], [1.0, 0.0], [0.3, 0.8]])
        self.assertTrue(is_rigid(tri, [(0, 1), (1, 2), (0, 2)]))
        sq = np.array([[0.0, 0.0], [1.0, 0.0], [1.1, 1.0], [0.0, 0.9]])
        self.assertFalse(is_rigid(sq, [(0, 1), (1, 2), (2, 3), (0, 3)]))
        self.assertTrue(is_rigid(sq, [(0, 1), (1, 2), (2, 3), (0, 3), (0, 2)]))
        self.assertFalse(is_redundantly_rigid(sq, [(0, 1), (1, 2), (2, 3), (0, 3), (0, 2)]))

    def test_mds_recovers_distances(self) -> None:
        p = _ring(7)
        q = horizontal_positions(_dist(p))
        np.testing.assert_allclose(_dist(q), _dist(p), atol=1e-9)

    def test_heights_are_removed(self) -> None:
        p = _ring(6)
        h = np.tile([0.0, 1.0, 0.0, 1.0, 0.0, 1.0], (6, 1))
        h = h - h.T
        d3 = np.sqrt(_dist(p) ** 2 + h ** 2)
        np.testing.assert_allclose(_dist(horizontal_positions(d3, h)), _dist(p), atol=1e-9)

    def test_rigid_subset_is_small_rigid_and_redundant(self) -> None:
        for n in (6, 8, 10, 12):
            d = _dist(_ring(n))
            pairs = rigid_ranging_pairs(d)
            self.assertLess(len(pairs), n * (n - 1) // 2)
            pos = horizontal_positions(d) + np.random.default_rng(1).normal(0, 1e-3, (n, 2))
            self.assertTrue(is_redundantly_rigid(pos, pairs))

    def test_more_neighbours_more_pairs(self) -> None:
        d = _dist(_ring(12))
        self.assertGreater(len(rigid_ranging_pairs(d, min_neighbours=6)), len(rigid_ranging_pairs(d)))
        self.assertEqual(len(nearest_neighbour_pairs(d, 11)), 66)

    def test_small_swarms_use_all_pairs(self) -> None:
        self.assertEqual(len(rigid_ranging_pairs(_dist(_ring(3)))), 3)


class ScheduleTests(unittest.TestCase):
    def test_every_pair_once_sink_never_initiates_and_balanced(self) -> None:
        for n in (6, 8, 10, 12):
            pairs = rigid_ranging_pairs(_dist(_ring(n)))
            rows = subset_schedule(n, pairs)
            got = sorted(tuple(sorted((i - 1, j - 1))) for i, rs in rows for j in rs)
            self.assertEqual(got, sorted(pairs))
            self.assertNotIn(n, [i for i, _ in rows])
            self.assertLessEqual(max(len(r) for _, r in rows), int(np.ceil(len(pairs) / (n - 1))) + 1)

    def test_protocol_with_subset_measures_only_those_pairs(self) -> None:
        n = 8
        pairs = rigid_ranging_pairs(_dist(_ring(n)))
        rows = subset_schedule(n, pairs)
        cap = max(len(r) for _, r in rows)
        timing = ProtocolTiming.radio_anchored(n, cap)
        self.assertLess(timing.cycle_s, ProtocolTiming.radio_anchored(n).cycle_s)
        protocol = InterleavedRangingProtocol(
            n, timing, FrameLoss(), np.random.default_rng(1), lambda i, j, d: d, schedule=rows
        )
        pos = np.c_[_ring(n), np.zeros(n)]
        seen = set()
        for k in range(int(1.0 / 0.01)):
            for delivery in protocol.advance(k * 0.01, pos):
                seen |= set(delivery.ranges)
        self.assertEqual(seen, set(pairs))
        self.assertAlmostEqual(protocol.stats.ranging_ratio, 1.0)

    def test_cap_smaller_than_schedule_rejected(self) -> None:
        n = 8
        with self.assertRaises(ValueError):
            InterleavedRangingProtocol(
                n, ProtocolTiming.radio_anchored(n, 1), FrameLoss(), np.random.default_rng(1),
                lambda i, j, d: d, schedule=subset_schedule(n, rigid_ranging_pairs(_dist(_ring(n)))),
            )


class EngineTests(unittest.TestCase):
    def test_engine_builds_rigid_schedule_and_faster_cycle(self) -> None:
        from simulator.experiments.campaign import make_case
        from simulator.experiments.ekf_ladder_diagnostic import build_runner

        common = dict(ranging_timing="radio", radio="6m8_p128")
        rigid = build_runner(make_case("ring:12", 1, 2.0, ranging_pairs="rigid", **common))[1]
        full = build_runner(make_case("ring:12", 1, 2.0, **common))[1]
        self.assertLess(len(rigid.ranged_pairs), 66)
        self.assertLess(rigid._ranging_cycle_s(), full._ranging_cycle_s())
        self.assertGreater(1.0 / rigid._ranging_cycle_s(), 10.0)
        protocol = rigid._build_ranging_protocol(0.0)
        self.assertEqual(protocol.schedule, rigid._ranging_schedule())
        self.assertIsNone(full._ranging_schedule())


if __name__ == "__main__":
    unittest.main()
