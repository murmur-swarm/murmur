"""Absent members (member timeout): generator masking and held relative input."""

from __future__ import annotations

import unittest

import numpy as np

from simulator.estimation.swarm_ekf import SwarmEKF, SwarmEKFConfig

CFG = SwarmEKFConfig(
    estimate_acceleration_bias=True,
    acceleration_bias_std=0.05,
    acceleration_bias_random_walk=1e-3,
    observability_constrained=True,
    rotation_std_cap_deg=5.0,
)


def _ring(n: int, radius: float = 3.0) -> np.ndarray:
    angles = 2.0 * np.pi * np.arange(n) / n
    return np.column_stack([radius * np.cos(angles), radius * np.sin(angles)])


def _filter(n: int = 5) -> SwarmEKF:
    ekf = SwarmEKF(initial_positions=_ring(n), spatial_dimension=2, cfg=CFG)
    rng = np.random.default_rng(3)
    for k in range(n):
        ekf.set_acceleration(k, rng.normal(0.0, 0.3, size=2))
    return ekf


class MembershipTests(unittest.TestCase):
    def test_no_absent_member_leaves_generator_unchanged(self) -> None:
        ekf = _filter()
        before = ekf.rotation_generator().copy()
        ekf.set_inactive_members([])
        np.testing.assert_array_equal(ekf.rotation_generator(), before)

    def test_absent_member_is_removed_from_every_generator_block(self) -> None:
        ekf = _filter()
        full = ekf.rotation_generator().copy()
        ekf.set_inactive_members([2])
        masked = ekf.rotation_generator()
        h, d, i = ekf._half, 2, 1          # drone 2 -> state block 1
        blocks = masked.size // h
        for b in range(blocks):
            seg = slice(b * h + i * d, b * h + (i + 1) * d)
            np.testing.assert_array_equal(masked[seg], 0.0)
            other = np.ones(h, dtype=bool)
            other[i * d : (i + 1) * d] = False
            np.testing.assert_array_equal(masked[b * h : (b + 1) * h][other], full[b * h : (b + 1) * h][other])

    def test_reference_drone_cannot_be_absent(self) -> None:
        ekf = _filter()
        ekf.set_inactive_members([0, 3])
        self.assertEqual(ekf.inactive_members, frozenset({3}))

    def test_absent_member_is_predicted_without_relative_acceleration(self) -> None:
        ekf = _filter()
        ekf.set_inactive_members([2])
        i = 1
        v0 = ekf.velocity_of(2).copy() - ekf.velocity_of(0)
        beta = ekf.x[2 * ekf._half + 2 * i : 2 * ekf._half + 2 * i + 2].copy()
        ekf.predict_to(1.0)
        v1 = ekf.velocity_of(2) - ekf.velocity_of(0)
        # only the (estimated) bias acts on an absent member: v changes by -beta * dt
        np.testing.assert_allclose(v1 - v0, -beta, atol=1e-12)

    def test_absent_member_survives_copy(self) -> None:
        ekf = _filter()
        ekf.set_inactive_members([4])
        self.assertEqual(ekf.copy().inactive_members, frozenset({4}))


if __name__ == "__main__":
    unittest.main()
